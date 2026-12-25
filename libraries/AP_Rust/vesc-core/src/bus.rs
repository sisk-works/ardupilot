//! One bus with motor controllers and battery packs, as the autopilot sees it.
//!
//! The CAN thread gives each frame to [`Bus::receive`] and asks
//! [`Bus::next_frame`] what to send. The main loop calls [`Bus::tick`] at 10 Hz
//! and takes the events and the alarm. The caller has the lock.

use crate::age;
use crate::faults::Faults;
use crate::motors::MOTORS;
use crate::packs::{News, Packs, LOST_MS};
use crate::winch::{self, End, Winch};
use vesc_can::monitor::{Release, Releaser};
use vesc_can::motor::{Motor, Motors};
use vesc_can::{cmd, Frame};

/// Motor controllers send their status at 50 Hz.
pub const MOTOR_SILENT_MS: u32 = 1000;
/// The packs must be weak for this time. It is longer than a step in the throttle.
pub const LOW_POWER_MS: u32 = 3000;
/// Longer than [`LOST_MS`], so that each lost pack is in the messages first
pub const NO_PACK_MS: u32 = LOST_MS * 2;

/// Values from parameters, and the state of the vehicle
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Limits {
    /// W, the packs must be able to give this. 0 = no limit
    pub power: f32,
    /// Packs that must carry the bus before arming
    pub packs: u8,
    /// Battery slots for single packs
    pub slots: u8,
    pub armed: bool,
    pub winch: winch::Setup,
}

/// What happened, for a message to the operator
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum What {
    #[default]
    None = 0,
    /// `n` is the slot, 255 = no slot is free
    PackFound = 1,
    PackOff = 2,
    PackGone = 3,
    PackLost = 4,
    PackFault = 5,
    Released = 6,
    ReleaseFailed = 7,
    /// `value` is the power in W
    LowPower = 8,
    NoPack = 9,
    /// `n` is the number of the motor
    MotorFound = 10,
    MotorSilent = 11,
    /// `value` is the fault code
    MotorFault = 12,
    MotorFaultGone = 13,
    /// The line has the length of the command
    WinchThere = 14,
    WinchStalled = 15,
    /// The hook is at the reel
    WinchFull = 16,
    /// `id` is the pack that the winch pulled into its bay
    WinchPack = 17,
    /// The controller or the main loop was silent
    WinchStopped = 18,
}

/// `id` is the CAN ID of the pack or the motor controller
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Event {
    pub what: What,
    pub id: u8,
    pub n: u8,
    pub value: u16,
}

/// No slot, no motor
pub const NOTHING: u8 = 255;

/// Reason for a failsafe of the vehicle. A higher one replaces a lower one.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Alarm {
    #[default]
    None = 0,
    LowPower = 1,
    PackLost = 2,
    PackFault = 3,
    /// No pack carries the bus
    NoPack = 4,
}

/// Answer to a request for a release
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Answer {
    Started = 0,
    /// No such pack
    Unknown = 1,
    /// No other pack carries the bus
    LastPack = 2,
    /// The other packs can not give the current of now
    TooWeak = 3,
    /// Another release is not complete
    Busy = 4,
}

/// Why the vehicle must not arm
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum Refusal {
    #[default]
    None = 0,
    /// `id` is the pack
    ReleaseActive = 1,
    /// `n`, `id`: the motor
    MotorSilent = 2,
    /// `value` is the fault code
    MotorFault = 3,
    PackFault = 4,
    /// `n` packs carry the bus, `value` are necessary
    FewPacks = 5,
    /// `value` is the power in W
    LowPower = 6,
    /// The controller of the winch does not send status 1 and 5
    WinchSilent = 7,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Check {
    pub refusal: Refusal,
    pub id: u8,
    pub n: u8,
    pub value: u16,
}

/// The oldest events first. When it is full, new ones are dropped.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Events {
    list: [Event; 16],
}

impl Events {
    fn push(&mut self, event: Event) {
        if let Some(place) = self.list.iter_mut().find(|e| e.what == What::None) {
            *place = event;
        }
    }

    fn pop(&mut self) -> Option<Event> {
        let first = *self.list.first()?;
        self.list.rotate_left(1);
        *self.list.last_mut()? = Event::default();
        (first.what != What::None).then_some(first)
    }
}

/// State of one motor controller in the messages
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Watch {
    alive: bool,
    fault: u8,
}

/// A state that must last for a time in both directions
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Lasting {
    since: Option<u32>,
    on: bool,
}

impl Lasting {
    /// True one time, when `now_on` lasted for `limit`.
    fn update(&mut self, now_on: bool, limit: u32, now: u32) -> bool {
        if now_on == self.on {
            self.since = None;
            return false;
        }
        let since = *self.since.get_or_insert(now);
        if age(now, since) < limit {
            return false;
        }
        (self.on, self.since) = (now_on, None);
        now_on
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bus {
    ids: [u8; MOTORS],
    count: u8,
    status: Motors,
    faults: Faults,
    watch: [Watch; MOTORS],
    packs: Packs,
    releaser: Releaser,
    release_id: u8,
    release_told: bool,
    /// First frame of a release, for the CAN thread
    first: Option<Frame>,
    events: Events,
    alarm: Alarm,
    low_power: Lasting,
    no_pack: Lasting,
    /// A pack carried the bus since the start. If not, the vehicle has another battery.
    has_packs: bool,
    winch: Winch,
    armed: bool,
}

fn whole(v: f32) -> u16 {
    u16::try_from(vesc_can::codec::round_i32(v.clamp(0.0, 65535.0))).unwrap_or(0)
}

impl Bus {
    /// CAN ID of motor 1, 2, ... and then of the winch. More than [`MOTORS`] are not used.
    pub fn configure(&mut self, ids: &[u8]) {
        self.ids.iter_mut().zip(ids).for_each(|(place, id)| *place = *id);
        self.count = u8::try_from(ids.len().min(MOTORS)).unwrap_or(0);
    }

    fn ids(&self) -> &[u8] {
        self.ids.get(..usize::from(self.count)).unwrap_or(&[])
    }

    /// Takes a frame from the bus. False: it is not for us.
    pub fn receive(&mut self, frame: &Frame, now: u32) -> bool {
        if self.status.receive(frame, now) {
            if frame.cmd() == Some(cmd::STATUS_5) && frame.id() == self.winch.id() {
                self.status.get(frame.id()).into_iter().for_each(|m| self.winch.follow(m.tacho));
            }
            return true;
        }
        self.faults.receive(self.ids.get(..usize::from(self.count)).unwrap_or(&[]), frame).is_some() || self.packs.receive(frame, now)
    }

    /// The next frame to send, or `None`. Motor commands are in [`crate::motors`].
    pub fn next_frame(&mut self, now: u32) -> Option<Frame> {
        let ids = self.ids.get(..usize::from(self.count)).unwrap_or(&[]);
        self.first.take().or_else(|| self.releaser.poll(self.packs.table(), now)).or_else(|| self.winch.frame(now)).or_else(|| self.faults.request(ids, now))
    }

    /// Finds what changed. Call it at about 10 Hz.
    pub fn tick(&mut self, limits: &Limits, now: u32) {
        let (events, mut alarm) = (&mut self.events, Alarm::None);
        self.packs.tick(limits.slots, now, |news| {
            let (what, id, n) = match news {
                News::Found(id, slot) => (What::PackFound, id, slot.unwrap_or(NOTHING)),
                News::Off(id) => (What::PackOff, id, 0),
                News::Gone(id) => (What::PackGone, id, 0),
                News::Lost(id) => (What::PackLost, id, 0),
                News::Fault(id) => (What::PackFault, id, 0),
            };
            if what == What::PackFound {
                self.winch.on_pack(id, now);
            }
            events.push(Event { what, id, n, value: 0 });
            alarm = alarm.max(match what {
                What::PackLost => Alarm::PackLost,
                What::PackFault => Alarm::PackFault,
                _ => Alarm::None,
            });
        });
        self.watch_release();
        self.watch_motors(now);
        self.watch_winch(limits, now);
        alarm = alarm.max(self.watch_power(limits, now));
        // An event on the ground must not start a failsafe after the takeoff.
        self.alarm = if limits.armed { self.alarm.max(alarm) } else { Alarm::None };
    }

    fn watch_release(&mut self) {
        let what = match self.releaser.step() {
            Release::Done => What::Released,
            Release::Failed => What::ReleaseFailed,
            _ => return,
        };
        if !self.release_told {
            self.release_told = true;
            self.events.push(Event { what, id: self.release_id, ..Event::default() });
        }
    }

    fn watch_motors(&mut self, now: u32) {
        let count = usize::from(self.count);
        for (n, (id, watch)) in (0u8..).zip(self.ids.iter().zip(&mut self.watch)).take(count) {
            let mut tell = |what, value| self.events.push(Event { what, id: *id, n, value });
            let alive = self.status.get(*id).is_some_and(|m| m.alive(now, MOTOR_SILENT_MS));
            if alive != watch.alive {
                tell(if alive { What::MotorFound } else { What::MotorSilent }, 0);
            }
            if !alive {
                self.faults.forget(n);
            }
            let fault = self.faults.code(n);
            if fault != watch.fault && alive {
                tell(if fault == 0 { What::MotorFaultGone } else { What::MotorFault }, u16::from(if fault == 0 { watch.fault } else { fault }));
            }
            *watch = Watch { alive, fault };
        }
    }

    fn watch_winch(&mut self, limits: &Limits, now: u32) {
        let setup = &limits.winch;
        if core::mem::replace(&mut self.armed, limits.armed) && !limits.armed {
            // the current that holds the line makes the motor hot
            self.winch.command(winch::action::RELAXED, 0.0, 0.0, true);
        }
        let (what, id) = match self.winch.tick(setup, self.status.get(setup.id), now) {
            None => return,
            Some(End::There) => (What::WinchThere, 0),
            Some(End::Stalled) => (What::WinchStalled, 0),
            Some(End::Full) => (What::WinchFull, 0),
            Some(End::Pack(id)) => (What::WinchPack, id),
            Some(End::Silent) => (What::WinchStopped, 0),
        };
        self.events.push(Event { what, id, ..Event::default() });
    }

    /// The packs together, only for a vehicle that is armed: on the ground they come and go.
    fn watch_power(&mut self, limits: &Limits, now: u32) -> Alarm {
        let total = self.packs.total(now);
        self.has_packs |= total.sharing > 0;
        if !limits.armed {
            (self.low_power, self.no_pack) = (Lasting::default(), Lasting::default());
            return Alarm::None;
        }
        let power = total.power();
        let weak = limits.power > 0.0 && power < limits.power && total.sharing > 0;
        let mut alarm = Alarm::None;
        if self.low_power.update(weak, LOW_POWER_MS, now) {
            self.events.push(Event { what: What::LowPower, value: whole(power), ..Event::default() });
            alarm = Alarm::LowPower;
        }
        if self.no_pack.update(total.sharing == 0 && self.has_packs, NO_PACK_MS, now) {
            self.events.push(Event { what: What::NoPack, ..Event::default() });
            alarm = Alarm::NoPack;
        }
        alarm
    }

    pub fn pop_event(&mut self) -> Option<Event> {
        self.events.pop()
    }

    /// The highest alarm since the last call. It comes one time.
    pub fn take_alarm(&mut self) -> Alarm {
        core::mem::take(&mut self.alarm)
    }

    #[must_use]
    pub const fn packs(&self) -> &Packs {
        &self.packs
    }

    /// Motor `n`: values and fault code. `None` when it never sent anything.
    #[must_use]
    pub fn motor(&self, n: u8) -> Option<(&Motor, u8)> {
        let id = self.ids().get(usize::from(n))?;
        Some((self.status.get(*id)?, self.faults.code(n)))
    }

    /// The winch, and the last status of its controller
    #[must_use]
    pub fn winch(&self) -> (&Winch, Option<&Motor>) {
        (&self.winch, self.status.get(self.winch.id()))
    }

    /// See [`Winch::command`]
    pub fn winch_command(&mut self, action: u8, length: f32, rate: f32, now: u32) -> winch::Answer {
        let ready = winch::ready(self.status.get(self.winch.id()), now);
        self.winch.command(action, length, rate, ready)
    }

    #[must_use]
    pub const fn release_active(&self) -> bool {
        matches!(self.releaser.step(), Release::Leaving | Release::Opening)
    }

    /// Takes the pack with CAN ID `id` off the bus and opens its latches. 0: the
    /// pack with the lowest charge. Gives the ID of the pack.
    pub fn release(&mut self, id: u8, now: u32) -> (Answer, u8) {
        let table = self.packs.table();
        let id = if id == 0 { self.packs.lowest(now).unwrap_or(0) } else { id };
        if self.release_active() {
            return (Answer::Busy, id);
        }
        let Some(pack) = table.get(id).filter(|p| p.share.is_some_and(|s| age(now, s.t) < vesc_can::PEER_AGE_MS)) else {
            return (Answer::Unknown, id);
        };
        let others = self.packs.total_without(Some(id), now);
        if others.sharing == 0 {
            return (Answer::LastPack, id);
        }
        if pack.carries(now) && others.i_max < self.packs.total(now).i_bus {
            return (Answer::TooWeak, id);
        }
        self.first = self.releaser.request(table, id, now);
        if self.first.is_none() {
            return (Answer::Unknown, id);
        }
        (self.release_id, self.release_told) = (id, false);
        (Answer::Started, id)
    }

    /// The first reason not to arm
    #[must_use]
    pub fn check(&self, limits: &Limits, now: u32) -> Check {
        if self.release_active() {
            return Check { refusal: Refusal::ReleaseActive, id: self.release_id, ..Check::default() };
        }
        for (n, id) in (0u8..).zip(self.ids()) {
            let bad = |refusal, value| Check { refusal, id: *id, n, value };
            match self.motor(n) {
                Some((m, _)) if !m.t_status.is_some_and(|t| age(now, t) < MOTOR_SILENT_MS) => return bad(Refusal::MotorSilent, 0),
                None => return bad(Refusal::MotorSilent, 0),
                Some((_, 0)) => {}
                Some((_, fault)) => return bad(Refusal::MotorFault, u16::from(fault)),
            }
        }
        if limits.winch.id != 0 && !winch::ready(self.status.get(limits.winch.id), now) {
            return Check { refusal: Refusal::WinchSilent, id: limits.winch.id, ..Check::default() };
        }
        if let Some(id) = self.packs.with_fault(now) {
            return Check { refusal: Refusal::PackFault, id, ..Check::default() };
        }
        let total = self.packs.total(now);
        if total.sharing < limits.packs {
            return Check { refusal: Refusal::FewPacks, n: total.sharing, value: u16::from(limits.packs), ..Check::default() };
        }
        if limits.power > 0.0 && total.power() < limits.power {
            return Check { refusal: Refusal::LowPower, value: whole(total.power()), ..Check::default() };
        }
        Check::default()
    }
}

//! One bus with motor controllers and battery packs, as the autopilot sees it.
//!
//! The CAN thread gives each frame to [`Bus::receive`] and asks
//! [`Bus::next_frame`] what to send. The main loop calls [`Bus::tick`] at 10 Hz
//! and takes the events and the alarm. The caller has the lock.

use crate::bay::{Bay, Do, Watch as BayWatch};
use crate::faults::Faults;
use crate::motors::MOTORS;
use crate::packs::{News, Packs, Total, COOL_MS, HOT_MS};
use crate::stop::{Stop, FRESH_MS, SILENT_MS};
use crate::supply::{self, Controller, State, Supply};
use crate::winch::{self, End, Winch};
use crate::{age, Lasting};
use vesc_can::monitor::{Release, Releaser};
use vesc_can::motor::{Motor, Motors};
use vesc_can::{cmd, Frame};

/// Motor controllers send their status at 50 Hz.
pub const MOTOR_SILENT_MS: u32 = 1000;
/// The packs must be weak for this time. It is longer than a step in the throttle.
pub const LOW_POWER_MS: u32 = 3000;
/// The failsafe of hot packs waits for a pickup for this time. 6 minutes of power stay at its start
pub const PICKUP_MS: u32 = 90_000;
/// A new pack carries the bus in this time after the winch pulled it in
pub const JOIN_MS: u32 = 10_000;
/// The measured voltage of the bus and the voltage of the packs must agree before arming
pub const VOLTAGE_ERROR: f32 = 0.1;

/// Values from parameters, and the state of the vehicle
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Limits {
    /// W, the packs must be able to give this. 0 = no limit
    pub power: f32,
    /// W, full throttle. In flight a pack can go only when the others can give this. 0 = the load of now is enough
    pub full: f32,
    /// V, the bus from a sensor of the autopilot. Negative = no value
    pub v_bus: f32,
    /// V, a lower bus is dead. 0 = voltages do not count
    pub v_min: f32,
    /// Packs that must carry the bus before arming
    pub packs: u8,
    /// Battery slots for single packs
    pub slots: u8,
    pub armed: bool,
    /// Proof that the vehicle stands on the ground. It counts at the time of arming
    pub ground: bool,
    /// The autopilot must have a value for `v_bus`
    pub measured: bool,
    pub winch: winch::Setup,
}

impl Limits {
    fn measured(&self) -> Option<f32> {
        Some(self.v_bus).filter(|v| v.is_finite() && *v >= 0.0)
    }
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
    /// `n` is the number of the next try, 0 = none
    ReleaseFailed = 7,
    /// `value` is the power in W
    LowPower = 8,
    /// `n` is the [`State`] of the bus, `value` its voltage in 0.1 V, 0 = not known
    Supply = 9,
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
    /// Motor `n` has no current, or it is blocked. `value` is 1 when its controller is silent: the packs do not give its current
    MotorStopped = 19,
    /// All motor controllers are silent, but the bus has power: they work with the PWM
    PwmOnly = 20,
    /// The pack came in the air and is not ready. `value` is its warmest cell in 0.1 °C, 0 = no cell data
    PackWarm = 21,
    /// Heat reduces the power of this pack, but not of all. `value` is its warmest cell in 0.1 °C
    PackHot = 22,
    /// Heat reduces the power of all packs that carry the bus. `n` is 1 when a pickup is under way, `value` is the warmest cell
    AllHot = 23,
    /// The controller of motor `n` is silent, but the motor takes its power: it obeys the PWM
    MotorPwm = 24,
    /// The pack that the mission wanted to release is in its bay. `id` is 0 when no release started
    NoPickup = 25,
    /// The line goes out now, the released pack is gone
    WinchOut = 26,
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
    /// All packs are hot, the power is good for some minutes
    Hot = 1,
    LowPower = 2,
    PackLost = 3,
    PackFault = 4,
    /// No pack and maybe no motor controller sends, but the bus has power
    Silent = 5,
    /// The bus has no power
    NoPower = 6,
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
    /// The packs that carry the bus send no voltage, so their power is not known
    NoVoltage = 8,
    /// The autopilot has no value for the bus, or a wrong one. `value` is in 0.1 V
    BusVoltage = 9,
    /// The pack `id` is in its dock and not ready. `value` is its warmest cell in 0.1 °C, 0 = no cell data
    PackWarm = 10,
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
    bay: BayWatch,
    /// Command for the winch that waits for a free bay: action, length, rate
    line: Option<(u8, f32, f32)>,
    /// First frame of a release, for the CAN thread
    first: Option<Frame>,
    events: Events,
    alarm: Alarm,
    low_power: Lasting,
    all_hot: Lasting,
    /// All packs are hot since this time, and the alarm did not come yet
    hot_waits: Option<u32>,
    /// Last time when a pickup was under way
    pickup: Option<u32>,
    supply: Supply,
    stop: Stop,
    stop_told: bool,
    pwm_only: Lasting,
    /// A pack carried the bus since the start. If not, the vehicle has another battery.
    has_packs: bool,
    winch: Winch,
    armed: bool,
    /// W, from the last call of `tick`, see [`Limits`]. 0 on the ground
    full: f32,
    /// V, the bus from a sensor of the autopilot
    volts: Option<f32>,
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

    /// Call it after [`Bus::receive`] took a status 1. `commands`: see [`crate::motors::Motors::pair`].
    pub fn watch_stop(&mut self, id: u8, commands: Option<[f32; 2]>, now: u32) {
        let [first, second, ..] = self.ids;
        let (Some(commands), Some(a), Some(b)) = (commands, self.status.get(first), self.status.get(second)) else { return };
        let n = if id == first {
            0
        } else if id == second {
            1
        } else {
            return;
        };
        if self.packs.hidden(now) {
            self.stop.distrust();
        }
        let winch = self.status.get(self.winch.id()).filter(|m| m.t_status4.is_some_and(|t| age(now, t) < FRESH_MS));
        let packs = self.packs.current(now).map(|i| i - winch.map_or(0.0, |m| m.current_in));
        self.stop.on_status(n, [a, b], commands, packs, now);
    }

    /// The next frame to send, or `None`. Motor commands are in [`crate::motors`].
    pub fn next_frame(&mut self, now: u32) -> Option<Frame> {
        let ids = self.ids.get(..usize::from(self.count)).unwrap_or(&[]);
        self.first.take().or_else(|| self.releaser.poll(self.packs.table(), now)).or_else(|| self.winch.frame(now)).or_else(|| self.faults.request(ids, now))
    }

    /// Finds what changed. Call it at about 10 Hz.
    pub fn tick(&mut self, limits: &Limits, now: u32) {
        (self.full, self.volts) = (if limits.armed { limits.full } else { 0.0 }, limits.measured());
        let (events, mut alarm) = (&mut self.events, Alarm::None);
        self.packs.tick(limits.slots, limits.armed, now, |news| {
            let (what, id, n, value) = match news {
                News::Found(id, slot, new) => {
                    // a pack of another bay that comes back is not the one on the line
                    if let Some(serial) = new {
                        self.winch.on_pack(id, serial, now);
                    }
                    (What::PackFound, id, slot.unwrap_or(NOTHING), 0)
                }
                News::Off(id) => (What::PackOff, id, 0, 0),
                News::Gone(id) => (What::PackGone, id, 0, 0),
                News::Lost(id) => (What::PackLost, id, 0, 0),
                News::Fault(id) => (What::PackFault, id, 0, 0),
                News::Warm(id, value) => (What::PackWarm, id, 0, value),
                News::Hot(id, value) => (What::PackHot, id, 0, value),
            };
            events.push(Event { what, id, n, value });
            alarm = alarm.max(match what {
                What::PackLost => Alarm::PackLost,
                What::PackFault => Alarm::PackFault,
                _ => Alarm::None,
            });
        });
        self.watch_release(limits.armed, now);
        self.watch_motors(now);
        if let Some((n, id)) = self.stop.stopped().and_then(|n| Some((n, *self.ids.get(usize::from(n))?))) {
            if !core::mem::replace(&mut self.stop_told, true) {
                let silent = self.status.get(id).is_none_or(|m| m.t_status.is_none_or(|t| age(now, t) >= SILENT_MS));
                self.events.push(Event { what: What::MotorStopped, id, n, value: silent.into() });
            }
        } else {
            self.stop_told = false;
        }
        if let Some((n, id)) = self.stop.take_works().and_then(|n| Some((n, *self.ids.get(usize::from(n))?))) {
            self.events.push(Event { what: What::MotorPwm, id, n, value: 0 });
        }
        self.watch_winch(limits, now);
        alarm = alarm.max(self.watch_power(limits, now));
        // An event on the ground must not start a failsafe after the takeoff.
        self.alarm = if limits.armed { self.alarm.max(alarm) } else { Alarm::None };
    }

    fn watch_release(&mut self, armed: bool, now: u32) {
        let end = match self.releaser.step() {
            Release::Done => Some(true),
            Release::Failed => Some(false),
            _ => None,
        }
        .filter(|_| !core::mem::replace(&mut self.release_told, true));
        let id = self.release_id;
        if end == Some(true) {
            self.events.push(Event { what: What::Released, id, ..Event::default() });
        }
        let (id, heard, state) = self.packs.find(self.bay.serial(), now).map_or((id, None, None), |(id, heard, state)| (id, Some(heard), state));
        let todo = self.bay.tick(end, state, heard, armed, now);
        if matches!(todo, Do::Tell | Do::GiveUp) {
            self.events.push(Event { what: What::ReleaseFailed, id, n: self.bay.next_try(), value: 0 });
        }
        if todo == Do::GiveUp && armed {
            self.events.push(Event { what: What::NoPickup, id, ..Event::default() });
        }
        if todo == Do::Again {
            // a release that is not permitted now waits
            let _ = self.start_release(id, true, now);
        }
        if self.bay.bay() == Bay::Stuck || !armed || self.stop.stopped().is_some() {
            self.line = None;
        }
        if let Some((action, length, rate)) = self.line.filter(|_| todo == Do::Gone) {
            let out = self.winch_command(action, length, rate, now) == winch::Answer::Started;
            self.events.push(Event { what: if out { What::WinchOut } else { What::WinchStopped }, ..Event::default() });
        }
    }

    /// The mission needs a free bay, and the release was refused
    pub fn release_refused(&mut self) {
        if self.armed && self.bay.bay() == Bay::Free {
            self.bay.refused();
            self.events.push(Event { what: What::NoPickup, ..Event::default() });
        }
    }

    /// The bay of the last release
    #[must_use]
    pub const fn bay(&self) -> Bay {
        self.bay.bay()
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
        if core::mem::replace(&mut self.armed, limits.armed) != limits.armed {
            if limits.armed {
                self.winch.on_arm(limits.ground);
            } else {
                // the current that holds the line makes the motor hot
                self.winch.command(winch::action::RELAXED, 0.0, 0.0, true);
            }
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
            (self.low_power, self.pwm_only, self.all_hot) = (Lasting::default(), Lasting::default(), Lasting::default());
            (self.hot_waits, self.pickup) = (None, None);
            self.supply.reset();
            self.stop.reset();
            return Alarm::None;
        }
        let power = total.power(limits.measured());
        let weak = limits.power > 0.0 && total.sharing > 0 && power.is_some_and(|p| p < limits.power);
        let mut alarm = Alarm::None;
        if self.low_power.update(weak, LOW_POWER_MS, now) {
            self.events.push(Event { what: What::LowPower, value: whole(power.unwrap_or(0.0)), ..Event::default() });
            alarm = Alarm::LowPower;
        }
        alarm.max(self.watch_heat(now)).max(self.watch_supply(limits, &total, now))
    }

    /// Heat reduces the power of all packs. The failsafe waits for a pickup that is under way,
    /// because the new pack is the help. It does not come when the new pack is cool.
    fn watch_heat(&mut self, now: u32) -> Alarm {
        if self.winch.picks_up() {
            self.pickup = Some(now);
        }
        self.pickup = self.pickup.filter(|t| age(now, *t) < JOIN_MS);
        let hot = self.packs.all_hot(now);
        if self.all_hot.update(hot, if hot { HOT_MS } else { COOL_MS }, now) {
            self.events.push(Event { what: What::AllHot, n: self.pickup.is_some().into(), value: self.packs.warmest(now), ..Event::default() });
            self.hot_waits = Some(now);
        }
        if !self.all_hot.on {
            self.hot_waits = None;
        }
        match self.hot_waits {
            Some(since) if hot && (self.pickup.is_none() || age(now, since) >= PICKUP_MS) => {
                self.hot_waits = None;
                Alarm::Hot
            }
            _ => Alarm::None,
        }
    }

    fn watch_supply(&mut self, limits: &Limits, total: &Total, now: u32) -> Alarm {
        if !self.has_packs {
            return Alarm::None;
        }
        let (status, faults) = (&self.status, &self.faults);
        let live = |m: &&Motor| m.alive(now, MOTOR_SILENT_MS);
        let controllers = (0u8..).zip(self.ids()).filter_map(|(n, id)| {
            let m = status.get(*id).filter(live)?;
            Some(Controller { volts: m.t_status5.filter(|t| age(now, *t) < MOTOR_SILENT_MS).map(|_| m.v_in), fault: faults.code(n) })
        });
        let motors = self.ids().iter().filter(|id| **id != limits.winch.id);
        let silent = self.count > 0 && !motors.clone().any(|id| status.get(*id).filter(live).is_some());
        let seen = supply::see(total.sharing > 0, controllers, limits.measured(), limits.v_min);
        let volts = limits.measured().unwrap_or_else(|| motors.filter_map(|id| status.get(*id).filter(live)).fold(0.0, |v, m| v.max(m.v_in)));
        let alarm = match self.supply.update(seen, now) {
            None | Some((State::None, State::Good)) => Alarm::None,
            Some((_, new)) => {
                self.events.push(Event { what: What::Supply, n: new as u8, value: whole(volts * 10.0), ..Event::default() });
                match new {
                    State::PacksSilent | State::Cut => Alarm::Silent,
                    State::Dead | State::Blind => Alarm::NoPower,
                    State::None | State::Good => Alarm::None,
                }
            }
        };
        if self.pwm_only.update(silent && total.sharing > 0, MOTOR_SILENT_MS, now) {
            self.events.push(Event { what: What::PwmOnly, ..Event::default() });
        }
        alarm
    }

    /// State of an armed vehicle for failsafes: the bus has power, or how it lost it
    #[must_use]
    pub const fn supply(&self) -> &Supply {
        &self.supply
    }

    /// The motor that stopped, 0 or 1. It stays until the vehicle is disarmed.
    #[must_use]
    pub const fn stopped(&self) -> Option<u8> {
        self.stop.stopped()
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

    /// Proof that nothing hangs on the line of the winch. The line was not used, see
    /// [`Winch::unused`]. Or it came in with a pack, no line went out since then, and this
    /// pack carries the bus, so the hooks of its bay hold it.
    /// The length of the line is no proof, see [`crate::winch`].
    #[must_use]
    pub fn winch_empty(&self, now: u32) -> bool {
        self.winch.unused() || self.winch.docked().is_some_and(|serial| self.packs.carries(serial, now))
    }

    /// See [`Winch::command`]
    pub fn winch_command(&mut self, action: u8, length: f32, rate: f32, now: u32) -> winch::Answer {
        let ready = winch::ready(self.status.get(self.winch.id()), now);
        self.line = None;
        if Winch::goes_out(action, length, rate) && self.bay.bay() != Bay::Free {
            // the other reasons against the command come at once
            let mut trial = self.winch;
            let answer = trial.command(action, length, rate, ready);
            if answer != winch::Answer::Started {
                return answer;
            }
            if self.bay.bay() == Bay::Stuck {
                return winch::Answer::NoBay;
            }
            self.line = Some((action, length, rate));
            return winch::Answer::Waits;
        }
        self.winch.command(action, length, rate, ready)
    }

    #[must_use]
    pub const fn release_active(&self) -> bool {
        matches!(self.releaser.step(), Release::Leaving | Release::Opening)
    }

    /// Takes the pack with CAN ID `id` off the bus and opens its latches. 0: the
    /// pack with the lowest charge. Gives the ID of the pack.
    pub fn release(&mut self, id: u8, now: u32) -> (Answer, u8) {
        self.start_release(id, false, now)
    }

    fn start_release(&mut self, id: u8, again: bool, now: u32) -> (Answer, u8) {
        let table = self.packs.table();
        let id = if id == 0 { self.packs.lowest(now).unwrap_or(0) } else { id };
        if self.release_active() {
            return (Answer::Busy, id);
        }
        let Some(pack) = table.get(id).filter(|p| p.share.is_some_and(|s| age(now, s.t) < vesc_can::PEER_AGE_MS)) else {
            return (Answer::Unknown, id);
        };
        let (serial, carries) = (pack.share.map_or(0, |s| s.serial), pack.carries(now));
        let others = self.packs.total_without(Some(id), now);
        if others.sharing == 0 {
            return (Answer::LastPack, id);
        }
        // the load of now says nothing about the load of a pickup, which needs full throttle
        let weak = self.full > 0.0 && others.power(self.volts).is_some_and(|p| p < self.full);
        // the next try comes before the pack is back on the bus, and the rule is the same
        if (carries || again) && (weak || others.i_max < self.packs.total(now).i_bus) {
            return (Answer::TooWeak, id);
        }
        self.first = self.releaser.request(table, id, now);
        if self.first.is_none() {
            return (Answer::Unknown, id);
        }
        (self.release_id, self.release_told) = (id, false);
        self.bay.start(serial, again, now);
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
        if let Some((id, value)) = self.packs.not_ready(now) {
            return Check { refusal: Refusal::PackWarm, id, value, ..Check::default() };
        }
        let total = self.packs.total(now);
        if total.sharing < limits.packs {
            return Check { refusal: Refusal::FewPacks, n: total.sharing, value: u16::from(limits.packs), ..Check::default() };
        }
        if limits.power > 0.0 {
            // the sensor does not replace a pack that does not work as it must
            let (refusal, power) = match total.power(None) {
                None if total.sharing > 0 => (Refusal::NoVoltage, 0.0),
                power => (Refusal::LowPower, power.unwrap_or(0.0)),
            };
            if power < limits.power {
                return Check { refusal, value: whole(power), ..Check::default() };
            }
        }
        if limits.measured {
            let volts = limits.measured().unwrap_or(0.0);
            let wrong = total.v_bus.is_some_and(|v| (v - volts).abs() > v.abs() * VOLTAGE_ERROR);
            if wrong || volts < limits.v_min {
                return Check { refusal: Refusal::BusVoltage, value: whole(volts * 10.0), ..Check::default() };
            }
        }
        Check::default()
    }
}

//! A bus with packs and motor controllers, 1 ms steps
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing, clippy::arithmetic_side_effects)]

use vesc_can::{cmd, Frame, PackState};
use vesc_core::bay::Bay;
use vesc_core::bus::{Alarm, Answer, Bus, Event, Limits, Refusal, What, NOTHING};
use vesc_core::faults::{OWN_ID, SHORT_BUFFER};
use vesc_core::supply::State;
use vesc_core::winch;

#[derive(Clone, Copy)]
struct Pack {
    id: u8,
    serial: u32,
    state: PackState,
    leaving: bool,
    amps: f32,
    max: f32,
    soc: f32,
    /// °C, three sensors at the cells and one on the board
    temps: [f32; 4],
    ready: bool,
    hot: bool,
    /// The latch does not open
    stuck: bool,
    /// ms since the first and since the second frame of a release
    first: Option<u32>,
    second: Option<u32>,
    /// ms since the latch started, since a release that failed, and since a new start of the processor
    open: u32,
    failed: Option<u32>,
    boot: Option<u32>,
    /// Starts of the latch, and ms from the last fault to the last one
    tries: u32,
    gap: u32,
}

impl Pack {
    fn new(id: u8, serial: u32) -> Self {
        Self {
            id,
            serial,
            state: PackState::Sharing,
            leaving: false,
            amps: 20.0,
            max: 89.0,
            soc: 0.8,
            temps: [20.0, 25.0, 24.0, 60.0],
            ready: true,
            hot: false,
            stuck: false,
            first: None,
            second: None,
            open: 0,
            failed: None,
            boot: None,
            tries: 0,
            gap: 0,
        }
    }

    /// Time from a new start of the processor to the bus, ms. The firmware needs 800 to 1400
    const BOOT: u32 = 1400;

    fn restart(&mut self) {
        (self.first, self.second, self.failed, self.boot, self.leaving) = (None, None, None, Some(0), false);
        self.state = PackState::Check;
    }

    /// One ms with the times of the firmware
    fn step(&mut self) {
        for t in [&mut self.first, &mut self.second, &mut self.failed, &mut self.boot].into_iter().flatten() {
            *t += 1;
        }
        let waits = self.state != PackState::Released;
        if self.first.is_some_and(|t| t > 1000) && waits {
            // no second frame, or the latch did not start: it forgets the release
            (self.first, self.second, self.leaving) = (None, None, false);
            if self.state == PackState::Leave {
                self.state = PackState::Sharing;
            }
        }
        if let Some(t) = self.boot {
            (self.state, self.boot) = if t < Self::BOOT { (PackState::Check, self.boot) } else { (PackState::Sharing, None) };
        }
        if let Some(t) = self.failed {
            self.state = match t {
                0..=19 => PackState::Fault,
                20..=949 => PackState::Check,
                950..=1049 => PackState::Precharge,
                _ => PackState::Sharing,
            };
            if self.state == PackState::Sharing {
                self.failed = None;
            }
        }
        if self.leaving && self.first.is_some() && self.state == PackState::Sharing {
            self.state = PackState::Leave;
        }
        // the shaft is at the lock 900 ms after the fault
        let ready = self.state == PackState::Leave || self.failed.is_some_and(|t| t >= 900);
        if self.second.is_some() && waits && ready {
            self.gap = self.failed.unwrap_or(0);
            (self.state, self.open, self.failed, self.tries) = (PackState::Released, 0, None, self.tries + 1);
        }
        if self.stuck && self.state == PackState::Released && self.first.is_some() {
            self.open += 1;
            if self.open >= 1500 {
                (self.first, self.second, self.leaving, self.failed) = (None, None, false, Some(0));
                self.state = PackState::Fault;
            }
        }
    }

    /// A release frame. The second one comes 20 ms to 1 s after the first, and only when the pack is off the bus
    fn release(&mut self) {
        if self.state != PackState::Sharing && self.first.is_some_and(|t| (20..=1000).contains(&t)) {
            self.second = Some(0);
        }
        // the link forgets the old release up to 10 ms after the fault
        if self.failed.is_none_or(|t| t >= 10) {
            (self.first, self.leaving) = (Some(0), true);
        }
    }

    /// The bits follow from the warmest cell
    fn heat(&mut self, celsius: f32) {
        self.temps[1] = celsius;
        (self.ready, self.hot) = (celsius <= 40.0, celsius >= 65.0);
    }

    fn share(&self) -> Frame {
        let i = if self.state == PackState::Sharing { self.amps } else { 0.0 };
        let s = self.serial.to_be_bytes();
        let bit = |on: bool, b: u8| if on { b } else { 0 };
        let state = self.state as u8 | bit(self.leaving, 0x80) | bit(!self.ready, 0x40) | bit(self.hot, 0x20);
        Frame::new(cmd::PACK_SHARE, self.id).i16(i, 100.0).u16(self.max, 100.0).bytes(&s[1..]).u8(state)
    }
}

/// The winch with the CAN ID 3. It obeys the speed commands
struct Reel {
    line: f32,
    speed: f32,
    /// The line does not come in more
    stop: f32,
}

struct World {
    now: u32,
    reel: Option<Reel>,
    bus: Bus,
    limits: Limits,
    packs: Vec<Pack>,
    motors: Vec<u8>,
    /// V in status 5 of the motor controllers, 0 = they do not send it
    v_in: f32,
    /// Command of both motors, and motors that do not turn
    throttle: f32,
    stopped: Vec<u8>,
    /// Motors with this controller work, but their CAN wires are cut
    cut: Vec<u8>,
    /// The packs on CAN and the hidden ones give the current of the motors, the winch and 1 A. They do not when this is false
    balance: bool,
    /// The same number of packs gives power and is not on CAN
    hidden: f32,
    /// A from the bus for the winch
    reel_amps: f32,
    /// The packs send no voltage
    no_volts: bool,
    fault: u8,
    events: Vec<(What, u8, u8)>,
    alarms: Vec<Alarm>,
}

impl World {
    fn new(now: u32, packs: &[Pack]) -> Self {
        let mut bus = Bus::default();
        bus.configure(&[1, 2]);
        let limits = Limits { power: 3000.0, v_bus: -1.0, v_min: 35.0, packs: 2, slots: 3, ..Limits::default() };
        Self {
            now,
            reel: None,
            bus,
            limits,
            packs: packs.to_vec(),
            motors: vec![1, 2],
            v_in: 0.0,
            throttle: 0.0,
            stopped: vec![],
            cut: vec![],
            balance: false,
            hidden: 0.0,
            reel_amps: 0.0,
            no_volts: false,
            fault: 0,
            events: vec![],
            alarms: vec![],
        }
    }

    fn run(&mut self, ms: u32) {
        for _ in 0..ms {
            self.now = self.now.wrapping_add(1);
            let now = self.now;
            self.packs.iter_mut().for_each(Pack::step);
            let amps = self.throttle.powi(2) * 24.0;
            if self.balance {
                let motors = [1, 2].iter().filter(|id| !self.stopped.contains(id)).count() as f32;
                let part = (motors * amps + self.reel_amps + 1.0) / (self.packs.len() as f32 + self.hidden);
                self.packs.iter_mut().for_each(|p| p.amps = part);
            }
            if now % 10 == 0 {
                for p in &self.packs {
                    self.bus.receive(&p.share(), now);
                }
            }
            if now % 200 == 0 {
                for p in &self.packs {
                    if !self.no_volts {
                        self.bus.receive(&Frame::new(cmd::BMS_V_TOT, p.id).f32_auto(38.0).f32_auto(56.0), now);
                    }
                    if now % 1000 == 0 {
                        let [a, b, c, board] = p.temps;
                        self.bus.receive(&Frame::new(cmd::BMS_TEMPS, p.id).bytes(&[0, 4]).i16(a, 100.0).i16(b, 100.0).i16(c, 100.0), now);
                        self.bus.receive(&Frame::new(cmd::BMS_TEMPS, p.id).bytes(&[3, 4]).i16(board, 100.0), now);
                    }
                    self.bus.receive(&Frame::new(cmd::BMS_I, p.id).f32_auto(p.amps * 1.5).f32_auto(p.amps * 1.5), now);
                    let soc = (p.soc * 255.0) as u8;
                    self.bus.receive(&Frame::new(cmd::BMS_SOC_SOH_TEMP_STAT, p.id).bytes(&[15, 0, 15, 0, soc, 255, 30, 0]), now);
                }
            }
            if now % 20 == 0 {
                for id in self.motors.iter().filter(|id| !self.cut.contains(id)) {
                    let duty = if self.stopped.contains(id) { 0.0 } else { self.throttle };
                    let rpm = (10_000.0 + duty * 60_000.0) as i32;
                    self.bus.receive(&Frame::new(cmd::STATUS, *id).bytes(&rpm.to_be_bytes()).i16(duty * 60.0, 10.0).i16(duty, 1000.0), now);
                    let amps = if duty > 0.0 { amps } else { 0.0 };
                    self.bus.receive(&Frame::new(cmd::STATUS_4, *id).i16(40.0, 10.0).i16(50.0, 10.0).i16(amps, 10.0).i16(0.0, 1.0), now);
                    self.bus.watch_stop(*id, Some([self.throttle; 2]), now);
                    if self.v_in > 0.0 {
                        self.bus.receive(&Frame::new(cmd::STATUS_5, *id).bytes(&[0; 4]).i16(self.v_in, 10.0).bytes(&[0; 2]), now);
                    }
                }
            }
            if let Some(r) = &mut self.reel {
                let line = (r.line + r.speed * 0.001).max(r.stop);
                let speed = (line - r.line) * 1000.0;
                r.line = line;
                if now % 20 == 0 {
                    winch_status(self, line, speed);
                }
            }
            if let Some(f) = self.bus.next_frame(now) {
                self.answer(&f);
            }
            if now % 100 == 0 {
                self.bus.tick(&self.limits, now);
                while let Some(Event { what, id, n, .. }) = self.bus.pop_event() {
                    self.events.push((what, id, n));
                }
                match self.bus.take_alarm() {
                    Alarm::None => {}
                    alarm => self.alarms.push(alarm),
                }
            }
        }
    }

    /// The packs and the motor controllers answer to frames of the autopilot.
    fn answer(&mut self, f: &Frame) {
        if f.cmd() == Some(cmd::PACK_RELEASE) {
            self.packs.iter_mut().find(|p| p.id == f.id()).unwrap().release();
        } else if let (3, Some(r)) = (f.id(), &mut self.reel) {
            match f.cmd() {
                Some(cmd::SET_RPM) => r.speed = f.reader().i32().unwrap() as f32 / 10_000.0,
                Some(winch::HANDBRAKE | cmd::SET_CURRENT) => r.speed = 0.0,
                Some(SHORT_BUFFER) => {
                    self.bus.receive(&Frame::new(SHORT_BUFFER, OWN_ID).bytes(&[3, 1, 50, 0, 0, 0x80, 0, 0]), self.now);
                }
                _ => {}
            }
        } else if f.cmd() == Some(SHORT_BUFFER) && self.motors.contains(&f.id()) {
            self.bus.receive(&Frame::new(SHORT_BUFFER, OWN_ID).bytes(&[f.id(), 1, 50, 0, 0, 0x80, 0, self.fault]), self.now);
        }
    }

    fn slots(&self) -> Vec<u8> {
        (0..3).map(|s| self.bus.packs().in_slot(s).map_or(0, |(k, _)| k.id)).collect()
    }

    fn take(&mut self) -> Vec<(What, u8, u8)> {
        core::mem::take(&mut self.events)
    }
}

/// Two packs carry the bus and the vehicle is armed. The clock wraps during the test.
fn flying() -> World {
    let mut w = World::new(u32::MAX - 4000, &[Pack::new(104, 11), Pack::new(110, 22)]);
    w.run(2000);
    assert_eq!(w.bus.check(&w.limits, w.now).refusal, Refusal::None);
    assert_eq!(w.slots(), [104, 110, 0]);
    let found = [(What::PackFound, 104, 0), (What::PackFound, 110, 1), (What::MotorFound, 1, 0), (What::MotorFound, 2, 1)];
    assert_eq!(w.take(), found);
    w.limits.armed = true;
    w
}

#[test]
fn a_swap_is_not_an_alarm() {
    let mut w = flying();
    // the new pack goes into the empty bay
    w.packs.push(Pack { state: PackState::Match, ..Pack::new(107, 33) });
    w.run(500);
    assert_eq!(w.take(), [(What::PackFound, 107, 2)]);
    w.packs[2].state = PackState::Sharing;
    w.packs[0].soc = 0.2;
    w.run(500);
    let t = w.bus.packs().total(w.now);
    assert_eq!((t.sharing, t.i_bus.round() as i32, t.v_bus.unwrap().round() as i32), (3, 60, 56));
    assert!((t.soc.unwrap() - 0.6).abs() < 0.01);
    // the pack with the lowest charge goes
    assert_eq!(w.bus.release(0, w.now), (Answer::Started, 104));
    assert_eq!(w.bus.release(110, w.now), (Answer::Busy, 110));
    w.run(1000);
    assert_eq!(w.take(), [(What::Released, 104, 0), (What::PackOff, 104, 0)]);
    assert_eq!(w.slots(), [104, 110, 107]);
    w.packs.remove(0);
    w.run(1200);
    assert_eq!(w.take(), [(What::PackGone, 104, 0)]);
    assert_eq!(w.slots(), [0, 110, 107]);
    // the next pack gets the free slot
    w.packs.push(Pack::new(119, 44));
    w.run(300);
    assert_eq!(w.slots(), [119, 110, 107]);
    w.run(20_000);
    assert_eq!(w.alarms, []);
}

#[test]
fn a_new_pack_can_have_the_can_id_of_the_old_one() {
    let mut w = flying();
    w.packs[0].leaving = true;
    w.run(300);
    let old = w.packs.remove(0);
    w.run(300);
    w.packs.insert(0, Pack::new(old.id, 99));
    w.run(300);
    assert_eq!(w.slots(), [104, 110, 0]);
    assert_eq!(w.bus.packs().in_slot(0).unwrap().0.serial, 99);
    w.run(20_000);
    assert_eq!(w.take().iter().filter(|e| e.0 == What::PackFound).collect::<Vec<_>>(), [&(What::PackFound, 104, 0)]);
    assert_eq!(w.alarms, []);
}

#[test]
fn a_pack_that_changes_its_id_stays_in_its_slot() {
    let mut w = flying();
    // a new pack has the ID of a pack on the bus, and the old pack moves on
    w.packs.push(Pack { state: PackState::Match, ..Pack::new(104, 5) });
    w.run(20);
    w.packs[0].id = 105;
    w.run(2000);
    assert_eq!(w.slots(), [105, 110, 104]);
    assert_eq!(w.alarms, []);
    assert_eq!(w.bus.packs().total(w.now).sharing, 2);
}

#[test]
fn a_lost_pack_is_one_alarm_and_a_new_pack_gets_its_slot() {
    let mut w = flying();
    w.limits.slots = 2;
    w.packs.remove(1);
    w.run(900);
    assert_eq!(w.alarms, []);
    w.run(400);
    assert_eq!((w.take(), &w.alarms[..]), (vec![(What::PackLost, 110, 0)], &[Alarm::PackLost][..]));
    assert_eq!(w.slots(), [104, 110, 0]);
    assert!(w.bus.packs().in_slot(1).unwrap().0.lost);
    w.packs.push(Pack::new(111, 77));
    w.run(200);
    assert_eq!(w.slots(), [104, 111, 0]);
    w.run(20_000);
    assert_eq!(w.alarms, [Alarm::PackLost]);
}

#[test]
fn a_short_silence_changes_nothing() {
    let mut w = flying();
    let all = w.packs.clone();
    w.packs.clear();
    w.run(700);
    assert_eq!(w.bus.packs().total(w.now).sharing, 0);
    w.packs = all;
    w.run(3000);
    assert_eq!((w.take(), w.alarms.len()), (vec![], 0));
}

/// State of the bus in the event
fn supply(s: State) -> (What, u8, u8) {
    (What::Supply, 0, s as u8)
}

const LOST: [(What, u8, u8); 2] = [(What::PackLost, 104, 0), (What::PackLost, 110, 0)];
const SILENT: [(What, u8, u8); 2] = [(What::MotorSilent, 1, 0), (What::MotorSilent, 2, 1)];

#[test]
fn a_dead_bus() {
    for (volts, state) in [(-1.0, State::Blind), (0.0, State::Dead)] {
        let mut w = flying();
        w.packs.clear();
        w.motors.clear();
        w.limits.v_bus = volts;
        w.run(1500);
        assert!(w.bus.supply().dead_now() && !w.bus.supply().state().is_dead());
        w.run(3500);
        assert_eq!(w.alarms, [Alarm::PackLost, Alarm::NoPower]);
        assert_eq!(w.take(), [&LOST[..], &SILENT[..], &[supply(state)][..]].concat());
        // a new pack
        w.packs = vec![Pack::new(104, 11)];
        w.motors = vec![1, 2];
        w.run(1000);
        assert_eq!(w.bus.supply().state(), State::Good);
        assert!(w.take().contains(&supply(State::Good)));
        w.packs.clear();
        w.motors.clear();
        w.run(5000);
        assert_eq!(w.alarms.last(), Some(&Alarm::NoPower));
    }
}

#[test]
fn a_controller_on_a_turning_motor_is_not_a_bus_with_power() {
    let mut w = flying();
    w.packs.clear();
    w.v_in = 16.0;
    w.run(5000);
    assert_eq!(w.alarms, [Alarm::PackLost, Alarm::NoPower]);
    assert_eq!(w.take().last(), Some(&supply(State::Dead)));
    // this one sends no voltage, only its fault
    let mut w = flying();
    w.packs.clear();
    w.fault = 2;
    w.run(5000);
    assert_eq!(w.alarms.last(), Some(&Alarm::NoPower));
}

#[test]
fn a_cut_cable_is_not_a_dead_bus() {
    let mut w = flying();
    w.limits.v_bus = 43.0;
    let packs = core::mem::take(&mut w.packs);
    w.motors.clear();
    w.run(5000);
    assert_eq!(w.alarms, [Alarm::PackLost, Alarm::Silent]);
    assert_eq!(w.take().last(), Some(&supply(State::Cut)));
    // then the bus dies
    w.limits.v_bus = 20.0;
    w.run(1000);
    assert_eq!(w.alarms.last(), Some(&Alarm::NoPower));
    assert_eq!(w.take(), [supply(State::Dead)]);
    // the cable makes contact again
    (w.packs, w.motors, w.limits.v_bus) = (packs, vec![1, 2], 43.0);
    w.run(1000);
    assert_eq!(w.bus.supply().state(), State::Good);
    assert_eq!(w.alarms.len(), 3);
}

#[test]
fn only_the_packs_are_silent() {
    for v_in in [0.0, 43.0] {
        let mut w = flying();
        w.packs.clear();
        w.v_in = v_in;
        w.run(5000);
        assert_eq!(w.alarms, [Alarm::PackLost, Alarm::Silent]);
        assert_eq!(w.take(), [&LOST[..], &[supply(State::PacksSilent)][..]].concat());
    }
}

#[test]
fn only_the_motor_controllers_are_silent() {
    let mut w = flying();
    w.motors.clear();
    w.run(5000);
    assert_eq!(w.alarms, []);
    assert_eq!(w.take(), [&SILENT[..], &[(What::PwmOnly, 0, 0)][..]].concat());
}

#[test]
fn a_pack_without_a_voltage_is_not_weak() {
    let mut w = flying();
    w.no_volts = true;
    w.run(20_000);
    assert_eq!((&w.alarms[..], w.bus.packs().total(w.now).v_bus), (&[][..], None));
    let c = w.bus.check(&w.limits, w.now);
    assert_eq!(c.refusal, Refusal::NoVoltage);
    // the voltage of the autopilot gives the power
    w.limits.v_bus = 10.0;
    w.run(5000);
    assert_eq!(w.alarms, [Alarm::LowPower]);
    // no packs is no power
    w.packs.clear();
    w.limits.packs = 0;
    w.run(2000);
    assert_eq!(w.bus.check(&w.limits, w.now).refusal, Refusal::LowPower);
}

#[test]
fn the_sensor_of_the_bus_is_checked_before_arming() {
    let mut w = flying();
    w.limits.measured = true;
    for (volts, refusal, value) in
        [(f32::NAN, Refusal::BusVoltage, 0), (0.0, Refusal::BusVoltage, 0), (49.0, Refusal::BusVoltage, 490), (54.0, Refusal::None, 0)]
    {
        w.limits.v_bus = volts;
        let c = w.bus.check(&w.limits, w.now);
        assert_eq!((c.refusal, c.value), (refusal, value));
    }
}

#[test]
fn one_motor_stops() {
    let mut w = flying();
    w.throttle = 0.8;
    w.run(2000);
    assert_eq!((w.bus.stopped(), w.take()), (None, vec![]));
    w.stopped = vec![2];
    w.run(200);
    assert_eq!(w.bus.stopped(), Some(1));
    w.stopped.clear();
    w.run(3000);
    assert_eq!((w.bus.stopped(), w.take()), (Some(1), vec![(What::MotorStopped, 2, 1)]));
    w.limits.armed = false;
    w.run(200);
    assert_eq!(w.bus.stopped(), None);
}

/// The climb with a silent motor controller
fn silent(change: impl Fn(&mut World)) -> World {
    let mut w = flying();
    (w.throttle, w.balance) = (1.0, true);
    w.run(1000);
    w.take();
    change(&mut w);
    w.run(500);
    w
}

#[test]
fn a_motor_with_a_dead_controller_stops() {
    let mut w = silent(|w| (w.stopped, w.motors) = (vec![1], vec![2]));
    assert_eq!((w.bus.stopped(), w.take()), (Some(0), vec![(What::MotorStopped, 1, 0)]));
    w.run(1000);
    assert_eq!(w.take(), [(What::MotorSilent, 1, 0)]);
}

#[test]
fn a_motor_with_a_cut_can_wire_works() {
    let mut w = silent(|w| w.cut = vec![1]);
    w.run(1000);
    assert_eq!((w.bus.stopped(), w.take()), (None, vec![(What::MotorPwm, 1, 0), (What::MotorSilent, 1, 0)]));
}

#[test]
fn a_cut_can_cable_with_a_pack_is_not_a_stop() {
    // one cut takes a motor controller and a pack away
    let mut w = silent(|w| {
        w.cut = vec![1];
        w.packs.pop();
        w.hidden = 1.0;
    });
    w.run(5000);
    assert_eq!(w.bus.stopped(), None);
    // the pack was away before. The sum does not fit to the motors
    let mut w = silent(|w| {
        w.packs.pop();
        w.hidden = 1.0;
        w.run(3000);
        w.cut = vec![1];
    });
    w.run(5000);
    assert_eq!(w.bus.stopped(), None);
    // the pack is gone and gives nothing. The sum fits again
    let w = silent(|w| {
        w.packs.pop();
        w.run(3000);
        (w.stopped, w.motors) = (vec![1], vec![2]);
    });
    assert_eq!(w.bus.stopped(), Some(0));
}

#[test]
fn the_current_of_the_winch_is_not_a_motor() {
    let w = silent(|w| {
        w.limits.winch = WINCH;
        w.reel = Some(Reel { line: 0.0, speed: 0.0, stop: -100.0 });
        w.reel_amps = 10.0;
        w.run(200);
        (w.stopped, w.motors) = (vec![1], vec![2]);
    });
    assert_eq!(w.bus.stopped(), Some(0));
}

#[test]
fn a_fault_must_last() {
    let mut w = flying();
    w.packs.push(Pack { state: PackState::Fault, ..Pack::new(107, 33) });
    w.run(800);
    w.packs[2].state = PackState::Check;
    w.run(1000);
    assert_eq!(w.alarms, []);
    w.packs[2].state = PackState::Fault;
    w.run(5000);
    assert_eq!(w.alarms, [Alarm::PackFault]);
    assert_eq!(w.bus.check(&w.limits, w.now).refusal, Refusal::PackFault);
}

#[test]
fn a_fault_in_flight_is_not_a_loss() {
    let mut w = flying();
    let _ = w.take();
    let id = w.packs[0].id;
    w.packs[0].state = PackState::Fault;
    w.run(5000);
    assert_eq!(w.alarms, [Alarm::PackFault]);
    assert_eq!(w.take(), [(What::PackFault, id, 0)]);

    // a short fault, and then it does not come back
    let mut w = flying();
    let _ = w.take();
    w.packs[0].state = PackState::Fault;
    w.run(900);
    w.packs[0].state = PackState::Check;
    w.run(5000);
    assert_eq!(w.alarms, [Alarm::PackLost]);
    assert_eq!(w.take(), [(What::PackLost, id, 0)]);
}

#[test]
fn weak_packs() {
    let mut w = flying();
    for p in &mut w.packs {
        p.max = 20.0;
    }
    w.run(2500);
    assert_eq!(w.alarms, []);
    w.run(1000);
    assert_eq!(w.alarms, [Alarm::LowPower]);
    assert_eq!(w.take(), [(What::LowPower, 0, 0)]);
    assert_eq!(w.bus.check(&w.limits, w.now).refusal, Refusal::LowPower);
    w.run(10_000);
    assert_eq!(w.alarms.len(), 1);
}

#[test]
fn nothing_is_an_alarm_on_the_ground() {
    let mut w = flying();
    w.limits.armed = false;
    w.packs.clear();
    w.run(5000);
    w.limits.armed = true;
    w.run(100);
    assert_eq!(w.alarms, []);
}

#[test]
fn a_vehicle_with_another_battery_has_no_alarm() {
    let mut w = World::new(0, &[]);
    w.limits = Limits { armed: true, ..Limits::default() };
    w.run(10_000);
    assert_eq!(w.alarms, []);
    assert_eq!(w.bus.check(&w.limits, w.now).refusal, Refusal::None);
}

#[test]
fn release_is_refused() {
    let mut w = flying();
    assert_eq!(w.bus.release(115, w.now), (Answer::Unknown, 115));
    assert_eq!(w.bus.release(1, w.now), (Answer::Unknown, 1));
    // the other pack can not give the current of both
    w.packs[1].max = 30.0;
    w.run(100);
    assert_eq!(w.bus.release(104, w.now), (Answer::TooWeak, 104));
    // a pack in its dock that does not carry the bus does not count
    w.packs[1].state = PackState::Match;
    w.run(100);
    assert_eq!(w.bus.release(104, w.now), (Answer::LastPack, 104));
    assert_eq!(w.bus.release(0, w.now), (Answer::LastPack, 104));
    // but it can go
    assert_eq!(w.bus.release(110, w.now), (Answer::Started, 110));
}

#[test]
fn the_other_pack_must_have_the_power_for_full_throttle() {
    let mut w = flying();
    w.limits.full = 1800.0;
    w.run(100);
    // 32 A at 56 V. This is more than the load of now, which is 40 A / 2 packs
    (w.packs[0].amps, w.packs[1].amps) = (5.0, 5.0);
    w.packs[1].max = 32.0;
    w.run(300);
    assert_eq!(w.bus.release(104, w.now), (Answer::TooWeak, 104));
    // the voltage is from the sensor when the packs send none
    w.no_volts = true;
    w.limits.v_bus = 55.0;
    w.packs[1].max = 32.6;
    w.run(6000);
    assert_eq!(w.bus.release(104, w.now), (Answer::TooWeak, 104));
    w.packs[1].max = 33.0;
    w.run(300);
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
}

#[test]
fn a_pack_that_does_not_go_is_told() {
    let mut w = flying();
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
    assert_eq!(w.bus.check(&w.limits, w.now).refusal, Refusal::ReleaseActive);
    // nobody hears the frame
    let first = w.bus.next_frame(w.now).unwrap();
    assert_eq!((first.eid(), first.payload()), (201 << 8 | 104, &[0x52, 0xAD][..]));
    w.run(1500);
    // the next try comes
    assert_eq!(w.take(), [(What::ReleaseFailed, 104, 2)]);
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
}

/// In flight, with the winch and the hook at the reel
fn with_winch() -> World {
    let mut w = flying();
    w.bus.configure(&[1, 2, 3]);
    w.limits.winch = WINCH;
    w.reel = Some(Reel { line: 0.0, speed: 0.0, stop: -100.0 });
    w.run(300);
    w.take();
    w
}

#[test]
fn the_line_waits_until_the_released_pack_is_gone() {
    let mut w = with_winch();
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
    w.run(200);
    assert_eq!(w.bus.winch_command(winch::action::RATE, 0.0, 1.0, w.now), winch::Answer::Waits);
    w.run(500);
    assert_eq!((w.bus.bay(), w.bus.winch().0.state()), (Bay::Waits, winch::State::Off));
    w.packs.remove(0);
    w.run(900);
    assert_eq!(w.bus.winch().0.state(), winch::State::Off);
    w.run(300);
    assert_eq!((w.bus.bay(), w.bus.winch().0.state()), (Bay::Free, winch::State::Out));
    assert_eq!(w.take(), [(What::Released, 104, 0), (What::PackOff, 104, 0), (What::PackGone, 104, 0), (What::WinchOut, 0, 0)]);
    // line in does not wait
    assert_eq!(w.bus.release(110, w.now).0, Answer::LastPack);
    assert_eq!(w.bus.winch_command(winch::action::RETRACT, 0.0, 0.0, w.now), winch::Answer::Started);
}

#[test]
fn a_stuck_pack_gets_three_tries_and_then_no_pickup() {
    let mut w = with_winch();
    w.packs[0].stuck = true;
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
    assert_eq!(w.bus.winch_command(winch::action::RATE, 0.0, 1.0, w.now), winch::Answer::Waits);
    // tries at 0, 2.4 and 4.8 s, and the last fault 1.5 s later
    w.run(6600);
    let events = w.take();
    let count = |what| events.iter().filter(|e| e.0 == what).count();
    assert_eq!((count(What::Released), count(What::WinchOut), count(What::NoPickup)), (3, 0, 1));
    let failed: Vec<_> = events.iter().filter(|e| e.0 == What::ReleaseFailed).copied().collect();
    assert_eq!(failed, [(What::ReleaseFailed, 104, 2), (What::ReleaseFailed, 104, 3), (What::ReleaseFailed, 104, 0)]);
    assert_eq!((w.bus.bay(), w.bus.winch().0.state()), (Bay::Stuck, winch::State::Off));
    assert_eq!(w.bus.winch_command(winch::action::RATE, 0.0, 1.0, w.now), winch::Answer::NoBay);
    assert_eq!(w.bus.winch_command(winch::action::RETRACT, 0.0, 0.0, w.now), winch::Answer::Started);
    assert_eq!((w.packs[0].tries, w.packs[0].gap), (3, 900));
    w.run(40_000);
    assert!(!w.take().iter().any(|e| matches!(e.0, What::Released | What::ReleaseFailed | What::NoPickup)) && w.alarms.is_empty());
    // the pack carries the bus again. A person lets it go later
    assert_eq!(w.bus.packs().total(w.now).sharing, 2);
    w.packs[0].stuck = false;
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
    w.run(300);
    w.packs.remove(0);
    w.run(1500);
    assert_eq!(w.bus.bay(), Bay::Free);
    assert_eq!(w.bus.winch_command(winch::action::RATE, 0.0, 1.0, w.now), winch::Answer::Started);
}

#[test]
fn the_second_try_works() {
    let mut w = with_winch();
    w.packs[0].stuck = true;
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
    w.run(1800);
    w.packs[0].stuck = false;
    w.run(900);
    assert_eq!((w.packs[0].state, w.packs[0].tries, w.packs[0].gap), (PackState::Released, 2, 900));
    w.packs.remove(0);
    w.run(1500);
    assert_eq!(w.bus.bay(), Bay::Free);
    assert!(!w.take().iter().any(|e| e.0 == What::NoPickup));
}

/// The processor of the pack starts again while the latches open. It forgets the release, and the pack stays in its bay
#[test]
fn a_pack_that_starts_again_in_a_release_gets_a_new_one() {
    for ms in (200..1500).step_by(130) {
        let mut w = with_winch();
        w.packs[0].stuck = true;
        assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
        assert_eq!(w.bus.winch_command(winch::action::RATE, 0.0, 1.0, w.now), winch::Answer::Waits);
        w.run(ms);
        assert_eq!(w.packs[0].state, PackState::Released);
        w.packs[0].restart();
        w.packs[0].stuck = false;
        w.run(1900);
        assert_eq!((w.packs[0].state, w.packs[0].tries, w.bus.bay()), (PackState::Released, 2, Bay::Waits), "{ms} ms");
        let failed: Vec<_> = w.take().into_iter().filter(|e| e.0 == What::ReleaseFailed).collect();
        assert_eq!(failed, [(What::ReleaseFailed, 104, 2)]);
        w.packs.remove(0);
        w.run(1500);
        assert_eq!((w.bus.bay(), w.bus.winch().0.state()), (Bay::Free, winch::State::Out));
    }
}

/// The pack is off the bus when the next try comes. The other pack must have the power for full throttle also then
#[test]
fn the_next_try_waits_for_the_power_of_the_other_pack() {
    for weak_ms in [1500, 3000, 60_000] {
        let mut w = with_winch();
        w.limits.full = 2000.0;
        w.packs[0].stuck = true;
        w.run(100);
        assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
        w.run(1000);
        // 30 A at 56 V
        w.packs[1].max = 30.0;
        w.run(weak_ms);
        assert_eq!(w.packs[0].tries, 1);
        w.packs[1].max = 89.0;
        w.run(400);
        if weak_ms < 4000 {
            assert_eq!((w.packs[0].tries, w.bus.bay()), (2, Bay::Waits), "{weak_ms} ms");
        } else {
            assert_eq!((w.packs[0].tries, w.packs[0].state, w.bus.bay()), (1, PackState::Sharing, Bay::Stuck));
            assert_eq!(w.take().iter().filter(|e| e.0 == What::NoPickup).count(), 1);
        }
    }
}

/// No other pack carries the bus: no more tries
#[test]
fn the_last_pack_is_not_released_in_the_next_try() {
    let mut w = with_winch();
    w.packs[0].stuck = true;
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
    w.run(1000);
    w.packs.remove(1);
    w.run(8000);
    assert_eq!((w.packs[0].tries, w.packs[0].state, w.bus.bay()), (1, PackState::Sharing, Bay::Stuck));
}

#[test]
fn a_refused_release_of_the_mission_is_no_pickup() {
    let mut w = with_winch();
    w.packs.pop();
    w.run(1500);
    w.take();
    assert_eq!(w.bus.release(104, w.now).0, Answer::LastPack);
    assert_eq!(w.bus.bay(), Bay::Free);
    w.bus.release_refused();
    w.run(200);
    assert_eq!((w.bus.bay(), w.take()), (Bay::Stuck, vec![(What::NoPickup, 0, 0)]));
    w.limits.armed = false;
    w.run(200);
    assert_eq!(w.bus.bay(), Bay::Free);
}

#[test]
fn motors_silent_and_with_a_fault() {
    let mut w = flying();
    w.fault = 5;
    w.run(1000);
    let c = w.bus.check(&w.limits, w.now);
    assert_eq!((c.refusal, c.id, c.n, c.value), (Refusal::MotorFault, 1, 0, 5));
    w.fault = 0;
    w.run(1000);
    w.motors = vec![1];
    w.run(1500);
    let c = w.bus.check(&w.limits, w.now);
    assert_eq!((c.refusal, c.id, c.n), (Refusal::MotorSilent, 2, 1));
    let events = w.take();
    assert!(events.contains(&(What::MotorFault, 2, 1)) && events.contains(&(What::MotorFaultGone, 2, 1)));
    assert_eq!(events.last(), Some(&(What::MotorSilent, 2, 1)));
    assert_eq!(w.alarms, []);
}

#[test]
fn few_packs() {
    let mut w = World::new(0, &[Pack::new(104, 11)]);
    w.run(2000);
    let c = w.bus.check(&w.limits, w.now);
    assert_eq!((c.refusal, c.n, c.value), (Refusal::FewPacks, 1, 2));
}

#[test]
fn more_packs_than_slots() {
    let packs: Vec<Pack> = (0..5).map(|n| Pack::new(100 + n, u32::from(n))).collect();
    let mut w = World::new(0, &packs);
    w.run(1000);
    assert_eq!(w.slots(), [100, 101, 102]);
    assert_eq!(w.bus.packs().total(w.now).sharing, 5);
    assert!(w.events.contains(&(What::PackFound, 104, NOTHING)));
    w.packs[1].leaving = true;
    w.run(500);
    w.packs.remove(1);
    w.run(1500);
    assert_eq!(w.slots(), [100, 103, 102]);
}

const WINCH: winch::Setup = winch::Setup { steps: 1000.0, amps: 40.0, hold: 50.0, speed: 1.0, length: 15.0, id: 3 };

/// Status 1 and 5 of the winch, with the line at `length` and `speed`
fn winch_status(w: &mut World, length: f32, speed: f32) {
    let rpm = ((speed * 10_000.0) as i32).to_be_bytes();
    let tacho = ((length * 1000.0) as i32).to_be_bytes();
    w.bus.receive(&Frame::new(cmd::STATUS, 3).bytes(&rpm).bytes(&[0; 4]), w.now);
    w.bus.receive(&Frame::new(cmd::STATUS_4, 3).bytes(&[0; 4]).i16(w.reel_amps, 10.0).bytes(&[0; 2]), w.now);
    w.bus.receive(&Frame::new(cmd::STATUS_5, 3).bytes(&tacho).bytes(&[2, 48, 0, 0]), w.now);
}

#[test]
fn the_winch_pulls_a_pack_into_its_bay() {
    let mut w = World::new(0, &[Pack::new(104, 11), Pack::new(110, 22)]);
    w.bus.configure(&[1, 2, 3]);
    w.limits.winch = WINCH;
    w.run(1000);
    let c = w.bus.check(&w.limits, w.now);
    assert_eq!((c.refusal, c.id, c.n), (Refusal::MotorSilent, 3, 2));
    // status 5 is off
    w.motors.push(3);
    w.run(1000);
    let c = w.bus.check(&w.limits, w.now);
    assert_eq!((c.refusal, c.id), (Refusal::WinchSilent, 3));
    assert_eq!(w.bus.winch_command(winch::action::RETRACT, 0.0, 0.0, w.now), winch::Answer::Silent);
    // nobody has 12 m of line at the start
    w.motors.pop();
    winch_status(&mut w, 9.0, 0.0);
    assert_eq!(w.bus.check(&w.limits, w.now).refusal, Refusal::None);
    assert_eq!(w.bus.winch_command(winch::action::RETRACT, 0.0, 0.0, w.now), winch::Answer::Started);
    w.take();
    for step in 0..110u8 {
        w.run(100);
        winch_status(&mut w, 9.0 - f32::from(step) * 0.1, -1.0);
        if step == 105 {
            w.packs.push(Pack { state: PackState::Check, ..Pack::new(107, 33) });
        }
    }
    for _ in 0..12 {
        w.run(100);
        winch_status(&mut w, -1.9, 0.0);
    }
    assert_eq!(w.take(), [(What::PackFound, 107, 2), (What::WinchPack, 107, 0)]);
    let (winch, motor) = w.bus.winch();
    assert_eq!((winch.state(), winch.length()), (winch::State::Hold, 0.0));
    assert_eq!(motor.unwrap().v_in, 56.0);
    // the proof that nothing hangs on the line: this pack carries the bus
    assert!(!w.bus.winch_empty(w.now));
    w.packs[2].state = PackState::Sharing;
    w.run(300);
    assert!(w.bus.winch_empty(w.now));
    w.packs[2].state = PackState::Check;
    w.run(300);
    assert!(!w.bus.winch_empty(w.now));
    // the winch is free after the flight
    w.limits.armed = true;
    w.run(300);
    assert_eq!(w.bus.winch().0.state(), winch::State::Hold);
    w.limits.armed = false;
    w.run(300);
    assert_eq!(w.bus.winch().0.state(), winch::State::Off);
    assert_eq!(w.alarms, []);
}

/// Two packs carry the bus, the hook is on the reel, and the vehicle was armed on the ground
fn flying_with_a_winch() -> World {
    let mut w = World::new(u32::MAX - 4000, &[Pack::new(104, 11), Pack::new(110, 22)]);
    w.bus.configure(&[1, 2, 3]);
    w.limits.winch = WINCH;
    w.limits.ground = true;
    w.reel = Some(Reel { line: 0.0, speed: 0.0, stop: 0.0 });
    w.run(2000);
    assert_eq!(w.bus.check(&w.limits, w.now).refusal, Refusal::None);
    assert!(!w.bus.winch_empty(w.now));
    w.limits.armed = true;
    w.run(300);
    w.limits.ground = false;
    w.take();
    w
}

fn command(w: &mut World, action: u8, length: f32) {
    assert_eq!(w.bus.winch_command(action, length, 0.0, w.now), winch::Answer::Started);
}

/// A new pack comes into its bay, and carries the bus after `ms`
fn dock(w: &mut World, pack: Pack, ms: u32) {
    w.packs.push(Pack { state: PackState::Check, ..pack });
    w.run(ms);
    w.packs.last_mut().unwrap().state = PackState::Sharing;
}

#[test]
fn a_warm_pack_does_not_take_off() {
    let mut w = flying();
    w.limits.armed = false;
    let mut check = |ready, warmest| {
        w.packs[1].ready = ready;
        w.packs[1].temps = [12.0, warmest, 31.0, 70.0];
        w.run(1100);
        let c = w.bus.check(&w.limits, w.now);
        (c.refusal, c.id, c.value)
    };
    assert_eq!(check(true, 40.0), (Refusal::None, 0, 0));
    assert_eq!(check(false, 40.1), (Refusal::PackWarm, 110, 401));
    assert_eq!(check(false, 67.0), (Refusal::PackWarm, 110, 670));
    // the cells are cool, so the reason is another one: no cell data. The board does not count
    assert_eq!(check(false, 25.0), (Refusal::PackWarm, 110, 0));
    assert_eq!(check(false, -20.0), (Refusal::PackWarm, 110, 0));
    assert_eq!(check(true, 25.0), (Refusal::None, 0, 0));
    // a pack that does not carry the bus also counts, and one that is out of its dock does not
    w.packs.push(Pack { state: PackState::Match, ready: false, ..Pack::new(107, 33) });
    w.run(100);
    let c = w.bus.check(&w.limits, w.now);
    assert_eq!((c.refusal, c.id), (Refusal::PackWarm, 107));
    w.packs.pop();
    w.run(300);
    assert_eq!(w.bus.check(&w.limits, w.now).refusal, Refusal::None);
}

#[test]
fn a_warm_pack_that_comes_in_the_air_is_only_told() {
    let mut w = flying();
    // no cell data in the first moment
    let mut new = Pack { ready: false, hot: true, ..Pack::new(107, 33) };
    dock(&mut w, new, 500);
    w.packs[2].heat(38.0);
    w.run(5000);
    assert_eq!(w.take(), [(What::PackFound, 107, 2)]);
    // it gets warm in its work: this is normal
    w.packs[2].heat(50.0);
    w.run(5000);
    assert_eq!(w.take(), []);
    // the next one is warm when it comes
    new = Pack::new(108, 44);
    new.heat(45.0);
    dock(&mut w, new, 500);
    w.run(20_000);
    assert_eq!(w.take(), [(What::PackFound, 108, NOTHING), (What::PackWarm, 108, 0)]);
    assert_eq!(w.bus.packs().total(w.now).sharing, 4);
    // it comes back after a time without a frame, and it is not new
    let pack = w.packs.pop().unwrap();
    w.run(12_000);
    w.packs.push(pack);
    w.run(5000);
    assert!(!w.take().contains(&(What::PackWarm, 108, 0)));
    assert_eq!(w.alarms, [Alarm::PackLost]);
}

#[test]
fn hot_packs() {
    let mut w = flying();
    // a short change
    for _ in 0..5 {
        w.packs.iter_mut().for_each(|p| p.heat(66.0));
        w.run(2500);
        w.packs.iter_mut().for_each(|p| p.heat(64.0));
        w.run(1000);
    }
    assert_eq!((w.take(), &w.alarms[..]), (vec![], &[][..]));
    // one is hot beside a cool one
    w.packs[1].heat(66.0);
    w.run(20_000);
    assert_eq!((w.take(), &w.alarms[..]), (vec![(What::PackHot, 110, 0)], &[][..]));
    // both, one message and one alarm, also when the heat goes and comes
    w.packs[0].heat(65.0);
    w.run(3500);
    assert_eq!((w.take(), &w.alarms[..]), (vec![(What::AllHot, 0, 0)], &[Alarm::Hot][..]));
    for _ in 0..5 {
        w.packs.iter_mut().for_each(|p| p.heat(64.0));
        w.run(20_000);
        w.packs.iter_mut().for_each(|p| p.heat(66.0));
        w.run(20_000);
    }
    assert_eq!((w.take(), w.alarms.len()), (vec![], 1));
    // cool for a long time, then hot again
    w.packs.iter_mut().for_each(|p| p.heat(50.0));
    w.run(61_000);
    w.packs.iter_mut().for_each(|p| p.heat(66.0));
    w.run(4000);
    assert_eq!((w.take(), w.alarms.len()), (vec![(What::AllHot, 0, 0)], 2));
}

#[test]
fn the_cool_pack_goes_and_the_hot_one_stays() {
    let mut w = flying();
    w.packs[1].heat(66.0);
    w.run(5000);
    w.take();
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
    w.run(5000);
    assert!(w.take().contains(&(What::AllHot, 0, 0)));
    assert_eq!(w.alarms, [Alarm::Hot]);
    // no message on the ground
    w.limits.armed = false;
    w.run(70_000);
    assert_eq!((w.take(), w.alarms.len()), (vec![], 1));
}

#[test]
fn the_failsafe_of_hot_packs_waits_for_a_pickup() {
    // the new pack is cool: no failsafe
    let mut w = flying_with_a_winch();
    command(&mut w, winch::action::LENGTH, 10.0);
    w.run(12_000);
    w.take();
    w.packs.iter_mut().for_each(|p| p.heat(66.0));
    w.run(20_000);
    assert_eq!((w.take(), &w.alarms[..]), (vec![(What::AllHot, 0, 1)], &[][..]));
    command(&mut w, winch::action::RETRACT, 0.0);
    w.reel.as_mut().unwrap().stop = -2.0;
    w.run(11_000);
    // the pack needs 5 s in its bay before it carries the bus
    dock(&mut w, Pack::new(107, 33), 5000);
    w.run(30_000);
    assert_eq!((w.take(), &w.alarms[..]), (vec![(What::PackFound, 107, 2), (What::WinchPack, 107, 0)], &[][..]));
    // the new pack fails at once, and the hot ones are alone
    w.packs[2].leaving = true;
    w.run(300);
    assert_eq!(w.alarms, [Alarm::Hot]);

    // the hook comes in without a pack
    let mut w = flying_with_a_winch();
    command(&mut w, winch::action::LENGTH, 10.0);
    w.packs.iter_mut().for_each(|p| p.heat(66.0));
    w.run(20_000);
    command(&mut w, winch::action::RETRACT, 0.0);
    w.run(20_000);
    assert_eq!(w.alarms, []);
    w.run(10_000);
    assert_eq!(w.alarms, [Alarm::Hot]);

    // the line stays out: the failsafe comes after 90 s
    let mut w = flying_with_a_winch();
    command(&mut w, winch::action::LENGTH, 10.0);
    w.packs.iter_mut().for_each(|p| p.heat(66.0));
    w.run(92_000);
    assert_eq!(w.alarms, []);
    w.run(2000);
    assert_eq!(w.alarms, [Alarm::Hot]);

    // a free line is not a pickup
    let mut w = flying_with_a_winch();
    command(&mut w, winch::action::LENGTH, 10.0);
    w.run(3000);
    command(&mut w, winch::action::ABANDON_LINE, 0.0);
    w.run(11_000);
    w.packs.iter_mut().for_each(|p| p.heat(66.0));
    w.run(3500);
    assert_eq!(w.alarms, [Alarm::Hot]);
}

#[test]
fn a_line_that_was_not_used_is_empty() {
    let mut w = flying_with_a_winch();
    w.run(60_000);
    assert!(w.bus.winch_empty(w.now));
    // these do not move the line
    for action in [winch::action::HOLD, winch::action::RELAXED] {
        command(&mut w, action, 0.0);
        w.run(500);
        assert!(w.bus.winch_empty(w.now));
    }
    assert_eq!(w.bus.winch_command(winch::action::LENGTH, 99.0, 0.0, w.now), winch::Answer::TooLong);
    assert!(w.bus.winch_empty(w.now));
    // the proof ends at once with a command, and it does not come back with the hook, a landing or a new flight
    for (action, length) in [(winch::action::LENGTH, 5.0), (winch::action::RETRACT, 0.0), (winch::action::ABANDON_LINE, 0.0)] {
        let mut w = flying_with_a_winch();
        command(&mut w, action, length);
        assert!(!w.bus.winch_empty(w.now));
        w.run(6000);
        command(&mut w, winch::action::RETRACT, 0.0);
        w.run(12_000);
        assert!(w.bus.winch().0.full() && !w.bus.winch_empty(w.now));
        w.limits.armed = false;
        w.run(1000);
        (w.limits.armed, w.limits.ground) = (true, true);
        w.run(1000);
        assert!(!w.bus.winch_empty(w.now));
    }
}

#[test]
fn what_ends_the_proof_of_a_line_that_was_not_used() {
    // the controller of the winch started again
    let mut w = flying_with_a_winch();
    let reel = w.reel.take();
    w.run(700);
    w.reel = reel;
    w.run(2000);
    assert!(w.bus.winch().1.is_some() && !w.bus.winch_empty(w.now));
    // something pulls the line out
    let mut w = flying_with_a_winch();
    w.reel.as_mut().unwrap().line = 0.5;
    w.run(200);
    w.reel.as_mut().unwrap().line = 0.0;
    w.run(200);
    assert!(!w.bus.winch_empty(w.now));
    // the autopilot started again in the air: a pack can hang on the line, also with a length near 0
    for (ground, line) in [(false, 0.0), (true, 0.5), (true, -0.5)] {
        let mut w = World::new(0, &[Pack::new(104, 11), Pack::new(110, 22)]);
        w.bus.configure(&[1, 2, 3]);
        (w.limits.winch, w.limits.ground) = (WINCH, ground);
        w.reel = Some(Reel { line, speed: 0.0, stop: -9.0 });
        w.run(2000);
        w.limits.armed = true;
        w.run(300);
        w.limits.ground = true;
        w.run(2000);
        assert!(!w.bus.winch_empty(w.now));
    }
    // the winch was silent at the time of arming
    let mut w = World::new(0, &[Pack::new(104, 11), Pack::new(110, 22)]);
    w.bus.configure(&[1, 2, 3]);
    (w.limits.winch, w.limits.ground, w.limits.armed) = (WINCH, true, true);
    w.run(2000);
    w.reel = Some(Reel { line: 0.0, speed: 0.0, stop: 0.0 });
    w.run(2000);
    assert!(!w.bus.winch_empty(w.now));
}

#[test]
fn a_pack_of_another_bay_is_not_the_one_on_the_line() {
    // silent before the reel-in, or silent in the reel-in
    for before in [true, false] {
        let mut w = flying_with_a_winch();
        command(&mut w, winch::action::LENGTH, 14.0);
        w.run(16_000);
        let other = w.packs.pop().unwrap();
        w.run(if before { 12_000 } else { 100 });
        command(&mut w, winch::action::RETRACT, 0.0);
        w.reel.as_mut().unwrap().stop = -2.0;
        w.run(12_000);
        assert!(w.take().contains(&(What::PackGone, 110, 0)));
        w.packs.push(other);
        w.run(1900);
        assert_eq!(w.take(), [(What::PackFound, 110, 1)]);
        // the winch goes on, and nothing says that the line is empty
        assert_eq!(w.bus.winch().0.state(), winch::State::In);
        assert!(!w.bus.winch_empty(w.now));
        w.run(1500);
        // the pack of the line
        dock(&mut w, Pack::new(107, 33), 500);
        w.run(2000);
        assert_eq!(w.take(), [(What::PackFound, 107, 2), (What::WinchPack, 107, 0)]);
        assert!(w.bus.winch_empty(w.now));
    }
}

#[test]
fn the_new_pack_has_the_can_id_of_a_pack_on_board() {
    let mut w = flying_with_a_winch();
    command(&mut w, winch::action::LENGTH, 5.0);
    w.run(8000);
    command(&mut w, winch::action::RETRACT, 0.0);
    w.run(4000);
    w.packs.push(Pack { state: PackState::Check, ..Pack::new(104, 33) });
    w.run(50);
    w.packs[2].id = 105;
    w.run(3000);
    assert!(w.take().iter().any(|e| e.0 == What::WinchPack));
    // the pack 104 carries the bus, but it is not the one that came
    assert!(!w.bus.winch_empty(w.now));
    w.packs[2].state = PackState::Sharing;
    w.run(100);
    assert!(w.bus.winch_empty(w.now));
}

#[test]
fn a_free_battery_slot_does_not_make_a_pack_new() {
    let mut w = flying_with_a_winch();
    w.limits.slots = 2;
    dock(&mut w, Pack::new(107, 33), 500);
    w.run(500);
    assert_eq!(w.take(), [(What::PackFound, 107, NOTHING)]);
    w.packs[0].leaving = true;
    command(&mut w, winch::action::LENGTH, 14.0);
    w.run(16_000);
    command(&mut w, winch::action::RETRACT, 0.0);
    w.run(3000);
    w.take();
    // the first pack goes, and the third one gets its slot
    w.packs.remove(0);
    w.run(3000);
    assert_eq!(w.take(), [(What::PackFound, 107, 0), (What::PackGone, 104, 0)]);
    assert!(!w.bus.winch_empty(w.now));
    assert_eq!(w.bus.winch().0.state(), winch::State::In);
}

#[test]
fn a_pack_can_come_again() {
    // released in this flight, or taken out by a person before the takeoff
    for released in [true, false] {
        let mut w = flying_with_a_winch();
        if released {
            assert_eq!(w.bus.release(110, w.now).0, Answer::Started);
            w.run(1000);
        } else {
            w.limits.armed = false;
        }
        let mut old = w.packs.pop().unwrap();
        w.run(12_000);
        if !released {
            w.limits.armed = true;
        }
        command(&mut w, winch::action::LENGTH, 5.0);
        w.run(8000);
        command(&mut w, winch::action::RETRACT, 0.0);
        w.run(4000);
        w.take();
        old.leaving = false;
        dock(&mut w, old, 500);
        w.run(2000);
        assert!(w.take().contains(&(What::WinchPack, 110, 0)));
        assert!(w.bus.winch_empty(w.now));
    }
}

#[test]
fn random_frames() {
    let mut bus = Bus::default();
    bus.configure(&[1, 2, 3]);
    let mut r = 1u64;
    let mut random = || {
        r = r.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        (r >> 32) as u32
    };
    let limits =
        Limits { power: 3000.0, full: 1800.0, v_bus: 40.0, v_min: 35.0, packs: 2, slots: 200, armed: true, ground: true, measured: true, winch: WINCH };
    for n in 0..3_000_000u32 {
        let now = n / 4;
        let id = [random() % 256, 100 + random() % 20][(n % 2) as usize];
        let c = [random() % 256, 200, 45, 38, 8][(random() % 5) as usize];
        let data = [random().to_be_bytes(), random().to_be_bytes()].concat();
        let frame = Frame::received(c << 8 | id, &data[..(random() % 9) as usize]).unwrap();
        bus.receive(&frame, now);
        bus.watch_stop((id % 3) as u8, Some([0.5; 2]), now);
        if n.is_multiple_of(40) {
            let t = bus.packs().total(now);
            assert!(t.v_bus.is_none_or(f32::is_finite) && t.power(None).is_none_or(f32::is_finite) && t.soc.is_none_or(|s| (0.0..=1.0).contains(&s)));
            bus.tick(&limits, now);
            while bus.pop_event().is_some() {}
            bus.release((random() % 120) as u8, now);
            let _ = bus.check(&limits, now);
            let number = f32::from_bits(random());
            bus.winch_command((random() % 8) as u8, number, f32::from_bits(random()), now);
            assert!(bus.winch().0.length().is_finite());
            // a pack has one slot at most
            let mut serials: Vec<u32> = (0..8).filter_map(|s| bus.packs().in_slot(s).map(|(k, _)| k.serial)).collect();
            let count = serials.len();
            serials.sort_unstable();
            serials.dedup();
            assert_eq!(serials.len(), count);
        }
        bus.next_frame(now);
    }
}

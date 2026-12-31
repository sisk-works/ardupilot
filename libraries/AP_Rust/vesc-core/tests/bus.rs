//! A bus with packs and motor controllers, 1 ms steps
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing, clippy::arithmetic_side_effects)]

use vesc_can::{cmd, Frame, PackState};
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
}

impl Pack {
    fn new(id: u8, serial: u32) -> Self {
        Self { id, serial, state: PackState::Sharing, leaving: false, amps: 20.0, max: 89.0, soc: 0.8 }
    }

    fn share(&self) -> Frame {
        let i = if self.state == PackState::Sharing { self.amps } else { 0.0 };
        let s = self.serial.to_be_bytes();
        let state = self.state as u8 | if self.leaving { 0x80 } else { 0 };
        Frame::new(cmd::PACK_SHARE, self.id).i16(i, 100.0).u16(self.max, 100.0).bytes(&s[1..]).u8(state)
    }
}

struct World {
    now: u32,
    bus: Bus,
    limits: Limits,
    packs: Vec<Pack>,
    motors: Vec<u8>,
    /// V in status 5 of the motor controllers, 0 = they do not send it
    v_in: f32,
    /// Command of both motors, and motors that do not turn
    throttle: f32,
    stopped: Vec<u8>,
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
            bus,
            limits,
            packs: packs.to_vec(),
            motors: vec![1, 2],
            v_in: 0.0,
            throttle: 0.0,
            stopped: vec![],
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
                    self.bus.receive(&Frame::new(cmd::BMS_I, p.id).f32_auto(p.amps * 1.5).f32_auto(p.amps * 1.5), now);
                    let soc = (p.soc * 255.0) as u8;
                    self.bus.receive(&Frame::new(cmd::BMS_SOC_SOH_TEMP_STAT, p.id).bytes(&[15, 0, 15, 0, soc, 255, 30, 0]), now);
                }
            }
            if now % 20 == 0 {
                for id in &self.motors {
                    let duty = if self.stopped.contains(id) { 0.0 } else { self.throttle };
                    let rpm = (10_000.0 + duty * 60_000.0) as i32;
                    self.bus.receive(&Frame::new(cmd::STATUS, *id).bytes(&rpm.to_be_bytes()).i16(duty * 60.0, 10.0).i16(duty, 1000.0), now);
                    self.bus.watch_stop(*id, Some([self.throttle; 2]), now);
                    if self.v_in > 0.0 {
                        self.bus.receive(&Frame::new(cmd::STATUS_5, *id).bytes(&[0; 4]).i16(self.v_in, 10.0).bytes(&[0; 2]), now);
                    }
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
            let p = self.packs.iter_mut().find(|p| p.id == f.id()).unwrap();
            p.state = if p.state == PackState::Sharing { PackState::Leave } else { PackState::Released };
            p.leaving = true;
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
fn a_pack_that_does_not_go_is_told() {
    let mut w = flying();
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
    assert_eq!(w.bus.check(&w.limits, w.now).refusal, Refusal::ReleaseActive);
    // nobody hears the frame
    let first = w.bus.next_frame(w.now).unwrap();
    assert_eq!((first.eid(), first.payload()), (201 << 8 | 104, &[0x52, 0xAD][..]));
    w.run(1500);
    assert_eq!(w.take(), [(What::ReleaseFailed, 104, 0)]);
    assert_eq!(w.bus.release(104, w.now).0, Answer::Started);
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

#[test]
fn random_frames() {
    let mut bus = Bus::default();
    bus.configure(&[1, 2, 3]);
    let mut r = 1u64;
    let mut random = || {
        r = r.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        (r >> 32) as u32
    };
    let limits = Limits { power: 3000.0, v_bus: 40.0, v_min: 35.0, packs: 2, slots: 200, armed: true, measured: true, winch: WINCH };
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

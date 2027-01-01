//! A winch with a VESC motor controller: line out, hold, line in.
//!
//! - Nothing moves after a start before a command comes.
//! - A movement ends at its length, when the motor does not turn, and when the
//!   controller or the main loop is silent. Then the winch holds.
//! - A stall on the way in, far from the reel, is not the end: the winch holds the
//!   line for [`PACK_MS`] and then pulls again, until the next command or its length.
//! - A free line has a motor without current: a load pulls it out.
//! - The controller has the current limit, and it stops when no commands come
//!   (its "timeout" setting).
//!
//! The length comes from the tachometer in `STATUS_5`. It is zero when the
//! controller gets power, so the line must be in at that time.
//!
//! The tachometer is on the motor side of a friction clutch. Line that slips
//! through the clutch is out, but it is not in the length: a pack can hang on
//! 8 m of line with a length of 0. So the length and a stall never show that the
//! line is empty. Only [`Winch::docked`] and [`Winch::unused`] do. A full reel
//! and a pack in its bay are the new zero.

use crate::age;
use vesc_can::motor::{Command, Motor};
use vesc_can::Frame;

/// `CAN_PACKET_SET_CURRENT_HANDBRAKE`: a current that holds the rotor
pub const HANDBRAKE: u8 = 12;
/// `CAN_PACKET_CONF_CURRENT_LIMITS`: motor current, min and max. It is not stored in the controller
pub const CURRENT_LIMITS: u8 = 21;

/// Time between two commands
pub const PERIOD_MS: u32 = 50;
/// Time between two frames with the current limit. A controller that started again has lost it
const LIMITS_MS: u32 = 1000;
/// A controller or a main loop that is silent for this time ends the movement
pub const SILENT_MS: u32 = 500;
/// The motor does not turn for this time: the end of the line, or a stall
pub const STALL_MS: u32 = 1000;
/// A pack needs this time after the pull into the bay to come on the bus
pub const PACK_MS: u32 = 3000;
/// The tachometer has 6 steps for each electrical revolution
const ERPM: f32 = 10.0;
/// 1/s, the winch gets slower near the end of its way
const GAIN: f32 = 2.0;
/// m/s, the slowest way to the end
const SLOW: f32 = 0.2;
/// m, a pack comes into the bay with at most this much of its own line on the reel
pub const LOOP: f32 = 10.0;
/// m, a stall this near to zero is a full reel
const NEAR: f32 = 3.0;
/// m, a larger step of the length is a controller that started again
const JUMP: f32 = 1.0;

/// Values from parameters
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Setup {
    /// Tachometer steps for 1 m of line. Negative when the line goes in with a positive speed
    pub steps: f32,
    /// A, limit of the motor current when it moves
    pub amps: f32,
    /// A, motor current that holds the line
    pub hold: f32,
    /// m/s, the largest speed
    pub speed: f32,
    /// m, the most line that goes out
    pub length: f32,
    /// CAN ID, 0 = no winch
    pub id: u8,
}

impl Setup {
    /// All numbers for a movement are there
    #[must_use]
    pub fn complete(&self) -> bool {
        self.steps.is_finite() && self.steps != 0.0 && [self.amps, self.hold, self.speed, self.length].iter().all(|v| v.is_finite() && *v > 0.0)
    }
}

/// `WINCH_ACTIONS` of MAVLink
pub mod action {
    /// No commands go out. The controller does what its timeout setting says: it holds the line
    pub const RELAXED: u8 = 0;
    /// `length` more line, negative: line in
    pub const LENGTH: u8 = 1;
    /// Out to the largest length, or in to the end
    pub const RATE: u8 = 2;
    pub const HOLD: u8 = 5;
    /// In to the end
    pub const RETRACT: u8 = 6;
    /// The motor is free: a load pulls the line out
    pub const ABANDON_LINE: u8 = 8;
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum State {
    /// No commands go out
    #[default]
    Off = 0,
    Hold = 1,
    Out = 2,
    In = 3,
    /// Commands with zero current go out
    Free = 4,
}

/// Answer to a command
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Answer {
    Started = 0,
    /// The vehicle has no winch
    None = 1,
    /// A parameter is missing
    NotSet = 2,
    /// No status frames
    Silent = 3,
    /// Not a number, or an action that this winch does not have
    Wrong = 4,
    /// More line than the parameter permits
    TooLong = 5,
    /// The line goes out when the released pack is gone
    Waits = 6,
    /// The pack of the last release is still in its bay
    NoBay = 7,
}

/// Why a movement ended
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    /// At the length of the command
    There,
    Stalled,
    /// The hook is at the reel. This is the new zero
    Full,
    /// This pack came on the bus
    Pack(u8),
    /// The controller or the main loop was silent
    Silent,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Winch {
    setup: Setup,
    state: State,
    /// m, end of the movement, and its speed in m/s
    target: f32,
    rate: f32,
    tacho: Option<i32>,
    zero: i32,
    full: bool,
    /// Serial number
    docked: Option<u32>,
    /// Line went out, and no hook or pack came in since then
    out: bool,
    /// The line had a command since the start of the autopilot
    used: bool,
    /// Armed on the ground, and the controller works since then
    watched: bool,
    ticked: u32,
    sent: u32,
    limits: Option<(u32, f32)>,
    /// The motor does not turn since this time
    slow: Option<u32>,
    /// End of a reel-in at a stall: waits for the pack
    waits: Option<u32>,
    /// The pack that came: CAN ID, serial number, and when
    pack: Option<(u8, u32, u32)>,
    /// This movement stalled before. The winch pulls again, and says it only one time
    again: bool,
    end: Option<End>,
}

/// Status frames 1 and 5 come. The caller gives the entry of the winch
#[must_use]
pub fn ready(motor: Option<&Motor>, now: u32) -> bool {
    motor.is_some_and(|m| [m.t_status, m.t_status5].iter().all(|t| t.is_some_and(|t| age(now, t) < SILENT_MS)))
}

impl Winch {
    /// CAN ID, 0 = no winch
    #[must_use]
    pub const fn id(&self) -> u8 {
        self.setup.id
    }

    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }

    #[must_use]
    pub const fn target(&self) -> f32 {
        self.target
    }

    /// The line is in: the hook is at the reel, or its pack is in the bay
    #[must_use]
    pub const fn full(&self) -> bool {
        self.full
    }

    /// Serial number of the pack that the winch pulled into its bay, when no line went out since then.
    /// The line holds nothing as long as this pack carries the bus.
    #[must_use]
    pub const fn docked(&self) -> Option<u32> {
        self.docked
    }

    /// The line had no command to move or to go free since the start of the autopilot, the
    /// vehicle was armed on the ground, and the controller did not stop since then.
    /// So the hook is on the reel, where it was at the start.
    #[must_use]
    pub const fn unused(&self) -> bool {
        self.watched && !self.used
    }

    /// The line is out for a pack, or it comes in
    #[must_use]
    pub const fn picks_up(&self) -> bool {
        self.out || matches!(self.state, State::In) || self.waits.is_some()
    }

    /// The vehicle was armed. `ground`: it stands on the ground
    pub fn on_arm(&mut self, ground: bool) {
        (self.watched, self.out) = (ground, false);
    }

    /// End of a reel-in without a pack. The line that slipped at a catch must also come in
    fn inside(&self) -> f32 {
        -(self.setup.length + LOOP)
    }

    const fn moves(&self) -> bool {
        matches!(self.state, State::Out | State::In)
    }

    /// m of line that are out, without the line that slipped through the clutch
    #[must_use]
    pub fn length(&self) -> f32 {
        let steps = self.tacho.map_or(0, |t| t.wrapping_sub(self.zero));
        if self.setup.steps == 0.0 {
            0.0
        } else {
            steps as f32 / self.setup.steps
        }
    }

    /// m/s, positive = out
    #[must_use]
    pub fn speed(&self, erpm: i32) -> f32 {
        if self.setup.steps == 0.0 {
            0.0
        } else {
            erpm as f32 / (self.setup.steps * ERPM)
        }
    }

    /// A new value of the tachometer
    pub fn follow(&mut self, tacho: i32) {
        if let Some(old) = self.tacho {
            let step = tacho.wrapping_sub(old);
            if step as f32 > JUMP * self.setup.steps.abs() || (step as f32) < -JUMP * self.setup.steps.abs() {
                // it counts from zero again, the line did not move
                self.zero = self.zero.wrapping_add(step);
            }
        }
        self.tacho = Some(tacho);
    }

    /// A pack came on the bus that was not in the aircraft before
    pub fn on_pack(&mut self, id: u8, serial: u32, now: u32) {
        if self.state == State::In || self.waits.is_some() {
            self.pack = Some((id, serial, now));
        }
    }

    fn stop(&mut self, end: Option<End>) {
        self.state = State::Hold;
        self.slow = None;
        self.end = end;
    }

    /// The command lets line out
    #[must_use]
    pub fn goes_out(action: u8, length: f32, rate: f32) -> bool {
        (action == action::LENGTH && length > 0.0) || (action == action::RATE && rate > 0.0)
    }

    /// `action` is a value of [`action`], `length` in m, `rate` in m/s, 0 = the largest speed
    pub fn command(&mut self, action: u8, length: f32, rate: f32, ready: bool) -> Answer {
        let setup = self.setup;
        if setup.id == 0 {
            return Answer::None;
        }
        // numbers that the action does not use may be anything
        let length = if action == action::LENGTH { length } else { 0.0 };
        let rate = if matches!(action, action::LENGTH | action::RATE) { rate } else { 0.0 };
        if !length.is_finite() || !rate.is_finite() {
            return Answer::Wrong;
        }
        let here = self.length();
        // below zero the real length is not known. Not more than the largest length goes out from here
        let most = setup.length + here.min(0.0);
        let (state, target) = match action {
            action::RELAXED | action::HOLD | action::ABANDON_LINE => {
                self.stop(None);
                self.waits = None;
                self.state = match action {
                    action::RELAXED => State::Off,
                    action::ABANDON_LINE => State::Free,
                    _ => State::Hold,
                };
                if self.state == State::Free {
                    (self.docked, self.out, self.used) = (None, false, true);
                }
                return Answer::Started;
            }
            action::LENGTH if length > 0.0 => (State::Out, here + length),
            action::LENGTH if length < 0.0 => (State::In, (here + length).max(self.inside())),
            action::RATE if rate > 0.0 => (State::Out, most),
            action::RATE if rate < 0.0 => (State::In, self.inside()),
            action::RETRACT => (State::In, self.inside()),
            _ => return Answer::Wrong,
        };
        if !setup.complete() {
            return Answer::NotSet;
        }
        if !ready {
            return Answer::Silent;
        }
        if state == State::Out && (target > most || here >= most) {
            return Answer::TooLong;
        }
        let rate = if rate == 0.0 { setup.speed } else { rate.abs().min(setup.speed) };
        (self.state, self.target, self.rate) = (state, target, rate);
        (self.slow, self.waits, self.pack, self.end) = (None, None, None, None);
        (self.again, self.used) = (false, true);
        if state == State::Out {
            (self.docked, self.out) = (None, true);
        }
        Answer::Started
    }

    /// m/s of the command, 0 = hold
    fn wanted(&self) -> f32 {
        let left = self.target - self.length();
        let speed = (left.abs() * GAIN).max(SLOW).min(self.rate);
        match self.state {
            State::Out if left > 0.0 => speed,
            State::In if left < 0.0 => -speed,
            _ => 0.0,
        }
    }

    /// The next frame for the CAN bus
    pub fn frame(&mut self, now: u32) -> Option<Frame> {
        let setup = self.setup;
        if setup.id == 0 || self.state == State::Off || age(now, self.sent) < PERIOD_MS {
            return None;
        }
        if self.moves() && age(now, self.ticked) >= SILENT_MS {
            self.stop(Some(End::Silent));
        }
        if self.state == State::Free {
            self.sent = now;
            return Some(Command::Current(0.0).frame(setup.id));
        }
        let speed = self.wanted();
        let amps = if speed == 0.0 { setup.hold } else { setup.amps };
        if self.limits.is_none_or(|(t, a)| a != amps || age(now, t) >= LIMITS_MS) {
            self.limits = Some((now, amps));
            return Some(Frame::new(CURRENT_LIMITS, setup.id).i32(-amps, 1e3).i32(amps, 1e3));
        }
        self.sent = now;
        Some(if speed == 0.0 { Frame::new(HANDBRAKE, setup.id).i32(amps, 1e3) } else { Command::Erpm(speed * setup.steps * ERPM).frame(setup.id) })
    }

    /// Finds the end of a movement. Call it at about 10 Hz.
    pub fn tick(&mut self, setup: &Setup, motor: Option<&Motor>, now: u32) -> Option<End> {
        (self.setup, self.ticked) = (*setup, now);
        // a controller without power does not hold the line
        self.watched &= ready(motor, now) && self.length().abs() <= SLOW;
        if self.moves() {
            self.watch(motor, now);
        }
        if let Some(since) = self.waits {
            if self.pack.is_some() || age(now, since) >= PACK_MS {
                self.waits = None;
                let end = self.at_the_end();
                if end == End::Stalled {
                    // a gust or a turn pulls more than the clutch holds. The pack must come in when it is over
                    self.state = State::In;
                }
                self.end = (end != End::Stalled || !core::mem::replace(&mut self.again, true)).then_some(end);
            }
        }
        if self.length() > SLOW {
            (self.full, self.docked) = (false, None);
        }
        self.end.take()
    }

    fn watch(&mut self, motor: Option<&Motor>, now: u32) {
        let Some(m) = motor.filter(|_| ready(motor, now)) else {
            return self.stop(Some(End::Silent));
        };
        let wanted = self.wanted();
        if wanted == 0.0 {
            return self.stop(Some(End::There));
        }
        // a load that pulls the line the other way is also a stall
        let turns = self.speed(m.erpm) * wanted.signum() * 10.0 >= wanted.abs();
        if turns {
            self.slow = None;
        }
        let stalled = !turns && age(now, *self.slow.get_or_insert(now)) >= STALL_MS;
        // the pack is in, but the clutch slips and the motor still turns
        let seated = self.pack.is_some_and(|(_, _, t)| age(now, t) >= STALL_MS);
        if stalled || seated {
            let inwards = self.state == State::In;
            self.stop(if inwards { None } else { Some(End::Stalled) });
            self.waits = inwards.then_some(now);
        }
    }

    /// The line does not come in more
    fn at_the_end(&mut self) -> End {
        if self.pack.is_none() && self.length().abs() > NEAR {
            return End::Stalled;
        }
        self.zero = self.tacho.unwrap_or(0);
        (self.full, self.out) = (true, false);
        let Some((id, serial, _)) = self.pack else { return End::Full };
        self.docked = Some(serial);
        End::Pack(id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vesc_can::cmd;

    const SETUP: Setup = Setup { steps: 2000.0, amps: 40.0, hold: 60.0, speed: 1.0, length: 15.0, id: 10 };

    /// A reel, 1 ms steps. The line can not go in more than `stop`, and not out more than `snag`
    struct World {
        now: u32,
        w: Winch,
        m: Motor,
        setup: Setup,
        line: f32,
        speed: f32,
        stop: f32,
        snag: f32,
        base: f32,
        main_loop: bool,
        controller: bool,
        frames: Vec<Frame>,
        ends: Vec<(End, u32)>,
    }

    impl World {
        fn new(setup: Setup) -> Self {
            Self::with_line(setup, 0.0)
        }

        fn with_line(setup: Setup, line: f32) -> Self {
            let m = Motor { id: 10, ..Motor::default() };
            let mut w = Self {
                now: u32::MAX - 3000,
                w: Winch::default(),
                m,
                setup,
                line,
                speed: 0.0,
                stop: 0.0,
                snag: 99.0,
                base: 0.0,
                main_loop: true,
                controller: true,
                frames: vec![],
                ends: vec![],
            };
            w.run(500);
            w
        }

        fn run(&mut self, ms: u32) {
            for _ in 0..ms {
                self.now = self.now.wrapping_add(1);
                let now = self.now;
                if now % 10 == 0 {
                    if let Some(f) = self.w.frame(now) {
                        assert_eq!(f.id(), 10);
                        let value = f.reader().i32().unwrap() as f32;
                        match f.cmd().unwrap() {
                            cmd::SET_RPM => self.speed = value / self.setup.steps / 10.0,
                            HANDBRAKE => self.speed = 0.0,
                            CURRENT_LIMITS | cmd::SET_CURRENT => {}
                            other => panic!("command {other}"),
                        }
                        self.frames.push(f);
                    }
                }
                let line = (self.line + self.speed * 0.001).clamp(self.stop, self.snag);
                let speed = (line - self.line) * 1000.0;
                self.line = line;
                if now % 20 == 0 && self.controller {
                    (self.m.t_status, self.m.t_status5) = (Some(now), Some(now));
                    self.m.erpm = (speed * self.setup.steps * 10.0) as i32;
                    self.m.tacho = ((self.line - self.base) * self.setup.steps) as i32;
                    self.w.follow(self.m.tacho);
                }
                if now % 100 == 0 && self.main_loop {
                    if let Some(end) = self.w.tick(&self.setup, Some(&self.m), now) {
                        self.ends.push((end, now));
                    }
                }
            }
        }

        fn command(&mut self, action: u8, length: f32, rate: f32) -> Answer {
            let ready = ready(Some(&self.m), self.now);
            self.w.command(action, length, rate, ready)
        }

        fn ends(&mut self) -> Vec<End> {
            core::mem::take(&mut self.ends).into_iter().map(|e| e.0).collect()
        }

        fn last(&self) -> Option<u8> {
            self.frames.last().and_then(Frame::cmd)
        }
    }

    #[test]
    fn nothing_moves_without_a_command() {
        let mut w = World::new(SETUP);
        w.run(5000);
        assert_eq!(w.frames, []);
        // hold is not a movement
        assert_eq!(w.command(action::HOLD, 0.0, 0.0), Answer::Started);
        w.run(5000);
        assert!(w.frames.iter().all(|f| [HANDBRAKE, CURRENT_LIMITS].contains(&f.cmd().unwrap())));
        assert_eq!((w.line, w.ends()), (0.0, vec![]));
        let count = w.frames.len();
        assert_eq!(w.command(action::RELAXED, 0.0, 0.0), Answer::Started);
        w.run(1000);
        assert_eq!((w.frames.len(), w.w.state()), (count, State::Off));
    }

    #[test]
    fn a_free_line_has_no_current() {
        let mut w = World::with_line(SETUP, 9.0);
        assert_eq!(w.command(action::RETRACT, 0.0, 0.0), Answer::Started);
        w.run(1000);
        assert_eq!(w.command(action::ABANDON_LINE, 0.0, 0.0), Answer::Started);
        let (count, line) = (w.frames.len(), w.line);
        w.speed = 2.0;
        w.run(1000);
        assert!((w.line - line - 2.0).abs() < 0.01);
        assert_eq!((w.w.state(), w.ends(), w.frames.len()), (State::Free, vec![], count + 20));
        assert!(w.frames[count..].iter().all(|f| f.cmd() == Some(cmd::SET_CURRENT) && f.payload() == [0; 4]));
    }

    #[test]
    fn out_and_in_again() {
        for steps in [2000.0, -731.5] {
            let mut w = World::new(Setup { steps, ..SETUP });
            assert_eq!(w.command(action::LENGTH, 12.0, 0.0), Answer::Started);
            w.run(8000);
            assert_eq!((w.w.state(), w.ends()), (State::Out, vec![]));
            assert!((w.w.speed(w.m.erpm) - 1.0).abs() < 0.01);
            w.run(6000);
            assert_eq!((w.w.state(), w.ends(), w.last()), (State::Hold, vec![End::There], Some(HANDBRAKE)));
            assert!((w.line - 12.0).abs() < 0.05 && (w.w.length() - w.line).abs() < 0.01, "{}", w.line);
            // 2 m in at half of the speed
            assert_eq!(w.command(action::LENGTH, -2.0, -0.5), Answer::Started);
            w.run(2000);
            assert!((w.line - 11.0).abs() < 0.1);
            w.run(4000);
            assert!((w.line - 10.0).abs() < 0.05, "{}", w.line);
            assert_eq!(w.ends(), [End::There]);
            // the slip of the clutch gave 1.2 m more line. The full reel is the new zero
            w.stop = -1.2;
            assert_eq!(w.command(action::RETRACT, 0.0, 0.0), Answer::Started);
            w.run(12_500);
            assert_eq!((w.ends(), w.w.state()), (vec![], State::Hold));
            w.run(PACK_MS);
            assert_eq!((w.ends(), w.w.full()), (vec![End::Full], true));
            assert!(w.w.length().abs() < 0.01);
            assert_eq!(w.command(action::RATE, 0.0, 0.7), Answer::Started);
            w.run(3000);
            assert!((w.w.length() - 2.1).abs() < 0.1 && !w.w.full());
        }
    }

    #[test]
    fn the_pack_ends_the_pull_into_the_bay() {
        for slips in [false, true] {
            let mut w = World::with_line(SETUP, 8.0);
            w.stop = if slips { -99.0 } else { -2.5 };
            assert_eq!(w.command(action::RATE, 0.0, -1.0), Answer::Started);
            w.run(10_600);
            w.w.on_pack(107, 33, w.now);
            w.run(1300);
            assert_eq!((w.ends(), w.w.state()), (vec![End::Pack(107)], State::Hold));
            assert!(w.w.full() && w.w.length().abs() < SLOW);
            // the proof ends with the first command for more line, before the line moves
            assert_eq!(w.command(action::LENGTH, 16.0, 0.0), Answer::TooLong);
            for action in [action::HOLD, action::RELAXED, action::RETRACT] {
                assert_eq!((w.command(action, 0.0, 0.0), w.w.docked()), (Answer::Started, Some(33)));
            }
            let more = if slips { (action::LENGTH, 3.0) } else { (action::ABANDON_LINE, 0.0) };
            assert_eq!((w.command(more.0, more.1, 0.0), w.w.docked()), (Answer::Started, None));
        }
        // a pack that a person puts in changes nothing
        let mut w = World::new(SETUP);
        w.w.on_pack(107, 33, w.now);
        w.run(2000);
        assert_eq!((w.ends(), w.w.state()), (vec![], State::Off));
    }

    #[test]
    fn a_pack_hangs_on_line_that_slipped() {
        // 8 m slipped at the catch, and 1.6 m of the line of the pack go on the reel
        let mut w = World::with_line(SETUP, 11.0);
        w.stop = -9.6;
        assert_eq!(w.command(action::RETRACT, 0.0, 0.0), Answer::Started);
        w.run(11_500);
        // the length says that the line is in, but the pack is 8 m below
        assert!(w.w.length() < 0.2);
        assert_eq!((w.w.state(), w.w.docked()), (State::In, None));
        w.run(9000);
        w.w.on_pack(107, 33, w.now);
        w.run(1500);
        assert_eq!((w.ends(), w.w.docked()), (vec![End::Pack(107)], Some(33)));

        // without a pack the stall is no proof, and the next line out is not longer than the largest length
        let mut w = World::with_line(SETUP, 11.0);
        w.stop = -8.0;
        w.command(action::RETRACT, 0.0, 0.0);
        w.run(20_000 + STALL_MS + PACK_MS);
        assert_eq!((w.ends(), w.w.docked()), (vec![End::Stalled], None));
        assert_eq!(w.command(action::LENGTH, 15.5, 0.0), Answer::TooLong);
        assert_eq!(w.command(action::RATE, 0.0, 1.0), Answer::Started);
        w.run(20_000);
        assert!((w.line - 7.0).abs() < 0.05, "{}", w.line);
        // a stall near zero is a full reel, but no proof
        w.stop = 0.5;
        w.command(action::RETRACT, 0.0, 0.0);
        w.run(8000 + STALL_MS + PACK_MS);
        assert_eq!((w.ends(), w.w.full(), w.w.docked()), (vec![End::There, End::Full], true, None));
    }

    #[test]
    fn a_stall_ends_the_movement() {
        let mut w = World::with_line(SETUP, 10.0);
        w.stop = 6.0;
        w.command(action::RETRACT, 0.0, 0.0);
        w.run(4000 + STALL_MS + 200);
        assert_eq!((w.w.state(), w.last()), (State::Hold, Some(HANDBRAKE)));
        w.run(PACK_MS);
        assert_eq!(w.ends(), [End::Stalled]);
        assert!((w.w.length() - 6.0).abs() < 0.01);
        w.snag = 7.0;
        w.command(action::LENGTH, 5.0, 0.0);
        w.run(1000 + STALL_MS + 200);
        assert_eq!((w.ends(), w.w.state()), (vec![End::Stalled], State::Hold));
        // the load is too heavy and pulls the line out
        w.command(action::RETRACT, 0.0, 0.0);
        w.controller = false;
        for _ in 0..12 {
            w.run(100);
            (w.m.t_status, w.m.t_status5, w.m.erpm) = (Some(w.now), Some(w.now), 9000);
        }
        assert_eq!(w.w.state(), State::Hold);
    }

    #[test]
    fn a_pack_that_stops_the_winch_comes_in_later() {
        let mut w = World::with_line(SETUP, 11.0);
        w.stop = -4.0;
        w.command(action::RATE, 0.0, -0.5);
        // two stalls, one message
        w.run(30_000 + 3 * (STALL_MS + PACK_MS));
        assert_eq!(w.ends(), [End::Stalled]);
        // the gust is over
        w.stop = -9.6;
        w.run(11_200 + PACK_MS);
        assert!((w.w.length() + 9.6).abs() < 0.05, "{}", w.w.length());
        w.w.on_pack(107, 33, w.now);
        w.run(STALL_MS + PACK_MS);
        assert_eq!((w.ends(), w.w.state()), (vec![End::Pack(107)], State::Hold));
        // a command ends it
        w.stop = -5.0;
        w.command(action::RATE, 0.0, -0.5);
        w.run(20_000);
        assert_eq!(w.command(action::HOLD, 0.0, 0.0), Answer::Started);
        w.run(3 * (STALL_MS + PACK_MS));
        assert_eq!(w.w.state(), State::Hold);
    }

    #[test]
    fn silence_ends_the_movement() {
        let mut w = World::new(SETUP);
        w.command(action::LENGTH, 12.0, 0.0);
        w.run(2000);
        w.main_loop = false;
        w.run(SILENT_MS + 100);
        assert_eq!((w.w.state(), w.speed), (State::Hold, 0.0));
        w.main_loop = true;
        w.run(3000);
        assert_eq!((w.ends(), w.w.state()), (vec![End::Silent], State::Hold));

        w.command(action::RETRACT, 0.0, 0.0);
        w.run(500);
        w.controller = false;
        w.run(SILENT_MS + 200);
        assert_eq!((w.ends(), w.w.state()), (vec![End::Silent], State::Hold));
        assert_eq!(w.command(action::RETRACT, 0.0, 0.0), Answer::Silent);
        // it started again and counts from zero. The length stays
        let before = w.w.length();
        (w.controller, w.base) = (true, w.line);
        w.run(1000);
        assert_eq!((w.w.length(), w.w.state()), (before, State::Hold));
    }

    #[test]
    fn wrong_commands_do_nothing() {
        let mut w = World::new(SETUP);
        let nan = f32::NAN;
        for (action, length, rate) in [
            (1, nan, 0.0),
            (1, 5.0, nan),
            (1, f32::INFINITY, 1.0),
            (1, 0.0, 1.0),
            (2, 0.0, nan),
            (2, 5.0, 0.0),
            (3, 1.0, 1.0),
            (4, 1.0, 1.0),
            (7, 0.0, 0.0),
            (255, 0.0, 0.0),
        ] {
            assert_eq!(w.command(action, length, rate), Answer::Wrong, "{action} {length} {rate}");
        }
        assert_eq!(w.command(action::LENGTH, 15.5, 0.0), Answer::TooLong);
        w.run(1000);
        assert_eq!((w.w.state(), w.frames.len()), (State::Off, 0));
        for (setup, answer) in [
            (Setup { id: 0, ..SETUP }, Answer::None),
            (Setup { steps: 0.0, ..SETUP }, Answer::NotSet),
            (Setup { steps: nan, ..SETUP }, Answer::NotSet),
            (Setup { amps: 0.0, ..SETUP }, Answer::NotSet),
            (Setup { hold: 0.0, ..SETUP }, Answer::NotSet),
            (Setup { speed: -1.0, ..SETUP }, Answer::NotSet),
        ] {
            w.setup = setup;
            w.run(200);
            assert_eq!(w.command(action::RETRACT, 0.0, 0.0), answer);
        }
    }

    #[test]
    fn the_current_limit_comes_before_the_movement() {
        let mut w = World::new(SETUP);
        w.command(action::RATE, 0.0, 5.0);
        w.run(2500);
        let limits = |a: i32| Frame::new(CURRENT_LIMITS, 10).bytes(&(-a).to_be_bytes()).bytes(&a.to_be_bytes());
        assert_eq!(w.frames[0], limits(40_000));
        // 1 m/s, not 5
        assert_eq!((w.frames[1].cmd(), w.frames[1].payload()), (Some(cmd::SET_RPM), &20_000i32.to_be_bytes()[..]));
        assert_eq!(w.frames.iter().filter(|f| **f == limits(40_000)).count(), 3);
        w.frames.clear();
        w.command(action::HOLD, 0.0, 0.0);
        w.run(100);
        assert_eq!((w.frames[0], w.frames[1].payload()), (limits(60_000), &60_000i32.to_be_bytes()[..]));
    }
}

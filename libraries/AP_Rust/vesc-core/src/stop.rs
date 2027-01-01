//! Finds the stop of one of two motors from the current in their status frames.
//!
//! Both motors get the same command in the same air, from the same bus. So the
//! live motor shows the current that the other one must have. The stopped motor:
//!
//! | Fault | Current | Duty cycle | Speed |
//! |---|---|---|---|
//! | the controller is off, or a wire is open | zero | any | from the air, or not known |
//! | the propeller is lost | idle | as the live motor | as the live motor or more |
//! | the motor is blocked | up to the limit | near zero | any |
//!
//! With little throttle the air turns the propellers. Then the live motor also
//! has nearly no current, no thrust is missing, and the stop shows when the
//! throttle opens.
//!
//! A motor without current that is as fast as the other one is not always the bad
//! one: damage can give the other one too much current. So this needs more
//! current in the live motor, see [`AMPS_FAST`].
//!
//! One motor alone is no measure: 3 % error in its speed for each volt is an
//! error of 10 A at half throttle.

use crate::age;
use crate::silent::{Found, Silent};
use vesc_can::motor::Motor;

/// A, a stopped motor has less. The idle current of a 300 g motor without propeller is 1.2 A
pub const STOPPED: f32 = 2.0;
/// A, the live motor must have this. A propeller 12x12E then gives 2 to 3 N in flight, so a stop below it is no danger
pub const AMPS: f32 = 5.0;
/// A, the same when the other motor is as fast. Each good motor then has more than [`STOPPED`]
pub const AMPS_FAST: f32 = 15.0;
/// Speeds or commands are equal from this part
pub const NEAR: f32 = 0.9;
/// Part of the duty cycle of the live motor. A blocked motor has less: the current is at its limit
pub const BLOCKED: f32 = 0.2;
/// Fall of the command between two frames, 25 % in 1 s. In a faster fall a good motor can have no current
pub const FALL: f32 = 0.005;
/// Electrical rpm. Above it a motor turns. A VESC that starts a motor, or cannot start it, reports up to 1500
pub const TURNS: u32 = 2000;
/// Two status frames at 50 Hz can be lost
pub const FRESH_MS: u32 = 70;
/// A controller that was silent for this time can have a new start
pub const SILENT_MS: u32 = 200;
/// Status frames in series that show the stop, 80 ms
pub const FRAMES: u8 = 4;
/// Before this the live motor must turn for this time, 120 ms. A motor that gets its speed back takes much current
pub const TURN_FRAMES: u8 = 6;
/// The same for a motor that did not run since the vehicle was armed, and for a blocked motor that stood still before.
/// It can be in its start for some time, and then it looks like a blocked one. 1 s
pub const START_FRAMES: u8 = 50;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stop {
    /// Commands at the last status of each motor
    last: [f32; 2],
    /// The motor turned with current since the vehicle was armed
    ran: [bool; 2],
    /// Time of the status of the other motor at the last step of `count`
    seen: [Option<u32>; 2],
    /// Goes up to [`TURN_FRAMES`] with each status of a motor that turns. Each other status halves it, and a silent controller
    /// makes it zero. A motor with the sign
    /// of a stop keeps its value
    turns: [u8; 2],
    count: [u8; 2],
    stopped: Option<u8>,
    silent: Silent,
    /// The controller of this motor is silent, and the motor works. It comes one time
    works: Option<u8>,
}

impl Stop {
    /// Motor 0 or 1. It stays until [`Stop::reset`].
    #[must_use]
    pub const fn stopped(&self) -> Option<u8> {
        self.stopped
    }

    /// The controller of this motor is silent, and the motor works with the PWM. It comes one time
    pub fn take_works(&mut self) -> Option<u8> {
        self.works.take()
    }

    /// A pack that carried the bus is silent
    pub fn distrust(&mut self) {
        self.silent.distrust();
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Motor `n` sent its status 1. `commands` are the throttles that go to the motors now, 0 when not armed. `packs` is the
    /// current of all packs without the winch, `None` when it is not known.
    pub fn on_status(&mut self, n: u8, motors: [&Motor; 2], commands: [f32; 2], packs: Option<f32>, now: u32) {
        let ([first, second], [a, b]) = (motors, commands);
        let (me, other, mine, its) = if n == 0 { (first, second, a, b) } else { (second, first, b, a) };
        let (k, o) = (usize::from(n), usize::from(n ^ 1));
        let newer = |m: &Motor, ms| m.t_status.is_some_and(|t| age(now, t) < ms);
        if newer(other, FRESH_MS) {
            self.silent.both(k, [me, other], mine, packs, now);
        } else {
            match self.silent.one(o, [other, me], [its, mine], packs, now) {
                Some(Found::Stopped) if self.stopped.is_none() => self.stopped = Some(n ^ 1),
                Some(Found::Works) => self.works = Some(n ^ 1),
                _ => {}
            }
        }
        if let Some(turns) = self.turns.get_mut(o).filter(|_| !newer(other, SILENT_MS)) {
            *turns = 0;
        }
        let other_turns = self.turns.get(o).is_some_and(|t| *t >= TURN_FRAMES);
        let (Some(last), Some(ran), Some(seen), Some(turns), Some(count)) =
            (self.last.get_mut(k), self.ran.get_mut(k), self.seen.get_mut(k), self.turns.get_mut(k), self.count.get_mut(k))
        else {
            return;
        };
        let falls = mine < core::mem::replace(last, mine) - FALL;
        let speed = |m: &Motor| m.erpm.unsigned_abs();
        let fast = speed(me) as f32 >= speed(other) as f32 * NEAR;
        let live = newer(other, FRESH_MS) && other_turns && other.current >= if fast { AMPS_FAST } else { AMPS };
        let measure = mine > 0.0 && mine >= its * NEAR && !falls && live;
        let off = me.current.abs() < STOPPED;
        let blocked = me.duty.abs() < other.duty.abs() * BLOCKED;
        if self.stopped.is_some() || !measure || !(off || blocked) {
            *count = 0;
            let me_turns = speed(me) >= TURNS;
            *turns = if me_turns { turns.saturating_add(1).min(TURN_FRAMES) } else { *turns / 2 };
            *ran |= measure && me_turns;
            return;
        }
        // a lost frame: one status of the live motor counts one time
        if core::mem::replace(seen, other.t_status) != other.t_status {
            *count = count.saturating_add(1);
        }
        if *count >= if *ran && (off || *turns >= TURN_FRAMES / 2) { FRAMES } else { START_FRAMES } {
            self.stopped = Some(n);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Motor: 250 rpm for each volt, 76 mOhm between two phases, 1 A idle, 14 poles. The current of a VESC
    /// is the amplitude in one phase, and its duty cycle the voltage between two phases.
    const RPM_V: f32 = 250.0;
    const FOC: f32 = 0.866;
    const OHM: f32 = 0.076 * FOC;
    /// Nm for each A of a VESC
    const NM_A: f32 = FOC * 9.549 / RPM_V;
    const IDLE: f32 = 1.0 / FOC;
    /// kg m², motor and propeller, and the motor alone. Estimates
    const INERTIA: f32 = 2.2e-4;
    const ROTOR: f32 = 0.7e-4;
    /// A, limits of the motor
    const LIMIT: f32 = 40.0;
    const BRAKE: f32 = 10.0;

    /// Nm of a propeller 12x12E at the revolutions per second and the airspeed. Linear fits of the table of APC,
    /// their largest error is 0.005 from 3000 to 10000 rpm
    fn propeller(n: f32, wind: f32) -> f32 {
        let advance = wind / 0.305;
        let rises = 0.059 * n * n + 0.042 * n * advance;
        let falls = 0.190 * n * n - 0.151 * n * advance;
        1.225 * 0.305f32.powi(5) / core::f32::consts::TAU * rises.min(0.080 * n * n).min(falls)
    }

    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Fault {
        None,
        /// The controller is off. It reports the voltage of the turning motor as duty cycle
        Off,
        /// The same, but it reports zero
        Dark,
        /// A wire is open: the controller works, no current flows, and the speed is not known
        Open,
        NoPropeller,
        Blocked,
    }
    const FAULTS: [Fault; 5] = [Fault::Off, Fault::Dark, Fault::Open, Fault::NoPropeller, Fault::Blocked];

    #[derive(Clone, Copy, Debug)]
    struct Drive {
        command: f32,
        /// What the controller works with. It gets a new command each 10 ms
        duty_set: f32,
        /// Its own input when it has no commands from the bus: this much later and more
        backup: Option<(usize, f32)>,
        rpm: f32,
        current: f32,
        duty: f32,
        fault: Fault,
        /// Difference from the data of the maker
        rpm_v: f32,
        load: f32,
        /// Nm, damage of the motor
        friction: f32,
        /// ms until a motor that stands still starts, and A in this time
        start: u32,
        start_amps: f32,
        /// A from the bus
        input: f32,
        silent: bool,
        /// ms since its CAN wires were cut. It holds its command for 121 ms, then it obeys the PWM: 4 % each 20 ms
        cut: Option<u32>,
        no_speed: bool,
    }

    impl Drive {
        /// A from the bus
        fn bus(&self) -> f32 {
            FOC * self.current * self.duty
        }

        fn step(&mut self, volts: f32, wind: f32) {
            let e = self.rpm / RPM_V / self.rpm_v;
            let on = self.duty_set > 0.0;
            if on && self.rpm < 500.0 && self.start > 0 {
                self.start -= 1;
                self.current = self.start_amps.min(self.duty_set * volts / OHM);
                self.duty = self.current * OHM / volts;
                return;
            }
            (self.current, self.duty) = match self.fault {
                Fault::Off => (0.0, e / volts),
                Fault::Dark => (0.0, 0.0),
                Fault::Open => (0.0, self.duty_set),
                _ if !on => (0.0, e / volts),
                _ => {
                    let i = ((self.duty_set * volts - e) / OHM).clamp(-BRAKE, LIMIT).min(self.input / FOC / self.duty.max(0.05));
                    (i, (e + i * OHM) / volts)
                }
            };
            let (load, inertia) = match self.fault {
                Fault::NoPropeller => (0.0, ROTOR),
                _ => (propeller(self.rpm / 60.0, wind) * self.load, INERTIA),
            };
            let idle = IDLE * (self.rpm / 100.0).min(1.0);
            let torque = (self.current - idle) * NM_A - load - self.friction * (self.rpm / 100.0).min(1.0);
            self.rpm = (self.rpm + torque / inertia * 9.549 * 0.001).max(0.0);
            if self.fault == Fault::Blocked {
                self.rpm = 0.0;
            }
        }
    }

    /// Two motors with status frames at 50 Hz
    struct World {
        now: u32,
        stop: Stop,
        m: [Drive; 2],
        volts: f32,
        wind: f32,
        /// Commands of the last 200 ms
        past: [[f32; 2]; 200],
        /// Largest error of the current in A, and part of the frames that is lost
        noise: f32,
        loss: f32,
        random: u32,
        /// A, all other loads, and the relative and absolute error of the sum of the packs
        others: f32,
        gain: f32,
        zero: f32,
        /// Part of the current that the packs on CAN give
        seen: f32,
        /// A, what the packs sent 100 times each second
        packs: f32,
        sent: [Motor; 2],
        found: Option<u32>,
    }

    impl World {
        /// Two motors that stand still on the ground
        fn ground() -> Self {
            let drive = Drive {
                command: 0.0,
                duty_set: 0.0,
                backup: None,
                rpm: 0.0,
                current: 0.0,
                duty: 0.0,
                fault: Fault::None,
                rpm_v: 1.0,
                load: 1.0,
                friction: 0.0,
                start: 200,
                start_amps: LIMIT,
                input: 24.0,
                silent: false,
                cut: None,
                no_speed: false,
            };
            Self {
                now: u32::MAX - 2500,
                stop: Stop::default(),
                m: [drive; 2],
                volts: 44.0,
                wind: 0.0,
                past: [[0.0; 2]; 200],
                noise: 0.0,
                loss: 0.0,
                random: 1,
                others: 1.0,
                gain: 1.0,
                zero: 0.0,
                seen: 1.0,
                packs: 0.0,
                sent: [Motor::default(); 2],
                found: None,
            }
        }

        /// In flight after a climb
        fn new(wind: f32, throttle: f32) -> Self {
            let mut w = Self::ground();
            w.wind = wind;
            w.command([0.9; 2]);
            w.run(1500);
            w.command([throttle; 2]);
            w.run(1500);
            w
        }

        fn command(&mut self, c: [f32; 2]) {
            self.m.iter_mut().zip(c).for_each(|(m, c)| m.command = c);
        }

        /// 0 to 1
        fn random(&mut self) -> f32 {
            self.random = self.random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (self.random >> 8) as f32 / 16_777_216.0
        }

        fn run(&mut self, ms: u32) {
            for _ in 0..ms {
                self.now = self.now.wrapping_add(1);
                let commands = [self.m[0].command, self.m[1].command];
                self.past.rotate_right(1);
                self.past[0] = commands;
                if self.now % 10 == 5 {
                    let bus: f32 = self.m.iter().map(Drive::bus).sum();
                    self.packs = (bus + self.others) * self.gain * self.seen + self.zero + 0.1 * self.noise * (self.now as f32).sin();
                }
                for n in 0..2 {
                    if let Some(t) = &mut self.m[n].cut {
                        *t += 1;
                        if *t > 121 && self.now % 20 == 0 {
                            let d = self.m[n].duty_set;
                            self.m[n].duty_set = d + (self.past[30][n] - d).clamp(-0.04, 0.04);
                        }
                    } else if let Some((late, more)) = self.m[n].backup {
                        self.m[n].duty_set = self.past[late][n] + more;
                    } else if self.now % 10 == n as u32 {
                        self.m[n].duty_set = self.m[n].command;
                    }
                    self.m[n].step(self.volts, self.wind);
                    if self.now % 20 == n as u32 * 7 && !self.m[n].silent && self.m[n].cut.is_none() && self.random() >= self.loss {
                        let m = self.m[n];
                        let on = m.current != 0.0;
                        let noise = if on { (self.random() * 2.0 - 1.0) * self.noise } else { 0.0 };
                        let current = ((m.current + noise) * 10.0).round() / 10.0;
                        let erpm = if m.no_speed || m.fault == Fault::Open { 0 } else { (m.rpm * 7.0) as i32 };
                        self.sent[n] = Motor { erpm, duty: m.duty, current, t_status: Some(self.now), ..Motor::default() };
                        (self.sent[n].current_in, self.sent[n].t_status4) = ((m.bus() * 10.0).round() / 10.0, Some(self.now));
                        self.stop.on_status(n as u8, [&self.sent[0], &self.sent[1]], commands, Some(self.packs), self.now);
                    }
                }
                if self.found.is_none() && self.stop.stopped().is_some() {
                    self.found = Some(self.now);
                    return;
                }
            }
        }

        /// ms until the stop is found
        fn time(&mut self, ms: u32) -> Option<u32> {
            let t = self.now;
            self.run(ms);
            self.found.map(|f| f.wrapping_sub(t))
        }

        fn good(&mut self, ms: u32, what: &str) {
            self.run(ms);
            let [a, b] = &self.sent;
            assert_eq!(
                self.found, None,
                "{what}: wind {}, commands {:?}, motor 1: {} erpm, {:.1} A, {:.2}, motor 2: {} erpm, {:.1} A, {:.2}",
                self.wind, self.past[0], a.erpm, a.current, a.duty, b.erpm, b.current, b.duty
            );
        }
    }

    const APPROACH: f32 = 18.3;
    const THROTTLES: [f32; 11] = [0.0, 0.01, 0.03, 0.05, 0.1, 0.15, 0.2, 0.3, 0.5, 0.7, 1.0];

    /// Time after the fault. When it was not found in 1 s the throttle opens: time after this
    fn times(w: &mut World, n: usize, fault: Fault) -> (Option<u32>, Option<u32>) {
        w.good(0, "before the fault");
        w.m[n].fault = fault;
        let early = w.time(1000);
        w.command([1.0; 2]);
        let late = if early.is_none() { w.time(3000) } else { None };
        assert!(w.found.is_none() || w.stop.stopped() == Some(n as u8), "{fault:?}: the good motor");
        (early, late)
    }

    /// See the table with: cargo test table -- --nocapture
    #[test]
    fn a_stop_is_found_with_each_throttle_table() {
        for volts in [44.0, 37.0] {
            for kind in FAULTS {
                for throttle in THROTTLES {
                    let (mut early, mut late) = (vec![], vec![]);
                    for k in 0..360u32 {
                        let mut w = World::new(APPROACH, throttle);
                        (w.volts, w.noise, w.loss, w.random) = (volts, (k % 3) as f32 * 0.5, (k / 3 % 3) as f32 * 0.05, k);
                        w.good(1000 + k % 40, "before the fault");
                        let (a, b) = times(&mut w, k as usize % 2, kind);
                        let limit = match kind {
                            // noise hides the loss of a propeller in some frames
                            Fault::NoPropeller if w.noise > 0.5 => 1000,
                            // it stood still before the throttle opened, so it can be in its start for 1 s. Lost frames start
                            // the second again
                            Fault::Blocked if b.is_some() => 2500,
                            _ => 300,
                        };
                        assert!(a.is_some() || b.is_some_and(|t| t <= limit), "{volts} V, {kind:?}, {throttle}: {a:?} {b:?}");
                        assert!(throttle < 1.0 || a.is_some_and(|t| t <= limit), "{volts} V, {kind:?}: {a:?}");
                        early.extend(a);
                        late.extend(b);
                    }
                    let text = |mut v: Vec<u32>| {
                        v.sort_unstable();
                        let at = |k: usize| v.get(k.min(v.len().saturating_sub(1))).copied().unwrap_or(0);
                        format!("{:3} found, {:3} {:3} {:3}", v.len(), at(0), at(v.len() / 2), at(v.len()))
                    };
                    println!("{volts} V {kind:?} {throttle}: after the stop {} ms, after the throttle opens {} ms", text(early), text(late));
                }
            }
        }
    }

    /// Both motors are good, with noise, loss of frames and motors that are not equal
    fn good_worlds(wind: f32, throttle: f32, unequal: f32, test: impl Fn(&mut World)) {
        for k in 0..360u32 {
            let mut w = World::new(wind, throttle);
            (w.noise, w.loss, w.random) = ((k % 3) as f32 * 0.5, (k / 3 % 3) as f32 * 0.05, k);
            let (a, b) = [(1.0, 1.0), (1.0 + unequal, 1.0 - unequal), (1.0 - unequal, 1.0 + unequal)][(k / 9 % 3) as usize];
            (w.m[0].rpm_v, w.m[1].rpm_v, w.m[0].load, w.m[1].load) = (a, b, a, b);
            w.good(200 + k, "steady");
            test(&mut w);
        }
    }

    #[test]
    fn steps_of_the_throttle_are_not_a_stop() {
        for wind in [0.0, 12.0, APPROACH, 25.0, 40.0] {
            good_worlds(wind, 0.5, 0.05, |w| {
                for (from, to) in [(0.0, 1.0), (1.0, 0.0), (0.0, 0.3), (1.0, 0.3), (0.05, 1.0), (1.0, 0.05), (0.45, 0.55), (0.6, 0.4)] {
                    w.command([from; 2]);
                    w.good(500, "step");
                    w.command([to; 2]);
                    w.good(500, "step");
                }
            });
        }
    }

    #[test]
    fn a_throttle_that_moves_is_not_a_stop() {
        // ms of one run of the main loop, and the difference of the motors. Large steps and very different motors together
        // can look like a stop in fast air
        for (run, unequal) in [(5, 0.05), (10, 0.05), (20, 0.03)] {
            for wind in [0.0, 12.0, APPROACH, 25.0, 40.0] {
                good_worlds(wind, 0.5, unequal, |w| {
                    for slew in [0.25f32, 0.5, 1.0, 2.5, 5.0] {
                        for k in 0..4000 / run {
                            w.command([1.0 - ((k * run) as f32 * slew / 1000.0 % 2.0 - 1.0).abs(); 2]);
                            w.good(run, "throttle that moves");
                        }
                    }
                });
            }
        }
    }

    #[test]
    fn a_long_flight_in_gusts_has_no_stop() {
        for wind in [APPROACH, 25.0, 35.0] {
            good_worlds(wind, 0.5, 0.05, |w| {
                for _ in 0..200 {
                    w.wind = wind + (w.random() * 2.0 - 1.0) * 4.0;
                    let throttle = 0.35 + w.random() * 0.3;
                    for _ in 0..5 {
                        let more = w.random() * 0.02;
                        w.command([throttle + more; 2]);
                        w.good(20, "gusts");
                    }
                }
            });
        }
    }

    #[test]
    fn different_commands_are_not_a_stop() {
        for wind in [0.0, APPROACH, 25.0, 40.0] {
            good_worlds(wind, 0.5, 0.05, |w| {
                for c in [[0.0, 0.8], [0.8, 0.8], [0.3, 1.0], [1.0, 0.8], [0.55, 0.5], [0.5, 0.55], [0.7, 0.64], [0.64, 0.7], [1.0, 0.0], [1.0, 1.0]] {
                    w.command(c);
                    w.good(700, "different commands");
                }
            });
        }
    }

    #[test]
    fn a_start_is_not_a_stop() {
        for amps in [LIMIT, 0.0] {
            for late in [0, 100, 300, 600] {
                for throttle in [0.1, 0.3, 0.5, 1.0] {
                    let mut w = World::ground();
                    (w.m[0].start_amps, w.m[1].start_amps, w.m[1].start) = (amps, amps, 200 + late);
                    w.good(1000, "before the start");
                    w.command([throttle; 2]);
                    w.good(3000, "the first start");
                    // a takeoff that ends, and the next one. A VESC starts a motor with much current
                    (w.m[0].start_amps, w.m[1].start_amps) = (LIMIT, LIMIT);
                    w.command([0.0; 2]);
                    w.good(6000, "both stand");
                    (w.m[0].start, w.m[1].start) = (200 + late, 200);
                    w.command([throttle; 2]);
                    w.good(3000, "the second start");
                }
            }
        }
    }

    /// The command of some % brakes a propeller, and then its friction can hold it. A controller needs some
    /// time to start it, with much current
    #[test]
    fn a_propeller_that_stands_still_in_flight_is_not_a_stop() {
        for throttle in [0.1, 0.2, 0.3, 0.4, 0.45, 0.5, 0.6, 0.8, 1.0] {
            for start in [0, 100, 250, 500] {
                for wind in [APPROACH, 25.0] {
                    good_worlds(wind, 0.0, 0.05, |w| {
                        for stand in [[true, false], [true, true]] {
                            for n in 0..2 {
                                if stand[n] {
                                    (w.m[n].rpm, w.m[n].start) = (0.0, start + n as u32 * 200);
                                }
                            }
                            w.good(100, "a propeller stands");
                            w.command([throttle; 2]);
                            w.good(1500, "start in flight");
                            w.command([0.0; 2]);
                            w.good(1500, "no throttle");
                        }
                    });
                }
            }
        }
    }

    #[test]
    fn a_controller_that_starts_again_is_not_a_stop() {
        for throttle in [0.0, 0.2, 0.3, 0.35, 0.4, 0.45, 0.5] {
            for off in [0, 300] {
                for stands in [false, true] {
                    for start in [0, 200] {
                        good_worlds(APPROACH, throttle, 0.05, |w| {
                            (w.m[0].silent, w.m[0].fault) = (true, Fault::Off);
                            w.good(1500, "the controller is silent");
                            if stands {
                                (w.m[0].rpm, w.m[0].start) = (0.0, start);
                            }
                            w.m[0].silent = false;
                            // with more throttle a controller that sends and does not work is a stop
                            if throttle < 0.35 {
                                w.good(off, "it sends again");
                            }
                            w.m[0].fault = Fault::None;
                            w.good(1500, "it works again");
                        });
                    }
                }
            }
        }
    }

    #[test]
    fn a_motor_that_never_starts_is_a_stop() {
        for kind in [Fault::Off, Fault::Dark, Fault::Open] {
            let mut w = World::ground();
            w.m[1].fault = kind;
            w.command([1.0; 2]);
            let t = w.time(3000).unwrap();
            assert!((1000..=1400).contains(&t), "{t}");
        }
    }

    #[test]
    fn a_change_of_the_power_is_not_a_stop() {
        for throttle in [0.3, 0.5, 0.7, 1.0] {
            good_worlds(APPROACH, throttle, 0.05, |w| {
                for volts in [48.0, 37.0, 48.0, 41.0, 37.0, 44.0] {
                    w.volts = volts;
                    w.good(150, "the voltage of the bus");
                }
                // the limits of the packs: lower, zero, and one controller gets them first
                for input in [[10.0, 10.0], [24.0, 24.0], [2.0, 2.0], [0.0, 0.0], [24.0, 24.0], [12.0, 24.0], [24.0, 24.0], [0.0, 0.0]] {
                    w.m[0].input = input[0];
                    w.good(20, "the limit of one");
                    w.m[1].input = input[1];
                    w.good(300, "the limits of the packs");
                }
                (w.m[0].input, w.m[1].input) = (24.0, 24.0);
                w.good(300, "power again");
                // the battery is cut, and it comes back
                w.volts = 5.0;
                w.good(300, "no battery");
                w.volts = 44.0;
                w.good(300, "the battery is back");
            });
        }
    }

    #[test]
    fn a_controller_with_its_pwm_backup_is_not_a_stop() {
        for more in [-0.03, 0.0, 0.03] {
            good_worlds(APPROACH, 0.5, 0.05, |w| {
                w.m[0].backup = Some((30, more));
                for throttle in [0.5, 1.0, 0.5, 0.7, 0.3, 1.0, 0.2, 0.6] {
                    w.command([throttle; 2]);
                    w.good(400, "backup");
                }
                // the loss of the commands: the last one stays for 100 ms, in the worst moment
                for throttle in [1.0, 0.5] {
                    w.m[1].backup = Some((130, more));
                    w.command([throttle; 2]);
                    w.good(500, "loss of the commands");
                }
            });
        }
    }

    #[test]
    fn a_silent_controller_is_not_a_stop() {
        for silent in [[true, false], [false, true], [true, true]] {
            good_worlds(APPROACH, 0.5, 0.05, |w| {
                (w.m[0].silent, w.m[1].silent) = (silent[0], silent[1]);
                w.good(500, "silent");
                w.command([1.0; 2]);
                w.good(1000, "silent, and the throttle opens");
                (w.m[0].silent, w.m[1].silent) = (false, false);
                w.good(1000, "it is back");
            });
        }
    }

    /// The errors of the packs and the other loads of world `k`
    fn sums(w: &mut World, k: u32) {
        (w.others, w.gain, w.zero) = ([0.7, 1.6, 2.2][k as usize % 3], [1.0, 0.97, 1.03][k as usize / 3 % 3], [0.0, -0.3, 0.3][k as usize / 9 % 3]);
    }

    #[test]
    fn a_cut_can_wire_is_not_a_stop() {
        for throttle in [0.2, 0.4, 0.6, 0.8, 1.0] {
            for wind in [0.0, APPROACH, 25.0, 40.0] {
                let count = core::cell::Cell::new(0);
                good_worlds(wind, throttle, 0.05, |w| {
                    let k = count.replace(count.get() + 1);
                    sums(w, k);
                    w.good(300, "both controllers send");
                    w.m[k as usize % 2].cut = Some(0);
                    // the step of the throttle comes before the silence, in it, or later
                    w.good([0, 60, 130, 250, 1000][k as usize % 5], "the wire is cut");
                    for c in [1.0, 0.3, 1.0, 0.0, 1.0, 0.55, 0.9, 0.5] {
                        w.command([c; 2]);
                        w.good(700, "the motor obeys the PWM");
                    }
                    // the packs give less: the controller without CAN keeps the limit that it has
                    for input in [12.0, 24.0, 8.0, 24.0] {
                        w.m[(k as usize + 1) % 2].input = input;
                        w.good(300, "the limit of the live motor");
                    }
                });
            }
        }
    }

    #[test]
    fn a_throttle_that_moves_with_a_cut_can_wire_is_not_a_stop() {
        for wind in [APPROACH, 30.0] {
            good_worlds(wind, 0.7, 0.05, |w| {
                w.others = 0.7;
                w.good(300, "both controllers send");
                w.m[1].cut = Some(0);
                for slew in [0.25f32, 0.5, 1.0, 2.5, 5.0] {
                    for k in 0..800 {
                        w.command([1.0 - ((k * 5) as f32 * slew / 1000.0 % 2.0 - 1.0).abs(); 2]);
                        w.good(5, "throttle that moves");
                    }
                }
            });
        }
    }

    #[test]
    fn a_dead_controller_is_a_stop() {
        for volts in [44.0, 37.0] {
            for throttle in THROTTLES {
                let (mut early, mut late) = (vec![], vec![]);
                for k in 0..360 {
                    let mut w = World::new(APPROACH, 0.9);
                    (w.volts, w.noise, w.loss, w.random) = (volts, (k % 3) as f32 * 0.5, (k / 3 % 3) as f32 * 0.05, k);
                    sums(&mut w, k / 9);
                    w.good(500, "the climb");
                    w.command([throttle; 2]);
                    w.good(1000 + k % 40, "before the fault");
                    let n = k as usize % 2;
                    w.m[n].silent = true;
                    let (a, b) = times(&mut w, n, Fault::Off);
                    assert!(throttle < 1.0 || a.is_some_and(|t| t <= 500), "{volts} V, {throttle}: {a:?}");
                    assert!(a.is_some() || b.is_some_and(|t| t <= 1000), "{volts} V, {throttle}: {a:?} {b:?}");
                    early.extend(a);
                    late.extend(b);
                }
                let max = |v: &[u32]| v.iter().copied().max().unwrap_or(0);
                println!(
                    "silent, {volts} V, {throttle}: after the stop {} found, {} ms, after the throttle opens {} found, {} ms",
                    early.len(),
                    max(&early),
                    late.len(),
                    max(&late)
                );
            }
        }
    }

    /// A pack on a cut CAN cable gives power that the autopilot does not see
    #[test]
    fn a_hidden_pack_does_not_stop_a_motor() {
        for seen in [0.5, 0.67] {
            for known in [false, true] {
                good_worlds(APPROACH, 0.8, 0.05, |w| {
                    w.others = 1.6;
                    w.good(300, "all packs send");
                    w.seen = seen;
                    if known {
                        w.stop.distrust();
                    } else {
                        w.good(400, "both controllers send");
                    }
                    w.m[0].cut = Some(0);
                    w.good(1500, "a hidden pack");
                    w.command([1.0; 2]);
                    w.good(1500, "full throttle");
                });
            }
        }
    }

    #[test]
    fn a_motor_on_the_pwm_is_told() {
        let mut w = World::new(APPROACH, 0.8);
        w.good(500, "both controllers send");
        w.m[1].cut = Some(0);
        w.good(1000, "it obeys the PWM");
        assert_eq!((w.stop.take_works(), w.stop.take_works()), (Some(1), None));
        // the controller stops later
        w.m[1].fault = Fault::Off;
        assert!(w.time(1000).is_some_and(|t| t <= 300));
    }

    #[test]
    fn a_missing_speed_is_not_a_stop() {
        good_worlds(APPROACH, 0.5, 0.05, |w| {
            for n in 0..2 {
                w.m[n].no_speed = true;
                for throttle in [1.0, 0.2, 0.7] {
                    w.command([throttle; 2]);
                    w.good(500, "no speed");
                }
            }
        });
    }

    #[test]
    fn two_stopped_motors_are_not_the_stop_of_one() {
        for kind in FAULTS {
            let mut w = World::new(APPROACH, 0.5);
            (w.m[0].fault, w.m[1].fault) = (kind, kind);
            w.good(1000, "two stopped motors");
            w.command([1.0; 2]);
            w.good(1000, "two stopped motors");
        }
    }

    #[test]
    fn damage_of_one_motor_does_not_stop_the_good_one() {
        for friction in [0.05, 0.1, 0.15, 0.2] {
            for throttle in [0.2, 0.3, 0.4, 0.5, 0.7, 1.0] {
                for wind in [APPROACH, 25.0, 40.0] {
                    good_worlds(wind, throttle, 0.05, |w| {
                        w.m[0].friction = friction;
                        w.good(1000, "friction");
                    });
                }
            }
        }
    }
}

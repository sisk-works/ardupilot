//! Finds the stop of one of two motors from their status frames.
//!
//! Both motors get nearly the same command in the same air, so each one is the
//! measure for the other one. A stopped motor does not have zero speed: the air
//! turns its propeller. The signs of a stop, compared with the other motor:
//!
//! - the speed is lower than [`SPEED`], and
//! - the duty cycle is lower than [`DUTY`], or the motor has no current. A
//!   controller that is off can report the voltage of the turning motor as duty.
//!
//! So a missing speed value alone is not a stop. No decision is possible when a
//! controller is silent, for example when it works with the PWM.

use crate::age;
use vesc_can::motor::Motor;

/// Part of the speed that the command must give
pub const SPEED: f32 = 0.9;
/// Part of the duty cycle that the command must give
pub const DUTY: f32 = 0.75;
/// Part of the motor current that the command must give, when the other motor has more than [`AMPS`]
pub const CURRENT: f32 = 0.2;
pub const AMPS: f32 = 5.0;
/// Lower commands do not count: the motors turn slowly, and a stop is not a danger
pub const COMMAND: f32 = 0.2;
/// Largest ratio between the two commands
pub const RATIO: f32 = 1.5;
/// The commands must be there for this time, so that a motor that starts is not a stop
pub const HELD_MS: u32 = 1000;
/// Two status frames at 50 Hz can be lost
pub const FRESH_MS: u32 = 70;
/// Status frames in series that show the stop, 80 ms
pub const FRAMES: u8 = 4;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stop {
    /// Start of the time with a command to both motors
    held: Option<u32>,
    count: [u8; 2],
    stopped: Option<u8>,
}

impl Stop {
    /// Motor 0 or 1. It stays until [`Stop::reset`].
    #[must_use]
    pub const fn stopped(&self) -> Option<u8> {
        self.stopped
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Motor `n` sent its status 1. `commands` are the throttles that go to the motors now, 0 when not armed.
    pub fn on_status(&mut self, n: u8, motors: [&Motor; 2], commands: [f32; 2], now: u32) {
        let [a, b] = commands;
        let ratio = if b > 0.0 { a / b } else { 0.0 };
        if self.stopped.is_some() || !(a >= COMMAND && b >= COMMAND && (1.0 / RATIO..=RATIO).contains(&ratio)) {
            (self.held, self.count) = (None, [0; 2]);
            return;
        }
        let held = age(now, *self.held.get_or_insert(now)) >= HELD_MS;
        let fresh = |m: &Motor| m.t_status.is_some_and(|t| age(now, t) < FRESH_MS);
        let [first, second] = motors;
        let (me, other, share) = if n == 0 { (first, second, ratio) } else { (second, first, 1.0 / ratio) };
        // two motors at the limit of the current are equal, also when one has the higher command
        let share = share.min(1.0);
        let slow = me.erpm.unsigned_abs() as f32 <= other.erpm.unsigned_abs() as f32 * share * SPEED;
        let no_current = other.current >= AMPS && me.current <= other.current * share * CURRENT;
        let weak = no_current || me.duty.abs() <= other.duty.abs() * share * DUTY;
        // two motors at zero show nothing
        let turns = other.erpm != 0 && other.duty.abs() >= COMMAND / 2.0;
        let Some(count) = self.count.get_mut(usize::from(n)) else { return };
        *count = if held && fresh(me) && fresh(other) && turns && slow && weak { count.saturating_add(1) } else { 0 };
        if *count >= FRAMES {
            self.stopped = Some(n);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two motors with status frames at 50 Hz. The left one can have a fault
    struct World {
        now: u32,
        stop: Stop,
        command: [f32; 2],
        /// rad/s, part of the full speed
        speed: [f32; 2],
        dead: [bool; 2],
        silent: [bool; 2],
        no_speed: [bool; 2],
        /// A controller that is off reports the voltage of the motor as duty
        back_emf: bool,
        m: [Motor; 2],
        found: Option<u32>,
    }

    /// Speed of a propeller in the wind without a motor, part of the full speed
    const WIND: f32 = 0.45;

    impl World {
        fn new() -> Self {
            let mut w = Self {
                now: u32::MAX - 2500,
                stop: Stop::default(),
                command: [0.5; 2],
                speed: [0.0; 2],
                dead: [false; 2],
                silent: [false; 2],
                no_speed: [false; 2],
                back_emf: false,
                m: [Motor::default(); 2],
                found: None,
            };
            w.run(3000);
            assert_eq!(w.found, None);
            w
        }

        fn run(&mut self, ms: u32) {
            for _ in 0..ms {
                self.now = self.now.wrapping_add(1);
                for n in 0..2 {
                    let duty = if self.dead[n] { 0.0 } else { self.command[n] };
                    let to = if duty > 0.0 { 0.2 + 0.8 * duty } else { WIND };
                    // the motor is faster than the drag of the propeller
                    let time = if to > self.speed[n] { 100.0 } else { 300.0 };
                    self.speed[n] += (to - self.speed[n]) / time;
                    if self.now % 20 == n as u32 * 7 && !self.silent[n] {
                        let erpm = if self.no_speed[n] { 0 } else { (self.speed[n] * 70_000.0) as i32 };
                        let duty = if self.dead[n] && self.back_emf { self.speed[n] } else { duty };
                        let current = if self.dead[n] { 0.0 } else { 60.0 * self.command[n] * self.command[n] };
                        self.m[n] = Motor { erpm, duty, current, t_status: Some(self.now), ..Motor::default() };
                        self.stop.on_status(n as u8, [&self.m[0], &self.m[1]], self.command, self.now);
                    }
                }
                if self.found.is_none() && self.stop.stopped().is_some() {
                    self.found = Some(self.now);
                }
            }
        }

        /// ms until the stop is found
        fn time(&mut self) -> Option<u32> {
            let t = self.now;
            self.run(2000);
            self.found.map(|f| f.wrapping_sub(t))
        }
    }

    #[test]
    fn a_stop_is_found_in_a_quarter_second() {
        for n in 0..2 {
            for phase in 0..40 {
                let mut w = World::new();
                w.back_emf = phase >= 20;
                w.command = [1.0; 2];
                w.run(500 + phase);
                assert_eq!(w.found, None);
                w.dead[n] = true;
                let t = w.time().unwrap();
                assert!((60..=200).contains(&t), "{t}");
                assert_eq!(w.stop.stopped(), Some(n as u8));
            }
        }
    }

    #[test]
    fn commands_of_the_autopilot_are_not_a_stop() {
        let mut w = World::new();
        // one motor off and on again, then both
        for command in [[0.0, 0.8], [0.8, 0.8], [0.0, 0.0], [1.0, 1.0], [0.3, 1.0], [1.0, 0.8], [0.25, 0.25], [1.0, 1.0]] {
            w.command = command;
            w.run(3000);
            assert_eq!(w.found, None, "{command:?}");
        }
    }

    #[test]
    fn a_silent_controller_is_not_a_stop() {
        for silent in [[true, false], [false, true], [true, true]] {
            let mut w = World::new();
            w.silent = silent;
            w.run(500);
            w.command = [1.0; 2];
            w.run(3000);
            assert_eq!(w.found, None);
            // it comes back
            w.silent = [false; 2];
            w.run(3000);
            assert_eq!(w.found, None);
        }
    }

    #[test]
    fn a_missing_speed_is_not_a_stop() {
        let mut w = World::new();
        w.no_speed[0] = true;
        assert_eq!(w.time(), None);
        w.no_speed[1] = true;
        assert_eq!(w.time(), None);
    }

    #[test]
    fn two_stopped_motors_are_not_the_stop_of_one() {
        let mut w = World::new();
        w.dead = [true; 2];
        assert_eq!(w.time(), None);
    }
}

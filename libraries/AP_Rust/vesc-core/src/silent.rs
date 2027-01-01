//! Finds the stop of a motor whose controller is silent, from the current that the packs give.
//!
//! Silence is no proof. With a cut CAN wire the controller obeys the PWM and the motor still pulls. But
//! the packs measure what all loads take:
//!
//! rest = current of the packs - live motor - winch
//!
//! Both motors have the same command, so the rest has the current of the live motor one time more when the
//! silent motor works. Without it only the avionics and the servos stay, 1 to 2 A.
//!
//! | Rest | The silent motor |
//! |---|---|
//! | less than [`PART`] of the live motor | is stopped |
//! | more than [`WORKS`] of the live motor | works with the PWM |
//!
//! A rest that is too large only hides a stop. A rest that is too small could stop a good motor. So the
//! sum of the packs must first show that it has all sources, see [`Silent::both`]. A pack that became silent
//! can still give power, and then the sum must show it again.
//!
//! The controller goes to the PWM after 0.12 s and then moves its duty cycle with 2.0 each second. So
//! a good motor can be later than the live one when the throttle goes up. In fast air 0.05 less duty
//! cycle already takes all current away. So the values count only with a steady throttle, see [`STEADY`].

use crate::age;
use crate::stop::{FRAMES, FRESH_MS, NEAR, SILENT_MS};
use vesc_can::motor::Motor;

/// A from the bus, the live motor must have this
pub const INPUT: f32 = 8.0;
/// Parts of the current of the live motor
pub const PART: f32 = 0.25;
pub const WORKS: f32 = 0.6;
/// The silent controller obeys the last command on CAN for this time. With one status period
pub const HOLD_MS: u32 = 140;
/// Duty cycle in 1 ms, 80 % of the speed of the controller
pub const SLEW: f32 = 0.0016;
/// The command that a good motor has for sure can be this much lower
pub const STEADY: f32 = 0.02;
/// The rest with both motors can be this much below zero: A, and part of both motors. Errors of the sensors
pub const ERROR: f32 = 0.5;
pub const ERROR_PART: f32 = 0.03;
/// Values in series that show that the sum has all sources, 0.1 s, and that it has not, 0.25 s
pub const PROOF: u8 = 10;
pub const AGAINST: u8 = 25;
/// Values that show a motor that works, 0.5 s
pub const WORK_FRAMES: u8 = 25;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Found {
    Stopped,
    Works,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Silent {
    /// The sum of the packs has all sources
    trusted: bool,
    proof: u8,
    against: u8,
    /// A good motor has this command or more, also when its controller went to the PWM
    sure: [f32; 2],
    /// The last commands of the silent motor, 80 ms: a pulse of the PWM comes each 20 ms
    past: [f32; 4],
    /// Time of the last step of `sure`, and of the last status 4 of the live motor
    at: u32,
    seen: Option<u32>,
    missing: u8,
    works: u8,
}

/// Current from the bus. `None` when the value is old
fn input(m: &Motor, now: u32) -> Option<f32> {
    m.t_status4.filter(|t| age(now, *t) < FRESH_MS).map(|_| m.current_in)
}

impl Silent {
    /// A pack that carried the bus is silent
    pub fn distrust(&mut self) {
        (self.trusted, self.proof, self.missing) = (false, 0, 0);
    }

    /// Motor `n` sent a status, and the other one works too. `packs`: current of all packs without the winch.
    pub fn both(&mut self, n: usize, motors: [&Motor; 2], command: f32, packs: Option<f32>, now: u32) {
        if let Some(sure) = self.sure.get_mut(n) {
            *sure = command;
        }
        (self.at, self.seen, self.missing, self.works) = (now, None, 0, 0);
        self.past = [command; 4];
        let [a, b] = motors.map(|m| input(m, now));
        let (Some(a), Some(b), Some(packs)) = (a, b, packs) else { return };
        if a + b < INPUT {
            return;
        }
        if packs - a - b > -ERROR - ERROR_PART * (a + b) {
            (self.proof, self.against) = (self.proof.saturating_add(1), 0);
            self.trusted |= self.proof >= PROOF;
        } else {
            (self.proof, self.against) = (0, self.against.saturating_add(1));
            self.trusted &= self.against < AGAINST;
        }
    }

    /// The live motor sent a status, and the controller of motor `n` is silent. `commands`: of motor `n` and of the live one.
    pub fn one(&mut self, n: usize, motors: [&Motor; 2], commands: [f32; 2], packs: Option<f32>, now: u32) -> Option<Found> {
        let ([silent, live], [mine, its]) = (motors, commands);
        let quiet = silent.t_status.map_or(u32::MAX, |t| age(now, t));
        let step = age(now, core::mem::replace(&mut self.at, now)).min(quiet.saturating_sub(HOLD_MS)).min(100);
        let sure = self.sure.get_mut(n)?;
        *sure = self.past.iter().fold(*sure + step as f32 * SLEW, |low, c| low.min(*c)).min(mine);
        self.past.rotate_right(1);
        if let Some(first) = self.past.first_mut() {
            *first = mine;
        }
        let equal = mine > 0.0 && mine >= its * NEAR && *sure >= mine - STEADY;
        let (Some(live_in), Some(packs)) = (input(live, now).filter(|i| *i >= INPUT), packs) else {
            self.missing = 0;
            return None;
        };
        if quiet < SILENT_MS || !equal || !self.trusted {
            self.missing = 0;
            return None;
        }
        // one status counts one time
        if core::mem::replace(&mut self.seen, live.t_status4) == live.t_status4 {
            return None;
        }
        let rest = packs - live_in;
        self.missing = if rest < live_in * PART { self.missing.saturating_add(1) } else { 0 };
        if self.missing >= FRAMES {
            return Some(Found::Stopped);
        }
        if rest > live_in * WORKS && self.works < WORK_FRAMES {
            self.works = self.works.saturating_add(1);
            return (self.works == WORK_FRAMES).then_some(Found::Works);
        }
        None
    }
}

//! Does the bus have power when no pack says so?
//!
//! The packs and the motor controllers share one CAN cable. When this cable is
//! cut, all of them are silent, but the motors go on: they take the throttle
//! from the PWM. A dead bus is also silent. So the voltage decides:
//!
//! | Packs | Controllers | Measured voltage | State |
//! |---|---|---|---|
//! | one or more carry the bus | any | any | `Good` |
//! | none | one reports a good voltage | any | `PacksSilent` |
//! | none | all report a low voltage | any | `Dead` |
//! | none | they send, but no voltage | good or not there | `PacksSilent`, `Dead` with an undervoltage fault |
//! | none | they send, but no voltage | low | `Dead` |
//! | none | silent | good | `Cut` |
//! | none | silent | low | `Dead` |
//! | none | silent | not there | `Blind` |
//!
//! `Blind` counts as a dead bus. If this is wrong, the vehicle lands without
//! thrust at a place that it can reach. The other error is worse: a vehicle
//! that waits for thrust that does not come loses the height for this landing.

use crate::age;

/// Longer than the time after which a pack is lost, so that each lost pack is in the messages first
pub const LOST_MS: u32 = crate::packs::LOST_MS * 2;
/// Time until a change between two bad states, or a pack that comes back, counts
pub const CHANGE_MS: u32 = 500;
/// `FAULT_CODE_UNDER_VOLTAGE` of the VESC firmware
pub const UNDER_VOLTAGE: u8 = 2;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum State {
    /// The vehicle is not armed, or it never had a pack
    #[default]
    None = 0,
    Good = 1,
    /// The controllers have power
    PacksSilent = 2,
    /// Nobody sends, but the bus has a voltage
    Cut = 3,
    Dead = 4,
    /// Nobody sends, and nobody measures the voltage
    Blind = 5,
}

impl State {
    /// No thrust from this bus
    #[must_use]
    pub const fn is_dead(self) -> bool {
        matches!(self, Self::Dead | Self::Blind)
    }
}

/// What one motor controller says about the voltage of the bus
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Controller {
    /// V, from `STATUS_5`
    pub volts: Option<f32>,
    pub fault: u8,
}

/// All that we see now. `controllers` are those that send.
pub fn see(carried: bool, controllers: impl Iterator<Item = Controller>, volts: Option<f32>, least: f32) -> State {
    if carried {
        return State::Good;
    }
    let (mut any, mut good, mut low, mut fault) = (false, false, false, false);
    for c in controllers {
        any = true;
        match c.volts.filter(|_| least > 0.0) {
            Some(v) if v >= least => good = true,
            Some(_) => low = true,
            None => fault |= c.fault == UNDER_VOLTAGE,
        }
    }
    let measured = volts.filter(|v| least > 0.0 && v.is_finite()).map(|v| v >= least);
    match (any, measured) {
        (true, _) if good => State::PacksSilent,
        (true, _) if low => State::Dead,
        (true, Some(true)) => State::PacksSilent,
        (true, None) if !fault => State::PacksSilent,
        (true, _) | (false, Some(false)) => State::Dead,
        (false, Some(true)) => State::Cut,
        (false, None) => State::Blind,
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Supply {
    state: State,
    seen: State,
    /// Start of `seen`
    since: u32,
    /// Start of the time without a pack
    bad: Option<u32>,
}

impl Supply {
    /// The state for messages and failsafes. It changes late.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }

    /// The bus has no power now. It changes at once.
    #[must_use]
    pub const fn dead_now(&self) -> bool {
        self.seen.is_dead()
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Call it at about 10 Hz. Gives the old and the new state when it changes.
    pub fn update(&mut self, seen: State, now: u32) -> Option<(State, State)> {
        if seen != self.seen {
            (self.seen, self.since) = (seen, now);
        }
        let old = self.state;
        if seen == State::Good {
            if self.bad.is_none() || age(now, self.since) >= CHANGE_MS {
                (self.state, self.bad) = (seen, None);
            }
        } else {
            let bad = *self.bad.get_or_insert(now);
            let first = matches!(old, State::None | State::Good);
            if if first { age(now, bad) >= LOST_MS } else { age(now, self.since) >= CHANGE_MS } {
                self.state = seen;
            }
        }
        (self.state != old).then_some((old, self.state))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table() {
        let says = |volts, fault| Some(Controller { volts, fault });
        let cases = [
            (None, None, State::Blind),
            (None, Some(44.0), State::Cut),
            (None, Some(12.0), State::Dead),
            (None, Some(f32::NAN), State::Blind),
            (says(Some(44.0), 0), None, State::PacksSilent),
            // the wire of the measurement is broken
            (says(Some(44.0), 0), Some(0.0), State::PacksSilent),
            // the propeller turns the motor, and the controller works from it
            (says(Some(16.0), 0), None, State::Dead),
            (says(Some(16.0), 2), Some(44.0), State::Dead),
            (says(None, 0), None, State::PacksSilent),
            (says(None, 2), None, State::Dead),
            (says(None, 2), Some(44.0), State::PacksSilent),
            (says(None, 0), Some(16.0), State::Dead),
        ];
        for (controller, volts, want) in cases {
            assert_eq!(see(false, controller.into_iter(), volts, 35.0), want, "{controller:?} {volts:?}");
            assert_eq!(see(true, controller.into_iter(), volts, 35.0), State::Good);
        }
        // one of two controllers has power
        let two = [Controller { volts: Some(3.0), fault: 2 }, Controller { volts: Some(44.0), fault: 0 }];
        assert_eq!(see(false, two.into_iter(), None, 35.0), State::PacksSilent);
        // no limit: the voltages say nothing
        assert_eq!(see(false, core::iter::empty(), Some(44.0), 0.0), State::Blind);
    }

    #[test]
    fn a_change_must_last() {
        let mut s = Supply::default();
        let mut now = u32::MAX - 1500;
        let mut run = |s: &mut Supply, seen, ms| {
            let mut changes = vec![];
            for _ in 0..ms / 100 {
                now = now.wrapping_add(100);
                changes.extend(s.update(seen, now).map(|(_, new)| new));
            }
            changes
        };
        assert_eq!(run(&mut s, State::Good, 100), [State::Good]);
        assert_eq!(run(&mut s, State::Dead, 1900), []);
        assert!(s.dead_now());
        assert_eq!(run(&mut s, State::Good, 200), []);
        assert_eq!(run(&mut s, State::Good, 1000), []);
        // it changes from one bad state to another one, the time goes on
        assert_eq!(run(&mut s, State::PacksSilent, 1000), []);
        assert_eq!(run(&mut s, State::Cut, 1200), [State::Cut]);
        assert!(!s.dead_now());
        // the voltage goes away later
        assert_eq!(run(&mut s, State::Dead, 1000), [State::Dead]);
        assert_eq!(run(&mut s, State::Good, 400), []);
        assert_eq!(run(&mut s, State::Good, 300), [State::Good]);
        assert_eq!(s.state(), State::Good);
    }
}

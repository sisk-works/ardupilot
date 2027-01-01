//! Logic of an autopilot on a bus with VESC motor controllers and battery packs.
//!
//! - [`bay`]: is a released pack gone? More tries, and then no pickup
//! - [`motors`]: timing of motor commands, and who may send them
//! - [`faults`]: asks the motor controllers for their fault code
//! - [`stop`]: finds the stop of one of two motors
//! - [`silent`]: the same for a motor whose controller is silent
//! - [`supply`]: a bus without a pack: is it dead, or is the CAN cable cut?
//! - [`packs`]: which pack is in which battery slot, lost packs, the sum of the packs
//! - [`winch`]: a winch with a motor controller of its own
//! - [`bus`]: all of it for one bus: events, alarms, arming checks, release of a pack
//!
//! Each function has a fixed upper limit of work. Nothing waits. Time is in
//! milliseconds since the start of the program, a `u32` that may wrap.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![cfg_attr(test, allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::indexing_slicing, clippy::arithmetic_side_effects))]

pub mod bay;
pub mod bus;
pub mod faults;
pub mod motors;
pub mod packs;
pub mod silent;
pub mod stop;
pub mod supply;
pub mod winch;

/// Two threads can read the clock in one order and use the result in the
/// other, so a time stamp can be this much in the future.
const FUTURE_MS: u32 = 1000;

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

/// Age of a time stamp. A time stamp from the near future has age 0.
#[must_use]
pub const fn age(now: u32, then: u32) -> u32 {
    let age = now.wrapping_sub(then);
    if age > u32::MAX - FUTURE_MS {
        0
    } else {
        age
    }
}

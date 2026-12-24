//! Logic between a Linux autopilot, its IO processor and its motor controllers.
//!
//! - [`snapshot`]: a group of words from one thread to others without a lock
//! - [`link`]: frames to and from the IO processor, stale data, sign of life of the main loop
//! - [`sync`]: writes the backup parameters and checks them
//! - [`safety`]: safety state of the outputs
//! - [`motors`]: timing of motor commands, and who may send them
//! - [`clock`]: time of samples that the IO processor took
//! - [`stats`]: how late a loop runs
//! - [`beat`]: sign of life for a watchdog program
//!
//! Each function has a fixed upper limit of work. Nothing waits. Threads share
//! atomics only, so a thread with a low priority can not block another one.
//! Time is in microseconds since the start of the program.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![cfg_attr(test, allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::indexing_slicing, clippy::arithmetic_side_effects))]

pub mod beat;
pub mod clock;
pub mod link;
pub mod motors;
pub mod safety;
pub mod snapshot;
pub mod stats;
pub mod sync;

/// Age of a time stamp. A time stamp from the future has age 0: two threads
/// can read the clock in one order and use the result in the other.
#[must_use]
pub const fn age(now: u64, then: u64) -> u64 {
    now.saturating_sub(then)
}

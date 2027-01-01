//! The bay after a release: is the pack gone?
//!
//! A pack says that it is released when its latches open. This does not show that it fell. A pack that is gone has no
//! power from its bay, so its frames stop. A pack that stays finds this with its seat contacts after 1.5 s, tells a
//! fault and goes back to work.
//!
//! The line for a new pack must not go out before the bay is free, so a command for more line waits. A pack that stays
//! gets some more tries. Then the vehicle must not pick up a pack.

use crate::age;
use crate::packs::GONE_MS;
use vesc_can::PackState;

/// Releases of one command in flight
pub const TRIES: u8 = 3;
/// A released pack that still sends after this time is in its bay
pub const STAY_MS: u32 = 3000;
/// The next try comes when the pack carried the bus for this time. For 10 s the pack ignores a release, because its
/// firmware still has the fault of the latches
pub const PAUSE_MS: u32 = 10_500;
/// It does not come back to work. It needs about 0.6 s
pub const LATE_MS: u32 = 8000;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum Bay {
    /// No release, or the pack is gone
    #[default]
    Free = 0,
    /// A release is not complete
    Waits = 1,
    /// The pack did not go. It stays until the pack is gone, a new release starts or the vehicle is disarmed
    Stuck = 2,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Step {
    #[default]
    None,
    /// The release frames go out
    Release,
    /// The latches are open
    Open,
    /// Before the next try
    Pause,
}

/// What the caller must do
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Do {
    Nothing,
    /// The pack is gone
    Gone,
    /// The pack is still there, and another try comes
    Tell,
    /// Start the release of the same pack again
    Again,
    /// The pack is still there, and no try is left
    GiveUp,
}

/// The pack as it is now. `None` in its place: it is silent
#[derive(Clone, Copy, Debug)]
pub struct Seen {
    pub state: PackState,
    pub carries: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Watch {
    bay: Bay,
    step: Step,
    /// Number of the present try, from 1
    tries: u8,
    serial: u32,
    t: u32,
    /// Since this time the pack carries the bus again
    back: Option<u32>,
}

impl Watch {
    #[must_use]
    pub const fn bay(&self) -> Bay {
        self.bay
    }

    #[must_use]
    pub const fn serial(&self) -> u32 {
        self.serial
    }

    /// Number of the next try, 0 = none
    #[must_use]
    pub const fn next_try(&self) -> u8 {
        match self.step {
            Step::Pause => self.tries.saturating_add(1),
            _ => 0,
        }
    }

    /// A release started. `again`: it is one more try
    pub fn start(&mut self, serial: u32, again: bool, now: u32) {
        let tries = if again { self.tries.saturating_add(1) } else { 1 };
        *self = Self { bay: Bay::Waits, step: Step::Release, tries, serial, t: now, back: None };
    }

    /// The mission needs a free bay, and no release can start
    pub fn refused(&mut self) {
        (self.bay, self.step) = (Bay::Stuck, Step::None);
    }

    /// The pack did not open its latches, or it is still there
    fn failed(&mut self, armed: bool, now: u32) -> Do {
        if armed && self.tries < TRIES {
            (self.step, self.t, self.back) = (Step::Pause, now, None);
            return Do::Tell;
        }
        // on the ground a person takes the pack
        (self.step, self.bay) = (Step::None, if armed { Bay::Stuck } else { Bay::Free });
        Do::GiveUp
    }

    /// Call it at 10 Hz. `released` is the end of the release frames, when it comes: the latches are open or not.
    /// `seen` is the pack, and `heard` the time of its last frame.
    pub fn tick(&mut self, released: Option<bool>, seen: Option<Seen>, heard: Option<u32>, armed: bool, now: u32) -> Do {
        let gone = heard.is_none_or(|t| age(now, t) >= GONE_MS);
        if self.bay == Bay::Stuck && !armed {
            self.bay = Bay::Free;
        }
        match self.step {
            Step::None if self.bay == Bay::Stuck && gone && self.tries > 0 => {
                // the last try worked late
                *self = Self::default();
                return Do::Gone;
            }
            Step::None => {}
            Step::Release => match released {
                Some(true) => (self.step, self.t) = (Step::Open, now),
                Some(false) => return self.failed(armed, now),
                None => {}
            },
            Step::Open if gone => {
                *self = Self::default();
                return Do::Gone;
            }
            Step::Open => {
                let stays = seen.is_some_and(|s| !matches!(s.state, PackState::Released | PackState::Leave));
                if stays || age(now, self.t) >= STAY_MS {
                    return self.failed(armed, now);
                }
            }
            Step::Pause if gone => {
                *self = Self::default();
                return Do::Gone;
            }
            // on the ground a person takes the pack
            Step::Pause if !armed => *self = Self::default(),
            Step::Pause if seen.is_some_and(|s| s.carries) => {
                if age(now, *self.back.get_or_insert(now)) >= PAUSE_MS {
                    return Do::Again;
                }
                self.t = now;
            }
            Step::Pause => {
                self.back = None;
                if age(now, self.t) >= LATE_MS {
                    self.tries = TRIES;
                    return self.failed(armed, now);
                }
            }
        }
        Do::Nothing
    }
}

//! Writes the parameters for the backup control into the IO processor and
//! checks that it has all of them.
//!
//! 1. Read the version of the table.
//! 2. Compare the hash. When it is equal nothing must be written.
//! 3. Else write each parameter, then compare the hash again.
//! 4. Let the IO processor save the set to its flash.
//! 5. Compare the hash each second, because the IO processor can restart.
//!
//! The same request goes out in each frame until its answer comes, so a lost
//! frame does no harm. Writes happen only while the vehicle is disarmed.

use crate::age;
use crate::link::Shared;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering::*};
use io_link::frame::from_io_flags;
use io_link::params::{self, save_state, PARAM_COUNT};
use io_link::{ConfigOp, FromIo};

/// A request without an answer ends after this time.
const ANSWER_LIMIT_US: u64 = 200_000;
/// Time to the next attempt after a failure, and between checks of the hash.
const PAUSE_US: u64 = 1_000_000;
/// The flash write must end in this time.
const SAVE_LIMIT_US: u64 = 5_000_000;

/// State for the arming check.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum SyncState {
    /// The autopilot gave no parameters
    #[default]
    NoTable = 0,
    /// The work is not finished, or the link is lost
    Working = 1,
    /// The IO processor has all parameters
    Ready = 2,
    /// The IO processor did not accept a parameter
    Refused = 3,
    /// The IO processor has another version of the parameter table
    WrongVersion = 4,
}

impl SyncState {
    #[must_use]
    pub const fn from_byte(byte: u8) -> Self {
        match byte {
            1 => Self::Working,
            2 => Self::Ready,
            3 => Self::Refused,
            4 => Self::WrongVersion,
            _ => Self::NoTable,
        }
    }
}

/// The parameters that the autopilot wants. One thread writes it.
#[derive(Debug)]
pub struct Table {
    values: [AtomicU32; PARAM_COUNT],
    /// A value changed after the last commit
    changed: AtomicBool,
    /// Changes when the set changed, 0 = no set
    generation: AtomicU32,
}

const fn default_bits(index: usize) -> u32 {
    // PARAM_COUNT is less than 256
    match params::info((index & 0xFF) as u8) {
        Some(info) => info.default.to_bits(),
        None => 0,
    }
}

impl Default for Table {
    fn default() -> Self {
        Self { values: core::array::from_fn(|index| AtomicU32::new(default_bits(index))), changed: AtomicBool::new(true), generation: AtomicU32::new(0) }
    }
}

impl Table {
    /// False when the value is not permitted. The old value stays then.
    pub fn set(&self, index: u8, value: f32) -> bool {
        let writable = params::info(index).is_some_and(|info| !info.read_only);
        if !writable || !params::is_valid(index, value) {
            return false;
        }
        // -0.0 becomes 0.0: they are equal, but they have another hash
        let value = value + 0.0;
        if let Some(place) = self.values.get(usize::from(index)) {
            if place.swap(value.to_bits(), Relaxed) != value.to_bits() {
                self.changed.store(true, Relaxed);
            }
        }
        true
    }

    /// The set is complete. The work starts only when a value changed.
    pub fn commit(&self) {
        if !self.changed.swap(false, Relaxed) {
            return;
        }
        let next = self.generation.load(Relaxed).wrapping_add(1).max(1);
        self.generation.store(next, Release);
    }

    fn get(&self, index: u8) -> f32 {
        self.values.get(usize::from(index)).map_or(0.0, |v| f32::from_bits(v.load(Relaxed)))
    }

    fn hash(&self) -> f32 {
        params::hash_value(&self.values.each_ref().map(|v| f32::from_bits(v.load(Relaxed))))
    }
}

/// One request in a frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Request {
    pub op: ConfigOp,
    pub index: u8,
    pub value: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Step {
    #[default]
    Version,
    /// Compare the hash. `true`: the writes are done, so it must be equal now.
    Hash(bool),
    Write(u8),
    ReadSave,
    WriteSave,
    WaitSave,
    /// All done or stopped. Start again after a pause.
    Pause,
}

/// State of the work. It belongs to the link thread.
#[derive(Debug, Default)]
pub struct Sync {
    step: Step,
    /// Start of the step
    since: u64,
    /// Sequence number of the first frame of this step, `None`: not sent yet
    first: Option<u16>,
    generation: u32,
    permitted: bool,
}

/// First parameter from `index` on that Linux can write.
fn next_writable(index: u8) -> Option<u8> {
    (index..=u8::MAX).take(PARAM_COUNT).find(|i| params::info(*i).is_some_and(|info| !info.read_only))
}

impl Sync {
    /// The IO processor had the correct parameters at the last check.
    #[must_use]
    pub const fn permits_backup(&self) -> bool {
        self.permitted
    }

    #[must_use]
    pub const fn current(&self) -> Option<Request> {
        let (op, index, value) = match self.step {
            Step::Version => (ConfigOp::Read, params::FORMAT, 0.0),
            Step::Hash(_) => (ConfigOp::Read, params::HASH, 0.0),
            Step::ReadSave | Step::WaitSave => (ConfigOp::Read, params::SAVE, 0.0),
            Step::WriteSave => (ConfigOp::Write, params::SAVE, 1.0),
            Step::Write(_) | Step::Pause => return None,
        };
        Some(Request { op, index, value })
    }

    fn go(&mut self, step: Step, now: u64) {
        self.step = step;
        self.since = now;
        self.first = None;
    }

    fn report(&mut self, shared: &Shared, state: SyncState, index: u8) {
        // While armed a failed check does not remove the permission: a backup
        // with old parameters is better than none.
        if state == SyncState::Ready {
            self.permitted = true;
        } else if !shared.is_armed() {
            self.permitted = false;
        }
        shared.sync_index.store(index, Relaxed);
        shared.sync_state.store(state as u8, Relaxed);
    }

    /// Request for the frame with this sequence number.
    pub fn request(&mut self, shared: &Shared, armed: bool, sequence: u16, now: u64) -> Option<Request> {
        let generation = shared.table.generation.load(Acquire);
        if generation == 0 {
            return None;
        }
        if generation != self.generation && !armed {
            self.generation = generation;
            shared.saved.store(false, Relaxed);
            self.report(shared, SyncState::Working, 0);
            self.go(Step::Version, now);
        }
        let took = age(now, self.since);
        match self.step {
            Step::Pause if took >= PAUSE_US => self.go(Step::Version, now),
            Step::Pause => return None,
            // The IO processor accepts no writes while the vehicle is armed.
            Step::Write(_) | Step::WriteSave if armed => self.go(Step::Pause, now),
            Step::WaitSave if took >= SAVE_LIMIT_US => self.go(Step::Pause, now),
            Step::WaitSave => {}
            _ if took >= ANSWER_LIMIT_US => {
                self.report(shared, SyncState::Working, 0);
                self.go(Step::Pause, now);
            }
            _ => {}
        }
        let request = match self.step {
            Step::Write(index) => Some(Request { op: ConfigOp::Write, index, value: shared.table.get(index) }),
            _ => self.current(),
        };
        if request.is_some() && self.first.is_none() {
            self.first = Some(sequence);
        }
        request
    }

    /// A new frame from the IO processor.
    pub fn answer(&mut self, shared: &Shared, frame: &FromIo, now: u64) {
        // The frame must come from a time when the IO processor had this
        // request. The difference wraps, half of the range is "before".
        let Some(first) = self.first else { return };
        if frame.last_good_sequence.wrapping_sub(first) >= 0x8000 {
            return;
        }
        let value = frame.param_value;
        match (self.step, frame.param_index) {
            (Step::Version, params::FORMAT) => {
                if value == params::TABLE_VERSION {
                    self.go(Step::Hash(false), now);
                } else {
                    self.report(shared, SyncState::WrongVersion, 0);
                    self.go(Step::Pause, now);
                }
            }
            (Step::Hash(written), params::HASH) => {
                let locked = shared.is_armed() || frame.has(from_io_flags::BACKUP_ACTIVE);
                if value == shared.table.hash() {
                    self.report(shared, SyncState::Ready, 0);
                    let next = if shared.saved.load(Relaxed) || locked { Step::Pause } else { Step::ReadSave };
                    self.go(next, now);
                } else if written {
                    self.report(shared, SyncState::Refused, params::HASH);
                    self.go(Step::Pause, now);
                } else {
                    // The IO processor lost its parameters, or has old ones.
                    shared.saved.store(false, Relaxed);
                    self.report(shared, SyncState::Working, 0);
                    self.go(if locked { Step::Pause } else { next_writable(0).map_or(Step::Pause, Step::Write) }, now);
                }
            }
            (Step::Write(index), answered) if index == answered => {
                if value == shared.table.get(index) {
                    self.go(next_writable(index.saturating_add(1)).map_or(Step::Hash(true), Step::Write), now);
                } else {
                    self.report(shared, SyncState::Refused, index);
                    self.go(Step::Pause, now);
                }
            }
            (Step::ReadSave, params::SAVE) => {
                let saved = value == save_state::SAVED;
                shared.saved.store(saved, Relaxed);
                self.go(if saved { Step::Pause } else { Step::WriteSave }, now);
            }
            (Step::WriteSave, params::SAVE) => self.go(Step::WaitSave, now),
            (Step::WaitSave, params::SAVE) => {
                if value == save_state::SAVED {
                    shared.saved.store(true, Relaxed);
                    self.go(Step::Pause, now);
                } else if value == save_state::FAILED {
                    self.go(Step::Pause, now);
                }
            }
            _ => {}
        }
    }
}

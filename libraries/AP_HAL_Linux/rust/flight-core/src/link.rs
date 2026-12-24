//! The autopilot side of the link to the IO processor.
//!
//! [`Shared`] is for all threads. [`Runner`] belongs to the link thread, which
//! sends [`Runner::prepare`] and gives the answer to [`Runner::accept`] each
//! millisecond.

use crate::age;
use crate::safety::{Command, Safety};
use crate::snapshot::Snapshot;
use crate::sync::{Request, Sync, SyncState, Table};
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, AtomicU64, AtomicU8, Ordering::Relaxed};
use io_link::frame::{from_io_flags, to_io_flags, RATE_GROUP_COUNT, SERVO_COUNT};
use io_link::{DecodeError, FromIo, ToIo, FRAME_LEN};

/// When the main loop did not run for this time while armed, the link thread
/// sends no valid frame, so the IO processor takes control 50 ms later.
pub const MAIN_LIMIT_US: u64 = 100_000;
/// Data from the IO processor is stale after this time.
pub const LINK_LIMIT_US: u64 = 50_000;

const WORDS: usize = FRAME_LEN / 4;

/// Counters since the start of the program.
#[derive(Debug, Default)]
struct Counters {
    sent: AtomicU32,
    good: AtomicU32,
    repeated: AtomicU32,
    crc: AtomicU32,
    no_frame: AtomicU32,
    silent: AtomicU32,
}

/// Data that all threads can use at the same time.
#[derive(Debug)]
pub struct Shared {
    servo_us: [AtomicU16; SERVO_COUNT],
    rate_hz: [AtomicU16; RATE_GROUP_COUNT],
    flags: AtomicU16,
    safety: Command,
    attitude: Snapshot<4>,
    main_us: AtomicU64,
    pub(crate) table: Table,
    rx: Snapshot<WORDS>,
    rx_us: AtomicU64,
    heard: AtomicBool,
    pub(crate) sync_state: AtomicU8,
    pub(crate) sync_index: AtomicU8,
    pub(crate) saved: AtomicBool,
    count: Counters,
}

impl Default for Shared {
    fn default() -> Self {
        Self {
            servo_us: [const { AtomicU16::new(0) }; SERVO_COUNT],
            rate_hz: [const { AtomicU16::new(50) }; RATE_GROUP_COUNT],
            flags: AtomicU16::new(0),
            safety: Command::default(),
            attitude: Snapshot::default(),
            main_us: AtomicU64::new(0),
            table: Table::default(),
            rx: Snapshot::default(),
            rx_us: AtomicU64::new(0),
            heard: AtomicBool::new(false),
            sync_state: AtomicU8::new(SyncState::NoTable as u8),
            sync_index: AtomicU8::new(0),
            saved: AtomicBool::new(false),
            count: Counters::default(),
        }
    }
}

/// State of the link for the arming check, the log and the motor commands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Status {
    /// A new good frame came in the last 50 ms
    pub good: bool,
    /// The IO processor receives our frames too
    pub heard: bool,
    /// The IO processor flies the aircraft. The last known value when the link is lost.
    pub backup_active: bool,
    /// The outputs are permitted. The last known value when the link is lost.
    pub safety_off: bool,
    pub sync_state: SyncState,
    /// Parameter that the IO processor did not accept
    pub sync_index: u8,
    /// The IO processor has the parameters in its flash
    pub saved: bool,
    pub sent: u32,
    pub good_frames: u32,
    pub repeated: u32,
    pub crc_errors: u32,
    /// Answers without magic or version, for example all bits 0
    pub no_frame: u32,
    /// Frames that were not valid because the main loop stopped
    pub silent: u32,
}

impl Shared {
    /// Pulses in microseconds, 0 = no pulse.
    pub fn set_servo(&self, channel: u8, us: u16) {
        if let Some(servo) = self.servo_us.get(usize::from(channel)) {
            servo.store(us, Relaxed);
        }
    }

    pub fn set_rate(&self, group: u8, hz: u16) {
        if let Some(rate) = self.rate_hz.get(usize::from(group)) {
            rate.store(hz, Relaxed);
        }
    }

    /// See `io_link::frame::to_io_flags`. The link adds "backup permitted"
    /// only when the IO processor has the correct parameters. It sets the
    /// request flag for the safety itself.
    pub fn set_flags(&self, flags: u16) {
        self.flags.store(flags, Relaxed);
    }

    /// `off`: outputs are permitted. The switch of the IO processor can change it later.
    pub fn set_safety(&self, off: bool) {
        self.safety.set(off);
    }

    /// A parameter for the backup control. False: the value is not permitted, the old one stays.
    pub fn table_set(&self, index: u8, value: f32) -> bool {
        self.table.set(index, value)
    }

    /// The parameters are complete. The link writes them when one changed.
    pub fn table_commit(&self) {
        self.table.commit();
    }

    #[must_use]
    pub fn is_armed(&self) -> bool {
        self.flags.load(Relaxed) & to_io_flags::ARMED != 0
    }

    /// Attitude for the backup estimator. Only from one thread.
    pub fn set_attitude(&self, attitude: [f32; 4]) {
        self.attitude.write(&attitude.map(f32::to_bits));
    }

    /// The main loop ended a run.
    pub fn main_loop_ran(&self, now: u64) {
        self.main_us.store(now, Relaxed);
    }

    /// The last good frame and its age, also when it is stale.
    #[must_use]
    pub fn last_frame(&self, now: u64) -> Option<(FromIo, u64)> {
        let time = self.rx_us.load(Relaxed);
        let words = self.rx.read()?;
        let mut bytes = [0; FRAME_LEN];
        bytes.iter_mut().zip(words.into_iter().flat_map(u32::to_le_bytes)).for_each(|(to, from)| *to = from);
        FromIo::decode(&bytes).ok().map(|frame| (frame, age(now, time)))
    }

    /// The last good frame, when it is not stale.
    #[must_use]
    pub fn fresh_frame(&self, now: u64) -> Option<FromIo> {
        self.last_frame(now).filter(|(_, age)| *age < LINK_LIMIT_US).map(|(frame, _)| frame)
    }

    #[must_use]
    pub fn status(&self, now: u64) -> Status {
        let last = self.last_frame(now);
        let good = last.is_some_and(|(_, age)| age < LINK_LIMIT_US);
        let c = &self.count;
        Status {
            good,
            heard: good && self.heard.load(Relaxed),
            backup_active: last.is_some_and(|(frame, _)| frame.has(from_io_flags::BACKUP_ACTIVE)),
            safety_off: last.is_some_and(|(frame, _)| frame.has(from_io_flags::SAFETY_OFF)),
            sync_state: SyncState::from_byte(self.sync_state.load(Relaxed)),
            sync_index: self.sync_index.load(Relaxed),
            saved: self.saved.load(Relaxed),
            sent: c.sent.load(Relaxed),
            good_frames: c.good.load(Relaxed),
            repeated: c.repeated.load(Relaxed),
            crc_errors: c.crc.load(Relaxed),
            no_frame: c.no_frame.load(Relaxed),
            silent: c.silent.load(Relaxed),
        }
    }
}

/// What the answer of the IO processor was.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Answer {
    /// A new good frame. The data is in [`Shared`].
    New = 0,
    /// A good frame that we had before: the IO processor stopped, only its SPI hardware works.
    Repeated = 1,
    /// Not a good frame
    Bad = 2,
}

/// State of the link thread.
#[derive(Debug, Default)]
pub struct Runner {
    sequence: u16,
    last_rx: Option<u16>,
    sync: Sync,
    safety: Safety,
}

/// Frames that the IO processor can be behind us when it hears us.
const HEARD_LIMIT: u16 = 20;

impl Runner {
    /// The next frame. All bytes are 0 when the main loop stopped in flight.
    pub fn prepare(&mut self, shared: &Shared, now: u64) -> [u8; FRAME_LEN] {
        let mut frame = [0; FRAME_LEN];
        let wanted = shared.flags.load(Relaxed);
        let armed = wanted & to_io_flags::ARMED != 0;
        let main_us = shared.main_us.load(Relaxed);
        if armed && age(now, main_us) > MAIN_LIMIT_US {
            shared.count.silent.fetch_add(1, Relaxed);
            return frame;
        }
        self.sequence = self.sequence.wrapping_add(1);
        shared.count.sent.fetch_add(1, Relaxed);

        let is_off = shared.fresh_frame(now).map(|frame| frame.has(from_io_flags::SAFETY_OFF));
        let safety = self.safety.step(&shared.safety, is_off);
        let mut flags = wanted & !(to_io_flags::BACKUP_PERMITTED | to_io_flags::SAFETY_OFF_REQUEST);
        if safety.request {
            flags |= to_io_flags::SAFETY_OFF_REQUEST;
        }
        if safety.block {
            flags &= !to_io_flags::OUTPUTS_ENABLED;
        }
        if wanted & to_io_flags::BACKUP_PERMITTED != 0 && self.sync.permits_backup() {
            flags |= to_io_flags::BACKUP_PERMITTED;
        }
        let request = self.sync.request(shared, armed, self.sequence, now);
        ToIo {
            sequence: self.sequence,
            flags,
            config_op: request.map_or(0, |r| r.op.to_byte()),
            param_index: request.map_or(0, |r| r.index),
            param_value: request.map_or(0.0, |r| r.value),
            servo_us: shared.servo_us.each_ref().map(|v| v.load(Relaxed)),
            rate_hz: shared.rate_hz.each_ref().map(|v| v.load(Relaxed)),
            // An attitude of all zeros is not valid, the IO processor ignores it.
            attitude: shared.attitude.read().unwrap_or_default().map(f32::from_bits),
        }
        .encode(&mut frame);
        frame
    }

    /// The frame that came back in the same transfer.
    pub fn accept(&mut self, shared: &Shared, bytes: &[u8; FRAME_LEN], now: u64) -> Answer {
        let frame = match FromIo::decode(bytes) {
            Ok(frame) => frame,
            Err(DecodeError::Crc) => {
                shared.count.crc.fetch_add(1, Relaxed);
                return Answer::Bad;
            }
            Err(_) => {
                shared.count.no_frame.fetch_add(1, Relaxed);
                return Answer::Bad;
            }
        };
        if self.last_rx == Some(frame.sequence) {
            shared.count.repeated.fetch_add(1, Relaxed);
            return Answer::Repeated;
        }
        self.last_rx = Some(frame.sequence);
        shared.count.good.fetch_add(1, Relaxed);

        let mut words = [0; WORDS];
        for (word, chunk) in words.iter_mut().zip(bytes.as_chunks::<4>().0) {
            *word = u32::from_le_bytes(*chunk);
        }
        shared.rx.write(&words);
        shared.rx_us.store(now, Relaxed);
        shared.heard.store(self.sequence.wrapping_sub(frame.last_good_sequence) < HEARD_LIMIT, Relaxed);
        self.sync.answer(shared, &frame, now);
        Answer::New
    }

    /// The request in the next frame, for tests.
    #[must_use]
    pub const fn current_request(&self) -> Option<Request> {
        self.sync.current()
    }
}

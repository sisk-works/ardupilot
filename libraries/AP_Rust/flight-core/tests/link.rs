//! The autopilot side against a small model of the IO processor.
#![allow(clippy::unwrap_used, clippy::indexing_slicing, clippy::arithmetic_side_effects, clippy::panic)]

use flight_core::link::{Answer, Runner, Shared, LINK_LIMIT_US, MAIN_LIMIT_US};
use flight_core::sync::SyncState;
use io_link::frame::{from_io_flags, to_io_flags as to};
use io_link::params::{self, hash_value, save_state, PARAM_COUNT};
use io_link::{ConfigOp, FromIo, ToIo, FRAME_LEN};

/// Answers one frame later, as the real one.
struct Io {
    values: [f32; PARAM_COUNT],
    save: f32,
    refuse: Option<u8>,
    version: f32,
    backup: bool,
    last: Option<ToIo>,
    reply: FromIo,
    writes: u32,
    last_request: (u8, u8, u32),
}

impl Io {
    fn new() -> Self {
        let values = core::array::from_fn(|i| params::info(i as u8).map_or(0.0, |p| p.default));
        let reply = FromIo { last_good_sequence: 0xFF00, ..FromIo::default() };
        Self { values, save: save_state::NOT_SAVED, refuse: None, version: 1.0, backup: false, last: None, reply, writes: 0, last_request: (0, 0, 0) }
    }

    fn transfer(&mut self, tx: &[u8; FRAME_LEN]) -> [u8; FRAME_LEN] {
        let mut rx = [0; FRAME_LEN];
        self.reply.sequence = self.reply.sequence.wrapping_add(1);
        self.reply.flags = if self.backup { from_io_flags::BACKUP_ACTIVE } else { 0 };
        self.reply.encode(&mut rx);
        if let Ok(m) = ToIo::decode(tx) {
            self.reply.last_good_sequence = m.sequence;
            let request = (m.config_op, m.param_index, m.param_value.to_bits());
            let new = request != self.last_request;
            self.last_request = request;
            let i = usize::from(m.param_index);
            let op = ConfigOp::from_byte(m.config_op);
            if op == ConfigOp::Write && new && m.flags & to::ARMED == 0 && !self.backup {
                if m.param_index == params::SAVE {
                    self.save = save_state::SAVED;
                } else if self.refuse != Some(m.param_index) && params::is_valid(m.param_index, m.param_value) && self.values[i] != m.param_value {
                    self.values[i] = m.param_value;
                    self.save = save_state::NOT_SAVED;
                    self.writes += 1;
                }
            }
            if op != ConfigOp::None {
                self.reply.param_index = m.param_index;
                self.reply.param_value = match m.param_index {
                    params::SAVE => self.save,
                    params::HASH => hash_value(&self.values),
                    params::FORMAT => self.version,
                    _ => self.values[i],
                };
            }
            self.last = Some(m);
        }
        rx
    }
}

struct Bench {
    shared: Shared,
    runner: Runner,
    io: Io,
    now: u64,
}

impl Bench {
    fn new() -> Self {
        Self { shared: Shared::default(), runner: Runner::default(), io: Io::new(), now: 1_000_000 }
    }

    /// `lose`: true for a frame that is damaged in both directions
    fn run(&mut self, ms: u32, mut lose: impl FnMut(u32) -> bool) {
        for n in 0..ms {
            self.now += 1000;
            self.shared.main_loop_ran(self.now);
            let mut tx = self.runner.prepare(&self.shared, self.now);
            let lost = lose(n);
            if lost {
                tx[20] ^= 0x40;
            }
            let mut rx = self.io.transfer(&tx);
            if lost {
                rx[50] ^= 1;
            }
            self.runner.accept(&self.shared, &rx, self.now);
        }
    }
}

#[test]
fn outputs_and_flags_arrive() {
    let mut b = Bench::new();
    b.shared.set_servo(0, 1100);
    b.shared.set_servo(15, 1900);
    b.shared.set_servo(16, 1);
    b.shared.set_rate(3, 300);
    b.shared.set_attitude([0.5, -0.5, 0.5, 0.5]);
    b.shared.set_flags(to::OUTPUTS_ENABLED | to::BACKUP_PERMITTED);
    b.run(2, |_| false);
    let m = b.io.last.unwrap();
    assert_eq!((m.servo_us[0], m.servo_us[1], m.servo_us[15], m.rate_hz[3]), (1100, 0, 1900, 300));
    assert_eq!(m.attitude, [0.5, -0.5, 0.5, 0.5]);
    // no backup before the parameters are checked
    assert_eq!(m.flags, to::OUTPUTS_ENABLED);
}

#[test]
fn parameters_are_written_checked_and_saved() {
    for loss in [0, 3, 7] {
        let mut b = Bench::new();
        b.shared.set_flags(to::BACKUP_PERMITTED);
        let commit = |b: &mut Bench, trim: f32| {
            assert!(b.shared.table_set(params::SERVO_BASE + 2, trim));
            b.shared.table_commit();
            b.run(2500, |n| loss != 0 && n % loss == 0);
        };
        commit(&mut b, 1480.0);
        assert_eq!(b.io.values[usize::from(params::SERVO_BASE) + 2], 1480.0);
        let s = b.shared.status(b.now);
        assert_eq!((s.sync_state, s.saved, s.good), (SyncState::Ready, true, true));
        assert_ne!(b.io.last.unwrap().flags & to::BACKUP_PERMITTED, 0);
        assert_eq!(b.io.writes, 1);
        commit(&mut b, 1510.0);
        let s = b.shared.status(b.now);
        assert_eq!((s.sync_state, s.saved, b.io.writes), (SyncState::Ready, true, 2));
        // the same values again are no work
        assert!(b.shared.table_set(params::SERVO_BASE + 2, 1510.0));
        b.shared.table_commit();
        b.run(1, |_| false);
        assert_eq!(b.shared.status(b.now).sync_state, SyncState::Ready);
    }
}

#[test]
fn values_out_of_range_do_not_go_out() {
    let b = Bench::new();
    for (index, value) in [(params::FORMAT, 1.0), (params::GLIDE_SPEED, 1000.0), (params::GLIDE_SPEED, f32::NAN), (60, 0.0), (params::HASH, 1.0)] {
        assert!(!b.shared.table_set(index, value), "{index} {value}");
    }
}

#[test]
fn minus_zero_is_zero() {
    let mut b = Bench::new();
    assert!(b.shared.table_set(params::IMU_ROLL, -0.0));
    b.shared.table_commit();
    b.run(500, |_| false);
    assert_eq!(b.shared.status(b.now).sync_state, SyncState::Ready);
}

#[test]
fn a_refused_parameter_stops_the_backup_and_has_its_number() {
    let mut b = Bench::new();
    b.io.refuse = Some(params::ROLL_P);
    b.shared.set_flags(to::BACKUP_PERMITTED);
    b.shared.table_set(params::ROLL_P, 1.25);
    b.shared.table_commit();
    b.run(900, |_| false);
    let s = b.shared.status(b.now);
    assert_eq!((s.sync_state, s.sync_index), (SyncState::Refused, params::ROLL_P));
    assert_eq!(b.io.last.unwrap().flags & to::BACKUP_PERMITTED, 0);
    // a later attempt is good
    b.io.refuse = None;
    b.run(3000, |_| false);
    assert_eq!(b.shared.status(b.now).sync_state, SyncState::Ready);
}

#[test]
fn another_table_version_is_not_used() {
    let mut b = Bench::new();
    b.io.version = 2.0;
    b.shared.table_commit();
    b.run(1500, |_| false);
    assert_eq!(b.shared.status(b.now).sync_state, SyncState::WrongVersion);
    assert_eq!(b.io.writes, 0);
}

#[test]
fn an_io_processor_that_starts_again_gets_its_parameters() {
    let mut b = Bench::new();
    b.shared.set_flags(to::BACKUP_PERMITTED);
    b.shared.table_set(params::ROLL_P, 1.25);
    b.shared.table_commit();
    b.run(2500, |_| false);
    b.io = Io::new();
    b.run(4000, |_| false);
    assert_eq!(b.io.values[usize::from(params::ROLL_P)], 1.25);
    assert_eq!((b.shared.status(b.now).sync_state, b.shared.status(b.now).saved), (SyncState::Ready, true));
    // the same in flight: no writes, but the permission stays
    b.shared.set_flags(to::ARMED | to::BACKUP_PERMITTED);
    b.io = Io::new();
    b.run(4000, |_| false);
    assert_eq!(b.io.writes, 0);
    assert_eq!(b.shared.status(b.now).sync_state, SyncState::Working);
    assert_ne!(b.io.last.unwrap().flags & to::BACKUP_PERMITTED, 0);
}

#[test]
fn no_valid_frame_when_the_main_loop_stops_in_flight() {
    let mut b = Bench::new();
    b.shared.set_flags(to::ARMED);
    b.run(10, |_| false);
    let stop = b.now;
    let mut last_good = 0;
    for ms in 1..=300u64 {
        let now = stop + ms * 1000;
        if ToIo::decode(&b.runner.prepare(&b.shared, now)).is_ok() {
            last_good = ms * 1000;
        }
    }
    assert_eq!(last_good, MAIN_LIMIT_US);
    // disarmed there is nothing to rescue
    b.shared.set_flags(0);
    assert!(ToIo::decode(&b.runner.prepare(&b.shared, stop + 400_000)).is_ok());
    b.shared.set_flags(to::ARMED);
    b.shared.main_loop_ran(stop + 500_000);
    assert!(ToIo::decode(&b.runner.prepare(&b.shared, stop + 500_500)).is_ok());
    assert_eq!(b.shared.status(stop).silent, 200);
}

#[test]
fn stale_and_repeated_data_is_known() {
    let mut b = Bench::new();
    b.run(5, |_| false);
    assert!(b.shared.fresh_frame(b.now + LINK_LIMIT_US - 1).is_some());
    assert!(b.shared.fresh_frame(b.now + LINK_LIMIT_US).is_none());
    // the SPI hardware of a stopped IO processor gives the same frame again
    let mut rx = [0; FRAME_LEN];
    FromIo { sequence: 9999, ..FromIo::default() }.encode(&mut rx);
    assert_eq!(b.runner.accept(&b.shared, &rx, b.now), Answer::New);
    for ms in 1..100 {
        assert_eq!(b.runner.accept(&b.shared, &rx, b.now + ms * 1000), Answer::Repeated);
    }
    assert!(!b.shared.status(b.now + 99_000).good);
    assert_eq!(b.runner.accept(&b.shared, &[0; FRAME_LEN], b.now), Answer::Bad);
    assert_eq!(b.runner.accept(&b.shared, &[0xFF; FRAME_LEN], b.now), Answer::Bad);
    assert_eq!((b.shared.status(b.now).no_frame, b.shared.status(b.now).repeated), (2, 99));
}

#[test]
fn random_bytes_are_never_data() {
    let mut b = Bench::new();
    b.run(3, |_| false);
    let before = b.shared.last_frame(b.now).unwrap().0;
    let mut seed = 0x1234_5678_9ABC_DEF1u64;
    let mut byte = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 24) as u8
    };
    let mut good = [0; FRAME_LEN];
    FromIo { sequence: 500, ..FromIo::default() }.encode(&mut good);
    for n in 0..2_000_000u32 {
        let mut bytes = good;
        if n % 2 == 0 {
            bytes = core::array::from_fn(|_| byte());
            bytes[0] = 0x5A;
            bytes[1] = 1;
        } else {
            // one to four damaged bytes
            for _ in 0..=byte() % 4 {
                bytes[usize::from(byte()) % FRAME_LEN] ^= byte() | 1;
            }
            if bytes == good {
                continue;
            }
        }
        assert_eq!(b.runner.accept(&b.shared, &bytes, b.now), Answer::Bad);
    }
    assert_eq!(b.shared.last_frame(b.now).unwrap().0, before);
}

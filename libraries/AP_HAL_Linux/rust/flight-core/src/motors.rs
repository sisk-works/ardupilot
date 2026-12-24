//! Motor commands on the bus of the motor controllers.
//!
//! The IO processor sends commands on the same bus when it flies the
//! aircraft. Two senders at the same time are not permitted:
//!
//! - The IO processor says that it flies: no commands from here.
//! - The link is lost: silence for 250 ms, so that the IO processor can start.
//!   While it sends commands they come in here, and the silence goes on. When
//!   nothing comes, the IO processor is dead and the commands start again.
//!
//! A command that the main loop did not renew in 100 ms becomes zero current.

use crate::age;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering::Relaxed};
use vesc_can::codec::Frame;
use vesc_can::motor::Command;

pub const MOTORS: usize = 12;

/// Age at which a command does not count.
pub const COMMAND_LIMIT_US: u64 = 100_000;
/// Silence after the link is lost.
pub const LOST_SILENCE_US: u64 = 250_000;
/// Silence after a command of another node.
pub const FOREIGN_SILENCE_US: u64 = 500_000;

/// What we know about the IO processor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Link {
    /// The board has no IO processor
    None,
    Good {
        backup_active: bool,
    },
    Lost,
}

/// How a throttle of -1 to 1 becomes a command.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Part of the full voltage
    #[default]
    Duty = 0,
    /// Part of `scale` in A
    Current = 1,
    /// Part of `scale` in electrical rpm
    Erpm = 3,
    /// Part of the maximum current that is set in the motor controller
    CurrentRel = 10,
}

impl Mode {
    #[must_use]
    pub const fn from_byte(byte: u8) -> Self {
        match byte {
            1 => Self::Current,
            3 => Self::Erpm,
            10 => Self::CurrentRel,
            _ => Self::Duty,
        }
    }
}

/// Why no commands go out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Sender {
    /// We send
    Us = 0,
    /// The IO processor flies
    Backup = 1,
    /// The link is lost, or another node sends commands
    Wait = 2,
}

/// The main loop writes the commands, the CAN thread sends them.
#[derive(Debug, Default)]
pub struct Motors {
    /// CAN ID of each motor, 255 = no motor
    id: [AtomicU8; MOTORS],
    count: AtomicU8,
    value: [AtomicU32; MOTORS],
    armed: AtomicBool,
    set_us: AtomicU64,
    mode: AtomicU8,
    scale: AtomicU32,
    foreign_us: AtomicU64,
    lost_us: AtomicU64,
}

/// Commands 0 to 4 and 10 to 13 move a motor: duty, current, brake, speed,
/// position, relative current and brake, hand brake.
const fn is_motor_command(cmd: u8) -> bool {
    matches!(cmd, 0..=4 | 10..=13)
}

impl Motors {
    /// `ids`: CAN ID of motor 1, 2, ... More than [`MOTORS`] are not used.
    pub fn configure(&self, mode: Mode, scale: f32, ids: &[u8]) {
        self.mode.store(mode as u8, Relaxed);
        self.scale.store(scale.to_bits(), Relaxed);
        self.id.iter().zip(ids).for_each(|(place, id)| place.store(*id, Relaxed));
        self.count.store(u8::try_from(ids.len().min(MOTORS)).unwrap_or(0), Relaxed);
    }

    /// Throttle of each motor, -1 to 1. Call it in each run of the main loop.
    pub fn set(&self, values: &[f32], armed: bool, now: u64) {
        self.value.iter().zip(values).for_each(|(place, value)| place.store(value.to_bits(), Relaxed));
        self.armed.store(armed, Relaxed);
        self.set_us.store(now, Relaxed);
    }

    /// A frame from another node.
    pub fn on_frame(&self, frame: &Frame, now: u64) {
        let count = usize::from(self.count.load(Relaxed));
        let ours = self.id.iter().take(count).any(|id| id.load(Relaxed) == frame.id());
        if ours && frame.cmd().is_some_and(is_motor_command) {
            self.foreign_us.store(now.max(1), Relaxed);
        }
    }

    /// Who may send now. Call it in each cycle of the CAN thread.
    #[must_use]
    pub fn sender(&self, link: Link, now: u64) -> Sender {
        let foreign = self.foreign_us.load(Relaxed);
        let other = foreign != 0 && age(now, foreign) < FOREIGN_SILENCE_US;
        match link {
            Link::Good { backup_active } => {
                self.lost_us.store(0, Relaxed);
                if backup_active {
                    Sender::Backup
                } else {
                    Sender::Us
                }
            }
            Link::None if other => Sender::Wait,
            Link::None => Sender::Us,
            Link::Lost => {
                let since = match self.lost_us.load(Relaxed) {
                    0 => now.max(1),
                    since => since,
                };
                self.lost_us.store(since, Relaxed);
                if other || age(now, since) < LOST_SILENCE_US {
                    Sender::Wait
                } else {
                    Sender::Us
                }
            }
        }
    }

    /// The frame for motor `n`, from 0. `None` when there is no such motor.
    #[must_use]
    pub fn frame(&self, n: u8, now: u64) -> Option<Frame> {
        if n >= self.count.load(Relaxed) {
            return None;
        }
        let id = self.id.get(usize::from(n))?.load(Relaxed);
        let value = f32::from_bits(self.value.get(usize::from(n))?.load(Relaxed));
        let live = self.armed.load(Relaxed) && age(now, self.set_us.load(Relaxed)) < COMMAND_LIMIT_US;
        // Zero throttle is zero current: the motor is free and does not brake.
        if !live || !value.is_finite() || value == 0.0 {
            return Some(Command::Current(0.0).frame(id));
        }
        let value = value.clamp(-1.0, 1.0);
        let scaled = value * f32::from_bits(self.scale.load(Relaxed));
        let command = match Mode::from_byte(self.mode.load(Relaxed)) {
            Mode::Duty => Command::Duty(value),
            Mode::CurrentRel => Command::CurrentRel(value),
            Mode::Current => Command::Current(scaled),
            Mode::Erpm => Command::Erpm(scaled),
        };
        Some(command.frame(id))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GOOD: Link = Link::Good { backup_active: false };
    const BACKUP: Link = Link::Good { backup_active: true };

    fn motors() -> Motors {
        let m = Motors::default();
        m.configure(Mode::Duty, 0.0, &[7, 9]);
        m
    }

    #[test]
    fn a_command_ends_when_the_main_loop_stops() {
        let m = motors();
        m.set(&[0.5, -2.0], true, 1_000_000);
        let f = m.frame(0, 1_050_000).unwrap();
        assert_eq!((f.eid(), f.payload()), (7, &50_000i32.to_be_bytes()[..]));
        assert_eq!(m.frame(1, 1_050_000).unwrap().payload(), (-100_000i32).to_be_bytes());
        assert_eq!(m.frame(2, 1_050_000), None);
        let f = m.frame(0, 1_100_000).unwrap();
        assert_eq!((f.eid(), f.payload()), (0x107, &[0; 4][..]));
    }

    #[test]
    fn disarmed_or_bad_values_give_zero_current() {
        let m = motors();
        m.set(&[0.5, f32::NAN], false, 10);
        assert_eq!(m.frame(0, 20).unwrap().eid(), 0x107);
        m.set(&[0.0, f32::NAN], true, 10);
        assert_eq!((m.frame(0, 20).unwrap().eid(), m.frame(1, 20).unwrap().eid()), (0x107, 0x109));
    }

    #[test]
    fn modes_have_their_scale() {
        for (mode, eid, value) in [(Mode::Current, 0x107, 40_000), (Mode::Erpm, 0x307, 40), (Mode::CurrentRel, 0xA07, 50_000)] {
            let m = motors();
            m.configure(mode, 80.0, &[7]);
            m.set(&[0.5], true, 10);
            let f = m.frame(0, 20).unwrap();
            assert_eq!((f.eid(), f.payload()), (eid, &i32::to_be_bytes(value)[..]));
            assert_eq!(m.frame(1, 20), None);
        }
    }

    #[test]
    fn the_backup_has_the_bus_alone() {
        let m = motors();
        assert_eq!(m.sender(GOOD, 1_000), Sender::Us);
        assert_eq!(m.sender(BACKUP, 2_000), Sender::Backup);
        assert_eq!(m.sender(GOOD, 3_000), Sender::Us);
        // the link is lost, the IO processor starts to send after 150 ms
        let mut now = 10_000;
        while now < 5_000_000 {
            if now > 160_000 {
                m.on_frame(&Frame::new(0, 7).bytes(&[0; 4]), now);
            }
            assert_eq!(m.sender(Link::Lost, now), Sender::Wait, "{now}");
            now += 20_000;
        }
        // it stops and the link is good again
        assert_eq!(m.sender(GOOD, now), Sender::Us);
    }

    #[test]
    fn a_dead_io_processor_does_not_stop_the_motors() {
        let m = motors();
        assert_eq!(m.sender(Link::Lost, 1_000), Sender::Wait);
        // status frames and commands to other nodes are not motor commands for us
        m.on_frame(&Frame::new(9, 7).bytes(&[0; 8]), 200_000);
        m.on_frame(&Frame::new(0, 8).bytes(&[0; 4]), 200_000);
        assert_eq!(m.sender(Link::Lost, 250_000), Sender::Wait);
        assert_eq!(m.sender(Link::Lost, 251_000), Sender::Us);
        assert_eq!(m.sender(Link::None, 251_000), Sender::Us);
        m.on_frame(&Frame::new(1, 9).bytes(&[0; 4]), 300_000);
        assert_eq!(m.sender(Link::None, 301_000), Sender::Wait);
        assert_eq!(m.sender(Link::None, 800_000), Sender::Us);
    }
}

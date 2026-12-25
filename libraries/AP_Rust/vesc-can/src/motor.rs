//! Motor controllers: commands and status frames 1, 4 and 5

use crate::{age, cmd, Frame, MOTOR_MAX, PACK_ID_FIRST};

/// A command to one motor controller. A value that is not a number becomes zero current: the motor is free.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Command {
    /// -1 to 1
    Duty(f32),
    /// A
    Current(f32),
    /// Part of the maximum current, -1 to 1
    CurrentRel(f32),
    /// A, positive
    Brake(f32),
    /// Electrical rpm
    Erpm(f32),
}

impl Command {
    #[must_use]
    pub fn frame(self, id: u8) -> Frame {
        match self {
            Self::Duty(v) if v.is_finite() => Frame::new(cmd::SET_DUTY, id).i32(v.clamp(-1.0, 1.0), 1e5),
            Self::Current(v) if v.is_finite() => Frame::new(cmd::SET_CURRENT, id).i32(v, 1e3),
            Self::CurrentRel(v) if v.is_finite() => Frame::new(cmd::SET_CURRENT_REL, id).i32(v.clamp(-1.0, 1.0), 1e5),
            Self::Brake(v) if v.is_finite() => Frame::new(cmd::SET_CURRENT_BRAKE, id).i32(v.max(0.0), 1e3),
            Self::Erpm(v) if v.is_finite() => Frame::new(cmd::SET_RPM, id).i32(v, 1.0),
            _ => Frame::new(cmd::SET_CURRENT, id).i32(0.0, 1e3),
        }
    }
}

/// Last known values of one motor controller. `t_*` is the time of the last frame of that kind.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Motor {
    pub id: u8,
    pub t_status: Option<u32>,
    pub erpm: i32,
    pub current: f32,
    pub duty: f32,
    pub t_status4: Option<u32>,
    pub temp_fet: f32,
    pub temp_motor: f32,
    pub current_in: f32,
    pub t_status5: Option<u32>,
    pub tacho: i32,
    pub v_in: f32,
}

impl Motor {
    /// True when any status frame came in the last `max_ms`
    #[must_use]
    pub fn alive(&self, now: u32, max_ms: u32) -> bool {
        [self.t_status, self.t_status4, self.t_status5].iter().flatten().any(|t| age(now, *t) < max_ms)
    }
}

/// Table of the motor controllers on one bus. A silent entry is used again for a new ID.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Motors {
    slot: [Option<Motor>; MOTOR_MAX],
}

/// A slot of a silent controller can go to another one after this time
const REUSE_MS: u32 = 5000;

impl Motors {
    pub fn iter(&self) -> impl Iterator<Item = &Motor> {
        self.slot.iter().flatten()
    }

    #[must_use]
    pub fn get(&self, id: u8) -> Option<&Motor> {
        self.iter().find(|m| m.id == id)
    }

    fn entry(&mut self, id: u8, now: u32) -> Option<&mut Motor> {
        let k = self
            .slot
            .iter()
            .position(|s| s.is_some_and(|m| m.id == id))
            .or_else(|| self.slot.iter().position(|s| s.is_none_or(|m| !m.alive(now, REUSE_MS))))?;
        let s = self.slot.get_mut(k)?;
        if s.is_none_or(|m| m.id != id) {
            *s = Some(Motor { id, ..Motor::default() });
        }
        s.as_mut()
    }

    /// Takes a status frame. False: the frame is not a complete status frame of a motor controller.
    pub fn receive(&mut self, f: &Frame, now: u32) -> bool {
        self.decode(f, now).is_some()
    }

    fn decode(&mut self, f: &Frame, now: u32) -> Option<()> {
        let mut r = f.reader();
        if f.id() >= PACK_ID_FIRST {
            return None;
        }
        match f.cmd()? {
            cmd::STATUS => {
                let (erpm, i, d) = (r.i32()?, r.i16()?, r.i16()?);
                let m = self.entry(f.id(), now)?;
                (m.erpm, m.current, m.duty, m.t_status) = (erpm, f32::from(i) * 0.1, f32::from(d) * 0.001, Some(now));
            }
            cmd::STATUS_4 => {
                let (tf, tm, i) = (r.i16()?, r.i16()?, r.i16()?);
                let m = self.entry(f.id(), now)?;
                (m.temp_fet, m.temp_motor, m.current_in, m.t_status4) = (f32::from(tf) * 0.1, f32::from(tm) * 0.1, f32::from(i) * 0.1, Some(now));
            }
            cmd::STATUS_5 => {
                let (t, v) = (r.i32()?, r.i16()?);
                let m = self.entry(f.id(), now)?;
                (m.tacho, m.v_in, m.t_status5) = (t, f32::from(v) * 0.1, Some(now));
            }
            _ => return None,
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_have_the_vesc_scale() {
        let f = Command::Current(-12.5).frame(7);
        assert_eq!((f.eid(), f.payload()), (0x107, &(-12500i32).to_be_bytes()[..]));
        assert_eq!(Command::Duty(2.0).frame(1).payload(), 100_000i32.to_be_bytes());
        assert_eq!(Command::Erpm(31_000.0).frame(1).eid(), 0x301);
        assert_eq!(Command::CurrentRel(0.5).frame(1).payload(), 50_000i32.to_be_bytes());
    }

    #[test]
    fn not_a_number_makes_the_motor_free() {
        for c in [Command::Duty(f32::NAN), Command::Erpm(f32::INFINITY), Command::Brake(f32::NAN), Command::Current(f32::NEG_INFINITY)] {
            assert_eq!((c.frame(3).eid(), c.frame(3).payload()), (0x103, &[0u8; 4][..]));
        }
    }

    #[test]
    fn short_frames_change_nothing() {
        let mut m = Motors::default();
        assert!(!m.receive(&Frame::received(0x901, &[1, 2, 3, 4, 5]).unwrap(), 0));
        assert_eq!(m, Motors::default());
    }

    #[test]
    fn a_full_table_takes_a_new_motor_only_after_silence() {
        let mut m = Motors::default();
        let status = |id: u8| Frame::new(cmd::STATUS, id).bytes(&[0, 0, 0x10, 0, 0, 10, 0, 100]);
        for id in 0..12 {
            assert!(m.receive(&status(id), 100));
        }
        assert!(!m.receive(&status(20), 200));
        assert!(m.receive(&status(20), 100 + REUSE_MS));
        assert_eq!(m.get(20).unwrap().erpm, 4096);
        assert_eq!(m.iter().count(), 12);
    }
}

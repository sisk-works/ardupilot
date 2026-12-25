//! The two frames of the link.

use crate::bytes::{Reader, Writer};
use crate::crc::crc32;

/// Length of each frame in bytes, CRC included.
pub const FRAME_LEN: usize = 96;
const BODY_LEN: usize = 92;
/// Number of servo outputs.
pub const SERVO_COUNT: usize = 16;
/// Number of RC channels.
pub const RC_CHANNEL_COUNT: usize = 16;
/// Number of servo timer groups.
pub const RATE_GROUP_COUNT: usize = 4;

/// First byte of a frame from Linux to the IO processor.
pub const MAGIC_TO_IO: u8 = 0xA5;
/// First byte of a frame from the IO processor to Linux.
pub const MAGIC_FROM_IO: u8 = 0x5A;
/// Protocol version.
pub const VERSION: u8 = 1;

/// Flags of the frame from Linux to the IO processor.
pub mod to_io_flags {
    /// The vehicle is armed.
    pub const ARMED: u16 = 1 << 0;
    /// The servo outputs may be on.
    pub const OUTPUTS_ENABLED: u16 = 1 << 1;
    /// The IO processor may fly the aircraft when the link stops.
    pub const BACKUP_PERMITTED: u16 = 1 << 2;
    /// The IMU heater may be on.
    pub const HEATER_ENABLE: u16 = 1 << 3;
    /// Linux asks to release the safety without the switch.
    pub const SAFETY_OFF_REQUEST: u16 = 1 << 4;
    /// Flight termination.
    pub const FLIGHT_TERMINATION: u16 = 1 << 5;
}

/// Flags of the frame from the IO processor to Linux.
pub mod from_io_flags {
    /// The RC data is valid.
    pub const RC_VALID: u16 = 1 << 0;
    /// The receiver is in failsafe, or RC frames stopped.
    pub const RC_FAILSAFE: u16 = 1 << 1;
    /// The safety is off, so outputs are possible.
    pub const SAFETY_OFF: u16 = 1 << 2;
    /// The IO processor flies the aircraft.
    pub const BACKUP_ACTIVE: u16 = 1 << 3;
    /// IMU C gives new data.
    pub const IMU_C_GOOD: u16 = 1 << 4;
    /// Barometer B gives new data.
    pub const BARO_B_GOOD: u16 = 1 << 5;
    /// The last reset came from a watchdog or from a software fault.
    pub const WATCHDOG_RESET: u16 = 1 << 6;
    /// CAN 1 is in error passive or bus-off state.
    pub const CAN1_ERROR: u16 = 1 << 7;
    /// CAN 2 is in error passive or bus-off state.
    pub const CAN2_ERROR: u16 = 1 << 8;
}

/// Why a frame was not accepted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DecodeError {
    /// The buffer does not have [`FRAME_LEN`] bytes.
    Length,
    /// The first byte is wrong.
    Magic,
    /// The protocol version is not [`VERSION`].
    Version,
    /// The CRC does not agree with the data.
    Crc,
}

/// Configuration opcode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfigOp {
    /// No request.
    None,
    /// Write a parameter.
    Write,
    /// Read a parameter.
    Read,
    /// Unknown opcode. The IO processor ignores the request.
    Unknown(u8),
}

impl ConfigOp {
    /// Opcode from its byte.
    #[must_use]
    pub const fn from_byte(byte: u8) -> Self {
        match byte {
            0 => Self::None,
            1 => Self::Write,
            2 => Self::Read,
            other => Self::Unknown(other),
        }
    }

    /// Byte of the opcode.
    #[must_use]
    pub const fn to_byte(self) -> u8 {
        match self {
            Self::None => 0,
            Self::Write => 1,
            Self::Read => 2,
            Self::Unknown(other) => other,
        }
    }
}

/// Data from Linux to the IO processor.
#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(C)]
pub struct ToIo {
    /// Counts up by one for each frame. A frame with the same number as the
    /// last one does not count as a sign of life.
    pub sequence: u16,
    /// See [`to_io_flags`].
    pub flags: u16,
    /// Configuration opcode, see [`ConfigOp`].
    pub config_op: u8,
    /// Parameter index, see [`crate::params`].
    pub param_index: u8,
    /// Parameter value for a write.
    pub param_value: f32,
    /// Servo pulses in microseconds, 0 = no pulse.
    pub servo_us: [u16; SERVO_COUNT],
    /// Pulse rate of servo 1 to 4, 5 to 8, 9 to 12, 13 to 16, in Hz.
    pub rate_hz: [u16; RATE_GROUP_COUNT],
    /// Attitude, body to earth (north, east, down), w x y z.
    pub attitude: [f32; 4],
}

impl Default for ToIo {
    fn default() -> Self {
        Self {
            sequence: 0,
            flags: 0,
            config_op: 0,
            param_index: 0,
            param_value: 0.0,
            servo_us: [0; SERVO_COUNT],
            rate_hz: [50; RATE_GROUP_COUNT],
            attitude: [1.0, 0.0, 0.0, 0.0],
        }
    }
}

/// Data from the IO processor to Linux.
#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(C)]
pub struct FromIo {
    /// Counts up by one for each new frame. If it stands still, the IO
    /// processor stopped and only its SPI hardware answers.
    pub sequence: u16,
    /// Sequence of the last good frame from Linux.
    pub last_good_sequence: u16,
    /// See [`from_io_flags`].
    pub flags: u16,
    /// Number of bad frames, wraps.
    pub bad_frames: u8,
    /// Index of the parameter in the answer.
    pub param_index: u8,
    /// Value of the parameter in the answer.
    pub param_value: f32,
    /// RC channels in microseconds.
    pub rc_us: [u16; RC_CHANNEL_COUNT],
    /// RC link quality, 0 to 100, 255 = unknown.
    pub rc_link_quality: u8,
    /// Temperature of IMU C, degrees C.
    pub imu_temperature_c: i8,
    /// Main input, 10 mV per count.
    pub main_input_10mv: u16,
    /// Backup input, 10 mV per count.
    pub backup_input_10mv: u16,
    /// 5 V rail, mV.
    pub rail_5v_mv: u16,
    /// Servo rail, mV.
    pub servo_rail_mv: u16,
    /// Time of the IMU C sample, microseconds of the IO processor, wraps.
    pub imu_time_us: u32,
    /// Gyro x, y, z, 2000 deg/s full scale.
    pub gyro: [i16; 3],
    /// Accelerometer x, y, z, 16 g full scale.
    pub accel: [i16; 3],
    /// Barometer B, Pa.
    pub baro_pa: f32,
    /// Barometer B temperature, 0.01 degrees C.
    pub baro_temperature_cc: i16,
    /// Time since the start of the IO processor, ms, wraps.
    pub uptime_ms: u32,
}

impl Default for FromIo {
    fn default() -> Self {
        Self {
            sequence: 0,
            last_good_sequence: 0,
            flags: 0,
            bad_frames: 0,
            param_index: crate::params::NO_ANSWER,
            param_value: 0.0,
            rc_us: [0; RC_CHANNEL_COUNT],
            rc_link_quality: 255,
            imu_temperature_c: 0,
            main_input_10mv: 0,
            backup_input_10mv: 0,
            rail_5v_mv: 0,
            servo_rail_mv: 0,
            imu_time_us: 0,
            gyro: [0; 3],
            accel: [0; 3],
            baro_pa: 0.0,
            baro_temperature_cc: 0,
            uptime_ms: 0,
        }
    }
}

fn seal(frame: &mut [u8; FRAME_LEN]) {
    if let Some((body, crc)) = frame.split_first_chunk_mut::<BODY_LEN>() {
        let value = crc32(body);
        Writer::new(crc).u32(value);
    }
}

/// Checks length, magic, version and CRC, in this order.
fn check(frame: &[u8], magic: u8) -> Result<&[u8; BODY_LEN], DecodeError> {
    let frame: &[u8; FRAME_LEN] = frame.try_into().map_err(|_| DecodeError::Length)?;
    let (body, tail) = frame.split_first_chunk::<BODY_LEN>().ok_or(DecodeError::Length)?;
    let mut reader = Reader::new(body);
    if reader.u8() != magic {
        return Err(DecodeError::Magic);
    }
    if reader.u8() != VERSION {
        return Err(DecodeError::Version);
    }
    if Reader::new(tail).u32() != crc32(body) {
        return Err(DecodeError::Crc);
    }
    Ok(body)
}

impl ToIo {
    /// Writes the frame with its CRC. The reserved bytes are 0.
    pub fn encode(&self, frame: &mut [u8; FRAME_LEN]) {
        *frame = [0; FRAME_LEN];
        let mut w = Writer::new(frame);
        w.u8(MAGIC_TO_IO);
        w.u8(VERSION);
        w.u16(self.sequence);
        w.u16(self.flags);
        w.u8(self.config_op);
        w.u8(self.param_index);
        w.f32(self.param_value);
        for servo in self.servo_us {
            w.u16(servo);
        }
        for rate in self.rate_hz {
            w.u16(rate);
        }
        for element in self.attitude {
            w.f32(element);
        }
        seal(frame);
    }

    /// Reads a frame. The reserved bytes are not checked.
    ///
    /// # Errors
    /// [`DecodeError`] when length, magic, version or CRC is wrong.
    pub fn decode(frame: &[u8]) -> Result<Self, DecodeError> {
        let mut r = Reader::new(check(frame, MAGIC_TO_IO)?);
        let _magic_and_version: [u8; 2] = r.take();
        // Rust evaluates struct fields in the written order.
        Ok(Self {
            sequence: r.u16(),
            flags: r.u16(),
            config_op: r.u8(),
            param_index: r.u8(),
            param_value: r.f32(),
            servo_us: core::array::from_fn(|_| r.u16()),
            rate_hz: core::array::from_fn(|_| r.u16()),
            attitude: core::array::from_fn(|_| r.f32()),
        })
    }

    /// True when all bits of `mask` are set.
    #[must_use]
    pub const fn has(&self, mask: u16) -> bool {
        self.flags & mask == mask
    }
}

impl FromIo {
    /// Writes the frame with its CRC. The reserved bytes are 0.
    pub fn encode(&self, frame: &mut [u8; FRAME_LEN]) {
        *frame = [0; FRAME_LEN];
        let mut w = Writer::new(frame);
        w.u8(MAGIC_FROM_IO);
        w.u8(VERSION);
        w.u16(self.sequence);
        w.u16(self.last_good_sequence);
        w.u16(self.flags);
        w.u8(self.bad_frames);
        w.u8(self.param_index);
        w.f32(self.param_value);
        for channel in self.rc_us {
            w.u16(channel);
        }
        w.u8(self.rc_link_quality);
        w.put(self.imu_temperature_c.to_le_bytes());
        w.u16(self.main_input_10mv);
        w.u16(self.backup_input_10mv);
        w.u16(self.rail_5v_mv);
        w.u16(self.servo_rail_mv);
        w.u32(self.imu_time_us);
        for axis in self.gyro {
            w.i16(axis);
        }
        for axis in self.accel {
            w.i16(axis);
        }
        w.f32(self.baro_pa);
        w.i16(self.baro_temperature_cc);
        w.u32(self.uptime_ms);
        seal(frame);
    }

    /// Reads a frame. The reserved bytes are not checked.
    ///
    /// # Errors
    /// [`DecodeError`] when length, magic, version or CRC is wrong.
    pub fn decode(frame: &[u8]) -> Result<Self, DecodeError> {
        let mut r = Reader::new(check(frame, MAGIC_FROM_IO)?);
        let _magic_and_version: [u8; 2] = r.take();
        Ok(Self {
            sequence: r.u16(),
            last_good_sequence: r.u16(),
            flags: r.u16(),
            bad_frames: r.u8(),
            param_index: r.u8(),
            param_value: r.f32(),
            rc_us: core::array::from_fn(|_| r.u16()),
            rc_link_quality: r.u8(),
            imu_temperature_c: r.i8(),
            main_input_10mv: r.u16(),
            backup_input_10mv: r.u16(),
            rail_5v_mv: r.u16(),
            servo_rail_mv: r.u16(),
            imu_time_us: r.u32(),
            gyro: core::array::from_fn(|_| r.i16()),
            accel: core::array::from_fn(|_| r.i16()),
            baro_pa: r.f32(),
            baro_temperature_cc: r.i16(),
            uptime_ms: r.u32(),
        })
    }

    /// True when all bits of `mask` are set.
    #[must_use]
    pub const fn has(&self, mask: u16) -> bool {
        self.flags & mask == mask
    }
}

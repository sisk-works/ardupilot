//! Parameter table: index, name, range and default value.
//!
//! Linux writes these values before arming with opcode 1 and reads them with
//! opcode 2. The IO processor refuses a value outside its range and any write
//! while it is armed. Its answer then holds the value that is still active, so
//! Linux must compare the answer with its own value.
//!
//! An index never changes its meaning. New parameters use free indexes.

use crate::crc::Crc32;

/// Version of this table, in parameter [`FORMAT`].
pub const TABLE_VERSION: f32 = 1.0;

/// Number of stored values. Indexes without a name are gaps and hold 0.
pub const PARAM_COUNT: usize = 144;

/// Read only: version of the table.
pub const FORMAT: u8 = 0;
/// Rotation of IMU C to the body, degrees, order yaw, pitch, roll as in
/// ArduPilot `CUST_ROT`. The board rotation is included.
pub const IMU_ROLL: u8 = 1;
/// See [`IMU_ROLL`].
pub const IMU_PITCH: u8 = 2;
/// See [`IMU_ROLL`].
pub const IMU_YAW: u8 = 3;
/// Assumed airspeed in backup control, m/s. Corrects the accelerometer for turns.
pub const GLIDE_SPEED: u8 = 4;
/// Pitch angle for best glide, degrees.
pub const GLIDE_PITCH: u8 = 5;
/// Roll angle to aileron, full deflection per rad.
pub const ROLL_P: u8 = 6;
/// Roll rate to aileron, full deflection per rad/s.
pub const ROLL_D: u8 = 7;
/// Roll integral, full deflection per rad and second.
pub const ROLL_I: u8 = 8;
/// Pitch angle to elevator, full deflection per rad.
pub const PITCH_P: u8 = 9;
/// Pitch rate to elevator, full deflection per rad/s.
pub const PITCH_D: u8 = 10;
/// Pitch integral, full deflection per rad and second.
pub const PITCH_I: u8 = 11;
/// Yaw rate to rudder, full deflection per rad/s.
pub const YAW_D: u8 = 12;
/// Largest aileron command in wings-level mode, 1 = full deflection.
pub const ROLL_LIMIT: u8 = 13;
/// Largest elevator command in wings-level mode, 1 = full deflection.
pub const PITCH_LIMIT: u8 = 14;
/// RC failsafe after this time without a frame, ms.
pub const RC_TIMEOUT: u8 = 15;
/// RC channel for roll, 1 to 16.
pub const RC_ROLL_CHANNEL: u8 = 16;
/// RC channel for pitch, 1 to 16.
pub const RC_PITCH_CHANNEL: u8 = 17;
/// RC channel for throttle, 1 to 16.
pub const RC_THROTTLE_CHANNEL: u8 = 18;
/// RC channel for yaw, 1 to 16.
pub const RC_YAW_CHANNEL: u8 = 19;
/// Reversed RC channels: bit 0 roll, 1 pitch, 2 throttle, 3 yaw.
pub const RC_REVERSE: u8 = 20;
/// RC low end, microseconds.
pub const RC_MIN: u8 = 21;
/// RC centre, microseconds.
pub const RC_TRIM: u8 = 22;
/// RC high end, microseconds.
pub const RC_MAX: u8 = 23;
/// RC dead zone on each side of the centre, microseconds.
pub const RC_DEADZONE: u8 = 24;
/// Receiver protocol: 0 automatic, 1 CRSF, 2 SBUS.
pub const RC_PROTOCOL: u8 = 25;
/// Throttle channel below this value means failsafe, microseconds. 0 = off.
pub const RC_THROTTLE_FAILSAFE: u8 = 26;
/// 1 = a safety switch is installed, so the safety is on after power-on.
/// 0 = no switch: only the request of Linux releases the safety.
pub const SAFETY_SWITCH: u8 = 27;
/// Number of motor VESCs on CAN 2, 0 to 8.
pub const MOTOR_COUNT: u8 = 30;
/// Motor command in backup control: 0 duty cycle, 1 relative current.
pub const MOTOR_MODE: u8 = 31;
/// Command at full throttle, 0 to 1.
pub const MOTOR_MAX: u8 = 32;
/// Rate of the motor commands in backup control, Hz.
pub const MOTOR_RATE: u8 = 33;
/// CAN ID of the first motor VESC. The IDs of the others follow.
pub const MOTOR_ID_FIRST: u8 = 34;
/// Target temperature of IMU C, degrees C.
pub const HEATER_TARGET: u8 = 42;
/// Heater duty per degree.
pub const HEATER_P: u8 = 43;
/// Heater duty per degree and second.
pub const HEATER_I: u8 = 44;
/// Gain of each input in a V-tail or elevon mix.
pub const MIX_GAIN: u8 = 48;
/// Aileron to rudder mix.
pub const RUDDER_MIX: u8 = 49;

/// First servo parameter. Servo n (0 to 15) starts at `SERVO_BASE + n * SERVO_STRIDE`.
pub const SERVO_BASE: u8 = 64;
/// Parameters for each servo.
pub const SERVO_STRIDE: u8 = 5;
/// Offset: function of the output in backup control, see [`servo_function`].
pub const SERVO_FUNCTION: u8 = 0;
/// Offset: lowest pulse, microseconds.
pub const SERVO_MIN: u8 = 1;
/// Offset: centre pulse, microseconds.
pub const SERVO_TRIM: u8 = 2;
/// Offset: highest pulse, microseconds.
pub const SERVO_MAX: u8 = 3;
/// Offset: 1 = reversed.
pub const SERVO_REVERSED: u8 = 4;

/// Not stored. A read gives the low 24 bits of [`hash`], so one read shows
/// that the IO processor holds the same set.
pub const HASH: u8 = 250;
/// Not stored. Write 1 to save the set to flash (only when disarmed).
/// A read gives one of [`save_state`].
pub const SAVE: u8 = 251;
/// Parameter index in the answer before the first request.
pub const NO_ANSWER: u8 = 255;

/// Functions of a servo output in backup control.
pub mod servo_function {
    /// Keep the last pulse from Linux.
    pub const HOLD: u8 = 0;
    /// Aileron.
    pub const AILERON: u8 = 1;
    /// Elevator.
    pub const ELEVATOR: u8 = 2;
    /// Rudder.
    pub const RUDDER: u8 = 3;
    /// Motor controller with a pulse input. Minimum = motor stop.
    pub const THROTTLE: u8 = 4;
    /// V-tail, left.
    pub const VTAIL_LEFT: u8 = 5;
    /// V-tail, right.
    pub const VTAIL_RIGHT: u8 = 6;
    /// Elevon, left.
    pub const ELEVON_LEFT: u8 = 7;
    /// Elevon, right.
    pub const ELEVON_RIGHT: u8 = 8;
    /// Go to the centre pulse, for example flaps up.
    pub const TRIM: u8 = 9;
    /// No pulse.
    pub const OFF: u8 = 10;
}

/// Values of parameter [`SAVE`].
pub mod save_state {
    /// The set in RAM is not in flash.
    pub const NOT_SAVED: f32 = 0.0;
    /// The set in RAM is in flash.
    pub const SAVED: f32 = 1.0;
    /// The flash write runs.
    pub const BUSY: f32 = 2.0;
    /// The flash write failed.
    pub const FAILED: f32 = 3.0;
}

/// Name, range and default value of a parameter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParamInfo {
    /// Name, at most 16 characters. Servo parameters have the servo number
    /// in [`ParamInfo::servo`] and not in the name.
    pub name: &'static str,
    /// Servo number 1 to 16, or 0.
    pub servo: u8,
    /// Smallest value.
    pub min: f32,
    /// Largest value.
    pub max: f32,
    /// Default value.
    pub default: f32,
    /// True when only whole numbers are permitted.
    pub integer: bool,
    /// True when Linux cannot write it.
    pub read_only: bool,
}

const fn real(name: &'static str, min: f32, max: f32, default: f32) -> Option<ParamInfo> {
    Some(ParamInfo { name, servo: 0, min, max, default, integer: false, read_only: false })
}

const fn whole(name: &'static str, min: f32, max: f32, default: f32) -> Option<ParamInfo> {
    Some(ParamInfo { name, servo: 0, min, max, default, integer: true, read_only: false })
}

const fn servo(servo: u8, offset: u8) -> Option<ParamInfo> {
    let (name, min, max, default) = match offset {
        SERVO_FUNCTION => ("FUNCTION", 0.0, 10.0, 0.0),
        SERVO_MIN => ("MIN", 500.0, 2200.0, 1100.0),
        SERVO_TRIM => ("TRIM", 500.0, 2200.0, 1500.0),
        SERVO_MAX => ("MAX", 500.0, 2200.0, 1900.0),
        SERVO_REVERSED => ("REVERSED", 0.0, 1.0, 0.0),
        _ => return None,
    };
    Some(ParamInfo { name, servo, min, max, default, integer: true, read_only: false })
}

/// Data of a stored parameter, or `None` for a gap.
#[must_use]
pub const fn info(index: u8) -> Option<ParamInfo> {
    match index {
        FORMAT => Some(ParamInfo { name: "FORMAT", servo: 0, min: TABLE_VERSION, max: TABLE_VERSION, default: TABLE_VERSION, integer: true, read_only: true }),
        IMU_ROLL => real("IMU_ROLL", -180.0, 180.0, 180.0),
        IMU_PITCH => real("IMU_PITCH", -90.0, 90.0, 0.0),
        IMU_YAW => real("IMU_YAW", -180.0, 180.0, 0.0),
        GLIDE_SPEED => real("GLIDE_SPEED", 5.0, 100.0, 18.0),
        GLIDE_PITCH => real("GLIDE_PITCH", -20.0, 20.0, -2.0),
        ROLL_P => real("ROLL_P", 0.0, 5.0, 0.8),
        ROLL_D => real("ROLL_D", 0.0, 2.0, 0.1),
        ROLL_I => real("ROLL_I", 0.0, 2.0, 0.05),
        PITCH_P => real("PITCH_P", 0.0, 5.0, 1.0),
        PITCH_D => real("PITCH_D", 0.0, 2.0, 0.15),
        PITCH_I => real("PITCH_I", 0.0, 2.0, 0.1),
        YAW_D => real("YAW_D", 0.0, 2.0, 0.1),
        ROLL_LIMIT => real("ROLL_LIMIT", 0.0, 1.0, 0.8),
        PITCH_LIMIT => real("PITCH_LIMIT", 0.0, 1.0, 0.4),
        RC_TIMEOUT => whole("RC_TIMEOUT", 50.0, 2000.0, 500.0),
        RC_ROLL_CHANNEL => whole("RC_ROLL_CH", 1.0, 16.0, 1.0),
        RC_PITCH_CHANNEL => whole("RC_PITCH_CH", 1.0, 16.0, 2.0),
        RC_THROTTLE_CHANNEL => whole("RC_THR_CH", 1.0, 16.0, 3.0),
        RC_YAW_CHANNEL => whole("RC_YAW_CH", 1.0, 16.0, 4.0),
        RC_REVERSE => whole("RC_REVERSE", 0.0, 15.0, 0.0),
        RC_MIN => whole("RC_MIN", 800.0, 1400.0, 1000.0),
        RC_TRIM => whole("RC_TRIM", 1401.0, 1599.0, 1500.0),
        RC_MAX => whole("RC_MAX", 1600.0, 2200.0, 2000.0),
        RC_DEADZONE => whole("RC_DEADZONE", 0.0, 100.0, 10.0),
        RC_PROTOCOL => whole("RC_PROTOCOL", 0.0, 2.0, 0.0),
        RC_THROTTLE_FAILSAFE => whole("RC_THR_FS", 0.0, 1400.0, 0.0),
        SAFETY_SWITCH => whole("SAFETY_SWITCH", 0.0, 1.0, 1.0),
        MOTOR_COUNT => whole("MOTOR_COUNT", 0.0, 8.0, 0.0),
        MOTOR_MODE => whole("MOTOR_MODE", 0.0, 1.0, 0.0),
        MOTOR_MAX => real("MOTOR_MAX", 0.0, 1.0, 0.95),
        MOTOR_RATE => whole("MOTOR_RATE", 10.0, 200.0, 50.0),
        MOTOR_ID_FIRST => whole("MOTOR_ID_1", 0.0, 253.0, 1.0),
        35 => whole("MOTOR_ID_2", 0.0, 253.0, 2.0),
        36 => whole("MOTOR_ID_3", 0.0, 253.0, 3.0),
        37 => whole("MOTOR_ID_4", 0.0, 253.0, 4.0),
        38 => whole("MOTOR_ID_5", 0.0, 253.0, 5.0),
        39 => whole("MOTOR_ID_6", 0.0, 253.0, 6.0),
        40 => whole("MOTOR_ID_7", 0.0, 253.0, 7.0),
        41 => whole("MOTOR_ID_8", 0.0, 253.0, 8.0),
        HEATER_TARGET => real("HEATER_TARGET", 0.0, 70.0, 45.0),
        HEATER_P => real("HEATER_P", 0.0, 1.0, 0.1),
        HEATER_I => real("HEATER_I", 0.0, 0.1, 0.005),
        MIX_GAIN => real("MIX_GAIN", 0.0, 1.5, 0.5),
        RUDDER_MIX => real("RUDDER_MIX", -1.0, 1.0, 0.0),
        SERVO_BASE..=143 => {
            let from_base = index.wrapping_sub(SERVO_BASE);
            let number = (from_base / SERVO_STRIDE).wrapping_add(1);
            servo(number, from_base % SERVO_STRIDE)
        }
        _ => None,
    }
}

/// Index of a servo parameter, for example `servo_index(1, SERVO_TRIM)`.
/// `servo` is 1 to 16.
#[must_use]
pub const fn servo_index(servo: u8, offset: u8) -> Option<u8> {
    if servo >= 1 && servo <= 16 && offset < SERVO_STRIDE {
        let start = servo.wrapping_sub(1).wrapping_mul(SERVO_STRIDE);
        Some(SERVO_BASE.wrapping_add(start).wrapping_add(offset))
    } else {
        None
    }
}

/// True when `value` is permitted for the parameter.
#[must_use]
pub fn is_valid(index: u8, value: f32) -> bool {
    match info(index) {
        // NaN fails each comparison. In the permitted ranges each whole f32
        // fits an i32 without loss.
        Some(p) => value >= p.min && value <= p.max && (!p.integer || (value as i32) as f32 == value),
        None => false,
    }
}

/// CRC-32 over the values of index 0 to `PARAM_COUNT - 1` as little-endian
/// floats. A gap counts as 0.0.
#[must_use]
pub fn hash(values: &[f32; PARAM_COUNT]) -> u32 {
    let mut crc = Crc32::new();
    for value in values {
        crc.update(&value.to_le_bytes());
    }
    crc.finish()
}

/// The answer to a read of [`HASH`]: the low 24 bits, which a float holds
/// without loss.
#[must_use]
pub fn hash_value(values: &[f32; PARAM_COUNT]) -> f32 {
    (hash(values) & 0x00FF_FFFF) as f32
}

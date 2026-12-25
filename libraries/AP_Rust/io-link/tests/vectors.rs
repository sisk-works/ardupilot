//! The shared vectors in `vectors/*.csv`. Python made them, see
//! `vectors/make_vectors.py`.

#![allow(clippy::unwrap_used, clippy::indexing_slicing, clippy::arithmetic_side_effects, clippy::panic)]

mod common;

use common::read_vectors;
use io_link::{DecodeError, FromIo, ToIo, FRAME_LEN};

fn result_name<T>(result: &Result<T, DecodeError>) -> &'static str {
    match result {
        Ok(_) => "ok",
        Err(DecodeError::Length) => "length",
        Err(DecodeError::Magic) => "magic",
        Err(DecodeError::Version) => "version",
        Err(DecodeError::Crc) => "crc",
    }
}

fn to_io(f: &[f64]) -> ToIo {
    ToIo {
        sequence: f[0] as u16,
        flags: f[1] as u16,
        config_op: f[2] as u8,
        param_index: f[3] as u8,
        param_value: f[4] as f32,
        servo_us: core::array::from_fn(|i| f[5 + i] as u16),
        rate_hz: core::array::from_fn(|i| f[21 + i] as u16),
        attitude: core::array::from_fn(|i| f[25 + i] as f32),
    }
}

fn from_io(f: &[f64]) -> FromIo {
    FromIo {
        sequence: f[0] as u16,
        last_good_sequence: f[1] as u16,
        flags: f[2] as u16,
        bad_frames: f[3] as u8,
        param_index: f[4] as u8,
        param_value: f[5] as f32,
        rc_us: core::array::from_fn(|i| f[6 + i] as u16),
        rc_link_quality: f[22] as u8,
        imu_temperature_c: f[23] as i8,
        main_input_10mv: f[24] as u16,
        backup_input_10mv: f[25] as u16,
        rail_5v_mv: f[26] as u16,
        servo_rail_mv: f[27] as u16,
        imu_time_us: f[28] as u32,
        gyro: core::array::from_fn(|i| f[29 + i] as i16),
        accel: core::array::from_fn(|i| f[32 + i] as i16),
        baro_pa: f[35] as f32,
        baro_temperature_cc: f[36] as i16,
        uptime_ms: f[37] as u32,
    }
}

#[test]
fn frames_to_io() {
    let rows = read_vectors(include_str!("../vectors/to_io.csv"));
    assert!(rows.len() > 30);
    for row in rows {
        let decoded = ToIo::decode(&row.frame);
        assert_eq!(result_name(&decoded), row.result, "{}", row.name);
        if let Ok(decoded) = decoded {
            let expected = to_io(&row.fields);
            assert_eq!(decoded, expected, "{}", row.name);
            let mut frame = [0xEE; FRAME_LEN];
            expected.encode(&mut frame);
            assert_eq!(frame.as_slice(), row.frame, "{}", row.name);
        }
    }
}

#[test]
fn frames_from_io() {
    let rows = read_vectors(include_str!("../vectors/from_io.csv"));
    assert!(rows.len() > 30);
    for row in rows {
        let decoded = FromIo::decode(&row.frame);
        assert_eq!(result_name(&decoded), row.result, "{}", row.name);
        if let Ok(decoded) = decoded {
            let expected = from_io(&row.fields);
            assert_eq!(decoded, expected, "{}", row.name);
            let mut frame = [0xEE; FRAME_LEN];
            expected.encode(&mut frame);
            assert_eq!(frame.as_slice(), row.frame, "{}", row.name);
        }
    }
}

#[test]
fn crc_check_value() {
    assert_eq!(io_link::crc32(b"123456789"), 0xCBF4_3926);
    assert_eq!(io_link::crc32(b""), 0);
}

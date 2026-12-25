//! Damaged and random frames: no panic, no wrong frame accepted.

#![allow(clippy::unwrap_used, clippy::indexing_slicing, clippy::arithmetic_side_effects, clippy::panic)]

mod common;

use common::Random;
use io_link::{DecodeError, FromIo, ToIo, FRAME_LEN};

const RANDOM_CASES: u32 = if cfg!(miri) { 200 } else { 10_000_000 };

fn frame_to_io() -> [u8; FRAME_LEN] {
    let mut frame = [0; FRAME_LEN];
    ToIo { sequence: 77, flags: 7, servo_us: [1500; 16], ..ToIo::default() }.encode(&mut frame);
    frame
}

fn frame_from_io() -> [u8; FRAME_LEN] {
    let mut frame = [0; FRAME_LEN];
    FromIo { sequence: 78, baro_pa: 101_325.0, ..FromIo::default() }.encode(&mut frame);
    frame
}

fn slow_crc(data: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for byte in data {
        crc ^= u32::from(*byte);
        for _ in 0..8 {
            crc = if crc & 1 == 1 { (crc >> 1) ^ 0xEDB8_8320 } else { crc >> 1 };
        }
    }
    !crc
}

/// An independent bitwise CRC decides what is right.
fn crc_is_good(frame: &[u8; FRAME_LEN]) -> bool {
    slow_crc(&frame[..92]).to_le_bytes() == frame[92..]
}

#[test]
fn each_single_bit_flip_is_found() {
    for bit in 0..FRAME_LEN * 8 {
        let mut frame = frame_to_io();
        frame[bit / 8] ^= 1 << (bit % 8);
        assert!(ToIo::decode(&frame).is_err(), "bit {bit}");
        let mut frame = frame_from_io();
        frame[bit / 8] ^= 1 << (bit % 8);
        assert!(FromIo::decode(&frame).is_err(), "bit {bit}");
    }
}

#[test]
fn each_double_bit_flip_is_found() {
    let step = if cfg!(miri) { 97 } else { 1 };
    for first in (0..FRAME_LEN * 8).step_by(step) {
        for second in (first + 1..FRAME_LEN * 8).step_by(step) {
            let mut frame = frame_to_io();
            frame[first / 8] ^= 1 << (first % 8);
            frame[second / 8] ^= 1 << (second % 8);
            assert!(ToIo::decode(&frame).is_err(), "bits {first}, {second}");
        }
    }
}

#[test]
fn each_burst_up_to_32_bits_is_found() {
    let mut random = Random::new(5);
    let cases = if cfg!(miri) { 100 } else { 1_000_000 };
    for _ in 0..cases {
        let mut frame = frame_from_io();
        let start = random.below(FRAME_LEN * 8 - 32);
        let pattern = (random.next() as u32) | 1;
        for bit in 0..32 {
            if (pattern >> bit) & 1 == 1 {
                let position = start + bit;
                frame[position / 8] ^= 1 << (position % 8);
            }
        }
        assert!(FromIo::decode(&frame).is_err());
    }
}

#[test]
fn a_frame_of_wrong_length_is_refused() {
    let frame = frame_to_io();
    for length in 0..FRAME_LEN {
        assert_eq!(ToIo::decode(&frame[..length]), Err(DecodeError::Length));
        // A transfer that stopped early: the rest of the buffer is empty.
        let mut partial = [0u8; FRAME_LEN];
        partial[..length].copy_from_slice(&frame[..length]);
        assert!(ToIo::decode(&partial).is_err(), "length {length}");
    }
    let mut long = [0u8; FRAME_LEN + 1];
    long[..FRAME_LEN].copy_from_slice(&frame);
    assert_eq!(ToIo::decode(&long), Err(DecodeError::Length));
}

#[test]
fn a_mix_of_two_frames_is_refused() {
    let a = frame_to_io();
    let mut b = [0; FRAME_LEN];
    ToIo { sequence: 78, flags: 3, servo_us: [1100; 16], ..ToIo::default() }.encode(&mut b);
    for cut in 0..=FRAME_LEN {
        let mut mixed = a;
        mixed[cut..].copy_from_slice(&b[cut..]);
        if mixed != a && mixed != b {
            assert!(ToIo::decode(&mixed).is_err(), "cut {cut}");
        }
    }
}

#[test]
fn random_input_to_io() {
    let mut random = Random::new(11);
    let mut frame = [0u8; FRAME_LEN];
    for _ in 0..RANDOM_CASES {
        random.fill(&mut frame);
        // Correct magic and version, so that each case reaches the CRC.
        frame[0] = 0xA5;
        frame[1] = 1;
        if ToIo::decode(&frame).is_ok() {
            assert!(crc_is_good(&frame));
        }
    }
}

#[test]
fn random_input_from_io() {
    let mut random = Random::new(12);
    let mut frame = [0u8; FRAME_LEN];
    for case in 0..RANDOM_CASES {
        random.fill(&mut frame);
        if case % 4 != 0 {
            frame[0] = 0x5A;
            frame[1] = 1;
        }
        if FromIo::decode(&frame).is_ok() {
            assert!(frame[0] == 0x5A && frame[1] == 1 && crc_is_good(&frame));
        }
    }
}

#[test]
fn random_content_survives_a_round_trip() {
    let mut random = Random::new(13);
    let cases = if cfg!(miri) { 50 } else { 1_000_000 };
    for _ in 0..cases {
        let mut frame = [0u8; FRAME_LEN];
        random.fill(&mut frame[..68]);
        frame[0] = 0xA5;
        frame[1] = 1;
        let crc = slow_crc(&frame[..92]);
        frame[92..].copy_from_slice(&crc.to_le_bytes());
        let decoded = ToIo::decode(&frame).unwrap();
        let mut again = [0u8; FRAME_LEN];
        decoded.encode(&mut again);
        assert_eq!(frame, again);
    }
}

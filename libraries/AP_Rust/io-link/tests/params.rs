#![allow(clippy::unwrap_used, clippy::indexing_slicing, clippy::arithmetic_side_effects, clippy::panic)]
use io_link::params::*;

#[test]
fn each_default_is_valid() {
    let mut count = 0;
    for index in 0..=255u8 {
        if let Some(p) = info(index) {
            assert!(usize::from(index) < PARAM_COUNT);
            assert!(is_valid(index, p.default), "{index} {}", p.name);
            assert!(p.min <= p.max);
            assert!(p.name.len() <= 16);
            count += 1;
        }
    }
    assert_eq!(count, 45 + 80);
}

#[test]
fn values_outside_the_range_are_refused() {
    for index in 0..=255u8 {
        for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 1.0e30, -1.0e30] {
            assert!(!is_valid(index, value), "{index} {value}");
        }
    }
    assert!(!is_valid(MOTOR_COUNT, 2.5));
    assert!(is_valid(MOTOR_COUNT, 2.0));
    assert!(!is_valid(MOTOR_COUNT, 9.0));
    assert!(!is_valid(60, 0.0));
}

#[test]
fn servo_indexes() {
    assert_eq!(servo_index(1, SERVO_FUNCTION), Some(64));
    assert_eq!(servo_index(16, SERVO_REVERSED), Some(143));
    assert_eq!(servo_index(0, 0), None);
    assert_eq!(servo_index(17, 0), None);
    assert_eq!(servo_index(1, 5), None);
    let p = info(servo_index(7, SERVO_TRIM).unwrap()).unwrap();
    assert_eq!((p.servo, p.name), (7, "TRIM"));
}

#[test]
fn hash_changes_with_each_value() {
    let base = [0.0f32; PARAM_COUNT];
    let base_hash = hash_value(&base);
    for i in 0..PARAM_COUNT {
        let mut other = base;
        other[i] = 1.0;
        assert_ne!(hash_value(&other), base_hash);
    }
    assert!(base_hash < 16_777_216.0);
}

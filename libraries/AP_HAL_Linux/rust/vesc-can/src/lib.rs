//! VESC CAN frames without heap, without panics and without waits.
//!
//! - [`codec`]: a frame of up to 8 bytes, with checked readers and writers
//! - [`motor`]: commands to motor controllers and their status frames
//! - [`monitor`]: collects the battery frames of all packs on a bus (for an autopilot)
//!
//! The crate `vesc-can-c` has the C interface.
//!
//! Formats: VESC firmware (`comm_can.c`, `bms.c`, `datatypes.h`). Extended ID = command << 8 | ID.
//! Time is a `u32` in milliseconds that may wrap.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![cfg_attr(test, allow(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::indexing_slicing, clippy::arithmetic_side_effects))]

pub mod codec;
pub mod monitor;
pub mod motor;

pub use codec::Frame;

/// Commands used here. Numbers of `CAN_PACKET_ID` in VESC; 200 and 201 are not used by VESC.
pub mod cmd {
    pub const SET_DUTY: u8 = 0;
    pub const SET_CURRENT: u8 = 1;
    pub const SET_CURRENT_BRAKE: u8 = 2;
    pub const SET_RPM: u8 = 3;
    pub const STATUS: u8 = 9;
    pub const SET_CURRENT_REL: u8 = 10;
    pub const STATUS_4: u8 = 16;
    pub const CONF_CURRENT_LIMITS_IN: u8 = 23;
    pub const STATUS_5: u8 = 27;
    pub const BMS_V_TOT: u8 = 38;
    pub const BMS_I: u8 = 39;
    pub const BMS_AH_WH: u8 = 40;
    pub const BMS_V_CELL: u8 = 41;
    pub const BMS_TEMPS: u8 = 43;
    pub const BMS_SOC_SOH_TEMP_STAT: u8 = 45;
    pub const PACK_SHARE: u8 = 200;
    pub const PACK_RELEASE: u8 = 201;
}

/// First pack ID. Packs use 100 to 119, motor controllers use lower IDs.
pub const PACK_ID_FIRST: u8 = 100;
/// Packs on one bus
pub const PACK_MAX: usize = 20;
/// Motor controllers on one bus
pub const MOTOR_MAX: usize = 12;
/// The two bytes of a release frame: a value and its complement
pub const RELEASE_KEY: [u8; 2] = [0x52, 0xAD];
/// A pack that is silent for this time does not count
pub const PEER_AGE_MS: u32 = 200;

/// Age of a time stamp. Correct when the millisecond counter wraps.
#[must_use]
pub const fn age(now: u32, then: u32) -> u32 {
    now.wrapping_sub(then)
}

/// State of a pack, as sent in the share frame
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum PackState {
    #[default]
    Sleep = 0,
    Check = 1,
    Precharge = 2,
    Match = 3,
    Sharing = 4,
    Leave = 5,
    Released = 6,
    Fault = 7,
}

impl PackState {
    /// An unknown number is `Fault`: a pack that we do not understand never counts as a source of power.
    #[must_use]
    pub const fn from_byte(b: u8) -> Self {
        match b & 0x0F {
            0 => Self::Sleep,
            1 => Self::Check,
            2 => Self::Precharge,
            3 => Self::Match,
            4 => Self::Sharing,
            5 => Self::Leave,
            6 => Self::Released,
            _ => Self::Fault,
        }
    }
}

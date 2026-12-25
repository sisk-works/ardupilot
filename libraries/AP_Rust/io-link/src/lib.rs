//! Link between the autopilot (Linux, SPI master) and the IO processor
//! (SPI slave). Section 6 of `docs/SPEC.md` is the contract.
//!
//! One full-duplex frame has 96 bytes, little-endian, with a CRC-32 in the
//! last four bytes. This crate has the codec for both directions, the CRC and
//! the parameter table. The C interface is in the crate `io-link-c`.
//!
//! No heap, no `std`, no panic, no `unsafe`.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod bytes;
pub mod crc;
pub mod frame;
pub mod params;

pub use crc::crc32;
pub use frame::{ConfigOp, DecodeError, FromIo, ToIo, FRAME_LEN};

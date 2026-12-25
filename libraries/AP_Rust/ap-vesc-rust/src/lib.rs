//! `vesc-core-c` as a static library for ChibiOS and SITL. A program can hold
//! one Rust panic handler only, so Linux boards have it in `ap-linux-rust`.
#![no_std]

// the functions of the C interface
pub use vesc_core_c::*;

/// No function here can panic. If a change adds a path to a panic, the link of
/// the firmware fails, because nothing has this function.
#[cfg(target_os = "none")]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    extern "C" {
        fn ap_rust_code_must_not_panic() -> !;
    }
    // SAFETY: a program with this call does not link.
    unsafe { ap_rust_code_must_not_panic() }
}

#[cfg(not(target_os = "none"))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    extern "C" {
        fn abort() -> !;
    }
    // SAFETY: `abort` of the C library has no conditions.
    unsafe { abort() }
}

//! C interface of `flight-core`, together with the one of `vesc-core-c`. Only these two crates have `unsafe` code.
//!
//! `vesc_core_c::object` has the rules for the pointers. No pointer is kept
//! after the call. Nothing waits and nothing uses a heap.
#![no_std]

use core::mem::size_of;
use flight_core::beat::{self, Beat};
use flight_core::clock::SampleClock;
use flight_core::link::{Runner, Shared, Status};
use flight_core::stats::{Report, Stat};
use io_link::{FromIo, FRAME_LEN};
use vesc_core_c::object::{init, put, shared, unique};

// the functions of its C interface
pub use vesc_core_c::*;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    extern "C" {
        fn abort() -> !;
    }
    // SAFETY: `abort` of the C library has no conditions. It ends the program, and its supervisor starts it again.
    unsafe { abort() }
}

vesc_core_c::memory!(ApLink, 128, Shared, 0x4150_4C01);
vesc_core_c::memory!(ApLinkRunner, 16, Runner, 0x4150_4C02);
vesc_core_c::memory!(ApBeat, 8, Beat, 0x4150_4C04);
vesc_core_c::memory!(ApClock, 4, SampleClock, 0x4150_4C05);

/// Compares the struct sizes of the C header with these here. The header calls it with its own sizes.
#[no_mangle]
pub extern "C" fn ap_rust_abi_check(link: u32, runner: u32, beat: u32, data: u32, status: u32, report: u32) -> bool {
    let same = |c: u32, r: usize| usize::try_from(c).is_ok_and(|c| c == r);
    same(link, size_of::<ApLink>())
        && same(runner, size_of::<ApLinkRunner>())
        && same(beat, size_of::<ApBeat>())
        && same(data, size_of::<FromIo>())
        && same(status, size_of::<ApLinkStatus>())
        && same(report, size_of::<Report>())
}

// Link to the IO processor

/// See [`Status`].
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ApLinkStatus {
    pub good: bool,
    pub heard: bool,
    pub backup_active: bool,
    pub safety_off: bool,
    pub saved: bool,
    pub sync_state: u8,
    pub sync_index: u8,
    pub sent: u32,
    pub good_frames: u32,
    pub repeated: u32,
    pub crc_errors: u32,
    pub no_frame: u32,
    pub silent: u32,
}

impl From<Status> for ApLinkStatus {
    fn from(s: Status) -> Self {
        Self {
            good: s.good,
            heard: s.heard,
            backup_active: s.backup_active,
            safety_off: s.safety_off,
            saved: s.saved,
            sync_state: s.sync_state as u8,
            sync_index: s.sync_index,
            sent: s.sent,
            good_frames: s.good_frames,
            repeated: s.repeated,
            crc_errors: s.crc_errors,
            no_frame: s.no_frame,
            silent: s.silent,
        }
    }
}

/// # Safety
/// Both pointers are null or point to memory of their type that no other thread uses.
#[no_mangle]
pub unsafe extern "C" fn ap_link_init(link: *mut ApLink, runner: *mut ApLinkRunner) -> bool {
    // SAFETY: condition of this function.
    unsafe { init(link) && init(runner) }
}

/// # Safety
/// `p` is null or points to an `ApLink`. This is the condition of all functions here with a `*const ApLink`.
unsafe fn link<'a>(p: *const ApLink) -> Option<&'a Shared> {
    // SAFETY: condition of this function. Nothing gives a mutable reference to a `Shared`.
    unsafe { shared(p) }
}

/// # Safety
/// See [`link`].
#[no_mangle]
pub unsafe extern "C" fn ap_link_set_servo(p: *const ApLink, channel: u8, us: u16) {
    // SAFETY: condition of this function.
    if let Some(link) = unsafe { link(p) } {
        link.set_servo(channel, us);
    }
}

/// # Safety
/// See [`link`].
#[no_mangle]
pub unsafe extern "C" fn ap_link_set_rate(p: *const ApLink, group: u8, hz: u16) {
    // SAFETY: condition of this function.
    if let Some(link) = unsafe { link(p) } {
        link.set_rate(group, hz);
    }
}

/// # Safety
/// See [`link`].
#[no_mangle]
pub unsafe extern "C" fn ap_link_set_flags(p: *const ApLink, flags: u16) {
    // SAFETY: condition of this function.
    if let Some(link) = unsafe { link(p) } {
        link.set_flags(flags);
    }
}

/// # Safety
/// See [`link`].
#[no_mangle]
pub unsafe extern "C" fn ap_link_set_safety(p: *const ApLink, off: bool) {
    // SAFETY: condition of this function.
    if let Some(link) = unsafe { link(p) } {
        link.set_safety(off);
    }
}

/// # Safety
/// See [`link`].
#[no_mangle]
pub unsafe extern "C" fn ap_link_set_attitude(p: *const ApLink, w: f32, x: f32, y: f32, z: f32) {
    // SAFETY: condition of this function.
    if let Some(link) = unsafe { link(p) } {
        link.set_attitude([w, x, y, z]);
    }
}

/// # Safety
/// See [`link`].
#[no_mangle]
pub unsafe extern "C" fn ap_link_main_loop_ran(p: *const ApLink, now_us: u64) {
    // SAFETY: condition of this function.
    if let Some(link) = unsafe { link(p) } {
        link.main_loop_ran(now_us);
    }
}

/// # Safety
/// See [`link`].
#[no_mangle]
pub unsafe extern "C" fn ap_link_param_set(p: *const ApLink, index: u8, value: f32) -> bool {
    // SAFETY: condition of this function.
    unsafe { link(p) }.is_some_and(|link| link.table_set(index, value))
}

/// # Safety
/// See [`link`].
#[no_mangle]
pub unsafe extern "C" fn ap_link_param_commit(p: *const ApLink) {
    // SAFETY: condition of this function.
    if let Some(link) = unsafe { link(p) } {
        link.table_commit();
    }
}

/// False when there is no frame of the last 50 ms.
///
/// # Safety
/// See [`link`]. `out` is null or points to a `FromIo`.
#[no_mangle]
pub unsafe extern "C" fn ap_link_read(p: *const ApLink, now_us: u64, out: *mut FromIo) -> bool {
    // SAFETY: condition of this function.
    let frame = unsafe { link(p) }.and_then(|link| link.fresh_frame(now_us));
    // SAFETY: condition of this function.
    unsafe { put(out, frame) }
}

/// # Safety
/// See [`link`]. `out` is null or points to an `ApLinkStatus`.
#[no_mangle]
pub unsafe extern "C" fn ap_link_get_status(p: *const ApLink, now_us: u64, out: *mut ApLinkStatus) -> bool {
    // SAFETY: condition of this function.
    let status = unsafe { link(p) }.map(|link| link.status(now_us).into());
    // SAFETY: condition of this function.
    unsafe { put(out, status) }
}

/// The frame to send. Only for the link thread.
///
/// # Safety
/// See [`link`]. `runner` is null or points to an `ApLinkRunner` of this thread, `tx` to 96 bytes.
#[no_mangle]
pub unsafe extern "C" fn ap_link_prepare(p: *const ApLink, runner: *mut ApLinkRunner, now_us: u64, tx: *mut [u8; FRAME_LEN]) -> bool {
    // SAFETY: condition of this function.
    let frame = match unsafe { (link(p), unique(runner)) } {
        (Some(link), Some(runner)) => Some(runner.prepare(link, now_us)),
        _ => None,
    };
    // SAFETY: condition of this function.
    unsafe { put(tx, frame) }
}

/// The frame that came back. Only for the link thread. True: there is new data.
///
/// # Safety
/// As for [`ap_link_prepare`], `rx` is null or points to 96 bytes.
#[no_mangle]
pub unsafe extern "C" fn ap_link_accept(p: *const ApLink, runner: *mut ApLinkRunner, now_us: u64, rx: *const [u8; FRAME_LEN]) -> bool {
    // SAFETY: condition of this function.
    match unsafe { (link(p), unique(runner), rx.as_ref()) } {
        (Some(link), Some(runner), Some(rx)) => runner.accept(link, rx, now_us) == flight_core::link::Answer::New,
        _ => false,
    }
}

/// # Safety
/// `p` is null or points to memory for an `ApClock` that no other thread uses.
#[no_mangle]
pub unsafe extern "C" fn ap_clock_init(p: *mut ApClock) -> bool {
    // SAFETY: condition of this function.
    unsafe { init(p) }
}

/// The local time of a sample from the IO processor. False when the sample is not new.
///
/// # Safety
/// `p` is null or points to an `ApClock` of this thread, `out` is null or points to a `u64`.
#[no_mangle]
pub unsafe extern "C" fn ap_clock_sample(p: *mut ApClock, stamp_us: u32, now_us: u64, out: *mut u64) -> bool {
    // SAFETY: condition of this function.
    let time = unsafe { unique(p) }.and_then(|clock| clock.sample(stamp_us, now_us));
    // SAFETY: condition of this function.
    unsafe { put(out, time) }
}

// Statistics of the loops

/// One entry for each loop, see `enum ap_rt_loop` in the header
static STATS: [Stat; 16] = [const { Stat::new() }; 16];

#[no_mangle]
pub extern "C" fn ap_rt_record(id: u8, late_us: u32, run_us: u32, skipped: u32) {
    if let Some(stat) = STATS.get(usize::from(id)) {
        stat.record(late_us, run_us, skipped);
    }
}

/// The values since the last call.
///
/// # Safety
/// `out` is null or points to a `Report`.
#[no_mangle]
pub unsafe extern "C" fn ap_rt_take(id: u8, out: *mut Report) -> bool {
    if out.is_null() {
        return false;
    }
    // SAFETY: condition of this function.
    unsafe { put(out, STATS.get(usize::from(id)).map(Stat::take)) }
}

// Sign of life

/// # Safety
/// `p` is null or points to memory for an `ApBeat` that no other thread uses.
#[no_mangle]
pub unsafe extern "C" fn ap_beat_init(p: *mut ApBeat) -> bool {
    // SAFETY: condition of this function.
    unsafe { init(p) }
}

/// The main loop ended a run. True when it was in time: then write `out` to the file.
///
/// # Safety
/// `p` is null or points to an `ApBeat` of this thread. `out` is null or points to 64 bytes.
#[no_mangle]
pub unsafe extern "C" fn ap_beat_tick(p: *mut ApBeat, now_us: u64, now_ns: u64, pid: u32, armed: bool, out: *mut [u8; beat::LEN]) -> bool {
    // SAFETY: condition of this function.
    let bytes = unsafe { unique(p) }.and_then(|b| b.tick(now_us, now_ns, pid, armed));
    // SAFETY: condition of this function.
    unsafe { put(out, bytes) }
}

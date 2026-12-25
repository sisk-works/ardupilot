//! C interface of `flight-core` and `vesc-can`. Only this crate and `vesc-can-c` have `unsafe` code.
//!
//! C gives the memory of each object and calls its init function one time before other threads use it.
//! A pointer that is null, or that points to an object without init, gives `false` or no effect.
//! No pointer is kept after the call. Nothing waits and nothing uses a heap.
#![no_std]

use core::mem::{align_of, size_of};
use core::sync::atomic::{AtomicU64, Ordering};
use flight_core::beat::{self, Beat};
use flight_core::clock::SampleClock;
use flight_core::link::{Runner, Shared, Status};
use flight_core::motors::{Link, Mode, Motors};
use flight_core::stats::{Report, Stat};
use io_link::{FromIo, FRAME_LEN};
use vesc_can::Frame;
use vesc_can_c::VescFrame;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    extern "C" {
        fn abort() -> !;
    }
    // SAFETY: `abort` of the C library has no conditions. It ends the program, and its supervisor starts it again.
    unsafe { abort() }
}

/// An object in memory of C.
#[repr(C)]
#[derive(Debug, Default)]
struct Object<T> {
    /// `T::MAGIC` after init
    magic: AtomicU64,
    inner: T,
}

trait Kind: Default {
    const MAGIC: u64;
}

impl Kind for Shared {
    const MAGIC: u64 = 0x4150_4C49_4E4B_0001;
}
impl Kind for Runner {
    const MAGIC: u64 = 0x4150_4C49_4E4B_0002;
}
impl Kind for Motors {
    const MAGIC: u64 = 0x4150_4C49_4E4B_0003;
}
impl Kind for Beat {
    const MAGIC: u64 = 0x4150_4C49_4E4B_0004;
}
impl Kind for SampleClock {
    const MAGIC: u64 = 0x4150_4C49_4E4B_0005;
}

macro_rules! memory {
    ($name:ident, $words:expr, $inner:ty) => {
        /// Memory for one object. C gives the memory, the content is private.
        #[repr(C)]
        #[derive(Debug)]
        pub struct $name {
            words: [u64; $words],
        }
        const _: () = assert!(size_of::<Object<$inner>>() <= size_of::<$name>() && align_of::<Object<$inner>>() <= align_of::<$name>());
    };
}
memory!(ApLink, 128, Shared);
memory!(ApLinkRunner, 16, Runner);
memory!(ApMotors, 20, Motors);
memory!(ApBeat, 8, Beat);
memory!(ApClock, 4, SampleClock);

/// # Safety
/// `p` is null or points to memory for an `Object<T>` that no other thread uses.
unsafe fn init<T: Kind>(p: *mut Object<T>) -> bool {
    if p.is_null() || !p.is_aligned() {
        return false;
    }
    // SAFETY: checked for null and alignment, valid by the function condition.
    unsafe { p.write(Object { magic: AtomicU64::new(T::MAGIC), inner: T::default() }) };
    true
}

/// # Safety
/// `p` is null or points to an `Object<T>` or to zeros of that size, and nobody has a mutable reference to it.
unsafe fn shared<'a, T: Kind>(p: *const Object<T>) -> Option<&'a T> {
    if p.is_null() || !p.is_aligned() {
        return None;
    }
    // SAFETY: valid by the function condition. An atomic number is good for each content of the memory.
    let magic = unsafe { &(*p).magic };
    // SAFETY: only `init` writes the number, together with a complete object.
    (magic.load(Ordering::Relaxed) == T::MAGIC).then(|| unsafe { &(*p).inner })
}

/// # Safety
/// As for [`shared`], and only one thread uses the object.
unsafe fn unique<'a, T: Kind>(p: *mut Object<T>) -> Option<&'a mut T> {
    // SAFETY: condition of this function.
    unsafe { shared(p.cast_const()) }?;
    // SAFETY: `shared` checked the pointer, and no other reference exists by the function condition.
    Some(unsafe { &mut (*p).inner })
}

/// Writes `v` when `out` is not null.
///
/// # Safety
/// `out` is null or points to memory for a `T`.
unsafe fn put<T>(out: *mut T, v: Option<T>) -> bool {
    match v {
        Some(v) if !out.is_null() && out.is_aligned() => {
            // SAFETY: checked for null and alignment, valid by the function condition.
            unsafe { out.write(v) };
            true
        }
        _ => false,
    }
}

/// # Safety
/// `p` is null or points to `n` values that do not change during the call.
unsafe fn slice<'a, T>(p: *const T, n: u8) -> &'a [T] {
    if p.is_null() || !p.is_aligned() {
        return &[];
    }
    // SAFETY: checked for null and alignment, `n` values are valid by the function condition.
    unsafe { core::slice::from_raw_parts(p, usize::from(n)) }
}

/// Compares the struct sizes of the C header with these here. The header calls it with its own sizes.
#[no_mangle]
pub extern "C" fn ap_rust_abi_check(link: u32, runner: u32, motors: u32, beat: u32, data: u32, status: u32, report: u32) -> bool {
    let same = |c: u32, r: usize| usize::try_from(c).is_ok_and(|c| c == r);
    same(link, size_of::<ApLink>())
        && same(runner, size_of::<ApLinkRunner>())
        && same(motors, size_of::<ApMotors>())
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
    // SAFETY: the types fit (checked at compile time), the rest is the condition of this function.
    unsafe { init::<Shared>(link.cast()) && init::<Runner>(runner.cast()) }
}

/// # Safety
/// `p` is null or points to an `ApLink`. This is the condition of all functions here with a `*const ApLink`.
unsafe fn link<'a>(p: *const ApLink) -> Option<&'a Shared> {
    // SAFETY: the type fits, the rest is the condition of this function. Nothing gives a mutable reference to a `Shared`.
    unsafe { shared::<Shared>(p.cast()) }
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
    let frame = match unsafe { (link(p), unique::<Runner>(runner.cast())) } {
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
    match unsafe { (link(p), unique::<Runner>(runner.cast()), rx.as_ref()) } {
        (Some(link), Some(runner), Some(rx)) => runner.accept(link, rx, now_us) == flight_core::link::Answer::New,
        _ => false,
    }
}

/// # Safety
/// `p` is null or points to memory for an `ApClock` that no other thread uses.
#[no_mangle]
pub unsafe extern "C" fn ap_clock_init(p: *mut ApClock) -> bool {
    // SAFETY: the type fits, the rest is the condition of this function.
    unsafe { init::<SampleClock>(p.cast()) }
}

/// The local time of a sample from the IO processor. False when the sample is not new.
///
/// # Safety
/// `p` is null or points to an `ApClock` of this thread, `out` is null or points to a `u64`.
#[no_mangle]
pub unsafe extern "C" fn ap_clock_sample(p: *mut ApClock, stamp_us: u32, now_us: u64, out: *mut u64) -> bool {
    // SAFETY: condition of this function.
    let time = unsafe { unique::<SampleClock>(p.cast()) }.and_then(|clock| clock.sample(stamp_us, now_us));
    // SAFETY: condition of this function.
    unsafe { put(out, time) }
}

// Motor commands

/// # Safety
/// `p` is null or points to memory for an `ApMotors` that no other thread uses.
#[no_mangle]
pub unsafe extern "C" fn ap_motors_init(p: *mut ApMotors) -> bool {
    // SAFETY: the type fits, the rest is the condition of this function.
    unsafe { init::<Motors>(p.cast()) }
}

/// # Safety
/// `p` is null or points to an `ApMotors`. This is the condition of all functions here with a `*const ApMotors`.
unsafe fn motors<'a>(p: *const ApMotors) -> Option<&'a Motors> {
    // SAFETY: the type fits, the rest is the condition of this function. Nothing gives a mutable reference to a `Motors`.
    unsafe { shared::<Motors>(p.cast()) }
}

/// # Safety
/// See [`motors`]. `ids` is null or points to `count` bytes.
#[no_mangle]
pub unsafe extern "C" fn ap_motors_configure(p: *const ApMotors, mode: u8, scale: f32, ids: *const u8, count: u8) {
    // SAFETY: condition of this function.
    if let Some(motors) = unsafe { motors(p) } {
        // SAFETY: condition of this function.
        motors.configure(Mode::from_byte(mode), scale, unsafe { slice(ids, count) });
    }
}

/// # Safety
/// See [`motors`]. `values` is null or points to `count` numbers.
#[no_mangle]
pub unsafe extern "C" fn ap_motors_set(p: *const ApMotors, values: *const f32, count: u8, armed: bool, now_us: u64) {
    // SAFETY: condition of this function.
    if let Some(motors) = unsafe { motors(p) } {
        // SAFETY: condition of this function.
        motors.set(unsafe { slice(values, count) }, armed, now_us);
    }
}

/// A frame from another node.
///
/// # Safety
/// See [`motors`].
#[no_mangle]
pub unsafe extern "C" fn ap_motors_on_frame(p: *const ApMotors, eid: u32, now_us: u64) {
    // SAFETY: condition of this function.
    if let (Some(motors), Some(frame)) = (unsafe { motors(p) }, Frame::received(eid, &[])) {
        motors.on_frame(&frame, now_us);
    }
}

/// `link`: 0 no IO processor, 1 good, 2 good and the backup is active, 3 lost. The result is 0 when we may send.
///
/// # Safety
/// See [`motors`].
#[no_mangle]
pub unsafe extern "C" fn ap_motors_sender(p: *const ApMotors, link: u8, now_us: u64) -> u8 {
    let link = match link {
        0 => Link::None,
        1 => Link::Good { backup_active: false },
        2 => Link::Good { backup_active: true },
        _ => Link::Lost,
    };
    // SAFETY: condition of this function.
    unsafe { motors(p) }.map_or(2, |motors| motors.sender(link, now_us) as u8)
}

/// The frame for motor `n`, from 0. False when there is no such motor.
///
/// # Safety
/// See [`motors`]. `out` is null or points to a `VescFrame`.
#[no_mangle]
pub unsafe extern "C" fn ap_motors_frame(p: *const ApMotors, n: u8, now_us: u64, out: *mut VescFrame) -> bool {
    // SAFETY: condition of this function.
    let frame = unsafe { motors(p) }.and_then(|motors| motors.frame(n, now_us));
    // SAFETY: condition of this function.
    unsafe { put(out, frame.map(VescFrame::from)) }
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
    // SAFETY: the type fits, the rest is the condition of this function.
    unsafe { init::<Beat>(p.cast()) }
}

/// The main loop ended a run. True when it was in time: then write `out` to the file.
///
/// # Safety
/// `p` is null or points to an `ApBeat` of this thread. `out` is null or points to 64 bytes.
#[no_mangle]
pub unsafe extern "C" fn ap_beat_tick(p: *mut ApBeat, now_us: u64, now_ns: u64, pid: u32, armed: bool, out: *mut [u8; beat::LEN]) -> bool {
    // SAFETY: condition of this function.
    let bytes = unsafe { unique::<Beat>(p.cast()) }.and_then(|b| b.tick(now_us, now_ns, pid, armed));
    // SAFETY: condition of this function.
    unsafe { put(out, bytes) }
}

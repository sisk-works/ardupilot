//! C interface of `vesc-can`, for programs in C or C++. Only this crate has `unsafe` code.
//!
//! Each function takes pointers that may be null: it then does nothing and gives `false` or 0.
//! No pointer is kept after the call. No function waits or takes memory from a heap.
//! The object is not safe for use from two threads at the same time: the caller has the lock.
#![no_std]

use core::mem::{align_of, size_of};
use vesc_can::codec::Frame;
use vesc_can::monitor::{Packs, Releaser, CELL_MAX, TEMP_MAX};
use vesc_can::motor::{Command, Motors};

#[cfg(all(target_os = "none", not(feature = "no-panic-handler")))]
compile_error!("firmware uses the crate vesc-can directly");

#[cfg(not(feature = "no-panic-handler"))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    extern "C" {
        fn abort() -> !;
    }
    // SAFETY: `abort` of the C library has no conditions. It ends the program, and the watchdog program starts it again.
    unsafe { abort() }
}

const WORDS: usize = 640;
const MAGIC: u64 = 0x5645_5343_4255_5331;

/// Memory for one bus. C gives the memory, the content is private.
#[repr(C)]
#[derive(Debug)]
pub struct VescBus {
    words: [u64; WORDS],
}

#[repr(C)]
#[derive(Debug, Default)]
struct Bus {
    magic: u64,
    motors: Motors,
    packs: Packs,
    releaser: Releaser,
}

const _: () = assert!(size_of::<Bus>() <= size_of::<VescBus>() && align_of::<Bus>() <= align_of::<VescBus>());

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct VescFrame {
    pub eid: u32,
    pub len: u8,
    pub data: [u8; 8],
}

impl From<Frame> for VescFrame {
    fn from(f: Frame) -> Self {
        let mut data = [0; 8];
        data.iter_mut().zip(f.payload()).for_each(|(d, s)| *d = *s);
        Self { eid: f.eid(), len: u8::try_from(f.payload().len()).unwrap_or(0), data }
    }
}

/// Times are ages in milliseconds. `UINT32_MAX`: no such frame yet.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct VescMotor {
    pub id: u8,
    pub age_status: u32,
    pub age_status4: u32,
    pub age_status5: u32,
    pub erpm: i32,
    pub tacho: i32,
    pub current: f32,
    pub duty: f32,
    pub temp_fet: f32,
    pub temp_motor: f32,
    pub current_in: f32,
    pub v_in: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct VescPack {
    pub id: u8,
    pub state: u8,
    pub carries_bus: bool,
    pub charging: bool,
    pub balancing: bool,
    pub cells: u8,
    pub temps: u8,
    pub temp_max: i8,
    pub age_voltage: u32,
    pub age_current: u32,
    pub age_soc: u32,
    pub age_share: u32,
    pub serial: u32,
    pub v_pack: f32,
    pub v_bus: f32,
    pub i_pack: f32,
    pub i_bus: f32,
    pub i_max: f32,
    pub ah_used: f32,
    pub wh_used: f32,
    pub soc: f32,
    pub soh: f32,
    pub cell_min: f32,
    pub cell_max: f32,
    pub cell_mv: [u16; CELL_MAX],
    pub temp_cc: [i16; TEMP_MAX],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct VescTotal {
    pub sharing: u8,
    pub v_bus: f32,
    pub i_bus: f32,
    pub i_max: f32,
    pub soc_min: f32,
    pub soc_mean: f32,
    pub ah_used: f32,
    pub wh_used: f32,
}

/// The object behind the pointer, or `None` when it is null or was not started with `vesc_bus_init`.
///
/// # Safety
/// `p` is null or points to a `VescBus` that C set to zero or that `vesc_bus_init` started, and no other thread uses it.
unsafe fn bus<'a>(p: *mut VescBus) -> Option<&'a mut Bus> {
    if p.is_null() || !p.is_aligned() {
        return None;
    }
    // SAFETY: the pointer is aligned and valid (function condition). The first word is a plain number in each state of the memory.
    let magic = unsafe { p.cast::<u64>().read() };
    // SAFETY: `magic` is the first field (checked below), and only `vesc_bus_init` writes it together with a complete `Bus`.
    (magic == MAGIC).then(|| unsafe { &mut *p.cast::<Bus>() })
}

const _: () = assert!(core::mem::offset_of!(Bus, magic) == 0);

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

/// Compares the struct sizes of the C header with these here. The header calls it with its own sizes.
#[no_mangle]
pub extern "C" fn vesc_abi_check(bus: u32, frame: u32, motor: u32, pack: u32, total: u32) -> bool {
    let same = |c: u32, r: usize| usize::try_from(c).is_ok_and(|c| c == r);
    same(bus, size_of::<VescBus>())
        && same(frame, size_of::<VescFrame>())
        && same(motor, size_of::<VescMotor>())
        && same(pack, size_of::<VescPack>())
        && same(total, size_of::<VescTotal>())
}

fn since(now: u32, t: Option<u32>) -> u32 {
    t.map_or(u32::MAX, |t| vesc_can::age(now, t))
}

/// # Safety
/// `p` is null or points to memory for a `VescBus`.
#[no_mangle]
pub unsafe extern "C" fn vesc_bus_init(p: *mut VescBus) -> bool {
    // SAFETY: `Bus` fits into `VescBus` (checked at compile time), the rest is the condition of this function.
    unsafe { put(p.cast::<Bus>(), Some(Bus { magic: MAGIC, ..Bus::default() })) }
}

/// Takes one frame from the bus. True when it was a complete frame of a motor controller or a pack.
///
/// # Safety
/// `p`: see [`vesc_bus_init`]. `data` is null or points to `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn vesc_bus_receive(p: *mut VescBus, eid: u32, data: *const u8, len: u8, now_ms: u32) -> bool {
    if data.is_null() || len > 8 {
        return false;
    }
    // SAFETY: not null, `len` bytes are valid by the function condition.
    let d = unsafe { core::slice::from_raw_parts(data, usize::from(len)) };
    // SAFETY: condition of this function.
    let (Some(b), Some(f)) = (unsafe { bus(p) }, Frame::received(eid, d)) else { return false };
    b.motors.receive(&f, now_ms) || b.packs.receive(&f, now_ms)
}

/// # Safety
/// `p`: see [`vesc_bus_init`]. `out` is null or points to a `VescMotor`.
#[no_mangle]
pub unsafe extern "C" fn vesc_bus_motor(p: *mut VescBus, id: u8, now_ms: u32, out: *mut VescMotor) -> bool {
    // SAFETY: condition of this function.
    let m = unsafe { bus(p) }.and_then(|b| b.motors.get(id).copied());
    let m = m.map(|m| VescMotor {
        id,
        age_status: since(now_ms, m.t_status),
        age_status4: since(now_ms, m.t_status4),
        age_status5: since(now_ms, m.t_status5),
        erpm: m.erpm,
        tacho: m.tacho,
        current: m.current,
        duty: m.duty,
        temp_fet: m.temp_fet,
        temp_motor: m.temp_motor,
        current_in: m.current_in,
        v_in: m.v_in,
    });
    // SAFETY: condition of this function.
    unsafe { put(out, m) }
}

/// Pack number `n`, from 0. False when there are fewer packs.
///
/// # Safety
/// `p`: see [`vesc_bus_init`]. `out` is null or points to a `VescPack`.
#[no_mangle]
pub unsafe extern "C" fn vesc_bus_pack(p: *mut VescBus, n: u8, now_ms: u32, out: *mut VescPack) -> bool {
    // SAFETY: condition of this function.
    let p = unsafe { bus(p) }.and_then(|b| b.packs.iter().nth(usize::from(n)).copied());
    let p = p.map(|p| VescPack {
        id: p.id,
        state: p.share.map_or(0, |s| s.state as u8),
        carries_bus: p.carries(now_ms),
        charging: p.charging,
        balancing: p.balancing,
        cells: p.cells,
        temps: p.temps,
        temp_max: p.temp_max,
        age_voltage: since(now_ms, p.t_voltage),
        age_current: since(now_ms, p.t_current),
        age_soc: since(now_ms, p.t_soc),
        age_share: since(now_ms, p.share.map(|s| s.t)),
        serial: p.share.map_or(0, |s| s.serial),
        v_pack: p.v_pack,
        v_bus: p.v_bus,
        i_pack: p.i_pack,
        i_bus: p.share.map_or(0.0, |s| s.i_bus),
        i_max: p.share.map_or(0.0, |s| s.i_max),
        ah_used: p.ah_used,
        wh_used: p.wh_used,
        soc: p.soc,
        soh: p.soh,
        cell_min: p.cell_min,
        cell_max: p.cell_max,
        cell_mv: p.cell_mv,
        temp_cc: p.temp_cc,
    });
    // SAFETY: condition of this function.
    unsafe { put(out, p) }
}

/// Sum over the packs that carry the bus. Also removes packs that are silent for 10 s.
///
/// # Safety
/// `p`: see [`vesc_bus_init`]. `out` is null or points to a `VescTotal`.
#[no_mangle]
pub unsafe extern "C" fn vesc_bus_total(p: *mut VescBus, now_ms: u32, out: *mut VescTotal) -> bool {
    // SAFETY: condition of this function.
    let t = unsafe { bus(p) }.map(|b| {
        b.packs.forget_silent(now_ms);
        let t = b.packs.total(now_ms);
        VescTotal {
            sharing: t.sharing,
            v_bus: t.v_bus,
            i_bus: t.i_bus,
            i_max: t.i_max,
            soc_min: t.soc_min,
            soc_mean: t.soc_mean,
            ah_used: t.ah_used,
            wh_used: t.wh_used,
        }
    });
    // SAFETY: condition of this function.
    unsafe { put(out, t) }
}

/// Starts the release of the pack with this ID. True: send `out` now, then call `vesc_bus_release_poll` at 20 Hz or faster.
///
/// # Safety
/// `p`: see [`vesc_bus_init`]. `out` is null or points to a `VescFrame`.
#[no_mangle]
pub unsafe extern "C" fn vesc_bus_release_request(p: *mut VescBus, id: u8, now_ms: u32, out: *mut VescFrame) -> bool {
    if out.is_null() {
        return false;
    }
    // SAFETY: condition of this function.
    let f = unsafe { bus(p) }.and_then(|b| b.releaser.request(&b.packs, id, now_ms));
    // SAFETY: condition of this function.
    unsafe { put(out, f.map(VescFrame::from)) }
}

/// True: send `out` now. The function gives it one time.
///
/// # Safety
/// `p`: see [`vesc_bus_init`]. `out` is null or points to a `VescFrame`.
#[no_mangle]
pub unsafe extern "C" fn vesc_bus_release_poll(p: *mut VescBus, now_ms: u32, out: *mut VescFrame) -> bool {
    if out.is_null() {
        return false;
    }
    // SAFETY: condition of this function.
    let f = unsafe { bus(p) }.and_then(|b| b.releaser.poll(&b.packs, now_ms));
    // SAFETY: condition of this function.
    unsafe { put(out, f.map(VescFrame::from)) }
}

/// Step of the release: see `enum vesc_release` in the header
///
/// # Safety
/// `p`: see [`vesc_bus_init`].
#[no_mangle]
pub unsafe extern "C" fn vesc_bus_release_step(p: *mut VescBus) -> u8 {
    // SAFETY: condition of this function.
    unsafe { bus(p) }.map_or(0, |b| b.releaser.step() as u8)
}

/// Frame for a motor command. `mode`: see `enum vesc_mode` in the header. An unknown mode or a wrong value gives zero current.
///
/// # Safety
/// `out` is null or points to a `VescFrame`.
#[no_mangle]
pub unsafe extern "C" fn vesc_motor_command(mode: u8, value: f32, id: u8, out: *mut VescFrame) -> bool {
    let c = match mode {
        0 => Command::Duty(value),
        1 => Command::Current(value),
        2 => Command::Brake(value),
        3 => Command::Erpm(value),
        10 => Command::CurrentRel(value),
        _ => Command::Current(0.0),
    };
    // SAFETY: condition of this function.
    unsafe { put(out, Some(c.frame(id).into())) }
}

//! C interface of `vesc-core`, for the C++ part of the autopilot.
//!
//! [`object`] has the rules for the pointers. No pointer is kept after a call.
//! Nothing waits and nothing uses a heap. The object `ap_vesc` is for one
//! thread at a time: the caller has the lock. `ap_motors` is for all threads.
#![no_std]

pub mod object;

use core::mem::size_of;
use object::{init, put, shared, slice, unique};
use vesc_can::monitor::{CELL_MAX, TEMP_MAX};
use vesc_can::{Frame, PEER_AGE_MS};
use vesc_core::age;
use vesc_core::bus::{Bus, Check, Event, Limits, Refusal, NOTHING};
use vesc_core::motors::{Link, Mode, Motors};

memory!(ApVesc, 768, Bus, 0x5645_5301);
memory!(ApMotors, 17, Motors, 0x5645_5302);

/// Age of a value that never came
const NEVER: u32 = u32::MAX;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ApVescFrame {
    pub eid: u32,
    pub len: u8,
    pub data: [u8; 8],
}

impl From<Frame> for ApVescFrame {
    fn from(f: Frame) -> Self {
        let mut data = [0; 8];
        data.iter_mut().zip(f.payload()).for_each(|(d, s)| *d = *s);
        Self { eid: f.eid(), len: u8::try_from(f.payload().len()).unwrap_or(0), data }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ApVescMotor {
    pub id: u8,
    pub fault: u8,
    pub age_status: u32,
    pub age_status4: u32,
    pub age_status5: u32,
    pub erpm: i32,
    pub current: f32,
    pub duty: f32,
    pub temp_fet: f32,
    pub temp_motor: f32,
    pub current_in: f32,
    pub v_in: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ApVescPack {
    pub id: u8,
    pub state: u8,
    pub carries_bus: bool,
    pub in_dock: bool,
    pub lost: bool,
    pub charging: bool,
    pub ready: bool,
    pub hot: bool,
    pub cells: u8,
    pub temp_max: i8,
    pub serial: u32,
    pub age_values: u32,
    pub v_pack: f32,
    pub v_bus: f32,
    pub i_pack: f32,
    pub i_bus: f32,
    pub i_max: f32,
    pub soc: f32,
    pub soh: f32,
    pub cell_mv: [u16; CELL_MAX],
    pub temp_cc: [i16; TEMP_MAX],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ApVescTotal {
    pub sharing: u8,
    pub v_bus: f32,
    pub i_bus: f32,
    pub i_max: f32,
    pub soc: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ApWinch {
    pub state: u8,
    pub healthy: bool,
    pub full: bool,
    pub empty: bool,
    pub length: f32,
    pub target: f32,
    pub speed: f32,
    pub current: f32,
    pub current_in: f32,
    pub v_in: f32,
    pub temp_motor: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct ApVescSupply {
    pub state: u8,
    pub dead: bool,
    pub dead_now: bool,
    pub stopped: u8,
    pub bay: u8,
}

/// Compares the struct sizes of the C header with these here. The header calls it with its own sizes.
#[no_mangle]
pub extern "C" fn ap_vesc_abi_check(
    vesc: u32,
    motors: u32,
    frame: u32,
    motor: u32,
    pack: u32,
    total: u32,
    limits: u32,
    event: u32,
    check: u32,
    winch: u32,
    supply: u32,
) -> bool {
    let same = |c: u32, r: usize| usize::try_from(c).is_ok_and(|c| c == r);
    same(vesc, size_of::<ApVesc>())
        && same(motors, size_of::<ApMotors>())
        && same(frame, size_of::<ApVescFrame>())
        && same(motor, size_of::<ApVescMotor>())
        && same(pack, size_of::<ApVescPack>())
        && same(total, size_of::<ApVescTotal>())
        && same(limits, size_of::<Limits>())
        && same(event, size_of::<Event>())
        && same(check, size_of::<Check>())
        && same(winch, size_of::<ApWinch>())
        && same(supply, size_of::<ApVescSupply>())
}

// The bus

/// # Safety
/// `p` is null or points to memory for an `ApVesc` that no other thread uses. `ids` is null or points to `count` bytes.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_init(p: *mut ApVesc, ids: *const u8, count: u8) -> bool {
    // SAFETY: condition of this function.
    let Some(bus) = (unsafe { init(p).then(|| bus(p)).flatten() }) else { return false };
    // SAFETY: condition of this function.
    bus.configure(unsafe { slice(ids, count) });
    true
}

/// # Safety
/// `p` is null or points to an `ApVesc` that no other thread uses during the call. This is the condition of all functions here with an `ApVesc`.
unsafe fn bus<'a>(p: *mut ApVesc) -> Option<&'a mut Bus> {
    // SAFETY: condition of this function.
    unsafe { unique(p) }
}

/// A frame from the bus. False: it is not for this object, or it is not complete.
///
/// # Safety
/// See [`bus`]. `data` is null or points to `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_receive(p: *mut ApVesc, eid: u32, data: *const u8, len: u8, now_ms: u32) -> bool {
    // SAFETY: condition of this function.
    match unsafe { (bus(p), Frame::received(eid, slice(data, len))) } {
        (Some(bus), Some(frame)) => bus.receive(&frame, now_ms),
        _ => false,
    }
}

/// Call it after [`ap_vesc_receive`] with a status 1 of a motor. It finds the stop of one of two motors.
///
/// # Safety
/// See [`bus`] and [`motors`].
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_watch_stop(p: *mut ApVesc, m: *const ApMotors, id: u8, now_ms: u32) {
    // SAFETY: condition of this function.
    if let (Some(bus), Some(motors)) = unsafe { (bus(p), motors(m)) } {
        bus.watch_stop(id, motors.pair(now_ms), now_ms);
    }
}

/// # Safety
/// See [`bus`]. `out` is null or points to an `ApVescFrame`.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_next_frame(p: *mut ApVesc, now_ms: u32, out: *mut ApVescFrame) -> bool {
    // SAFETY: condition of this function.
    let frame = unsafe { bus(p) }.and_then(|bus| bus.next_frame(now_ms));
    // SAFETY: condition of this function.
    unsafe { put(out, frame.map(ApVescFrame::from)) }
}

/// # Safety
/// See [`bus`]. `limits` is null or points to a `Limits`.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_tick(p: *mut ApVesc, limits: *const Limits, now_ms: u32) {
    // SAFETY: condition of this function.
    if let (Some(bus), Some(limits)) = unsafe { (bus(p), limits.as_ref()) } {
        bus.tick(limits, now_ms);
    }
}

/// # Safety
/// See [`bus`]. `out` is null or points to an `Event`.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_next_event(p: *mut ApVesc, out: *mut Event) -> bool {
    // SAFETY: condition of this function.
    let event = unsafe { bus(p) }.and_then(Bus::pop_event);
    // SAFETY: condition of this function.
    unsafe { put(out, event) }
}

/// # Safety
/// See [`bus`].
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_take_alarm(p: *mut ApVesc) -> u8 {
    // SAFETY: condition of this function.
    unsafe { bus(p) }.map_or(0, |bus| bus.take_alarm() as u8)
}

/// # Safety
/// See [`bus`]. `out` is null or points to an `ApVescSupply`.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_get_supply(p: *mut ApVesc, out: *mut ApVescSupply) -> bool {
    // SAFETY: condition of this function.
    let supply = unsafe { bus(p) }.map(|bus| ApVescSupply {
        state: bus.supply().state() as u8,
        dead: bus.supply().state().is_dead(),
        dead_now: bus.supply().dead_now(),
        stopped: bus.stopped().unwrap_or(NOTHING),
        bay: bus.bay() as u8,
    });
    // SAFETY: condition of this function.
    unsafe { put(out, supply) }
}

/// # Safety
/// See [`bus`]. `out` is null or points to an `ApVescMotor`.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_get_motor(p: *mut ApVesc, n: u8, now_ms: u32, out: *mut ApVescMotor) -> bool {
    let since = |t: Option<u32>| t.map_or(NEVER, |t| age(now_ms, t));
    // SAFETY: condition of this function.
    let motor = unsafe { bus(p) }.and_then(|bus| bus.motor(n)).map(|(m, fault)| ApVescMotor {
        id: m.id,
        fault,
        age_status: since(m.t_status),
        age_status4: since(m.t_status4),
        age_status5: since(m.t_status5),
        erpm: m.erpm,
        current: m.current,
        duty: m.duty,
        temp_fet: m.temp_fet,
        temp_motor: m.temp_motor,
        current_in: m.current_in,
        v_in: m.v_in,
    });
    // SAFETY: condition of this function.
    unsafe { put(out, motor) }
}

/// # Safety
/// See [`bus`]. `out` is null or points to an `ApVescPack`.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_get_pack(p: *mut ApVesc, slot: u8, now_ms: u32, out: *mut ApVescPack) -> bool {
    let since = |t: Option<u32>| t.map_or(NEVER, |t| age(now_ms, t));
    // SAFETY: condition of this function.
    let pack = unsafe { bus(p) }.and_then(|bus| bus.packs().in_slot(slot)).map(|(k, p)| ApVescPack {
        id: k.id,
        state: p.share.map_or(0, |s| s.state as u8),
        carries_bus: p.carries(now_ms),
        in_dock: p.share.is_some_and(|s| age(now_ms, s.t) < PEER_AGE_MS),
        lost: k.lost,
        charging: p.charging,
        ready: p.share.is_some_and(|s| s.ready),
        hot: p.share.is_some_and(|s| s.hot),
        cells: p.cells,
        temp_max: p.temp_max,
        serial: k.serial,
        age_values: since(p.t_voltage).max(since(p.t_current)).max(since(p.t_soc)),
        v_pack: p.v_pack,
        v_bus: p.v_bus,
        i_pack: p.i_pack,
        i_bus: p.share.map_or(0.0, |s| s.i_bus),
        i_max: p.share.map_or(0.0, |s| s.i_max),
        soc: p.soc,
        soh: p.soh,
        cell_mv: p.cell_mv,
        temp_cc: p.temp_cc,
    });
    // SAFETY: condition of this function.
    unsafe { put(out, pack) }
}

/// # Safety
/// See [`bus`]. `out` is null or points to an `ApVescTotal`.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_get_total(p: *mut ApVesc, now_ms: u32, out: *mut ApVescTotal) -> bool {
    // SAFETY: condition of this function.
    let total = unsafe { bus(p) }.map(|bus| bus.packs().total(now_ms)).map(|t| ApVescTotal {
        sharing: t.sharing,
        v_bus: t.v_bus.unwrap_or(0.0),
        i_bus: t.i_bus,
        i_max: t.i_max,
        soc: t.soc.unwrap_or(-1.0),
    });
    // SAFETY: condition of this function.
    unsafe { put(out, total) }
}

/// Writes the ID of the pack to `id`. The result is `enum ap_vesc_answer`.
///
/// # Safety
/// See [`bus`]. `id` is null or points to a byte.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_release(p: *mut ApVesc, id: *mut u8, now_ms: u32) -> u8 {
    // SAFETY: condition of this function.
    let (Some(bus), Some(id)) = (unsafe { (bus(p), id.as_mut()) }) else {
        return vesc_core::bus::Answer::Unknown as u8;
    };
    let answer;
    (answer, *id) = bus.release(*id, now_ms);
    answer as u8
}

/// The mission needs a free bay, and the release was refused.
///
/// # Safety
/// See [`bus`].
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_release_refused(p: *mut ApVesc) {
    // SAFETY: condition of this function.
    if let Some(bus) = unsafe { bus(p) } {
        bus.release_refused();
    }
}

/// False: there is a reason not to arm, see `out`.
///
/// # Safety
/// See [`bus`]. `limits` is null or points to a `Limits`, `out` is null or points to a `Check`.
#[no_mangle]
pub unsafe extern "C" fn ap_vesc_may_arm(p: *mut ApVesc, limits: *const Limits, now_ms: u32, out: *mut Check) -> bool {
    // SAFETY: condition of this function.
    let check = match unsafe { (bus(p), limits.as_ref()) } {
        (Some(bus), Some(limits)) => bus.check(limits, now_ms),
        _ => return false,
    };
    // SAFETY: condition of this function.
    unsafe { put(out, Some(check)) && check.refusal == Refusal::None }
}

/// `action` is a value of `WINCH_ACTIONS` in MAVLink, `length` in m and `rate` in m/s are positive for more line. The result is `enum ap_winch_answer`.
///
/// # Safety
/// See [`bus`].
#[no_mangle]
pub unsafe extern "C" fn ap_winch_command(p: *mut ApVesc, action: u8, length: f32, rate: f32, now_ms: u32) -> u8 {
    // SAFETY: condition of this function.
    unsafe { bus(p) }.map_or(vesc_core::winch::Answer::None, |bus| bus.winch_command(action, length, rate, now_ms)) as u8
}

/// False: the winch never sent anything.
///
/// # Safety
/// See [`bus`]. `out` is null or points to an `ApWinch`.
#[no_mangle]
pub unsafe extern "C" fn ap_winch_get(p: *mut ApVesc, now_ms: u32, out: *mut ApWinch) -> bool {
    // SAFETY: condition of this function.
    let winch = unsafe { bus(p) }.and_then(|bus| {
        let (w, m) = bus.winch();
        m.map(|m| ApWinch {
            state: w.state() as u8,
            healthy: vesc_core::winch::ready(Some(m), now_ms),
            full: w.full(),
            empty: bus.winch_empty(now_ms),
            length: w.length(),
            target: w.target(),
            speed: w.speed(m.erpm),
            current: m.current,
            current_in: m.current_in,
            v_in: m.v_in,
            temp_motor: m.temp_motor,
        })
    });
    // SAFETY: condition of this function.
    unsafe { put(out, winch) }
}

// Motor commands

/// # Safety
/// `p` is null or points to memory for an `ApMotors` that no other thread uses.
#[no_mangle]
pub unsafe extern "C" fn ap_motors_init(p: *mut ApMotors) -> bool {
    // SAFETY: condition of this function.
    unsafe { init(p) }
}

/// # Safety
/// `p` is null or points to an `ApMotors`. This is the condition of all functions here with a `*const ApMotors`.
unsafe fn motors<'a>(p: *const ApMotors) -> Option<&'a Motors> {
    // SAFETY: condition of this function. Nothing gives a mutable reference to a `Motors`.
    unsafe { shared(p) }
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
pub unsafe extern "C" fn ap_motors_set(p: *const ApMotors, values: *const f32, count: u8, armed: bool, now_ms: u32) {
    // SAFETY: condition of this function.
    if let Some(motors) = unsafe { motors(p) } {
        // SAFETY: condition of this function.
        motors.set(unsafe { slice(values, count) }, armed, now_ms);
    }
}

/// A frame from another node.
///
/// # Safety
/// See [`motors`].
#[no_mangle]
pub unsafe extern "C" fn ap_motors_on_frame(p: *const ApMotors, eid: u32, now_ms: u32) {
    // SAFETY: condition of this function.
    if let (Some(motors), Some(frame)) = (unsafe { motors(p) }, Frame::received(eid, &[])) {
        motors.on_frame(&frame, now_ms);
    }
}

/// `link`: 0 no IO processor, 1 good, 2 good and the backup is active, 3 lost. The result is 0 when we may send.
///
/// # Safety
/// See [`motors`].
#[no_mangle]
pub unsafe extern "C" fn ap_motors_sender(p: *const ApMotors, link: u8, now_ms: u32) -> u8 {
    let link = match link {
        0 => Link::None,
        1 => Link::Good { backup_active: false },
        2 => Link::Good { backup_active: true },
        _ => Link::Lost,
    };
    // SAFETY: condition of this function.
    unsafe { motors(p) }.map_or(2, |motors| motors.sender(link, now_ms) as u8)
}

/// The frame for motor `n`, from 0. False when there is no such motor.
///
/// # Safety
/// See [`motors`]. `out` is null or points to an `ApVescFrame`.
#[no_mangle]
pub unsafe extern "C" fn ap_motors_frame(p: *const ApMotors, n: u8, now_ms: u32, out: *mut ApVescFrame) -> bool {
    // SAFETY: condition of this function.
    let frame = unsafe { motors(p) }.and_then(|motors| motors.frame(n, now_ms));
    // SAFETY: condition of this function.
    unsafe { put(out, frame.map(ApVescFrame::from)) }
}

//! Test tool, not for flight. With `LD_PRELOAD` it gives a program the devices of the board:
//!
//! - `/dev/spidev0.0` ICM-45686, `/dev/spidev1.0` ICM-42688-P
//! - `/dev/spidev1.1` the IO processor behind the Unix socket `FAKE_HW_IO` (write 96 bytes, read 96 bytes)
//! - `/dev/i2c-2` BMP581 and MMC5983MA, `/dev/i2c-3` without devices
//! - when `FAKE_HW_CAN` is a folder: `SocketCAN` interfaces `can0`, `can1`. Each program with this library and the
//!   same folder is on the same buses
//!
//! It takes the place of some functions of the C library. All other files and sockets work as before.

#![allow(clippy::missing_safety_doc, clippy::cast_possible_truncation)]

mod chips;

use chips::{Bmp581, Chip, Imu, Mmc5983};
use std::ffi::{c_char, c_int, c_uint, c_ulong, c_void, CStr};
use std::io::{Read, Write};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU8, Ordering::Relaxed};
use std::sync::{Mutex, MutexGuard, OnceLock, PoisonError};
use std::time::Instant;

const FD_MAX: usize = 1024;
const FREE: u8 = 0;
const SPI: u8 = 1;
const I2C: u8 = 3;
const CAN: u8 = 4;
/// What each file descriptor is
static KIND: [AtomicU8; FD_MAX] = [const { AtomicU8::new(FREE) }; FD_MAX];
static CAN_SOCKETS: Mutex<Vec<CanSocket>> = Mutex::new(Vec::new());

const ENXIO: c_int = 6;
const EREMOTEIO: c_int = 121;

#[repr(C)]
struct SpiTransfer {
    tx: u64,
    rx: u64,
    len: u32,
    speed_hz: u32,
    other: [u32; 2],
}

#[repr(C)]
struct I2cMessage {
    address: u16,
    flags: u16,
    len: u16,
    data: *mut u8,
}

#[repr(C)]
struct I2cTransfer {
    messages: *mut I2cMessage,
    count: u32,
}

#[repr(C)]
struct InterfaceRequest {
    name: [u8; 16],
    /// Interface number, or the flags in the low half
    value: i32,
    rest: [i32; 5],
}

#[repr(C)]
struct SockAddrUn {
    family: u16,
    path: [u8; 108],
}

#[repr(C)]
struct MsgHdr {
    name: *mut c_void,
    name_len: u32,
    iov: *mut c_void,
    iov_len: usize,
    control: *mut c_void,
    control_len: usize,
    flags: c_int,
}

struct CanSocket {
    fd: c_int,
    folder: PathBuf,
    path: PathBuf,
    own_messages: bool,
    peers: Vec<SockAddrUn>,
    peers_time: Option<Instant>,
}

extern "C" {
    fn dlsym(handle: *mut c_void, name: *const c_char) -> *mut c_void;
    fn __errno_location() -> *mut c_int;
    fn getpid() -> c_int;
    fn sendto(fd: c_int, data: *const c_void, len: usize, flags: c_int, to: *const SockAddrUn, to_len: u32) -> isize;
}

/// The function of the C library with this name.
macro_rules! real {
    ($name:literal, $kind:ty) => {{
        static ADDRESS: OnceLock<usize> = OnceLock::new();
        let next = usize::MAX as *mut c_void; // RTLD_NEXT
                                              // SAFETY: the name ends with 0. The type is the one of the C library.
        let address = *ADDRESS.get_or_init(|| unsafe { dlsym(next, concat!($name, "\0").as_ptr().cast()) } as usize);
        assert!(address != 0, "no function {}", $name);
        // SAFETY: as above.
        unsafe { std::mem::transmute::<usize, $kind>(address) }
    }};
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

fn fail(error: c_int) -> c_int {
    // SAFETY: the C library gives a valid pointer for this thread.
    unsafe { *__errno_location() = error };
    -1
}

fn kind(fd: c_int) -> u8 {
    usize::try_from(fd).ok().and_then(|n| KIND.get(n)).map_or(FREE, |k| k.load(Relaxed))
}

fn set_kind(fd: c_int, kind: u8) {
    if let Some(k) = usize::try_from(fd).ok().and_then(|n| KIND.get(n)) {
        k.store(kind, Relaxed);
    }
}

/// IO processor behind a socket. The transfer ends with the last byte.
struct IoProcessor(Option<UnixStream>);

impl IoProcessor {
    fn transfer(&mut self, data: &mut [u8]) {
        if self.0.is_none() {
            self.0 = std::env::var_os("FAKE_HW_IO").and_then(|path| UnixStream::connect(path).ok());
        }
        let done = self.0.as_mut().is_some_and(|s| s.write_all(data).and_then(|()| s.read_exact(data)).is_ok());
        if !done {
            self.0 = None;
            data.fill(0);
        }
    }
}

/// The device number is in the kind of the file descriptor.
fn spi_transfer(device: u8, data: &mut [u8]) {
    static IMU_A: OnceLock<Mutex<Imu>> = OnceLock::new();
    static IMU_B: OnceLock<Mutex<Imu>> = OnceLock::new();
    static IO: Mutex<IoProcessor> = Mutex::new(IoProcessor(None));
    // each bus does one transfer at a time
    static BUS: [Mutex<()>; 2] = [const { Mutex::new(()) }; 2];
    let _bus = lock(&BUS[usize::from(device >> 4) & 1]);
    let mut imu = match device {
        0x00 => lock(IMU_A.get_or_init(|| Mutex::new(Imu::icm45686()))),
        0x10 => lock(IMU_B.get_or_init(|| Mutex::new(Imu::icm42688()))),
        0x11 => return lock(&IO).transfer(data),
        _ => return data.fill(0xFF),
    };
    imu.start();
    for byte in data {
        *byte = imu.byte(*byte);
    }
}

struct I2cChips {
    baro: Bmp581,
    compass: Mmc5983,
}

fn i2c_transfer(bus: u8, messages: &[I2cMessage]) -> bool {
    static CHIPS: OnceLock<Mutex<I2cChips>> = OnceLock::new();
    let mut chips = lock(CHIPS.get_or_init(|| Mutex::new(I2cChips { baro: Bmp581::new(), compass: Mmc5983::new() })));
    let I2cChips { baro, compass } = &mut *chips;
    for m in messages {
        if m.data.is_null() || bus != 2 {
            return false;
        }
        // SAFETY: the caller gives memory for `len` bytes, as for the kernel.
        let data = unsafe { std::slice::from_raw_parts_mut(m.data, usize::from(m.len)) };
        let chip: &mut dyn Chip = match m.address {
            0x47 => baro,
            0x30 => compass,
            _ => return false,
        };
        if m.flags & 1 != 0 {
            data.iter_mut().for_each(|b| *b = chip.byte(0));
        } else if let [address, values @ ..] = data {
            chip.start();
            chip.byte(*address);
            for (n, value) in values.iter().enumerate() {
                let to = address.wrapping_add(n as u8);
                match m.address {
                    0x47 => baro.write(to, *value),
                    _ => compass.write(to, *value),
                }
            }
        }
    }
    true
}

type Open = unsafe extern "C" fn(*const c_char, c_int, c_uint) -> c_int;

unsafe fn open_file(real: Open, path: *const c_char, flags: c_int, mode: c_uint) -> c_int {
    let numbers = |rest: &[u8]| -> Option<(u8, u8)> {
        match rest {
            [bus @ b'0'..=b'9'] => Some((bus - b'0', 0)),
            [bus @ b'0'..=b'9', b'.', device @ b'0'..=b'9'] => Some((bus - b'0', device - b'0')),
            _ => None,
        }
    };
    // SAFETY: the caller gives a text that ends with 0.
    let name = unsafe { CStr::from_ptr(path) }.to_bytes();
    let found = if let Some(rest) = name.strip_prefix(b"/dev/spidev") {
        numbers(rest).filter(|n| matches!(n, (0 | 1, 0) | (1, 1))).map(|(bus, device)| SPI << 6 | bus << 4 | device)
    } else if let Some(rest) = name.strip_prefix(b"/dev/i2c-") {
        numbers(rest).filter(|n| matches!(n, (2 | 3, _))).map(|(bus, _)| I2C << 6 | bus)
    } else {
        // SAFETY: arguments of the caller.
        return unsafe { real(path, flags, mode) };
    };
    let Some(found) = found else { return fail(ENXIO) };
    // SAFETY: a valid text. The number of this file is in use until close().
    let fd = unsafe { real(c"/dev/null".as_ptr(), flags, 0) };
    set_kind(fd, found);
    fd
}

// The C type has "..." for the mode. An integer is in the same register on x86-64 and aarch64.
#[allow(invalid_runtime_symbol_definitions)]
#[no_mangle]
pub unsafe extern "C" fn open(path: *const c_char, flags: c_int, mode: c_uint) -> c_int {
    let real = real!("open", Open);
    // SAFETY: arguments of the caller.
    unsafe { open_file(real, path, flags, mode) }
}

#[no_mangle]
pub unsafe extern "C" fn open64(path: *const c_char, flags: c_int, mode: c_uint) -> c_int {
    let real = real!("open64", Open);
    // SAFETY: arguments of the caller.
    unsafe { open_file(real, path, flags, mode) }
}

#[no_mangle]
pub unsafe extern "C" fn close(fd: c_int) -> c_int {
    if kind(fd) == CAN {
        let mut sockets = lock(&CAN_SOCKETS);
        if let Some(n) = sockets.iter().position(|s| s.fd == fd) {
            let _ = std::fs::remove_file(&sockets.swap_remove(n).path);
        }
    }
    set_kind(fd, FREE);
    let real = real!("close", unsafe extern "C" fn(c_int) -> c_int);
    // SAFETY: argument of the caller.
    unsafe { real(fd) }
}

#[no_mangle]
pub unsafe extern "C" fn ioctl(fd: c_int, request: c_ulong, argument: *mut c_void) -> c_int {
    let kind = kind(fd);
    let request = request & 0xFFFF_FFFF;
    match (kind >> 6, request) {
        // number of transfers in the size field
        (SPI, 0x4000_6B00..=0x7FFF_6B00) if request & 0xFFFF == 0x6B00 => {
            let count = (request >> 16 & 0x3FFF) as usize / size_of::<SpiTransfer>();
            // SAFETY: the size is in the request, as for the kernel.
            let transfers = unsafe { std::slice::from_raw_parts(argument.cast::<SpiTransfer>(), count) };
            let mut data = [0u8; 4096];
            let mut end = 0;
            for t in transfers {
                let len = t.len as usize;
                let Some(part) = data.get_mut(end..end + len) else { return fail(ENXIO) };
                if t.tx != 0 {
                    // SAFETY: the caller gives `len` bytes.
                    part.copy_from_slice(unsafe { std::slice::from_raw_parts(t.tx as *const u8, len) });
                }
                end += len;
            }
            spi_transfer(kind & 0x3F, &mut data[..end]);
            let mut start = 0;
            for t in transfers {
                let len = t.len as usize;
                if t.rx != 0 {
                    // SAFETY: the caller gives memory for `len` bytes.
                    unsafe { std::slice::from_raw_parts_mut(t.rx as *mut u8, len) }.copy_from_slice(&data[start..start + len]);
                }
                start += len;
            }
            end as c_int
        }
        (SPI, 0x8001_6B01) => {
            // SAFETY: the request is for one byte. The mode of the kernel after the start is 0.
            unsafe { argument.cast::<u8>().write(0) };
            0
        }
        (SPI, _) => 0,
        (I2C, 0x0707) => {
            // SAFETY: the type belongs to the request.
            let transfer = unsafe { &*argument.cast::<I2cTransfer>() };
            // SAFETY: the caller gives `count` messages.
            let messages = unsafe { std::slice::from_raw_parts(transfer.messages, transfer.count as usize) };
            if i2c_transfer(kind & 0x3F, messages) {
                transfer.count as c_int
            } else {
                fail(EREMOTEIO)
            }
        }
        (I2C, _) => 0,
        _ if kind == CAN && matches!(request, 0x8933 | 0x8913) => {
            // SAFETY: the type belongs to the request.
            let r = unsafe { &mut *argument.cast::<InterfaceRequest>() };
            match r.name {
                [b'c', b'a', b'n', n @ b'0'..=b'9', 0, ..] => {
                    r.value = if request == 0x8933 { i32::from(n - b'0') + 1 } else { 0x41 };
                    0
                }
                _ => fail(ENXIO),
            }
        }
        _ => {
            let real = real!("ioctl", unsafe extern "C" fn(c_int, c_ulong, *mut c_void) -> c_int);
            // SAFETY: arguments of the caller.
            unsafe { real(fd, request, argument) }
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn socket(family: c_int, mut kind: c_int, mut protocol: c_int) -> c_int {
    let folder = std::env::var_os("FAKE_HW_CAN").filter(|_| family == 29).map(PathBuf::from);
    let mut used = family;
    if folder.is_some() {
        // Unix datagrams, with the flags of the caller
        (used, kind, protocol) = (1, kind & !0xF | 2, 0);
    }
    let real = real!("socket", unsafe extern "C" fn(c_int, c_int, c_int) -> c_int);
    // SAFETY: numbers only.
    let fd = unsafe { real(used, kind, protocol) };
    if let (Some(folder), true) = (folder, fd >= 0) {
        lock(&CAN_SOCKETS).push(CanSocket { fd, folder, path: PathBuf::new(), own_messages: false, peers: Vec::new(), peers_time: None });
        set_kind(fd, CAN);
    }
    fd
}

fn unix_address(path: &std::path::Path) -> SockAddrUn {
    use std::os::unix::ffi::OsStrExt;
    let mut address = SockAddrUn { family: 1, path: [0; 108] };
    address.path[..107].iter_mut().zip(path.as_os_str().as_bytes()).for_each(|(to, from)| *to = *from);
    address
}

#[no_mangle]
pub unsafe extern "C" fn bind(fd: c_int, address: *const c_void, len: u32) -> c_int {
    let real = real!("bind", unsafe extern "C" fn(c_int, *const c_void, u32) -> c_int);
    if kind(fd) != CAN {
        // SAFETY: arguments of the caller.
        return unsafe { real(fd, address, len) };
    }
    // SAFETY: a CAN address: family, 2 unused bytes, number of the interface.
    let interface = unsafe { address.cast::<i32>().add(1).read_unaligned() };
    let mut sockets = lock(&CAN_SOCKETS);
    let Some(s) = sockets.iter_mut().find(|s| s.fd == fd) else { return fail(ENXIO) };
    s.folder.push(format!("can{}", interface - 1));
    let _ = std::fs::create_dir_all(&s.folder);
    // SAFETY: no condition.
    s.path = s.folder.join(format!("{}-{fd}", unsafe { getpid() }));
    let _ = std::fs::remove_file(&s.path);
    let address = unix_address(&s.path);
    // SAFETY: a valid address of this size.
    unsafe { real(fd, (&raw const address).cast(), size_of::<SockAddrUn>() as u32) }
}

#[no_mangle]
pub unsafe extern "C" fn setsockopt(fd: c_int, level: c_int, option: c_int, value: *const c_void, len: u32) -> c_int {
    if kind(fd) == CAN && level == 101 {
        if option == 4 {
            if let Some(s) = lock(&CAN_SOCKETS).iter_mut().find(|s| s.fd == fd) {
                // SAFETY: this option has an int.
                s.own_messages = unsafe { value.cast::<c_int>().read_unaligned() } != 0;
            }
        }
        return 0;
    }
    let real = real!("setsockopt", unsafe extern "C" fn(c_int, c_int, c_int, *const c_void, u32) -> c_int);
    // SAFETY: arguments of the caller.
    unsafe { real(fd, level, option, value, len) }
}

/// Sends a frame to all sockets of the bus. The own copy has one byte more, see `recvmsg`.
unsafe fn can_send(fd: c_int, data: *const c_void, len: usize) -> isize {
    const DONT_WAIT: c_int = 0x40;
    let mut frame = [0u8; 80];
    let Some(part) = frame.get_mut(..len) else { return fail(ENXIO) as isize };
    // SAFETY: the caller gives `len` bytes.
    part.copy_from_slice(unsafe { std::slice::from_raw_parts(data.cast(), len) });
    let mut sockets = lock(&CAN_SOCKETS);
    let Some(s) = sockets.iter_mut().find(|s| s.fd == fd) else { return fail(ENXIO) as isize };
    if s.peers_time.is_none_or(|t| t.elapsed().as_millis() > 300) {
        s.peers_time = Some(Instant::now());
        s.peers.clear();
        if let Ok(files) = std::fs::read_dir(&s.folder) {
            s.peers.extend(files.flatten().map(|f| f.path()).filter(|p| *p != s.path).map(|p| unix_address(&p)));
        }
    }
    let size = size_of::<SockAddrUn>() as u32;
    for peer in &s.peers {
        // A receiver that is full or gone loses the frame, as on a real bus.
        // SAFETY: valid data and address.
        unsafe { sendto(fd, frame.as_ptr().cast(), len, DONT_WAIT, peer, size) };
    }
    if s.own_messages {
        let own = unix_address(&s.path);
        // SAFETY: valid data and address.
        unsafe { sendto(fd, frame.as_ptr().cast(), len + 1, DONT_WAIT, &raw const own, size) };
    }
    len as isize
}

#[no_mangle]
pub unsafe extern "C" fn write(fd: c_int, data: *const c_void, len: usize) -> isize {
    if kind(fd) == CAN {
        // SAFETY: arguments of the caller.
        return unsafe { can_send(fd, data, len) };
    }
    let real = real!("write", unsafe extern "C" fn(c_int, *const c_void, usize) -> isize);
    // SAFETY: arguments of the caller.
    unsafe { real(fd, data, len) }
}

#[no_mangle]
pub unsafe extern "C" fn send(fd: c_int, data: *const c_void, len: usize, flags: c_int) -> isize {
    if kind(fd) == CAN {
        // SAFETY: arguments of the caller.
        return unsafe { can_send(fd, data, len) };
    }
    let real = real!("send", unsafe extern "C" fn(c_int, *const c_void, usize, c_int) -> isize);
    // SAFETY: arguments of the caller.
    unsafe { real(fd, data, len, flags) }
}

#[no_mangle]
pub unsafe extern "C" fn recvmsg(fd: c_int, message: *mut c_void, flags: c_int) -> isize {
    let real = real!("recvmsg", unsafe extern "C" fn(c_int, *mut c_void, c_int) -> isize);
    // SAFETY: arguments of the caller.
    let n = unsafe { real(fd, message, flags) };
    if n > 0 && kind(fd) == CAN {
        const TRUNCATED: c_int = 0x20;
        const OWN: c_int = 0x800;
        // SAFETY: the C library used the same message.
        let message = unsafe { &mut *message.cast::<MsgHdr>() };
        if message.flags & TRUNCATED != 0 {
            message.flags = message.flags & !TRUNCATED | OWN;
        }
    }
    n
}

//! Registers and data of the chips. All of them lie still, with the Z axis up.

use std::time::Instant;

/// One chip on a bus. `start` is the start of a transfer.
pub trait Chip: Send {
    fn start(&mut self);
    /// Next byte of the transfer, gives the byte that comes back.
    fn byte(&mut self, tx: u8) -> u8;
}

/// Small random numbers, so that no value stays the same.
struct Noise(u32);

impl Noise {
    /// -3 to 4
    fn next(&mut self) -> i16 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        (self.0 % 8) as i16 - 3
    }
}

/// Addresses that are different between the two IMU types.
struct ImuMap {
    who: (u8, u8),
    /// Register and bit for 20 bit data
    high_resolution: (u8, u8),
    fifo_count: u8,
    fifo_data: u8,
    /// Registers that empty the FIFO
    flush: &'static [u8],
    rate_hz: u32,
    one_g: i16,
    banks: bool,
}

const ICM42688: ImuMap =
    ImuMap { who: (0x75, 0x47), high_resolution: (0x5F, 0x10), fifo_count: 0x2E, fifo_data: 0x30, flush: &[0x4B], rate_hz: 1000, one_g: 2048, banks: true };

const ICM45686: ImuMap = ImuMap {
    who: (0x72, 0xE9),
    high_resolution: (0x21, 0x08),
    fifo_count: 0x12,
    fifo_data: 0x14,
    flush: &[0x20, 0x21],
    rate_hz: 3200,
    one_g: 1024,
    banks: false,
};

const FIFO_MAX: u64 = 128;

pub struct Imu {
    map: &'static ImuMap,
    regs: [[u8; 128]; 5],
    address: Option<(u8, bool)>,
    /// Samples since this time are in the FIFO, without the ones that were read
    since: Instant,
    taken: u64,
    out: Vec<u8>,
    noise: Noise,
}

impl Imu {
    fn new(map: &'static ImuMap) -> Self {
        let mut regs = [[0; 128]; 5];
        regs[0][usize::from(map.who.0)] = map.who.1;
        if !map.banks {
            regs[0][0x19] = 0x80; // reset done
            regs[0][0x7F] = 0x01; // indirect access ready
        }
        Self { map, regs, address: None, since: Instant::now(), taken: 0, out: Vec::with_capacity(4096), noise: Noise(0x1234_5678) }
    }

    pub fn icm42688() -> Self {
        Self::new(&ICM42688)
    }

    pub fn icm45686() -> Self {
        Self::new(&ICM45686)
    }

    fn waiting(&mut self) -> u64 {
        let made = self.since.elapsed().as_micros() as u64 * u64::from(self.map.rate_hz) / 1_000_000;
        // the FIFO stops when it is full
        self.taken = self.taken.max(made.saturating_sub(FIFO_MAX));
        made - self.taken
    }

    fn sample(&mut self) {
        let (register, bit) = self.map.high_resolution;
        let high = self.regs[0][usize::from(register)] & bit != 0;
        let accel = [self.noise.next(), self.noise.next(), self.noise.next() + self.map.one_g]; // Z is up on the board
        let gyro = [self.noise.next(), self.noise.next(), self.noise.next()];
        self.out.push(if high { 0x78 } else { 0x68 });
        for v in accel.into_iter().chain(gyro) {
            self.out.extend(v.to_le_bytes());
        }
        if high {
            self.out.extend([0; 7]);
        } else {
            self.out.extend([0; 3]);
        }
    }

    fn bank(&self) -> usize {
        if self.map.banks {
            usize::from(self.regs[0][0x76] & 7).min(4)
        } else {
            0
        }
    }
}

impl Chip for Imu {
    fn start(&mut self) {
        self.address = None;
        self.out.clear();
    }

    fn byte(&mut self, tx: u8) -> u8 {
        let Some((address, read)) = self.address else {
            self.address = Some((tx & 0x7F, tx & 0x80 != 0));
            return 0;
        };
        if read && address == self.map.fifo_data {
            if self.out.is_empty() {
                if self.waiting() > 0 {
                    self.taken += 1;
                    self.sample();
                } else {
                    return 0xFF;
                }
                self.out.reverse();
            }
            return self.out.pop().unwrap_or(0xFF);
        }
        self.address = Some((address.wrapping_add(1) & 0x7F, read));
        if read {
            if address == self.map.fifo_count {
                return self.waiting() as u8;
            }
            if address == self.map.fifo_count + 1 {
                return 0;
            }
            let bank = if address == self.map.who.0 || address == 0x76 { 0 } else { self.bank() };
            return self.regs[bank][usize::from(address)];
        }
        if self.map.flush.contains(&address) {
            self.since = Instant::now();
            self.taken = 0;
        }
        let protected = address == self.map.who.0 || (!self.map.banks && matches!(address, 0x19 | 0x7F));
        if !protected {
            let bank = if self.map.banks && address != 0x76 { self.bank() } else { 0 };
            self.regs[bank][usize::from(address)] = tx;
        }
        0
    }
}

/// Barometer BMP581 on I2C.
pub struct Bmp581 {
    regs: [u8; 128],
    address: Option<u8>,
    noise: Noise,
    data: [u8; 6],
    made: Option<Instant>,
}

impl Bmp581 {
    pub fn new() -> Self {
        let mut regs = [0; 128];
        regs[0x01] = 0x50;
        regs[0x28] = 0x02;
        regs[0x27] = 0x10;
        Self { regs, address: None, noise: Noise(0x9876_5432), data: [0; 6], made: None }
    }
}

impl Chip for Bmp581 {
    fn start(&mut self) {
        self.address = None;
        if self.made.is_none_or(|t| t.elapsed().as_millis() >= 20) {
            self.made = Some(Instant::now());
            let temperature = (25i32 << 16) + i32::from(self.noise.next()) * 16;
            let pressure = 101_325i32 * 64 + i32::from(self.noise.next()) * 16;
            self.data[..3].copy_from_slice(&temperature.to_le_bytes()[..3]);
            self.data[3..].copy_from_slice(&pressure.to_le_bytes()[..3]);
        }
    }

    fn byte(&mut self, tx: u8) -> u8 {
        let Some(address) = self.address else {
            self.address = Some(tx & 0x7F);
            return 0;
        };
        self.address = Some(address.wrapping_add(1) & 0x7F);
        match address {
            0x1D..=0x22 => self.data[usize::from(address - 0x1D)],
            _ => self.regs[usize::from(address)],
        }
    }
}

impl Bmp581 {
    pub fn write(&mut self, address: u8, value: u8) {
        if !matches!(address, 0x01 | 0x27 | 0x28) {
            self.regs[usize::from(address & 0x7F)] = value;
        }
    }
}

/// Magnetometer MMC5983MA on I2C.
pub struct Mmc5983 {
    address: Option<u8>,
    noise: Noise,
    /// After the "set" pulse the sign is the other way round
    negative: bool,
}

impl Mmc5983 {
    pub fn new() -> Self {
        Self { address: None, noise: Noise(0x2468_ACE1), negative: false }
    }

    pub fn write(&mut self, address: u8, value: u8) {
        if address == 0x09 && value & 0x18 != 0 {
            self.negative = value & 0x08 != 0;
        }
    }

    fn axis(&mut self, axis: u8) -> [u8; 2] {
        const FIELD_MGAUSS: [i32; 3] = [220, 10, 430];
        let counts = FIELD_MGAUSS[usize::from(axis)] * 4096 / 1000 + i32::from(self.noise.next());
        let raw = 32768 + 100 + if self.negative { -counts } else { counts };
        (raw as u16).to_be_bytes()
    }
}

impl Chip for Mmc5983 {
    fn start(&mut self) {
        self.address = None;
    }

    fn byte(&mut self, tx: u8) -> u8 {
        let Some(address) = self.address else {
            self.address = Some(tx);
            return 0;
        };
        self.address = Some(address.wrapping_add(1));
        match address {
            0..=5 => self.axis(address / 2)[usize::from(address % 2)],
            0x08 => 1,
            0x2F => 0x30,
            _ => 0,
        }
    }
}

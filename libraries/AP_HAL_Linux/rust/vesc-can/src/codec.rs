//! One CAN frame with checked access. All numbers are big-endian, as in VESC.

/// Extended CAN data frame
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Frame {
    eid: u32,
    len: u8,
    data: [u8; 8],
}

/// Rounds to the nearest integer and saturates. NaN gives 0.
#[must_use]
#[allow(clippy::cast_possible_truncation)]
pub fn round_i32(v: f32) -> i32 {
    if v >= 0.0 {
        (v + 0.5) as i32
    } else {
        (v - 0.5) as i32
    }
}

fn clamp_i16(v: i32) -> i16 {
    i16::try_from(v).unwrap_or(if v < 0 { i16::MIN } else { i16::MAX })
}

impl Frame {
    /// Empty frame for command `cmd` from or to node `id`
    #[must_use]
    pub fn new(cmd: u8, id: u8) -> Self {
        Self { eid: (u32::from(cmd) << 8) | u32::from(id), len: 0, data: [0; 8] }
    }

    /// A received frame. `None` when the ID has more than 29 bits or the data is longer than 8 bytes.
    #[must_use]
    pub fn received(eid: u32, data: &[u8]) -> Option<Self> {
        if eid > 0x1FFF_FFFF {
            return None;
        }
        let mut f = Self { eid, len: u8::try_from(data.len()).ok()?, data: [0; 8] };
        f.data.get_mut(..data.len())?.copy_from_slice(data);
        Some(f)
    }

    #[must_use]
    pub const fn eid(&self) -> u32 {
        self.eid
    }

    /// Command number, or `None` when the ID is not in the VESC form
    #[must_use]
    pub fn cmd(&self) -> Option<u8> {
        u8::try_from(self.eid >> 8).ok()
    }

    /// Node ID: the low byte
    #[must_use]
    pub const fn id(&self) -> u8 {
        self.eid.to_be_bytes()[3]
    }

    #[must_use]
    pub fn payload(&self) -> &[u8] {
        self.data.get(..usize::from(self.len)).unwrap_or(&[])
    }

    #[must_use]
    pub fn reader(&self) -> Reader<'_> {
        Reader(self.payload())
    }

    /// Adds bytes. Bytes after the eighth are dropped.
    #[must_use]
    pub fn bytes(mut self, b: &[u8]) -> Self {
        for v in b {
            if let Some(d) = self.data.get_mut(usize::from(self.len)) {
                *d = *v;
                self.len = self.len.saturating_add(1);
            }
        }
        self
    }

    #[must_use]
    pub fn u8(self, v: u8) -> Self {
        self.bytes(&[v])
    }

    /// `v * scale` as `i16`, rounded and saturated
    #[must_use]
    pub fn i16(self, v: f32, scale: f32) -> Self {
        self.bytes(&clamp_i16(round_i32(v * scale)).to_be_bytes())
    }

    /// `v * scale` as `u16`, rounded and saturated
    #[must_use]
    pub fn u16(self, v: f32, scale: f32) -> Self {
        let r = round_i32(v * scale).clamp(0, 0xFFFF);
        self.bytes(&u16::try_from(r).unwrap_or(0).to_be_bytes())
    }

    /// `v * scale` as `i32`, rounded and saturated
    #[must_use]
    pub fn i32(self, v: f32, scale: f32) -> Self {
        self.bytes(&round_i32(v * scale).to_be_bytes())
    }

    /// `buffer_append_float32_auto` of VESC. For normal numbers this is IEEE 754. A number that is too small, or not a number, is sent as 0.
    #[must_use]
    pub fn f32_auto(self, v: f32) -> Self {
        let v = if v.is_normal() { v } else { 0.0 };
        self.bytes(&v.to_bits().to_be_bytes())
    }
}

/// Reads numbers in sequence. Each read gives `None` when the frame is too short.
#[derive(Clone, Copy, Debug)]
pub struct Reader<'a>(&'a [u8]);

impl Reader<'_> {
    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let (head, tail) = self.0.split_first_chunk::<N>()?;
        self.0 = tail;
        Some(*head)
    }

    pub fn u8(&mut self) -> Option<u8> {
        self.take::<1>().map(|[b]| b)
    }

    pub fn i8(&mut self) -> Option<i8> {
        self.take::<1>().map(i8::from_be_bytes)
    }

    pub fn u16(&mut self) -> Option<u16> {
        self.take().map(u16::from_be_bytes)
    }

    pub fn i16(&mut self) -> Option<i16> {
        self.take().map(i16::from_be_bytes)
    }

    pub fn u24(&mut self) -> Option<u32> {
        self.take::<3>().map(|[a, b, c]| u32::from_be_bytes([0, a, b, c]))
    }

    pub fn i32(&mut self) -> Option<i32> {
        self.take().map(i32::from_be_bytes)
    }

    /// `None` also for infinity and "not a number"
    pub fn f32_auto(&mut self) -> Option<f32> {
        self.take().map(|b| f32::from_bits(u32::from_be_bytes(b))).filter(|v| v.is_finite())
    }
}

//! CRC-32 (IEEE 802.3, reflected, the same as zlib).

const POLYNOMIAL: u32 = 0xEDB8_8320;

const TABLE: [u32; 256] = build_table();

// Runs only in the compiler. An error here stops the build.
#[allow(clippy::indexing_slicing, clippy::arithmetic_side_effects)]
const fn build_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut value = i as u32;
        let mut bit = 0;
        while bit < 8 {
            value = if value & 1 != 0 { (value >> 1) ^ POLYNOMIAL } else { value >> 1 };
            bit += 1;
        }
        table[i] = value;
        i += 1;
    }
    table
}

/// CRC-32 over data that comes in parts.
#[derive(Clone, Copy, Debug)]
pub struct Crc32(u32);

impl Default for Crc32 {
    fn default() -> Self {
        Self::new()
    }
}

impl Crc32 {
    /// Starts a new CRC.
    #[must_use]
    pub const fn new() -> Self {
        Self(u32::MAX)
    }

    /// Adds data.
    pub fn update(&mut self, data: &[u8]) {
        for byte in data {
            // The index is a u8, so `get` always finds an entry.
            let index = usize::from(self.0.to_le_bytes()[0] ^ byte);
            let entry = TABLE.get(index).copied().unwrap_or(0);
            self.0 = (self.0 >> 8) ^ entry;
        }
    }

    /// The CRC of all data so far.
    #[must_use]
    pub const fn finish(self) -> u32 {
        !self.0
    }
}

/// CRC-32 of `data`. `crc32(b"123456789")` is `0xCBF4_3926`.
#[must_use]
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = Crc32::new();
    crc.update(data);
    crc.finish()
}

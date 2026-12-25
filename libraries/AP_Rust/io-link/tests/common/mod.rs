#![allow(dead_code)]

/// xorshift64*: small, repeatable random numbers.
pub struct Random(u64);

impl Random {
    pub fn new(seed: u64) -> Self {
        Self(seed | 1)
    }
    pub fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn below(&mut self, limit: usize) -> usize {
        ((self.next() >> 32) as usize) % limit
    }
    pub fn fill(&mut self, buffer: &mut [u8]) {
        for chunk in buffer.chunks_mut(8) {
            let bytes = self.next().to_le_bytes();
            chunk.copy_from_slice(&bytes[..chunk.len()]);
        }
    }
}

pub struct Row {
    pub name: String,
    pub result: String,
    pub frame: Vec<u8>,
    pub fields: Vec<f64>,
}

pub fn read_vectors(content: &str) -> Vec<Row> {
    let mut lines = content.lines();
    let columns = lines.next().unwrap().split(',').count();
    lines
        .map(|line| {
            let cells: Vec<&str> = line.split(',').collect();
            assert_eq!(cells.len(), columns, "{line}");
            let hex = cells[2];
            Row {
                name: cells[0].into(),
                result: cells[1].into(),
                frame: (0..hex.len() / 2).map(|i| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap()).collect(),
                fields: cells[3..].iter().map(|c| c.parse().unwrap()).collect(),
            }
        })
        .collect()
}

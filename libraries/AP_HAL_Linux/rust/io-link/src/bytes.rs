//! Little-endian reader and writer over a fixed buffer, without panics.
//! A write after the end is dropped and a read after the end gives zeros.
//! The frame layouts are constant, so neither can occur (see the tests).

pub struct Writer<'a> {
    rest: &'a mut [u8],
}

impl<'a> Writer<'a> {
    pub fn new(buffer: &'a mut [u8]) -> Self {
        Self { rest: buffer }
    }

    pub fn put<const N: usize>(&mut self, bytes: [u8; N]) {
        let rest = core::mem::take(&mut self.rest);
        if let Some((head, tail)) = rest.split_first_chunk_mut::<N>() {
            *head = bytes;
            self.rest = tail;
        }
    }

    pub fn u8(&mut self, value: u8) {
        self.put([value]);
    }
    pub fn u16(&mut self, value: u16) {
        self.put(value.to_le_bytes());
    }
    pub fn i16(&mut self, value: i16) {
        self.put(value.to_le_bytes());
    }
    pub fn u32(&mut self, value: u32) {
        self.put(value.to_le_bytes());
    }
    pub fn f32(&mut self, value: f32) {
        self.put(value.to_le_bytes());
    }
}

pub struct Reader<'a> {
    rest: &'a [u8],
}

impl<'a> Reader<'a> {
    pub fn new(buffer: &'a [u8]) -> Self {
        Self { rest: buffer }
    }

    pub fn take<const N: usize>(&mut self) -> [u8; N] {
        match self.rest.split_first_chunk::<N>() {
            Some((head, tail)) => {
                self.rest = tail;
                *head
            }
            None => {
                self.rest = &[];
                [0; N]
            }
        }
    }

    pub fn u8(&mut self) -> u8 {
        u8::from_le_bytes(self.take())
    }
    pub fn i8(&mut self) -> i8 {
        i8::from_le_bytes(self.take())
    }
    pub fn u16(&mut self) -> u16 {
        u16::from_le_bytes(self.take())
    }
    pub fn i16(&mut self) -> i16 {
        i16::from_le_bytes(self.take())
    }
    pub fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take())
    }
    pub fn f32(&mut self) -> f32 {
        f32::from_le_bytes(self.take())
    }
}

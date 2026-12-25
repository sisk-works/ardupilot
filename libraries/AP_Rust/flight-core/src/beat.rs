//! Sign of life for a watchdog program. It is a small file that the main loop
//! changes, only while the main loop is in time.
//!
//! | Byte | Field, little-endian |
//! |---|---|
//! | 0 | magic "APHB" |
//! | 4 | version, u32 = 1 |
//! | 8 | counter, u64: runs of the main loop in time |
//! | 16 | `CLOCK_MONOTONIC` of the last change, ns, u64 |
//! | 24 | process ID, u32 |
//! | 28 | flags, u32: bit 0 armed |
//! | 32 | longest run of the main loop, us, u32 |
//! | 36 | reserved, 0 |

pub const LEN: usize = 64;
const MAGIC: [u8; 4] = *b"APHB";
const VERSION: u32 = 1;

/// A run of the main loop that takes longer does not change the counter.
pub const LIMIT_US: u64 = 100_000;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Beat {
    last_us: Option<u64>,
    counter: u64,
    longest_us: u32,
}

impl Beat {
    /// The main loop ended a run. Gives the content of the file when the run was in time.
    pub fn tick(&mut self, now_us: u64, now_ns: u64, pid: u32, armed: bool) -> Option<[u8; LEN]> {
        let took = self.last_us.map_or(0, |last| crate::age(now_us, last));
        self.last_us = Some(now_us);
        self.longest_us = self.longest_us.max(u32::try_from(took).unwrap_or(u32::MAX));
        if took > LIMIT_US {
            return None;
        }
        self.counter = self.counter.wrapping_add(1);
        let mut out = [0; LEN];
        let fields = MAGIC
            .into_iter()
            .chain(VERSION.to_le_bytes())
            .chain(self.counter.to_le_bytes())
            .chain(now_ns.to_le_bytes())
            .chain(pid.to_le_bytes())
            .chain(u32::from(armed).to_le_bytes())
            .chain(self.longest_us.to_le_bytes());
        out.iter_mut().zip(fields).for_each(|(o, b)| *o = b);
        Some(out)
    }

    #[must_use]
    pub const fn counter(&self) -> u64 {
        self.counter
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_slow_loop_gives_no_sign_of_life() {
        let mut beat = Beat::default();
        let first = beat.tick(5_000_000, 7, 42, true).unwrap();
        assert_eq!(&first[..12], b"APHB\x01\0\0\0\x01\0\0\0");
        assert_eq!((first[16], first[24], first[28]), (7, 42, 1));
        assert!(beat.tick(5_002_500, 8, 42, true).is_some());
        assert_eq!(beat.tick(5_002_500 + LIMIT_US + 1, 9, 42, true), None);
        assert_eq!(beat.counter(), 2);
        assert!(beat.tick(5_110_000, 10, 42, false).is_some());
        // a loop that is always slow is not alive
        let mut now = 6_000_000;
        beat.tick(now, 0, 42, false);
        let before = beat.counter();
        for _ in 0..100 {
            now += 200_000;
            assert_eq!(beat.tick(now, 0, 42, false), None);
        }
        assert_eq!(beat.counter(), before);
    }
}

//! A group of words that one thread writes and others read, always from the same write.

use core::sync::atomic::{fence, AtomicU32, Ordering};

/// The number of attempts of a reader. One attempt fails only when a write runs at the same time.
const ATTEMPTS: u8 = 8;

/// One writer, any number of readers, no lock. The writer never waits.
/// The number is odd while a write runs.
#[derive(Debug)]
pub struct Snapshot<const N: usize> {
    number: AtomicU32,
    words: [AtomicU32; N],
}

impl<const N: usize> Default for Snapshot<N> {
    fn default() -> Self {
        Self { number: AtomicU32::new(0), words: [const { AtomicU32::new(0) }; N] }
    }
}

impl<const N: usize> Snapshot<N> {
    /// Only one thread may call it. Two writers at the same time can mix their data, but nothing worse.
    pub fn write(&self, values: &[u32; N]) {
        let number = self.number.load(Ordering::Relaxed);
        self.number.store(number.wrapping_add(1), Ordering::Relaxed);
        fence(Ordering::Release);
        for (word, value) in self.words.iter().zip(values) {
            word.store(*value, Ordering::Relaxed);
        }
        self.number.store(number.wrapping_add(2), Ordering::Release);
    }

    /// `None` before the first write, and when each attempt met a write.
    #[must_use]
    pub fn read(&self) -> Option<[u32; N]> {
        for _ in 0..ATTEMPTS {
            let before = self.number.load(Ordering::Acquire);
            let values = self.words.each_ref().map(|word| word.load(Ordering::Relaxed));
            fence(Ordering::Acquire);
            let after = self.number.load(Ordering::Relaxed);
            if before == after && before & 1 == 0 {
                return (before != 0).then_some(values);
            }
            core::hint::spin_loop();
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_reader_never_sees_two_writes_mixed() {
        let shared = Snapshot::<24>::default();
        assert_eq!(shared.read(), None);
        std::thread::scope(|scope| {
            scope.spawn(|| (1..200_000u32).for_each(|n| shared.write(&[n; 24])));
            for _ in 0..3 {
                scope.spawn(|| {
                    let mut last = 0;
                    while last < 199_999 {
                        if let Some(values) = shared.read() {
                            assert!(values.iter().all(|v| *v == values[0]));
                            assert!(values[0] >= last);
                            last = values[0];
                        }
                    }
                });
            }
        });
    }
}

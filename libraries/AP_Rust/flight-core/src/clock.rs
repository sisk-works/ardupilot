//! Time of samples that another processor took.
//!
//! The samples have a time stamp of the clock of the other processor. The
//! time between two samples comes from this clock, so the delay of the link
//! does not change it. A slow correction follows the local clock, because the
//! two clocks do not have the same speed.

/// A gap of this length, or a difference of the clocks, starts the time again.
const LIMIT_US: u32 = 20_000;

/// Gives the local time of each new sample. It belongs to one thread.
#[derive(Debug, Default)]
pub struct SampleClock {
    /// Time stamp and local time of the last sample
    last: Option<(u32, u64)>,
}

impl SampleClock {
    /// `stamp`: time of the other clock in microseconds, it wraps. `None`: the sample is not new.
    pub fn sample(&mut self, stamp: u32, now: u64) -> Option<u64> {
        let time = match self.last {
            Some((last, _)) if last == stamp => return None,
            Some((last, local)) => {
                let step = stamp.wrapping_sub(last);
                let expected = local.saturating_add(u64::from(step));
                if step > LIMIT_US || now.abs_diff(expected) > u64::from(LIMIT_US) {
                    now
                } else {
                    let (late, early) = (now.saturating_sub(expected), expected.saturating_sub(now));
                    expected.saturating_add(late >> 8).saturating_sub(early >> 8)
                }
                // the time never goes back
                .max(local.saturating_add(1))
            }
            None => now,
        };
        self.last = Some((stamp, time));
        Some(time)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sample_counts_one_time() {
        let mut c = SampleClock::default();
        assert_eq!(c.sample(5, 1_000), Some(1_000));
        assert_eq!(c.sample(5, 2_000), None);
        assert_eq!(c.sample(1_005, 2_000), Some(2_000));
    }

    #[test]
    fn delay_of_the_link_does_not_change_the_step() {
        let mut c = SampleClock::default();
        let mut stamp = u32::MAX - 5_000;
        let mut last = c.sample(stamp, 1_000_000).unwrap();
        // the other clock is 100 ppm slow, and the link is 0 to 900 us late
        for n in 1..100_000u64 {
            stamp = stamp.wrapping_add(1_000);
            let now = 1_000_000 + n * 1_000 + n / 10 + (n * 377) % 900;
            let time = c.sample(stamp, now).unwrap();
            assert!((994..=1_006).contains(&(time - last)), "{n}: {}", time - last);
            assert!(now.abs_diff(time) < 1_000, "{n}");
            last = time;
        }
    }

    #[test]
    fn starts_again_after_a_gap_or_a_restart() {
        let mut c = SampleClock::default();
        c.sample(1_000_000, 50_000);
        assert_eq!(c.sample(1_100_000, 150_000), Some(150_000));
        // the other processor started again
        assert_eq!(c.sample(3, 900_000), Some(900_000));
        // the link stopped, the stamp is only one step later
        assert_eq!(c.sample(1_003, 2_000_000), Some(2_000_000));
        // never back
        assert_eq!(c.sample(1_004, 1_000_000), Some(2_000_001));
    }
}

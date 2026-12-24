//! How late a loop starts and how long it runs. One thread writes, any thread can take a report.

use core::sync::atomic::{AtomicU32, Ordering::Relaxed};

/// Upper ends of the classes of the histogram, microseconds. The last class has no upper end.
pub const CLASS_US: [u32; 7] = [20, 50, 100, 200, 500, 1000, 2000];

#[derive(Debug, Default)]
pub struct Stat {
    runs: AtomicU32,
    late_max: AtomicU32,
    late_sum: AtomicU32,
    run_max: AtomicU32,
    skipped: AtomicU32,
    class: [AtomicU32; 8],
}

/// Values since the last report. The histogram counts from the start of the program.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct Report {
    pub runs: u32,
    pub late_max_us: u32,
    pub late_mean_us: u32,
    pub run_max_us: u32,
    /// Periods without a run
    pub skipped: u32,
    /// Number of runs in each class of lateness, see [`CLASS_US`]
    pub class: [u32; 8],
}

impl Stat {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            runs: AtomicU32::new(0),
            late_max: AtomicU32::new(0),
            late_sum: AtomicU32::new(0),
            run_max: AtomicU32::new(0),
            skipped: AtomicU32::new(0),
            class: [const { AtomicU32::new(0) }; 8],
        }
    }

    /// One run: time from the planned to the real start, time in the run, and lost periods.
    pub fn record(&self, late_us: u32, run_us: u32, skipped: u32) {
        self.runs.fetch_add(1, Relaxed);
        self.late_sum.fetch_add(late_us, Relaxed);
        self.late_max.fetch_max(late_us, Relaxed);
        self.run_max.fetch_max(run_us, Relaxed);
        self.skipped.fetch_add(skipped, Relaxed);
        let place = CLASS_US.iter().position(|end| late_us < *end).unwrap_or(CLASS_US.len());
        if let Some(class) = self.class.get(place) {
            class.fetch_add(1, Relaxed);
        }
    }

    /// Values since the last call. A run at the same time counts in this or in the next report.
    pub fn take(&self) -> Report {
        let runs = self.runs.swap(0, Relaxed);
        Report {
            runs,
            late_max_us: self.late_max.swap(0, Relaxed),
            late_mean_us: self.late_sum.swap(0, Relaxed).checked_div(runs).unwrap_or(0),
            run_max_us: self.run_max.swap(0, Relaxed),
            skipped: self.skipped.swap(0, Relaxed),
            class: self.class.each_ref().map(|c| c.load(Relaxed)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maxima_start_again_and_the_histogram_stays() {
        let stat = Stat::new();
        stat.record(10, 100, 0);
        stat.record(700, 50, 2);
        let r = stat.take();
        assert_eq!((r.runs, r.late_max_us, r.late_mean_us, r.run_max_us, r.skipped), (2, 700, 355, 100, 2));
        assert_eq!(r.class, [1, 0, 0, 0, 0, 1, 0, 0]);
        stat.record(u32::MAX, 1, 0);
        let r = stat.take();
        assert_eq!((r.runs, r.run_max_us, r.class[7]), (1, 1, 1));
        assert_eq!(stat.take().late_mean_us, 0);
    }
}

//! Safety state of the outputs. The IO processor holds the state, because its
//! switch works without the autopilot. It takes each change of the request flag:
//! to 1 is "off", to 0 is "on", only while the outputs are off. A press of its
//! switch does not change the request flag.

use core::sync::atomic::{AtomicU8, Ordering::Relaxed};

/// The flag keeps each level for this number of frames, so that single bad frames do no harm.
const HOLD: u8 = 20;
/// Then the change starts again when the IO processor did not do it.
const RETRY: u8 = 200;

/// Command of the autopilot. All threads can use it.
#[derive(Debug, Default)]
pub struct Command(AtomicU8);

impl Command {
    /// `off`: outputs are permitted
    pub fn set(&self, off: bool) {
        self.0.store(if off { 2 } else { 1 }, Relaxed);
    }

    fn take(&self) -> Option<bool> {
        match self.0.swap(0, Relaxed) {
            0 => None,
            v => Some(v == 2),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum State {
    /// The switch decides. The request flag is 0.
    #[default]
    Switch,
    /// The safety is off by our request. The request flag is 1.
    Released,
    TurnOff(u8),
    TurnOn(u8),
}

/// What goes into the next frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flags {
    pub request: bool,
    /// Outputs must stay off
    pub block: bool,
}

/// State of the link thread.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Safety(State);

impl Safety {
    /// Call it for each frame. `is_off`: state in the last answer, `None` without a good link.
    pub fn step(&mut self, command: &Command, is_off: Option<bool>) -> Flags {
        match command.take() {
            Some(true) if self.0 != State::Released => self.0 = State::TurnOff(0),
            Some(false) => self.0 = State::TurnOn(0),
            _ => {}
        }
        let next = |n: u8| if n >= RETRY { 0 } else { n.saturating_add(1) };
        self.0 = match self.0 {
            // a person pressed the switch
            State::Released if is_off == Some(false) => State::Switch,
            State::TurnOff(n) if n > HOLD && is_off == Some(true) => State::Released,
            State::TurnOff(n) => State::TurnOff(next(n)),
            State::TurnOn(n) if n > 2 * HOLD && is_off == Some(false) => State::Switch,
            State::TurnOn(n) => State::TurnOn(next(n)),
            state => state,
        };
        match self.0 {
            State::Switch => Flags { request: false, block: false },
            State::Released => Flags { request: true, block: false },
            State::TurnOff(n) => Flags { request: n > HOLD, block: false },
            State::TurnOn(n) => Flags { request: n <= HOLD, block: true },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The rules of the IO processor.
    #[derive(Default)]
    struct Io {
        off: bool,
        request: bool,
        running: bool,
    }

    #[derive(Default)]
    struct Bench {
        command: Command,
        safety: Safety,
        io: Io,
        armed: bool,
        flags: Option<Flags>,
    }

    impl Bench {
        fn run(&mut self, ms: u32, lose: impl Fn(u32) -> bool) {
            for n in 0..ms {
                let flags = self.safety.step(&self.command, Some(self.io.off));
                self.flags = Some(flags);
                if lose(n) {
                    continue;
                }
                if flags.request != self.io.request && !self.io.running {
                    self.io.off = flags.request;
                }
                if !self.io.running || flags.request {
                    self.io.request = flags.request;
                }
                self.io.running = self.armed && !flags.block && self.io.off;
            }
        }

        fn press(&mut self) {
            if !self.io.running {
                self.io.off = !self.io.off;
            }
        }
    }

    #[test]
    fn commands_and_switch_work_in_each_order() {
        // each step: 0 off by command, 1 on by command, 2 switch
        for steps in 0..3u32.pow(6) {
            let mut b = Bench::default();
            let mut rest = steps;
            let mut wanted = false;
            for _ in 0..6 {
                match rest % 3 {
                    0 => b.command.set(true),
                    1 => b.command.set(false),
                    _ => b.press(),
                }
                wanted = match rest % 3 {
                    0 => true,
                    1 => false,
                    _ => !wanted,
                };
                rest /= 3;
                b.run(500, |n| n % 3 == 0);
                assert_eq!(b.io.off, wanted, "steps {steps}");
                assert!(!b.flags.unwrap().block);
            }
        }
    }

    #[test]
    fn on_stops_the_outputs_at_once() {
        for by_switch in [false, true] {
            let mut b = Bench { armed: true, ..Bench::default() };
            if by_switch {
                b.press();
            } else {
                b.command.set(true);
            }
            b.run(500, |_| false);
            assert!(b.io.running);
            b.command.set(false);
            b.run(1, |_| false);
            assert!(!b.io.running);
            b.run(500, |_| false);
            assert!(!b.io.off && !b.io.running);
        }
    }

    #[test]
    fn off_command_in_flight_changes_nothing() {
        let mut b = Bench { armed: true, ..Bench::default() };
        b.press();
        b.run(100, |_| false);
        b.command.set(true);
        for _ in 0..500 {
            b.run(1, |_| false);
            assert!(b.io.running);
        }
    }

    #[test]
    fn without_a_link_the_command_waits() {
        let mut b = Bench::default();
        b.command.set(true);
        b.run(1000, |_| true);
        assert!(!b.io.off);
        b.run(300, |_| false);
        assert!(b.io.off);
    }
}

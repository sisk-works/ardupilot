//! The fault code of a motor controller is not in its status frames, so we ask for it.
//!
//! `COMM_GET_VALUES_SELECTIVE` with the mask of the fault code alone has an
//! answer of one frame. A VESC firmware without a change answers it.

use crate::motors::MOTORS;
use vesc_can::Frame;

/// CAN ID of the autopilot. Motor controllers have IDs below 100, packs 100 to
/// 119, 255 is for all. The search of VESC Tool ends at 253.
pub const OWN_ID: u8 = 254;
/// Each controller gets one question in this time. A fault stays for 500 ms or more.
pub const PERIOD_MS: u32 = 400;

/// `CAN_PACKET_PROCESS_SHORT_BUFFER`: a command of up to 6 bytes in one frame
pub const SHORT_BUFFER: u8 = 8;
/// `COMM_GET_VALUES_SELECTIVE`
const GET_VALUES: u8 = 50;
/// Bit of the fault code in the mask
const MASK: [u8; 4] = (1u32 << 15).to_be_bytes();

/// Fault code of each motor controller, `None` = no answer yet
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Faults {
    code: [Option<u8>; MOTORS],
    asked: u32,
    next: u8,
}

impl Faults {
    /// The next question, or `None` when it is not the time for it.
    pub fn request(&mut self, ids: &[u8], now: u32) -> Option<Frame> {
        let count = u32::try_from(ids.len()).ok()?;
        if now.wrapping_sub(self.asked) < PERIOD_MS.checked_div(count)? {
            return None;
        }
        let id = ids.get(usize::from(self.next)).or_else(|| ids.first())?;
        self.next = if usize::from(self.next) < ids.len() { self.next.saturating_add(1) } else { 1 };
        self.asked = now;
        // 0: process the command and send the answer to the sender
        Some(Frame::new(SHORT_BUFFER, *id).bytes(&[OWN_ID, 0, GET_VALUES]).bytes(&MASK))
    }

    /// An answer. Gives the number of the motor.
    pub fn receive(&mut self, ids: &[u8], frame: &Frame) -> Option<u8> {
        if frame.cmd() != Some(SHORT_BUFFER) || frame.id() != OWN_ID {
            return None;
        }
        let mut data = frame.reader();
        let id = data.u8()?;
        let _how = data.u8()?;
        let same = data.u8()? == GET_VALUES && [data.u8()?, data.u8()?, data.u8()?, data.u8()?] == MASK;
        let code = data.u8()?;
        let n = ids.iter().position(|i| *i == id).filter(|_| same)?;
        *self.code.get_mut(n)? = Some(code);
        u8::try_from(n).ok()
    }

    /// Fault code of motor `n`, 0 = no fault or not known
    #[must_use]
    pub fn code(&self, n: u8) -> u8 {
        self.code.get(usize::from(n)).copied().flatten().unwrap_or(0)
    }

    /// The controller is silent, so its last answer is not true now
    pub fn forget(&mut self, n: u8) {
        if let Some(code) = self.code.get_mut(usize::from(n)) {
            *code = None;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn answer(id: u8, code: u8) -> Frame {
        Frame::new(SHORT_BUFFER, OWN_ID).bytes(&[id, 1, 50, 0, 0, 0x80, 0, code])
    }

    #[test]
    fn each_controller_gets_a_question() {
        let mut f = Faults::default();
        let ids = [1, 2, 5];
        let mut asked = Vec::new();
        for now in 1000..2210 {
            if let Some(q) = f.request(&ids, now) {
                assert_eq!(q.cmd(), Some(8));
                assert_eq!(q.payload(), [254, 0, 50, 0, 0, 0x80, 0]);
                asked.push((q.id(), now));
            }
        }
        assert_eq!(asked.iter().map(|a| a.0).collect::<Vec<_>>(), [1, 2, 5, 1, 2, 5, 1, 2, 5, 1]);
        assert!(asked[3].1 - asked[0].1 <= PERIOD_MS);
        assert_eq!(f.request(&[], 5000), None);
    }

    #[test]
    fn only_a_complete_answer_counts() {
        let mut f = Faults::default();
        assert_eq!(f.receive(&[1, 2], &answer(2, 5)), Some(1));
        assert_eq!((f.code(0), f.code(1), f.code(99)), (0, 5, 0));
        assert_eq!(f.receive(&[1, 2], &answer(3, 5)), None);
        assert_eq!(f.receive(&[1, 2], &Frame::new(SHORT_BUFFER, OWN_ID).bytes(&[1, 1, 50, 0, 0, 0x80, 0])), None);
        assert_eq!(f.receive(&[1, 2], &Frame::new(SHORT_BUFFER, OWN_ID).bytes(&[1, 1, 50, 0, 0, 0x81, 0, 4])), None);
        assert_eq!(f.receive(&[1, 2], &Frame::new(SHORT_BUFFER, 1).bytes(&[1, 1, 50, 0, 0, 0x80, 0, 4])), None);
        assert_eq!(f.code(0), 0);
        f.forget(1);
        assert_eq!(f.code(1), 0);
    }
}

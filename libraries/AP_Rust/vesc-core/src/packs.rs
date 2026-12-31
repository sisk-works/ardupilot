//! Battery packs: which pack is in which battery slot, which pack is lost, and the sum over the packs.
//!
//! No pack has a setup. A pack is known from its first share frame, and it is
//! the same pack as long as the serial number is the same: a pack changes its
//! CAN ID when another one has the same.
//!
//! - A new pack gets the first free slot and keeps it until it is silent for 1 s.
//! - A pack that is lost keeps its slot for 10 s, so that a person sees which one
//!   it was. A new pack takes this slot at once when no other one is free.
//! - A pack without a slot counts in the sum. It gets the next free slot.

use crate::age;
use vesc_can::monitor::{Pack, Packs as Table, Share};
use vesc_can::{cmd, Frame, PackState, PACK_MAX, PEER_AGE_MS};

/// Battery slots of the autopilot
pub const SLOTS: usize = 8;
/// A pack that did not carry the bus for this time, and did not say that it leaves or has a fault, is lost.
pub const LOST_MS: u32 = 1000;
/// A pack that is silent for this time is not in its dock.
pub const GONE_MS: u32 = 1000;
/// Time for which a lost pack keeps its slot
pub const SHOW_LOST_MS: u32 = 10_000;
/// A shorter fault does not count.
pub const FAULT_MS: u32 = 1000;
/// Voltage, current and charge come at 5 Hz. Older values do not count.
pub const VALUE_MS: u32 = 1000;

/// What we know about one pack, in addition to its values
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Known {
    pub id: u8,
    pub serial: u32,
    /// Time of the last share frame
    heard: u32,
    /// Last time when it carried the bus. `None`: not since it came or left
    carried: Option<u32>,
    /// It said that it goes off the bus
    announced: bool,
    pub lost: bool,
    /// Start of a fault
    fault: Option<u32>,
    fault_told: bool,
    found_told: bool,
    slot: Option<u8>,
}

impl Known {
    fn silent(&self, now: u32) -> bool {
        age(now, self.heard) >= PEER_AGE_MS
    }

    fn has_fault(&self, now: u32) -> bool {
        self.fault.is_some_and(|t| age(now, t) >= FAULT_MS)
    }
}

/// News for the operator
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum News {
    /// A new pack, `None` = no slot is free
    Found(u8, Option<u8>),
    /// Went off the bus after it said so
    Off(u8),
    /// Not in its dock
    Gone(u8),
    /// Off the bus without a word
    Lost(u8),
    Fault(u8),
}

/// Sum over the packs that carry the bus
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Total {
    pub sharing: u8,
    /// V, mean of the packs. `None` without a value
    pub v_bus: Option<f32>,
    /// A
    pub i_bus: f32,
    /// A, the most that they can give now
    pub i_max: f32,
    /// Mean charge of these packs, 0 to 1. `None` without a value
    pub soc: Option<f32>,
}

impl Total {
    /// W, the most that the packs can give now. `measured` is the voltage of the
    /// bus from another source, for packs that send none. `None`: no voltage, so
    /// the power is not known. This is not the same as no power.
    #[must_use]
    pub fn power(&self, measured: Option<f32>) -> Option<f32> {
        Some(self.v_bus.or(measured)? * self.i_max)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Packs {
    table: Table,
    known: [Option<Known>; PACK_MAX],
}

/// Values from a bad frame must not become infinite in a sum.
fn sane(v: f32) -> f32 {
    v.clamp(-10_000.0, 10_000.0)
}

impl Packs {
    /// The values of the packs by CAN ID
    #[must_use]
    pub const fn table(&self) -> &Table {
        &self.table
    }

    /// Takes a battery frame. False: not a complete frame of a pack.
    pub fn receive(&mut self, frame: &Frame, now: u32) -> bool {
        if !self.table.receive(frame, now) {
            return false;
        }
        if frame.cmd() == Some(cmd::PACK_SHARE) {
            if let Some(share) = Share::decode(frame, now) {
                self.on_share(frame.id(), &share, now);
            }
        }
        true
    }

    fn on_share(&mut self, id: u8, share: &Share, now: u32) {
        let Some(k) = self.entry(id, share.serial, now) else { return };
        (k.id, k.heard) = (id, now);
        if share.carries(now) {
            (k.carried, k.announced, k.lost) = (Some(now), false, false);
        } else if share.leaving || matches!(share.state, PackState::Leave | PackState::Released) {
            k.announced = true;
        }
        if share.state != PackState::Fault {
            (k.fault, k.fault_told) = (None, false);
        } else if k.fault.is_none() {
            k.fault = Some(now);
        }
    }

    /// The entry of the pack with this serial number, or a new one
    fn entry(&mut self, id: u8, serial: u32, now: u32) -> Option<&mut Known> {
        let known = |k: &Option<Known>| k.is_some_and(|k| k.serial == serial);
        if !self.known.iter().any(known) {
            // the new pack has the CAN ID of one that is not here now
            for old in self.known.iter_mut().flatten().filter(|k| k.id == id && k.silent(now)) {
                old.slot = None;
            }
            let oldest = |(_, k): &(usize, &Option<Known>)| k.map_or(u32::MAX, |k| age(now, k.heard));
            // from the end, because max_by_key() gives the last one: the first pack gets the first slot
            let (place, _) = self.known.iter().enumerate().rev().max_by_key(oldest)?;
            *self.known.get_mut(place)? = Some(Known { id, serial, heard: now, ..Known::default() });
        }
        self.known.iter_mut().find(|k| known(k))?.as_mut()
    }

    /// Finds what changed. Call it at about 10 Hz. `slots`: number of slots that the autopilot has.
    pub fn tick(&mut self, slots: u8, now: u32, mut tell: impl FnMut(News)) {
        for place in &mut self.known {
            let Some(k) = place else { continue };
            if let Some(t) = k.carried {
                if k.announced && age(now, t) >= PEER_AGE_MS {
                    k.carried = None;
                    tell(News::Off(k.id));
                } else if age(now, t) >= LOST_MS && k.has_fault(now) {
                    // the news is the fault
                    k.carried = None;
                } else if age(now, t) >= LOST_MS && k.fault.is_none() {
                    (k.carried, k.lost) = (None, true);
                    tell(News::Lost(k.id));
                }
            }
            if k.has_fault(now) && !k.fault_told {
                k.fault_told = true;
                tell(News::Fault(k.id));
            }
            if age(now, k.heard) >= if k.lost { SHOW_LOST_MS } else { GONE_MS } {
                tell(News::Gone(k.id));
                *place = None;
            }
        }
        for n in 0..self.known.len() {
            self.give_slot(n, slots, now, &mut tell);
        }
        self.table.forget_silent(now);
    }

    fn give_slot(&mut self, n: usize, slots: u8, now: u32, tell: &mut impl FnMut(News)) {
        let Some(Some(k)) = self.known.get(n) else { return };
        if k.slot.is_some() || k.silent(now) {
            return;
        }
        let count = u8::try_from(SLOTS).unwrap_or(0).min(slots);
        let user = |slot: u8| self.known.iter().flatten().find(move |k| k.slot == Some(slot));
        let free = (0..count).find(|s| user(*s).is_none());
        let slot = free.or_else(|| (0..count).find(|s| user(*s).is_some_and(|k| k.silent(now))));
        if let Some(slot) = slot {
            for old in self.known.iter_mut().flatten().filter(|k| k.slot == Some(slot)) {
                old.slot = None;
            }
        }
        let Some(Some(k)) = self.known.get_mut(n) else { return };
        if slot.is_some() || !k.found_told {
            tell(News::Found(k.id, slot));
        }
        (k.slot, k.found_told) = (slot, true);
    }

    /// The pack in a slot: what we know, and its values
    #[must_use]
    pub fn in_slot(&self, slot: u8) -> Option<(&Known, &Pack)> {
        let k = self.known.iter().flatten().find(|k| k.slot == Some(slot))?;
        Some((k, self.table.get(k.id)?))
    }

    /// A pack in its dock that has a fault
    #[must_use]
    pub fn with_fault(&self, now: u32) -> Option<u8> {
        self.known.iter().flatten().find(|k| !k.silent(now) && k.has_fault(now)).map(|k| k.id)
    }

    /// Sum over the packs that carry the bus, without the pack `not`
    #[must_use]
    pub fn total_without(&self, not: Option<u8>, now: u32) -> Total {
        let mut t = Total::default();
        let (mut volts, mut volt, mut charges, mut charge) = (0.0f32, 0.0, 0.0f32, 0.0);
        for p in self.table.iter().filter(|p| p.carries(now) && Some(p.id) != not) {
            let Some(share) = p.share else { continue };
            t.sharing = t.sharing.saturating_add(1);
            t.i_bus += share.i_bus;
            t.i_max += share.i_max;
            if p.t_voltage.is_some_and(|t| age(now, t) < VALUE_MS) {
                volt += sane(p.v_bus);
                volts += 1.0;
            }
            if p.t_soc.is_some_and(|t| age(now, t) < VALUE_MS) {
                charge += p.soc;
                charges += 1.0;
            }
        }
        // The limit is for the compiler: it may divide before it checks the number.
        t.v_bus = (volts > 0.0).then_some(volt / volts.max(1.0));
        t.soc = (charges > 0.0).then_some(charge / charges.max(1.0));
        t
    }

    #[must_use]
    pub fn total(&self, now: u32) -> Total {
        self.total_without(None, now)
    }

    /// The pack with the lowest charge of those that carry the bus
    #[must_use]
    pub fn lowest(&self, now: u32) -> Option<u8> {
        let on_bus = self.table.iter().filter(|p| p.carries(now) && p.t_soc.is_some_and(|t| age(now, t) < VALUE_MS));
        on_bus.min_by(|a, b| a.soc.total_cmp(&b.soc)).map(|p| p.id)
    }
}

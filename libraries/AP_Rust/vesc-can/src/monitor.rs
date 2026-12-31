//! Battery frames of all packs on one bus, and the release of a pack. For the autopilot or another node that is not a pack.

use crate::{age, cmd, Frame, PackState, PACK_ID_FIRST, PACK_MAX, PEER_AGE_MS, RELEASE_KEY};

pub const CELL_MAX: usize = 24;
pub const TEMP_MAX: usize = 8;

/// Share frame of a pack (command 200, 100 Hz)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Share {
    pub t: u32,
    /// Current into the bus, A
    pub i_bus: f32,
    /// Most current that the pack can give now, A
    pub i_max: f32,
    /// Low 24 bits of the serial number
    pub serial: u32,
    pub state: PackState,
    /// The pack told the others that it goes off the bus
    pub leaving: bool,
    /// Cells at 40 °C or less: ready for a take-off or a pickup. A warmer pack still works.
    pub ready: bool,
    /// Heat reduces the continuous power of the pack, or the pack has no cell data: go home
    pub hot: bool,
}

/// Bits in the state byte: the pack goes off the bus, the cells are too warm for a take-off, heat reduces the continuous power
pub(crate) const LEAVING_BIT: u8 = 0x80;
pub(crate) const WARM_BIT: u8 = 0x40;
pub(crate) const HOT_BIT: u8 = 0x20;

impl Share {
    #[must_use]
    pub fn decode(f: &Frame, now: u32) -> Option<Self> {
        if f.cmd()? != cmd::PACK_SHARE || f.payload().len() != 8 {
            return None;
        }
        let mut r = f.reader();
        let (i, m, serial, s) = (r.i16()?, r.u16()?, r.u24()?, r.u8()?);
        Some(Self {
            t: now,
            i_bus: f32::from(i) * 0.01,
            i_max: f32::from(m) * 0.01,
            serial,
            state: PackState::from_byte(s),
            leaving: s & LEAVING_BIT != 0,
            ready: s & WARM_BIT == 0,
            hot: s & HOT_BIT != 0,
        })
    }

    /// The pack carries the bus and stays on it
    #[must_use]
    pub fn carries(&self, now: u32) -> bool {
        age(now, self.t) < PEER_AGE_MS && self.state == PackState::Sharing && !self.leaving
    }
}

/// Last known values of one pack
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pack {
    pub id: u8,
    pub t_voltage: Option<u32>,
    pub v_pack: f32,
    pub v_bus: f32,
    pub t_current: Option<u32>,
    /// Current out of the cells, A
    pub i_pack: f32,
    pub ah_used: f32,
    pub wh_used: f32,
    /// Number of cells and temperature sensors that the pack reports
    pub cells: u8,
    pub temps: u8,
    pub cell_mv: [u16; CELL_MAX],
    pub temp_cc: [i16; TEMP_MAX],
    pub t_soc: Option<u32>,
    pub soc: f32,
    pub soh: f32,
    pub cell_min: f32,
    pub cell_max: f32,
    pub temp_max: i8,
    pub charging: bool,
    pub balancing: bool,
    pub share: Option<Share>,
}

impl Pack {
    /// Any frame came in the last `max_ms`
    #[must_use]
    pub fn alive(&self, now: u32, max_ms: u32) -> bool {
        [self.t_voltage, self.t_current, self.t_soc, self.share.map(|s| s.t)].iter().flatten().any(|t| age(now, *t) < max_ms)
    }

    #[must_use]
    pub fn carries(&self, now: u32) -> bool {
        self.share.is_some_and(|s| s.carries(now))
    }

    fn decode(&mut self, f: &Frame, now: u32) -> Option<()> {
        let mut r = f.reader();
        match f.cmd()? {
            cmd::BMS_V_TOT => (self.v_pack, self.v_bus, self.t_voltage) = (r.f32_auto()?, r.f32_auto()?, Some(now)),
            cmd::BMS_I => (self.i_pack, self.t_current) = (r.f32_auto()?, Some(now)),
            cmd::BMS_AH_WH => (self.ah_used, self.wh_used) = (r.f32_auto()?, r.f32_auto()?),
            cmd::BMS_V_CELL => {
                let (first, n) = (r.u8()?, r.u8()?);
                self.cells = n.min(CELL_MAX as u8);
                for d in self.cell_mv.iter_mut().skip(usize::from(first)) {
                    let Some(v) = r.i16() else { break };
                    *d = u16::try_from(v).unwrap_or(0);
                }
            }
            cmd::BMS_TEMPS => {
                let (first, n) = (r.u8()?, r.u8()?);
                self.temps = n.min(TEMP_MAX as u8);
                for d in self.temp_cc.iter_mut().skip(usize::from(first)) {
                    let Some(v) = r.i16() else { break };
                    *d = v;
                }
            }
            cmd::BMS_SOC_SOH_TEMP_STAT => {
                let (lo, hi, soc, soh, t, s) = (r.i16()?, r.i16()?, r.u8()?, r.u8()?, r.i8()?, r.u8()?);
                (self.cell_min, self.cell_max) = (f32::from(lo) * 0.001, f32::from(hi) * 0.001);
                (self.soc, self.soh, self.temp_max) = (f32::from(soc) / 255.0, f32::from(soh) / 255.0, t);
                (self.charging, self.balancing, self.t_soc) = (s & 1 != 0, s & 2 != 0, Some(now));
            }
            cmd::PACK_SHARE => self.share = Some(Share::decode(f, now)?),
            _ => return None,
        }
        Some(())
    }
}

/// Sum over all packs that carry the bus
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Total {
    pub sharing: u8,
    /// Mean of the bus voltages that the packs report, V
    pub v_bus: f32,
    pub i_bus: f32,
    /// Sum of the current limits, A
    pub i_max: f32,
    /// Lowest and mean state of charge, 0 to 1
    pub soc_min: f32,
    pub soc_mean: f32,
    pub ah_used: f32,
    pub wh_used: f32,
}

/// Packs with the IDs 100 to 119
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Packs {
    slot: [Option<Pack>; PACK_MAX],
}

/// A pack that is silent for this time goes out of the list: it was released or removed
pub const FORGET_MS: u32 = 10_000;

fn slot_of(id: u8) -> Option<usize> {
    id.checked_sub(PACK_ID_FIRST).map(usize::from).filter(|k| *k < PACK_MAX)
}

impl Packs {
    pub fn iter(&self) -> impl Iterator<Item = &Pack> {
        self.slot.iter().flatten()
    }

    #[must_use]
    pub fn get(&self, id: u8) -> Option<&Pack> {
        self.slot.get(slot_of(id)?)?.as_ref()
    }

    /// Takes a battery frame. False: not a complete battery frame of a pack.
    pub fn receive(&mut self, f: &Frame, now: u32) -> bool {
        let Some(s) = slot_of(f.id()).and_then(|k| self.slot.get_mut(k)) else { return false };
        let mut p = s.unwrap_or(Pack { id: f.id(), ..Pack::default() });
        let good = p.decode(f, now).is_some();
        if good {
            *s = Some(p);
        }
        good
    }

    /// Removes packs that are silent. Call it about one time each second.
    pub fn forget_silent(&mut self, now: u32) {
        for s in &mut self.slot {
            if s.is_some_and(|p| !p.alive(now, FORGET_MS)) {
                *s = None;
            }
        }
    }

    #[must_use]
    pub fn total(&self, now: u32) -> Total {
        let mut t = Total { soc_min: 1.0, ..Total::default() };
        let mut n = 0.0;
        for p in self.iter().filter(|p| p.carries(now)) {
            let Some(s) = p.share else { continue };
            n += 1.0;
            t.sharing = t.sharing.saturating_add(1);
            t.v_bus += p.v_bus;
            t.i_bus += s.i_bus;
            t.i_max += s.i_max;
            t.soc_min = t.soc_min.min(p.soc);
            t.soc_mean += p.soc;
            t.ah_used += p.ah_used;
            t.wh_used += p.wh_used;
        }
        if n > 0.0 {
            t.v_bus /= n;
            t.soc_mean /= n;
        } else {
            t.soc_min = 0.0;
        }
        t
    }
}

/// Result of a release
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum Release {
    #[default]
    Idle = 0,
    /// The first frame is sent, the pack goes off the bus
    Leaving = 1,
    /// The second frame is sent, the latches open
    Opening = 2,
    Done = 3,
    /// The pack did not go off the bus in time. It goes back to work by itself.
    Failed = 4,
    /// No other pack carries the bus, or the pack is not known
    Refused = 5,
}

/// Sends the two release frames in the correct sequence. One pack at a time.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Releaser {
    step: Release,
    id: u8,
    t: u32,
}

/// The pack must be off the bus in this time, or the release stops. The pack accepts the second frame for 1 s.
const LEAVE_LIMIT_MS: u32 = 900;
const OPEN_LIMIT_MS: u32 = 2000;

impl Releaser {
    #[must_use]
    pub const fn step(&self) -> Release {
        self.step
    }

    /// Starts the release of pack `id`. Gives the first frame when the release is permitted.
    pub fn request(&mut self, packs: &Packs, id: u8, now: u32) -> Option<Frame> {
        if matches!(self.step, Release::Leaving | Release::Opening) {
            return None;
        }
        let known = packs.get(id).is_some_and(|p| p.share.is_some_and(|s| age(now, s.t) < PEER_AGE_MS));
        let others = packs.iter().any(|p| p.id != id && p.carries(now));
        if !(known && others) {
            self.step = Release::Refused;
            return None;
        }
        *self = Self { step: Release::Leaving, id, t: now };
        Some(Frame::new(cmd::PACK_RELEASE, id).bytes(&RELEASE_KEY))
    }

    /// Call it at 20 Hz or faster. Gives the second frame when the pack is off the bus.
    pub fn poll(&mut self, packs: &Packs, now: u32) -> Option<Frame> {
        let dt = age(now, self.t);
        let share = packs.get(self.id).and_then(|p| p.share);
        match self.step {
            Release::Leaving if dt > LEAVE_LIMIT_MS => self.step = Release::Failed,
            Release::Leaving => {
                let off = share.is_some_and(|s| age(now, s.t) < PEER_AGE_MS && s.state != PackState::Sharing && s.i_bus.abs() < 0.5);
                if off && dt >= 50 {
                    (self.step, self.t) = (Release::Opening, now);
                    return Some(Frame::new(cmd::PACK_RELEASE, self.id).bytes(&RELEASE_KEY));
                }
            }
            Release::Opening if share.is_some_and(|s| s.state == PackState::Released) => self.step = Release::Done,
            Release::Opening if dt > OPEN_LIMIT_MS => self.step = Release::Failed,
            _ => {}
        }
        None
    }
}

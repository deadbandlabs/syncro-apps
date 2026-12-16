//! Maps `(pocket, range, split)` to host gear.
//!
//! Sim gear and HID button use gate pocket. Truck range/split controls can
//! change host gear. Learned observations translate each combination; identity
//! fallback applies only without range/split.
//!
//! [`GearLearner`] settles host-gear edges before recording them in [`GearMap`].

use crate::limits::{COMBOS, MAX_GEAR_TAG, MAX_GEARS, MAX_REVERSE_GEARS, POCKETS};
use std::time::{Duration, Instant};

use syncro_protocol::params::GEAR_BLOCKED;

/// Range/split state from two HID bits
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Combo {
    pub range_high: bool,
    pub split_od: bool,
}

impl Combo {
    /// Cell index: bit 0 split, bit 1 range
    pub(crate) fn index(self) -> usize {
        (self.split_od as usize) | ((self.range_high as usize) << 1)
    }

    /// Low-range, direct-split state
    pub fn is_default(self) -> bool {
        !self.range_high && !self.split_od
    }
}

/// Range/split combo confirmed by host
///
/// Split changes can wait for throttle lift, leaving buttons ahead of host
/// indefinitely. Pending requests make expected gear unknown instead of false.
#[derive(Clone, Copy, Debug, Default)]
pub struct ComboApply {
    applied: Combo,
    /// Last seated pocket; zero is neutral, not a seat
    seated: i8,
    /// Departure time used to reject pocket-depth flicker
    out_since: Option<Instant>,
    /// Set on tick a pending request resolved with pocket unchanged
    confirmed: bool,
}

/// Minimum absence counted as pocket move
const LEAVE: Duration = Duration::from_millis(60);

impl ComboApply {
    pub fn new() -> Self {
        Self::default()
    }

    /// Return host-applied combo, or `None` while `requested` remains pending
    ///
    /// `base` is seated pocket; zero means neutral
    pub fn update(
        &mut self,
        map: &GearMap,
        ex: &ExplicitTables,
        base: i8,
        requested: Combo,
        host: i8,
        now: Instant,
    ) -> Option<Combo> {
        self.confirmed = false;
        // Neutral transit starts absence without becoming a seat
        let away = base == 0 || base != self.seated;
        if away {
            self.out_since.get_or_insert(now);
        }
        // Different pocket or sustained re-entry applies requested combo
        let left = self
            .out_since
            .is_some_and(|t| now.saturating_duration_since(t) >= LEAVE);
        if base != 0 && (base != self.seated || left) {
            self.applied = requested;
            self.seated = base;
            self.out_since = None;
            return Some(self.applied);
        }
        if !away {
            // Brief return clears flicker departure
            self.out_since = None;
        }
        if self.applied == requested {
            return Some(self.applied);
        }
        if let Some(expected) = map.effective(base, requested, ex)
            && expected == host
        {
            self.applied = requested;
            self.confirmed = true;
            return Some(self.applied);
        }
        None
    }

    /// True on the tick the host applied a pending request with no pocket move
    pub fn just_confirmed(&self) -> bool {
        self.confirmed
    }

    /// Clear pending state and apply `requested`
    pub fn reset(&mut self, requested: Combo) {
        self.applied = requested;
        self.out_since = None;
        self.confirmed = false;
    }
}

/// Convert supported pocket tag to storage slot
pub fn slot(base: i8) -> Option<usize> {
    if (1..=MAX_GEAR_TAG as i8).contains(&base) {
        Some((base - 1) as usize)
    } else if (-(MAX_REVERSE_GEARS as i8)..=-1).contains(&base) {
        Some((base.unsigned_abs() - 1) as usize + MAX_GEAR_TAG)
    } else {
        None
    }
}

/// Map gear-map pocket nibble (0x08/0x09) to signed base
/// Forward `0x1..=0x8` maps to `1..=8`; reverse `0xF..=0xC` to `-1..=-4`
pub fn pocket_base(nibble: u8) -> Option<i8> {
    match nibble {
        0x1..=0x8 => Some(nibble as i8),
        0xF => Some(-1),
        0xE => Some(-2),
        0xD => Some(-3),
        0xC => Some(-4),
        _ => None,
    }
}

/// Decode gear-map cell ID (0x08/0x09) into `(base, combo)`
/// Combo bits: 0=`split_od`, 1=`range_high`. Invalid IDs return `None`
pub fn decode_cell_id(id: u16) -> Option<(i8, Combo)> {
    let pocket = ((id >> 4) & 0x0F) as u8;
    let combo = (id & 0x0F) as u8;
    let base = pocket_base(pocket)?;
    if combo as usize >= COMBOS {
        return None;
    }
    Some((
        base,
        Combo {
            range_high: combo & 0b10 != 0,
            split_od: combo & 0b01 != 0,
        },
    ))
}

/// Observed host gear and confirmation count
#[derive(Clone, Copy, Debug, Default)]
struct Cell {
    host: i8,
    confirms: u8,
}

/// Confirmations required to reject isolated host changes
const CONFIRM_MIN: u8 = 2;

/// Explicit `(pocket, combo)` gear tables (Truck 0x08/0x09 params)
/// Owned by config, queried through [`GearMap`]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ExplicitTables {
    /// `(pocket, combo)` -> expected telemetry gear, `GEAR_BLOCKED` suppresses
    pub input: [[Option<i8>; COMBOS]; POCKETS],
    /// `(pocket, combo)` -> HID button gear, `GEAR_BLOCKED` suppresses
    pub output: [[Option<i8>; COMBOS]; POCKETS],
}

impl ExplicitTables {
    /// No explicit cells
    pub const EMPTY: Self = Self {
        input: [[None; COMBOS]; POCKETS],
        output: [[None; COMBOS]; POCKETS],
    };

    /// Raw input cell (0x08)
    pub fn input_at(&self, base: i8, combo: Combo) -> Option<i8> {
        let s = slot(base)?;
        self.input[s][combo.index()]
    }

    /// Raw output cell (0x09)
    pub fn output_at(&self, base: i8, combo: Combo) -> Option<i8> {
        let s = slot(base)?;
        self.output[s][combo.index()]
    }

    /// Set input cell (0x08), `None` clears
    pub fn set_input(&mut self, base: i8, combo: Combo, val: Option<i8>) {
        if let Some(s) = slot(base) {
            self.input[s][combo.index()] = val;
        }
    }

    /// Set output cell (0x09), `None` clears
    pub fn set_output(&mut self, base: i8, combo: Combo, val: Option<i8>) {
        if let Some(s) = slot(base) {
            self.output[s][combo.index()] = val;
        }
    }
}

/// Learned `(pocket, combo) -> host gear` map
#[derive(Clone, Copy, Debug)]
pub struct GearMap {
    cells: [[Cell; COMBOS]; POCKETS],
    /// Whether pocket identity is valid without learned mapping
    identity: bool,
}

impl Default for GearMap {
    fn default() -> Self {
        Self {
            cells: [[Cell::default(); COMBOS]; POCKETS],
            identity: true,
        }
    }
}

impl GearMap {
    /// Empty map with pocket identity fallback
    pub fn new() -> Self {
        Self::default()
    }

    /// Empty map requiring learned range/split cells
    pub fn range_split() -> Self {
        Self {
            identity: false,
            ..Self::default()
        }
    }

    /// Record host gear for (`base`, `combo`); return whether cell is trusted
    ///
    /// Matching values increment confirmation; contradictions replace candidate
    pub fn record(&mut self, base: i8, combo: Combo, host: i8) -> bool {
        let s = match slot(base) {
            Some(s) => s,
            None => return false,
        };
        if host.signum() != base.signum() {
            return false;
        }
        let ceiling = if host > 0 {
            MAX_GEARS
        } else {
            MAX_REVERSE_GEARS
        };
        if host.unsigned_abs() as usize > ceiling {
            return false;
        }

        let cell = &mut self.cells[s][combo.index()];
        if cell.confirms == 0 || cell.host != host {
            // Contradiction seeds replacement candidate at one confirmation
            *cell = Cell { host, confirms: 1 };
            false
        } else {
            cell.confirms = cell.confirms.saturating_add(1);
            cell.confirms >= CONFIRM_MIN
        }
    }

    /// Expected telemetry gear for (`base`, `combo`)
    ///
    /// Mode 0: explicit, then default-combo identity
    /// Mode 1: explicit, then learned
    /// `GEAR_BLOCKED` and unknown mappings return `None`
    pub fn effective(&self, base: i8, combo: Combo, ex: &ExplicitTables) -> Option<i8> {
        let s = slot(base)?;

        if let Some(v) = ex.input[s][combo.index()] {
            return if v == GEAR_BLOCKED { None } else { Some(v) };
        }

        if !self.identity {
            return self.measured(base, combo);
        }

        if combo.is_default() {
            return Some(base);
        }
        None
    }

    /// Effective group-0x08 input value
    ///
    /// Explicit, then learned or identity; `GEAR_BLOCKED` stays -128
    /// Invalid and unknown cells return 0. Config `param_get` returns raw explicit cells
    pub fn effective_input_param(&self, id: u16, ex: &ExplicitTables) -> i8 {
        match decode_cell_id(id) {
            Some((base, combo)) => ex
                .input_at(base, combo)
                .unwrap_or_else(|| self.effective(base, combo, ex).unwrap_or(0)),
            None => 0,
        }
    }

    /// Trusted cell without identity fallback
    pub fn measured(&self, base: i8, combo: Combo) -> Option<i8> {
        let s = slot(base)?;
        let cell = self.cells[s][combo.index()];
        (cell.confirms >= CONFIRM_MIN).then_some(cell.host)
    }

    /// HID button gear: explicit output or pocket identity
    /// `GEAR_BLOCKED` returns `None`
    pub fn effective_output(&self, base: i8, combo: Combo, ex: &ExplicitTables) -> Option<i8> {
        let s = slot(base)?;
        match ex.output[s][combo.index()] {
            Some(GEAR_BLOCKED) => None,
            Some(v) => Some(v),
            None => Some(base),
        }
    }

    /// Candidate value and confirmation count for diagnostics
    pub fn observed(&self, base: i8, combo: Combo) -> Option<(i8, u8)> {
        let s = slot(base)?;
        let cell = self.cells[s][combo.index()];
        (cell.confirms > 0).then_some((cell.host, cell.confirms))
    }

    /// Whether identity fallback is active
    pub fn identity_fallback(&self) -> bool {
        self.identity
    }

    /// Set gear-map mode: `true` identity, `false` learn
    /// Preserves learned cells
    pub fn set_identity(&mut self, identity: bool) {
        self.identity = identity;
    }

    /// Trusted cell count
    pub fn measured_cells(&self) -> usize {
        self.cells
            .iter()
            .flatten()
            .filter(|c| c.confirms >= CONFIRM_MIN)
            .count()
    }

    /// Clear learned cells, preserve identity
    pub fn reset(&mut self) {
        self.cells = [[Cell::default(); COMBOS]; POCKETS];
    }

    /// Clear untrusted candidates (trusted cells survive)
    ///
    /// Stale telemetry may hide a car change, so a lone pre-gap
    /// confirmation must not combine with a post-gap one
    pub fn drop_candidates(&mut self) {
        for c in self.cells.iter_mut().flatten() {
            if c.confirms < CONFIRM_MIN {
                *c = Cell::default();
            }
        }
    }
}

/// Stable interval before recording host-gear edge
const SETTLE: Duration = Duration::from_millis(150);

/// Host-gear edge awaiting stable pocket and combo
#[derive(Clone, Copy, Debug)]
struct Pending {
    base: i8,
    combo: Combo,
    host: i8,
    since: Instant,
}

/// Settles host-gear edges into [`GearMap`] observations
#[derive(Clone, Copy, Debug, Default)]
pub struct GearLearner {
    last_host: i8,
    pending: Option<Pending>,
    /// Last recorded host gear for adjacent-step fast confirmation
    last_recorded: i8,
}

impl GearLearner {
    /// Empty learner awaiting first host-gear edge
    pub fn new() -> Self {
        Self::default()
    }

    /// Observe one tick; return whether a cell became trusted
    ///
    /// Settle or discard pending sample before arming current host-gear edge
    pub fn observe(
        &mut self,
        map: &mut GearMap,
        base: i8,
        combo: Combo,
        host: i8,
        now: Instant,
    ) -> bool {
        let mut recorded = false;

        if let Some(p) = self.pending {
            if p.base != base || p.combo != combo {
                // Pocket or combo changed before settle
                self.pending = None;
            } else if now.saturating_duration_since(p.since) >= SETTLE {
                recorded = map.record(p.base, p.combo, p.host);
                // Adjacent host step gets second confirmation immediately
                if !recorded && self.last_recorded != 0 && (p.host - self.last_recorded).abs() == 1
                {
                    recorded = map.record(p.base, p.combo, p.host);
                }
                self.last_recorded = p.host;
                self.pending = None;
            }
        }

        if host != self.last_host {
            self.last_host = host;
            if host != 0 && base != 0 {
                self.pending = Some(Pending {
                    base,
                    combo,
                    host,
                    since: now,
                });
            } else {
                // Neutral edge cannot identify pocket
                self.pending = None;
            }
        }

        recorded
    }

    /// Whether pair has unsettled host-gear edge
    ///
    /// Pending edges suppress mismatch; real refusals create no edge
    pub fn pending_at(&self, base: i8, combo: Combo) -> bool {
        self.pending
            .is_some_and(|p| p.base == base && p.combo == combo)
    }

    /// Clear edge and monotonic tracking
    pub fn reset(&mut self) {
        *self = Self::new();
    }
}

#[cfg(test)]
mod tests;

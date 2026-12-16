//! HID gear report: logical gear, range/split modifiers, accessory latch

use std::time::{Duration, Instant};

use crate::binding::FN_INPUTS;
use cogbox_sim::{
    ChannelConfig, Combo, EXTENDED_GEARS, ExplicitTables, GearMap, MAX_GEAR_BUTTONS,
    MAX_REVERSE_GEARS,
};
use syncro_protocol::params::{FN_RANGE_SPLIT, FUNCTION_INPUT_UNMAPPED, GEAR_BLOCKED};
use syncro_protocol::{BTN_SEQ_DOWN, BTN_SEQ_UP, GearState, Position};

use crate::accessory_fd::{AccessoryFds, FFB_ROLE, KEY_BITMAP_BYTES, code_pressed};
use crate::binding::Bindings;

/// Reported gear and extended flag for one tick
///
/// Map-driven flags are Truck-only. Mode tags are UI hints: other modes can
/// carry them, and direct report there pins every tick to neutral
pub(crate) fn gear_report(
    base: i8,
    combo: Combo,
    map: &GearMap,
    c: &ChannelConfig,
    truck: bool,
) -> (i8, bool) {
    let rep = reported_gear(
        base,
        combo,
        map,
        c.explicit_tables(),
        truck && c.direct_gear_report,
    );
    (rep, truck && c.extended_gear_report)
}

/// Logical HID gear for seated base pocket and requested combo
/// Priority:
///
/// 1. Explicit output (0x09); `GEAR_BLOCKED` emits neutral
/// 2. Direct input map; unknown or blocked emits neutral
/// 3. Base pocket tag
///
/// Sequential codes and neutral have no map slot; use base identity.
pub(crate) fn reported_gear(
    base: i8,
    combo: Combo,
    map: &GearMap,
    ex: &ExplicitTables,
    direct: bool,
) -> i8 {
    if let Some(v) = ex.output_at(base, combo) {
        return if v == GEAR_BLOCKED { 0 } else { v };
    }
    if direct {
        return map.effective(base, combo, ex).unwrap_or(0);
    }
    base
}

/// Modifier slot of extended gear `rep`, if any
///
/// Slot `i` = gear `MAX_GEAR_BUTTONS + 1 + i`; reported as `range_h`,
/// `range_l`, `split_od`, `split_dir` in that order
fn extended_slot(rep: i8) -> Option<usize> {
    let i = usize::try_from(rep as i32 - MAX_GEAR_BUTTONS as i32 - 1).ok()?;
    (i < EXTENDED_GEARS).then_some(i)
}

/// Build HID [`GearState`] from logical gear and range/split modifiers
///
/// `BTN_SEQ_UP`/`BTN_SEQ_DOWN` set the seq bits. With `extended`, gears past
/// the button range go on a modifier bit (position neutral); without it, neutral
pub(crate) fn build_report_state(rep: i8, extended: bool, mods: [bool; 4]) -> GearState {
    let g = rep as u8;
    if g == BTN_SEQ_UP {
        return GearState {
            seq_up: true,
            ..Default::default()
        };
    }
    if g == BTN_SEQ_DOWN {
        return GearState {
            seq_down: true,
            ..Default::default()
        };
    }
    // Gear 19+ has no `Position::Gear` button (those numbers are R1..R4/P/N/D);
    // it reports on the modifier bits
    if extended && let Some(i) = extended_slot(rep) {
        return GearState {
            position: Position::Neutral,
            range_h: i == 0,
            range_l: i == 1,
            split_od: i == 2,
            split_dir: i == 3,
            ..Default::default()
        };
    }
    let position = match rep {
        0 => Position::Neutral,
        g if (1..=MAX_GEAR_BUTTONS as i8).contains(&g) => Position::Gear(g as u8),
        g if (-(MAX_REVERSE_GEARS as i8)..=-1).contains(&g) => Position::Reverse((-g) as u8),
        _ => Position::Neutral,
    };
    GearState {
        position,
        range_h: mods[0],
        range_l: mods[1],
        split_od: mods[2],
        split_dir: mods[3],
        ..Default::default()
    }
}

/// Pulse width for range/split report modes 1 and 2
const RANGE_SPLIT_PULSE: Duration = Duration::from_millis(100);

/// Per-axis range/split HID modifier state
///
/// Tracks toggles and pulse deadlines; init and mode changes suppress pulses,
/// later edges restart them
///
/// Needs mapped high/up input; missing input emits neither side
#[derive(Clone, Debug, Default)]
struct AxisReport {
    present: bool,
    mode: u8,
    prev: Option<bool>,
    end_high: Option<Instant>,
    end_low: Option<Instant>,
}

impl AxisReport {
    fn report(&mut self, present: bool, mode: u8, high: bool, now: Instant) -> [bool; 2] {
        if present != self.present || mode != self.mode {
            self.present = present;
            self.mode = mode;
            self.prev = None;
            self.end_high = None;
            self.end_low = None;
        }
        if !present {
            self.prev = Some(high);
            self.end_high = None;
            self.end_low = None;
            return [false, false];
        }

        match mode {
            1 => {
                if self.prev.is_some_and(|prev| prev != high) {
                    self.end_high = Some(now + RANGE_SPLIT_PULSE);
                }
                self.prev = Some(high);
                self.end_low = None;
            }
            2 => {
                if let Some(prev) = self.prev
                    && high != prev
                {
                    if high {
                        self.end_high = Some(now + RANGE_SPLIT_PULSE);
                        self.end_low = None;
                    } else {
                        self.end_low = Some(now + RANGE_SPLIT_PULSE);
                        self.end_high = None;
                    }
                }
                self.prev = Some(high);
            }
            _ => {
                self.prev = Some(high);
                self.end_high = None;
                self.end_low = None;
                return [high, !high];
            }
        }

        let high_active = self.end_high.is_some_and(|end| now < end);
        let low_active = self.end_low.is_some_and(|end| now < end);
        if !high_active {
            self.end_high = None;
        }
        if !low_active {
            self.end_low = None;
        }
        [high_active, low_active]
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct RangeSplitReport {
    range: AxisReport,
    split: AxisReport,
}

impl RangeSplitReport {
    pub(crate) fn report(
        &mut self,
        range_present: bool,
        split_present: bool,
        extended: bool,
        mode: u8,
        toggles: Combo,
        now: Instant,
    ) -> [bool; 4] {
        let [range_h, range_l] =
            self.range
                .report(range_present && !extended, mode, toggles.range_high, now);
        let [split_od, split_dir] =
            self.split
                .report(split_present && !extended, mode, toggles.split_od, now);
        [range_h, range_l, split_od, split_dir]
    }
}

/// Latch device identity: role index and resolved event number
type LatchKey = (u8, Option<u8>);

/// One [`RangeSplitInput::step`] input: device, key bitmap, function codes
type LatchSource<'a> = (LatchKey, &'a [u8; KEY_BITMAP_BYTES], &'a [u16; FN_INPUTS]);

/// Range/split state across ticks
///
/// Unmapped `_lo`/`_down` selects level mode; mapped selects momentary latch
#[derive(Default)]
pub(crate) struct RangeSplitInput {
    state: Combo,
    prev: [bool; 4],
    key: Option<LatchKey>,
}

impl RangeSplitInput {
    /// Sample range/split accessory
    ///
    /// Returns toggles plus range/split availability from mapped high/up slots.
    /// Unavailable input clears latch state and reports neither axis
    pub(crate) fn sample(
        &mut self,
        binding: &Bindings,
        accessory_fds: &mut AccessoryFds,
    ) -> (Combo, bool, bool) {
        for (role, (rc, codes)) in binding
            .cfg
            .roles
            .iter()
            .zip(binding.cfg.fn_inputs.iter())
            .enumerate()
        {
            if role == FFB_ROLE as usize {
                continue;
            }
            if rc.function != FN_RANGE_SPLIT {
                continue;
            }
            if binding.bound[role].is_none() {
                continue;
            }
            let role_u8 = role as u8;
            // Unreadable fd falls through to next candidate role
            let Some(bitmap) = accessory_fds.key_state(role_u8) else {
                continue;
            };
            let source = ((role_u8, binding.bound[role]), &bitmap, codes);
            let state = self.step(Some(source));
            let range_present = codes[0] != FUNCTION_INPUT_UNMAPPED;
            let split_present = codes[2] != FUNCTION_INPUT_UNMAPPED;
            return (state, range_present, split_present);
        }
        // No source: clear latch and report both axes absent
        (self.step(None), false, false)
    }

    /// Advance the latch, missing or changed source clears state
    fn step(&mut self, source: Option<LatchSource<'_>>) -> Combo {
        let Some((key, bitmap, codes)) = source else {
            self.reset();
            return self.state;
        };
        if self.key != Some(key) {
            // Device changed; discard stale state
            self.reset();
        }
        let (toggles, cur) = map_range_split(bitmap, codes, self.prev, self.state);
        self.state = toggles;
        self.prev = cur;
        self.key = Some(key);
        toggles
    }

    fn reset(&mut self) {
        self.state = Combo::default();
        self.prev = [false; 4];
        self.key = None;
    }
}

/// Resolve toggles and return current pressed bits for next tick
///
/// Unmapped low input = high-button level mode; mapped = edge-triggered latch.
/// Simultaneous edges favor low; unmapped high stays low
fn map_range_split(
    bitmap: &[u8; KEY_BITMAP_BYTES],
    codes: &[u16; FN_INPUTS],
    prev: [bool; 4],
    prev_state: Combo,
) -> (Combo, [bool; 4]) {
    let cur: [bool; 4] = std::array::from_fn(|i| {
        codes[i] != FUNCTION_INPUT_UNMAPPED && code_pressed(bitmap, codes[i])
    });

    (
        // Range: slots 0 high, 1 low
        // Split: slots 2 up, 3 down
        Combo {
            range_high: axis(codes[0], codes[1], cur, prev, 0, prev_state.range_high),
            split_od: axis(codes[2], codes[3], cur, prev, 2, prev_state.split_od),
        },
        cur,
    )
}

/// Axis from high/low codes, current/previous pressed bits, previous toggle
fn axis(
    hi_code: u16,
    lo_code: u16,
    cur: [bool; 4],
    prev: [bool; 4],
    base: usize,
    prev_state: bool,
) -> bool {
    if hi_code == FUNCTION_INPUT_UNMAPPED {
        return false;
    }
    if lo_code == FUNCTION_INPUT_UNMAPPED {
        return cur[base];
    }
    let hi_rise = cur[base] && !prev[base];
    let lo_rise = cur[base + 1] && !prev[base + 1];
    if hi_rise && lo_rise {
        false
    } else if hi_rise {
        true
    } else if lo_rise {
        false
    } else {
        prev_state
    }
}

#[cfg(test)]
mod tests;

//! Shared array-size limits for gears, pockets, lanes and detents

/// HID gear buttons (`Position::Gear(1..=MAX_GEAR_BUTTONS)`)
///
/// Mirrors protocol button map (additional gears have no dedicated button)
pub const MAX_GEAR_BUTTONS: usize = 18;

/// Gears assignable to 4 range/split modifier bits under `extended_gear_report`
pub const EXTENDED_GEARS: usize = 4;

/// Forward gears tracked (`1..=MAX_GEARS`)
///
/// Ratios, deny, and mismatch key on logical gear, covering extended range
pub const MAX_GEARS: usize = MAX_GEAR_BUTTONS + EXTENDED_GEARS;

/// Forward gear detents covered by map (`1..=MAX_GEAR_TAG`)
pub const MAX_GEAR_TAG: usize = 8;

/// Reverse pockets and reverse host gears (`-1..=-MAX_REVERSE_GEARS`)
pub const MAX_REVERSE_GEARS: usize = 4;

/// Supported pockets: `1..=MAX_GEAR_TAG` and `-1..=-MAX_REVERSE_GEARS`
pub const POCKETS: usize = MAX_GEAR_TAG + MAX_REVERSE_GEARS;

/// Range/split combos per pocket
pub const COMBOS: usize = syncro_protocol::params::WIRE_MAX_COMBOS as usize;

/// Max lanes held by [`crate::Region`] (`Copy`, no `Vec`)
pub const MAX_REGION_LANES: usize = 8;

/// Throw-axis detents per lane (= wire `WIRE_MAX_DETENTS`)
pub const MAX_DETENTS: usize = syncro_protocol::params::WIRE_MAX_DETENTS as usize;

/// Storage index of forward gear `gear` (`1..=MAX_GEARS`), `None` otherwise
pub(crate) fn fwd_index(gear: i8) -> Option<usize> {
    if gear >= 1 && (gear as usize) <= MAX_GEARS {
        Some(gear as usize - 1)
    } else {
        None
    }
}

//! Load-based feel gains:
//!  * torque-lock: gear exit resistance scaled/increased by throttle/torque-curve
//!  * entry resistance: gear entry stiffened by ratio slip
//!  * wells widen with strength to keep center slope constant

/// Torque-curve floor at idle (Set >0 for engine lugging force at low RPM)
const CURVE_FLOOR: f32 = 0.35;
/// Strength-multiplier per unit of positive torque signal
const BOOST_SLOPE: f32 = 2.2;
/// Entry-resistance strength multiplier at full slip ([`ENTRY_SLIP_SAT`])
const ENTRY_SLOPE: f32 = 2.2;
/// Slip fraction where entry resistance saturates:
/// adjacent-gear mismatch scale (ratio steps ~1.2-1.4)
pub const ENTRY_SLIP_SAT: f32 = 0.30;
/// Engine-vibe magnitude multiplier ceiling
const VIB_BOOST_MAX: f32 = 3.0;

/// Engine-vibe gain from contact force (not torque hold).
/// Maps output force 2-norm `[0,1]` -> `[1, VIB_BOOST_MAX]`.
pub fn vib_gain(force_mag: f32) -> f32 {
    1.0 + (VIB_BOOST_MAX - 1.0) * force_mag.clamp(0.0, 1.0)
}

/// Torque curve: ramp from floor at 0 to max at 0.5, hold through redline.
/// `x` = rpm fraction of redline, clamped 0..0.5
fn curve(x: f32) -> f32 {
    let x = x.clamp(0.0, 0.5);
    CURVE_FLOOR + (1.0 - CURVE_FLOOR) * (std::f32::consts::PI * x).sin()
}

/// Mass-free torque estimate: positive under load, 0 off throttle
pub fn signal(throttle_frac: f32, rpm_frac: f32) -> f32 {
    throttle_frac.clamp(0.0, 1.0) * curve(rpm_frac)
}

/// Exit strength multiplier, >=1 (increase-only, never below preset).
/// `gain=0` = 1.0 (off). `gain>0` = throttle*curve scaled by slope.
/// `clutch` fades toward 1.0 (driveline disconnected).
/// `rpm_percent` = telemetry % of redline
/// 0 (game without redline data) reads rpm_frac=0.
/// Unbounded: per-detent cap downstream (param 0x020D).
pub fn hold_gain(gain: f32, throttle: u8, clutch: u8, rpm_percent: u8) -> f32 {
    if gain <= 0.0 {
        return 1.0;
    }
    let s = signal(
        crate::tele::throttle_frac(throttle),
        crate::tele::rpm_frac(rpm_percent),
    );
    let mult = 1.0 + s * BOOST_SLOPE;
    let clutch_frac = crate::tele::clutch_frac(clutch);
    let mult = 1.0 + (mult - 1.0) * (1.0 - clutch_frac.clamp(0.0, 1.0));
    1.0 + gain.clamp(0.0, 1.0) * (mult - 1.0)
}

/// Normalized entry-resist signal `[0,1]`: 0 at/under the deny margin
/// (where the shift would mesh, nothing to warn about), ramping to 1 at
/// [`ENTRY_SLIP_SAT`]. Shared by [`entry_gain`] and the entry-chatter amp
pub fn entry_norm(slip_frac: f32, margin: f32) -> f32 {
    if margin <= 0.0 || slip_frac <= margin {
        return 0.0;
    }
    ((slip_frac - margin) / (ENTRY_SLIP_SAT - margin).max(f32::EPSILON)).clamp(0.0, 1.0)
}

/// Entry-click strength multiplier, >=1: dog/synchro rejection guarding a
/// shift [`crate::PreemptDeny`] would deny. Resistance rises with slip past
/// the margin; pushing through into the pocket hands off to grind
/// At/under the margin the shift meshes nominally
/// `gain=0` or `margin=0` = 1.0 (off). Clutch gating in
/// [`crate::PreemptDeny::update`] zeroes slips on a clutched shift
pub fn entry_gain(gain: f32, slip_frac: f32, margin: f32) -> f32 {
    if gain <= 0.0 {
        return 1.0;
    }
    1.0 + gain.clamp(0.0, 1.0) * ENTRY_SLOPE * entry_norm(slip_frac, margin)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gain_gates() {
        assert_eq!(hold_gain(0.0, 255, 0, 86), 1.0, "hold gain 0");
        assert_eq!(hold_gain(1.0, 0, 0, 0), 1.0, "closed throttle, idle");
        assert_eq!(hold_gain(1.0, 0, 0, 93), 1.0, "closed throttle, high rpm");
        // Clutch in, no boost regardless of throttle/rpm
        assert_eq!(hold_gain(1.0, 255, 255, 50), 1.0, "clutch in, throttle");
        assert_eq!(hold_gain(1.0, 0, 255, 93), 1.0, "clutch in, no throttle");
        assert_eq!(entry_gain(0.0, 0.3, 0.1), 1.0, "entry gain 0");
        assert_eq!(entry_gain(1.0, 0.3, 0.0), 1.0, "entry margin 0");
        assert_eq!(entry_gain(1.0, 0.0, 0.02), 1.0, "slip 0");
        assert_eq!(entry_gain(1.0, 0.02, 0.02), 1.0, "slip at margin");
    }

    #[test]
    fn gain_bounds() {
        let g = hold_gain(1.0, 255, 0, 50);
        assert!(g > 1.0 && g <= 1.0 + BOOST_SLOPE, "hold gain {g}");
        assert_eq!(
            entry_gain(1.0, ENTRY_SLIP_SAT, 0.02),
            1.0 + ENTRY_SLOPE,
            "entry at sat"
        );
        assert_eq!(
            entry_gain(1.0, 1.0, 0.02),
            1.0 + ENTRY_SLOPE,
            "entry at full slip"
        );
        assert_eq!(vib_gain(0.0), 1.0, "vib seated");
        assert_eq!(vib_gain(1.0), VIB_BOOST_MAX, "vib full budget");
        assert_eq!(vib_gain(1.5), VIB_BOOST_MAX, "vib overshoot capped");
    }
}

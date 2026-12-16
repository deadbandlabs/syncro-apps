//! Online per-gear ratio learner:
//! engine rpm per unit road speed, refined from clean on-throttle samples
//!
//! `r_g = rpm / speed` is distinct per gear; speed in km/h (from wire cm/s).
//! Refinement gated
//! to loaded driveline (clutch engaged, on throttle, above speed floor) so
//! clutch slip, coasting slack, and overrun never bias the estimate.
//! Unobserved gears extrapolated from nearest measured gear via learned
//! geometric step.
//!

use syncro_protocol::Telemetry;

use crate::limits::{MAX_GEARS, fwd_index};

/// Clutch pedal (u8) at/below which the driveline counts as ENGAGED
/// Above max the clutch is slipping/open and the sample is dropped
/// Same engagement point as float-shift deny
pub(crate) const CLUTCH_ENGAGED_MAX: u8 = 64;
/// Throttle (u8) at/above which the driveline is loaded enough for a clean read
const ON_THROTTLE_MIN: u8 = 16;
/// Car speed floor; lower samples risk launch wheelspin bias
const SPEED_FLOOR: f32 = 10.0; // km/h
/// Range/split speed floor; captures crawler gears without near-zero division
const SPEED_FLOOR_TRUCK: f32 = 1.0; // km/h
/// EMA time constant (s) for refining a gear's ratio from its sample stream
const REFINE_TAU: f32 = 2.0;
/// Longest gap (s) a single sample may credit
const MAX_DT: f32 = 0.1;
/// Once a gear is seeded, reject a sample whose instantaneous ratio deviates
/// more than this fraction from the running estimate (wheelspin spikes,
/// shift transients, and any clutch-slip that is untracked)
const OUTLIER_FRAC: f32 = 0.15;
/// Typical geometric step between adjacent gear ratios (`r_{g+1} -> STEP·r_g`),
/// the fallback for guessing an unobserved gear before two gears are measured
const DEFAULT_STEP: f32 = 0.80;
/// Continuous clean-sample outlier time (s) after which a gear's estimate is
/// re-seeded from the live stream: a poisoned seed (clutch slip, wheel spin)
/// or a real ratio change (vehicle swap/setup change) would otherwise reject
/// samples forever
/// Wheelspin bursts reset the clock on the next accepted sample
const RESEED_OUTLIER_S: f32 = 1.0;

/// One gear's learned ratio and the clean on-throttle time backing it
#[derive(Clone, Copy, Debug, Default)]
struct GearRatio {
    /// EMA of `rpm/speed` (speed in km/h), meaningful only when `dwell > 0`
    est: f32,
    /// Seconds of clean on-throttle dwell accumulated (confidence)
    dwell: f32,
    /// Consecutive rejected-outlier time (s), cleared by any accepted sample
    outlier_s: f32,
}

/// Per-gear `rpm/speed` learner. Feed it telemetry via [`Self::observe`]; read
/// learned/guessed ratios via [`Self::ratio`] and post-shift rpm predictions
/// via [`Self::predict_rpm`]
#[derive(Clone, Copy, Debug)]
pub struct GearRatios {
    gears: [GearRatio; MAX_GEARS],
    /// Mode-derived sample gate (km/h)
    speed_floor: f32,
}

/// Car learner, as [`Self::new`]; avoid zeroing `speed_floor` using `Default`
impl Default for GearRatios {
    fn default() -> Self {
        Self {
            gears: [GearRatio::default(); MAX_GEARS],
            speed_floor: SPEED_FLOOR,
        }
    }
}

impl GearRatios {
    /// Car/base-gear learner
    pub fn new() -> Self {
        Self::default()
    }

    /// Range/split learner with crawler-gear speed floor
    pub fn range_split() -> Self {
        Self {
            gears: [GearRatio::default(); MAX_GEARS],
            speed_floor: SPEED_FLOOR_TRUCK,
        }
    }

    /// Clear learned ratios; preserve mode-derived speed floor
    pub fn reset(&mut self) {
        self.gears = [GearRatio::default(); MAX_GEARS];
    }

    /// Feed one telemetry sample, `dt` seconds after the previous one. Refines
    /// the current gear's ratio only when the sample is clean: a forward gear,
    /// clutch engaged, on throttle, above the speed floor, running, not paused,
    /// and (once the gear is seeded) within `OUTLIER_FRAC` of its estimate
    pub fn observe(&mut self, t: &Telemetry, dt: f32) {
        if !crate::tele::is_live(t) || t.gear < 1 || t.gear as usize > MAX_GEARS {
            return;
        }
        if t.clutch > CLUTCH_ENGAGED_MAX || t.throttle < ON_THROTTLE_MIN {
            return;
        }
        if t.speed_kmh < self.speed_floor || t.rpm == 0 {
            return;
        }
        let dt = dt.clamp(0.0, MAX_DT);
        let r = t.rpm as f32 / t.speed_kmh;
        let slot = &mut self.gears[t.gear as usize - 1];
        if slot.dwell == 0.0 {
            slot.est = r; // seed on the first clean sample
        } else if (r - slot.est).abs() > OUTLIER_FRAC * slot.est {
            slot.outlier_s += dt;
            if slot.outlier_s < RESEED_OUTLIER_S {
                return; // outlier: wheelspin / shift transient / clutch-slip
            }
            // Sustained contradiction: the estimate is wrong, not the stream
            // Restart from here; confidence (dwell) starts over with it
            *slot = GearRatio {
                est: r,
                ..Default::default()
            };
        } else {
            let a = (dt / REFINE_TAU).clamp(0.0, 1.0);
            slot.est += a * (r - slot.est);
            slot.outlier_s = 0.0;
        }
        slot.dwell += dt;
    }

    /// Learned ratio for `gear`, else a GUESS extrapolated from the nearest
    /// measured gear through the learned geometric step
    /// `None` only for a non-forward gear or before any gear has been observed
    pub fn ratio(&self, gear: i8) -> Option<f32> {
        let k = fwd_index(gear)?;
        if self.gears[k].dwell > 0.0 {
            return Some(self.gears[k].est);
        }
        // Guess: nearest measured gear, walked to `k` by the learned step
        let (mi, mest) = self
            .gears
            .iter()
            .enumerate()
            .filter_map(|(i, g)| (g.dwell > 0.0).then_some((i, g.est)))
            .min_by_key(|(i, _)| (*i as i32 - k as i32).unsigned_abs())?;
        Some(mest * self.learned_step().powi(k as i32 - mi as i32))
    }

    /// Predicted engine RPM for `gear` at given speed (km/h)
    /// Returns `None` without measured or interpolated ratio
    pub fn predict_rpm(&self, gear: i8, speed_kmh: f32) -> Option<f32> {
        self.ratio(gear).map(|r| r * speed_kmh)
    }

    /// Measured ratio + on-throttle dwell (s) for `gear`, or `None` if the gear
    /// has never been observed (its [`Self::ratio`] would be a guess). For the
    /// trace log / diagnostics
    pub fn measured(&self, gear: i8) -> Option<(f32, f32)> {
        let k = fwd_index(gear)?;
        let g = self.gears[k];
        (g.dwell > 0.0).then_some((g.est, g.dwell))
    }

    /// Geometric step between adjacent gear ratios, fitted across the measured
    /// extremes (`(r_hi/r_lo)^{1/delta_gear}`);
    /// [`DEFAULT_STEP`] until two gears are measured
    /// The fitted value is clamped to `0.5..=0.95`: non-monotonic / noisy
    /// measurements can fit a step `>= 1.0` (ratios grow with gear number)
    /// and must not produce a growing step
    fn learned_step(&self) -> f32 {
        let mut first: Option<(usize, f32)> = None;
        let mut last: Option<(usize, f32)> = None;
        for (i, g) in self.gears.iter().enumerate() {
            if g.dwell > 0.0 {
                first.get_or_insert((i, g.est));
                last = Some((i, g.est));
            }
        }
        match (first, last) {
            (Some((fi, fr)), Some((li, lr))) if li > fi && fr > 0.0 => {
                (lr / fr).powf(1.0 / (li - fi) as f32).clamp(0.5, 0.95)
            }
            _ => DEFAULT_STEP,
        }
    }
}

#[cfg(test)]
mod tests;

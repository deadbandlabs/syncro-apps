use std::time::Duration;

use crate::{ema_alpha, hash01};

/// Salt for the oscillation dither hash
const DITHER_LANE: u64 = 0xBF58476D1CE4E5B9;
/// Golden-ratio fractional part for hash mixing (phi = 2^64 × (sqrt(5)−1)/2)
const PHI64: u64 = 0x9E3779B97F4A7C15;

/// Oscillation-suppression strategy
///
/// * Asymmetric force profiles break oscillation symmetry
/// * Adaptive dither (scaled by OscGuard env) adds stochastic noise when
///   oscillation is detected
/// * EMA smoothing of the dither factor prevents sharp force discontinuities
/// * Edge-gating limits dither to boundary zones where bouncing occurs
///
/// Together these suppress limit cycles without jarring feel in the middle of zones
///
/// Dither amount from OscGuard envelope: 0 below 0.01, ramps to 1 by 0.03.
fn dither_amount(env: f32) -> f32 {
    if env <= 0.01 {
        0.0
    } else {
        ((env - 0.01) / 0.02).clamp(0.0, 1.0)
    }
}

/// Smoothed oscillation dither state
/// Replaces independent per-tick random values with an EMA-lowpassed pair
/// (negative/positive side) so force transitions are smooth instead of sharp frame-to-frame jumps
#[derive(Clone, Copy, Debug)]
pub struct Dither {
    pub(crate) neg: f32,
    pub(crate) pos: f32,
}

impl Default for Dither {
    fn default() -> Self {
        Dither { neg: 1.0, pos: 1.0 }
    }
}

impl Dither {
    fn factor(&self, d: f32) -> f32 {
        if d < 0.0 { self.neg } else { self.pos }
    }

    pub(crate) fn update(&mut self, env: f32, tick: u64, dt: f32, tau: Duration) {
        let amount = dither_amount(env);
        if amount == 0.0 {
            self.neg = 1.0;
            self.pos = 1.0;
            return;
        }
        // Note: one shared neg/pos pair covers all dither sites.
        let neg_target = 1.0 - amount * hash01(tick.wrapping_mul(PHI64).wrapping_add(DITHER_LANE));
        let pos_target = 1.0
            - amount
                * hash01(
                    tick.wrapping_mul(PHI64)
                        .wrapping_add(DITHER_LANE)
                        .wrapping_add(1),
                );
        let alpha = ema_alpha(dt, tau);
        self.neg += alpha * (neg_target - self.neg);
        self.pos += alpha * (pos_target - self.pos);
    }
}

/// Edge-gated dither multiplier. Returns the EMA-smoothed dither factor for
/// the side given by `d` (negative/positive) when the stick is near the
/// relevant boundary, otherwise 1.0 (full force)
/// The smoothing state is updated by the guard once per tick;
/// this only selects whether to use it for the current force site
/// With a default (idle) [`Dither`] the factor is 1.0
pub(crate) fn gated_dither_factor(near: bool, d: f32, dither: &Dither) -> f32 {
    if near { dither.factor(d) } else { 1.0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ema_bounds_step() {
        let mut d = Dither::default();
        let tau = Duration::from_millis(8);
        let dt = 0.001;
        let mut prev = d.neg;
        let mut max_delta = 0.0f32;
        for tick in 1..=100u64 {
            d.update(1.0, tick, dt, tau);
            max_delta = max_delta.max((d.neg - prev).abs());
            prev = d.neg;
        }
        // alpha = dt / (tau + dt) ~= 0.111, a step moves at most ~amount * alpha
        assert!(max_delta < 0.15, "max_delta {max_delta}");
    }
}

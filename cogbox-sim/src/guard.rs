use crate::{Dither, EnergyObserver, ModEnv, OscConfig, Vec2, ema_alpha};

/// Per-tick guard supervisor, owned by [`crate::Shifter`] above modes:
/// runs the [`OscGuard`] on the previous tick's commanded force, updates
/// the dither, and emits the [`ModEnv`] every force primitive reads this tick
pub(crate) struct Supervisor {
    osc: OscGuard,
    dither: Dither,
    prev_cmd: Vec2, // last tick's final normalized commanded force (guard input)
    tick: u64,      // monotonic tick counter for the dither hash
    energy: EnergyObserver,
}

impl Supervisor {
    pub(crate) fn new() -> Self {
        Supervisor {
            osc: OscGuard::new(),
            dither: Dither::default(),
            prev_cmd: Vec2::ZERO,
            tick: 0,
            energy: EnergyObserver::default(),
        }
    }

    /// Run the guard cascade and emit [`ModEnv`] with normalized `force_cap`.
    pub(crate) fn env(&mut self, ff_level: f32, dt: f32, cfg: &OscConfig) -> ModEnv {
        self.tick = self.tick.wrapping_add(1);
        let cap = self.osc.level_cap(self.prev_cmd, ff_level, dt, cfg);
        let env = self.osc.env;
        // Smooth the oscillation dither so the wall force doesn't jump sharply
        // frame-to-frame while still varying enough to break the limit cycle
        self.dither.update(env, self.tick, dt, cfg.dither_tau);
        ModEnv {
            k_relax: cap.k_relax,
            k_floor: cfg.k_floor,
            damp2_scale: cap.damp2_scale,
            force_cap: cap.level / ff_level,
            dither: self.dither,
            edge_frac: cfg.dither_edge_frac,
        }
    }

    /// Observe this tick's final commanded force (normalized to +/- 1 by ff_level);
    /// becomes the guard input next tick
    /// Also feeds the log-only energy observer
    pub(crate) fn observe(&mut self, commanded: Vec2, pos: Vec2) {
        self.energy.update(commanded, pos);
        self.prev_cmd = commanded;
    }

    /// OscGuard internals for logging: (band envelope, wall_k relax, force relax)
    pub(crate) fn debug(&self) -> (f32, f32, f32) {
        (self.osc.env, self.osc.relax, self.osc.relax_f)
    }

    /// Energy observer internals for logging: (w, w_peak, episodes, leak_total)
    pub(crate) fn energy_debug(&self) -> (f32, f32, u32, f32) {
        self.energy.debug()
    }

    /// New osc tuning: drop guard filter state, re-seed next tick
    pub(crate) fn reset(&mut self) {
        self.osc.reset();
    }
}

/// Oscillation guard: caps wall force on a sustained limit cycle (gain reduction),
/// restoring full force when the buzz stops
/// Every-tick, continuous; hysteresis stops chatter
pub(crate) struct OscGuard {
    // Two cascaded 1-pole bandpass stages (each `lp_hi - lp_lo`)
    // One stage leaks 3Hz hand motion at ~1/4 the buzz gain;
    // two stages square the skirts (~13x separation) so frequency,
    // not amplitude, gates the detector
    pub(crate) lp_hi1: Vec2,
    pub(crate) lp_lo1: Vec2,
    pub(crate) lp_hi2: Vec2,
    pub(crate) lp_lo2: Vec2,
    pub(crate) env: f32, // envelope of the bandpassed magnitude (the buzz signature)
    pub(crate) relax: f32, // stage 1: 0 = full wall_k, 1 = wall_k clamped to k_floor (ramped)
    pub(crate) relax_f: f32, // stage 2: 0 = full force, 1 = force clamped to stable_level
    pub(crate) tripped: bool, // hysteresis latch
    pub(crate) started: bool,
    /// Zero next tick's dt, reset filter state has no elapsed time
    skip_dt: bool,
}

/// Guard output for a tick: how far to soften the near-edge `wall_k` (stage 1),
/// zero damp2 (stage 1b), and the force cap (stage 2)
/// `k_relax` 0 = full wall_k, 1 = ramped to `k_floor`
/// `damp2_scale` 1.0 = full damp2, 0.0 = zero
pub(crate) struct OscCap {
    pub(crate) k_relax: f32,
    pub(crate) damp2_scale: f32,
    pub(crate) level: f32,
}

impl OscGuard {
    pub(crate) fn new() -> Self {
        OscGuard {
            lp_hi1: Vec2::ZERO,
            lp_lo1: Vec2::ZERO,
            lp_hi2: Vec2::ZERO,
            lp_lo2: Vec2::ZERO,
            env: 0.0,
            relax: 0.0,
            relax_f: 0.0,
            tripped: false,
            started: false,
            skip_dt: true,
        }
    }

    /// Observe the latest 2D commanded-force vector (buzz can live on either axis, or any diagonal)
    /// Returns the cascade for this tick: a `wall_k` softening factor (stage 1)
    /// and a force cap (stage 2, only after stage 1 saturates and the buzz persists)
    /// Call every tick
    pub(crate) fn level_cap(
        &mut self,
        signal: Vec2,
        ff_level: f32,
        dt: f32,
        cfg: &OscConfig,
    ) -> OscCap {
        if !cfg.enabled {
            return OscCap {
                k_relax: 0.0,
                damp2_scale: 1.0,
                level: ff_level,
            }; // disabled: full wall_k + full damp2 + full force
        }
        let dt = if self.skip_dt {
            self.skip_dt = false;
            0.0
        } else {
            dt.clamp(0.0, 0.05)
        };
        if !self.started {
            self.lp_hi1 = signal;
            self.lp_lo1 = signal;
            self.started = true;
        }

        // 15-40Hz bandpass, two cascaded 1-pole stages.
        // Each stage = lp_hi - lp_lo: hi ~40Hz, lo ~15Hz
        // 2D magnitude = any axis trips
        let a_hi = ema_alpha(dt, cfg.band_hi_tau);
        let a_lo = ema_alpha(dt, cfg.band_lo_tau);
        self.lp_hi1.lerp_to(signal, a_hi);
        self.lp_lo1.lerp_to(signal, a_lo);
        let b1 = self.lp_hi1 - self.lp_lo1;
        self.lp_hi2.lerp_to(b1, a_hi);
        self.lp_lo2.lerp_to(b1, a_lo);
        let band = (self.lp_hi2 - self.lp_lo2).len();

        // Envelope of the band
        // Quick shift barely charges it; sustained in-band buzz drives it past amp
        self.env += ema_alpha(dt, cfg.env_tau) * (band - self.env);

        // Hysteresis: trip at amp, release at 40% (no chattering)
        self.tripped = if self.tripped {
            self.env > cfg.amp * 0.4
        } else {
            self.env > cfg.amp
        };

        // Proportional dial-back, not binary. Severity from env overshoot above amp
        // Mild buzz nudges wall_k (feel preserved); runaway drives to k_floor.
        // Self-finds gentlest k that holds oscillation in check (no hunt/breathe)
        //
        //   env = amp          -> sev 0   (just tripped)
        //   env = amp*(1+SPAN) -> sev 1   (k_floor)
        const SPAN: f32 = 2.0; // overshoot factor for full stage-1 engagement
        let sev = if self.tripped {
            ((self.env / cfg.amp - 1.0) / SPAN).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let k_tau = if sev > self.relax {
            cfg.attack
        } else {
            cfg.release
        };
        self.relax += ema_alpha(dt, k_tau) * (sev - self.relax);

        // Stage 2 (force cap): actuates when wall_k is at k_floor and env still growing
        // Proportional, same as stage 1
        let sev_f = ((self.env / cfg.amp - 1.0 - SPAN) / SPAN).clamp(0.0, 1.0);
        let f_tau = if sev_f > self.relax_f {
            cfg.force_attack
        } else {
            cfg.release
        };
        self.relax_f += ema_alpha(dt, f_tau) * (sev_f - self.relax_f);

        let stable = cfg.stable_level.min(ff_level);
        // When tripped, zero damp2 proportionally:
        // quadratic damping at force max with velocity reversal pumps the oscillation
        // Scale 1.0->0.0 as sev 0->1
        let damp2_scale = if self.tripped { 1.0 - sev } else { 1.0 };
        OscCap {
            k_relax: self.relax,
            damp2_scale,
            level: ff_level + (stable - ff_level) * self.relax_f,
        }
    }

    /// Drop filter state for config swap
    pub(crate) fn reset(&mut self) {
        *self = Self::new();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FULL: f32 = 32000.0 / 32767.0;

    /// `amp * sin(2pi * hz * t)` at 1 kHz for `secs`, capped on last tick
    fn drive(osc: &mut OscGuard, cfg: &OscConfig, hz: f32, amp: f32, secs: u64) -> OscCap {
        let n = secs * 1000;
        let mut last = OscCap {
            k_relax: 0.0,
            damp2_scale: 1.0,
            level: FULL,
        };
        for i in 0..n {
            let off = amp * (std::f32::consts::TAU * hz * (i as f32 / 1000.0)).sin();
            last = osc.level_cap(Vec2 { x: off, y: 0.0 }, FULL, 0.001, cfg);
        }
        last
    }

    #[test]
    fn disabled_no_cap() {
        let cfg = OscConfig {
            enabled: false,
            ..OscConfig::default()
        };
        let out = drive(&mut OscGuard::new(), &cfg, 28.0, 1.5, 1);
        assert!((out.level - FULL).abs() < 1e-6, "level capped");
        assert_eq!(out.k_relax, 0.0, "k_relax");
    }

    #[test]
    fn buzz_softens_wall_k() {
        let cfg = OscConfig::default();
        let out = drive(&mut OscGuard::new(), &cfg, 28.0, 1.5, 1);
        assert!(out.k_relax > 0.5, "k_relax {}", out.k_relax);
    }

    #[test]
    fn slow_motion_no_trip() {
        // 1 Hz below ~10 Hz band edge on 2-pole skirt
        let cfg = OscConfig::default();
        let out = drive(&mut OscGuard::new(), &cfg, 1.0, 1.0, 1);
        assert!(out.k_relax < 0.1, "k_relax {}", out.k_relax);
        assert!((out.level - FULL).abs() < 1e-6, "level capped");
    }
}

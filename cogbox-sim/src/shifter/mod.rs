use std::time::Instant;

use syncro_protocol::{GearState, Mode, Telemetry};

use crate::{
    Budget, ChannelConfig, DIR_X, DIR_Y, Effect, EncodePolicy, Force, Supervisor, Vec2, encode,
    encode_axis,
};

pub mod channel;
pub mod gearmap;
pub mod gears;
pub mod ratios;
pub mod selector;

pub use channel::*;
pub use gearmap::*;
pub use gears::*;
pub use ratios::*;
pub use selector::*;

/// Gear buttons + effects the mode wants active this tick.
#[derive(Clone, Debug, PartialEq)]
pub struct Outcome {
    pub gear: i8, // reported gear 1..=MAX_GEAR_BUTTONS fwd, -1 reverse, 0 neutral
    pub request: EffectRequest, // every effect the mode wants active this tick
    /// Raw force pre-budget (normalized, 1.0 = ff_level). Mode field output.
    /// [`Shifter::update`] budgets + encodes to per-axis FF_CONSTANTs.
    pub force: Vec2,
    /// Final commanded force (post budget/cap, normalized to 1). Observed
    /// next tick by `crate::Supervisor` as OscGuard input.
    pub commanded: Vec2,
    /// Engine-vibe multiplier (>=1, see [`crate::torque::vib_gain`])
    pub vib_gain: f32,
    /// Throw fraction of an `axis_report` lane, 0..=1
    pub axis: Option<f32>,
    /// Complete HID state from a mode report engine (PRNDL, Handbrake)
    /// `None` = shell builds it from `gear` (HPattern, Truck, Sequential)
    pub report: Option<GearState>,
}

impl Default for Outcome {
    // Manual impl: override derive default so vib_gain=1.0 (0.0 mutes)
    fn default() -> Self {
        Outcome {
            gear: 0,
            request: EffectRequest::default(),
            force: Vec2::ZERO,
            commanded: Vec2::ZERO,
            vib_gain: 1.0,
            axis: None,
            report: None,
        }
    }
}

/// Mode-owned report engine
#[derive(Clone, Copy, Debug)]
enum ReportEngine {
    /// Shell maps `Outcome::gear`
    Gear,
    Selector(Selector),
    Handbrake(HandbrakeLatch),
}

/// Effects the shifter mode wants active this tick. One uniform list; shell applies it.
/// Absence semantics:
///   - [`Effect::Constant`] absent -> release. Re-emit each tick to keep it.
///   - condition (spring/friction) absent -> last value persists (no evdev null-update).
///     Re-emit each tick; upload on first seen, update only on param change.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EffectRequest {
    pub effects: Vec<Effect>,
}

impl EffectRequest {
    /// The FF_CONSTANT force this tick, if the mode requested one.
    pub fn constant(&self) -> Option<Force> {
        self.effects.iter().find_map(|e| match e {
            Effect::Constant(f) => Some(*f),
            _ => None,
        })
    }

    /// The condition effects this tick (everything but the constant force).
    pub fn conditions(&self) -> impl Iterator<Item = &Effect> {
        self.effects
            .iter()
            .filter(|e| !matches!(e, Effect::Constant(_)))
    }
}

/// Channel engine + `Supervisor` running the guard cascade above it
/// Per tick: supervisor emits [`crate::ModEnv`] -> mode returns [`Outcome`] ->
/// supervisor observes commanded force for next tick's guard input.
///
/// I/O shell interface: [`Shifter::update`] -> [`Outcome`].
pub struct Shifter {
    channel: Channel,
    proto: Mode,
    sup: Supervisor,
    budget: Budget,
    encode: EncodePolicy,
    /// Last tick's clock, sole `dt` source for guard and estimator
    prev: Option<Instant>,
    report: ReportEngine,
}

/// Axis fraction to the HID slider (0..=65535), 0 without an axis lane
fn axis_u16(axis: Option<f32>) -> u16 {
    (axis.unwrap_or(0.0).clamp(0.0, 1.0) * u16::MAX as f32).round() as u16
}

/// true = manual gearbox with rev-match, grind, recenter
/// false = sequential (never grinds), PRNDL, handbrake
/// exhaustive match, new mode must opt in explicitly
fn absolute_gears(mode: Mode) -> bool {
    match mode {
        Mode::HPattern | Mode::Truck => true,
        Mode::Sequential | Mode::PRNDL | Mode::Handbrake => false,
    }
}

/// Whether mode requires learned `(pocket, combo) -> host gear` mappings
/// Exhaustive match forces new modes to opt in
fn range_split(mode: Mode) -> bool {
    match mode {
        Mode::Truck => true,
        Mode::HPattern | Mode::Sequential | Mode::PRNDL | Mode::Handbrake => false,
    }
}

impl Shifter {
    pub fn mode(&self) -> Mode {
        self.proto
    }

    /// Live channel config, mode-derived flags (`range_split`, `absolute_gears`)
    /// stamped onto this copy
    pub fn config(&self) -> &ChannelConfig {
        &self.channel.cfg
    }

    /// Build shifter for host-selected [`Mode`] + [`ChannelConfig`]
    /// `None` = unimplemented, caller retains current shifter
    /// Fresh learned state: gear-map cells and ratios start empty
    /// (gear map may persist via explicit tables (0x08))
    pub fn from_mode(mode: Mode, mut c: ChannelConfig) -> Option<Shifter> {
        let report = match mode {
            Mode::HPattern | Mode::Truck | Mode::Sequential => ReportEngine::Gear,
            Mode::PRNDL => ReportEngine::Selector(Selector::default()),
            Mode::Handbrake => ReportEngine::Handbrake(HandbrakeLatch::default()),
        };
        c.absolute_gears = absolute_gears(mode);
        c.range_split = range_split(mode);
        // Preserve supplied `gear_map_mode`; daemon factory defaults:
        // Truck=1, others=0
        Some(Shifter {
            channel: Channel::new(c),
            proto: mode,
            sup: Supervisor::new(),
            budget: Budget::default(),
            encode: EncodePolicy::default(),
            prev: None,
            report,
        })
    }

    pub fn update(&mut self, cx: f32, cy: f32, tele: Option<&Telemetry>, now: Instant) -> Outcome {
        let dt = match self.prev {
            Some(prev) => now.saturating_duration_since(prev).as_secs_f32(),
            None => 0.0,
        };
        self.prev = Some(now);
        let (ff_level, osc_cfg) = (self.channel.cfg.ff_level, self.channel.cfg.osc);
        let menv = self.sup.env(ff_level, dt, &osc_cfg);
        let mut out = self.channel.update(cx, cy, tele, now, dt, &menv);
        let cfg = &self.channel.cfg;
        out.report = match &mut self.report {
            ReportEngine::Gear => None,
            ReportEngine::Selector(s) => Some(s.update(out.gear, cfg, tele, now)),
            ReportEngine::Handbrake(h) => Some(h.update(out.axis.unwrap_or(0.0), cfg)),
        }
        .map(|st| GearState {
            handbrake_axis: axis_u16(out.axis),
            ..st
        });

        // Clamp to 2-norm, then encode as cardinal FF_CONSTANTs; summed in hardware
        // Guard cap scales encoded level
        let f = self.budget.clamp(out.force);
        let cap = menv.force_cap * ff_level;
        match self.encode {
            EncodePolicy::AxisCardinals => {
                out.request.effects.extend(encode_axis(f.x, DIR_X, cap));
                out.request.effects.extend(encode_axis(f.y, DIR_Y, cap));
            }
            EncodePolicy::Vector => {
                if let Some(fc) = encode(f, cap) {
                    out.request.effects.push(Effect::Constant(fc));
                }
            }
        }
        // Hardware force (normalized by ff_level). Next tick's OscGuard input.
        out.commanded = f.scale(menv.force_cap);
        self.sup.observe(out.commanded, Vec2 { x: cx, y: cy });
        out
    }

    /// Select FF_CONSTANT encode strategy.
    /// Survives reconfig; mode-switch via [`Self::from_mode`] resets to default.
    pub fn set_encode(&mut self, policy: EncodePolicy) {
        self.encode = policy;
    }

    /// Drain the force-budget stats since the last call: (clip count, peak
    /// pre-clamp magnitude). For the I/O shell's --debug line.
    pub fn budget_stats(&mut self) -> (u32, f32) {
        self.budget.drain()
    }

    /// OscGuard internals for logging: (band envelope, wall_k relax, force relax).
    /// Zero while the guard is disabled (e.g. h-pattern default config).
    pub fn osc_debug(&self) -> (f32, f32, f32) {
        self.sup.debug()
    }

    /// Energy observer internals for logging: (episode work, episode peak, episodes, leak total).
    pub fn energy_debug(&self) -> (f32, f32, u32, f32) {
        self.sup.energy_debug()
    }

    /// Hot-swap running shifter config (vendor-HID runtime updates).
    /// Same-mode only; cross-mode rebuild via [`Self::from_mode`].
    pub fn reconfigure(&mut self, cfg: ChannelConfig) {
        self.channel.set_cfg(cfg); // swap cfg + rebuild gear core if kind flipped
        self.sup.reset(); // new osc tuning -> drop filter state, re-seed next tick
    }

    /// Latest accessory range/split request
    pub fn set_combo(&mut self, combo: Combo) {
        self.channel.set_combo(combo)
    }

    /// Learned `(pocket, combo) -> host gear` map
    pub fn gear_map(&self) -> &GearMap {
        self.channel.gear_map()
    }

    pub fn ratios(&self) -> &GearRatios {
        self.channel.ratios()
    }

    /// Clear learned gear-map cells, learner state, and gear ratios.
    /// Preserve explicit tables, gear-map mode, and ratio speed floor.
    pub fn reset_learned(&mut self) {
        self.channel.reset_learned()
    }

    /// Call instead of [`Self::update`] on ticks with no stick present
    /// Avoids a pre-gap host edge settling on the first tick back
    pub fn input_lost(&mut self) {
        self.channel.input_lost()
    }
}

//! Engine RPM vibration via one kernel FF_PERIODIC triangle effect.
//! Pure decision logic (no IO): telemetry+config in, EngineVibCommand out.
//!
//! f0 = rpm/120 Hz. Octave wrap: tone at wrap*2^u, u=frac(log2(f0/wrap)),
//! confined to [wrap, 2*wrap). Single voice (two overran FFB budget).
//!  * Band drifts up with rpm, level ramps with rpm
//!  * Idle lope below 2000rpm, erratic scatter above 6000rpm, clean midband

/// Convert engine RPM to the FF_PERIODIC period (ms)
/// 0 when `rpm == 0`, clamped to `1..=u16::MAX`
pub fn period_ms(rpm: u16) -> u16 {
    if rpm == 0 {
        return 0;
    }
    let p = 120_000u32 / rpm as u32;
    p.max(1).min(u16::MAX as u32) as u16
}

/// Low edge (Hz) of the octave-wrap band at `DRIFT_REF_RPM`:
/// wrapped tone confined to `[wrap, 2*wrap)`
/// Only plays simple fundamental below the REF_RPM
pub const WRAP_HZ: f32 = 32.7;
/// Octaves of band drift per octave of rpm. 0 = fixed band
const DRIFT_EXP: f32 = 0.15;
/// rpm at which the drifting band reaches [`WRAP_HZ`] (band top = 2*WRAP_HZ)
const DRIFT_REF_RPM: f32 = 15000.0;
/// Magnitude fraction at 0 rpm; ramps linearly to 1.0 at [`RAMP_TOP_RPM`]
const RAMP_FLOOR: f32 = 0.55;
/// Full magnitude at/above this rpm
const RAMP_TOP_RPM: f32 = 8000.0;

/// The wrap band's low edge (Hz) at this rpm
fn wrap_hz(rpm: u16) -> f32 {
    WRAP_HZ * (rpm as f32 / DRIFT_REF_RPM).powf(DRIFT_EXP)
}

/// The single FF_PERIODIC triangle tone for this tick
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tone {
    pub period_ms: u16,
    pub magnitude: f32, // normalized 0.0..1.0
    pub direction: u16, // Direction used for vibration
}

/// Octave-wrap: map (rpm, magnitude) to the single tone
///
/// Below wrap band the fundamental plays. Above, `u = frac(log2(f0/wrap))`
/// places tone at `wrap*2^u`, continuous at band entry,
/// level-constant everywhere. u = 1 -> 0 fold steps pitch down
/// exactly one octave
pub fn mix(rpm: u16, magnitude: f32) -> Tone {
    if rpm == 0 || magnitude == 0.0 {
        return Tone::default();
    }
    let f0 = rpm as f32 / 120.0;
    let ramp = RAMP_FLOOR + (1.0 - RAMP_FLOOR) * (rpm as f32 / RAMP_TOP_RPM).min(1.0);
    let m = (magnitude * ramp).clamp(0.0, 1.0);
    let wrap = wrap_hz(rpm);
    if f0 < wrap {
        return Tone {
            period_ms: period_ms(rpm),
            magnitude: m,
            direction: 0,
        };
    }
    let u = (f0 / wrap).log2().fract();
    let hz = wrap * 2f32.powf(u);
    Tone {
        period_ms: (1000.0 / hz).round().clamp(1.0, u16::MAX as f32) as u16,
        magnitude: m,
        direction: 0,
    }
}

/// Live inputs the shell builds for [`EngineVib::decide`] this tick
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EngineVibInput {
    pub running: bool,
    pub paused: bool,
    pub tele_stale: bool,
    pub rpm: u16,
    pub magnitude: f32, // normalized 0.0..1.0
    /// None in neutral crossbar (previous aim held).
    pub direction: Option<u16>,
    pub now_ms: u64,
    pub min_update_ms: u64,
    /// Stick is mid-shift (gear==0):
    /// suppress edge scatter to avoid random force affecting gear throw
    pub in_transit: bool,
}

/// What the pure state machine wants the shell to do this tick
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EngineVibCommand {
    /// No ioctl (unchanged params, or rate-limited)
    Idle,
    /// `stop()` the effect
    Stop,
    /// Go live: upload (if first time) + play, else update + play after stop
    Begin { tone: Tone },
    /// Adjust the playing effect via `update()`. Emitted when the tone
    /// changes and `min_update_ms` has elapsed
    Refresh { tone: Tone },
}

const LUMP_FULL_RPM: f32 = 2000.0;
const LUMP_FADE_TOP_RPM: f32 = 3000.0;
const LUMP_STEP_RPM: f32 = 30.0;
const LUMP_MAX_RPM: f32 = 90.0;
const EDGE_START_RPM: f32 = 6000.0;
const EDGE_FULL_RPM: f32 = 9000.0;
/// +/-rpm scatter at full weight (fresh each window)
const EDGE_SPAN_RPM: f32 = 150.0;
/// +/- magnitude fraction at full weight
const EDGE_MAG_FRAC: f32 = 0.15;
/// Salt for vibe-jitter [`crate::hash01`] stream
const JITTER_SALT: u64 = 0xD1B5_4A32_D192_ED03;

/// Pure state for the engine-vibration channel. Shell owns one alongside its `FFEffect`
#[derive(Clone, Copy, Debug, Default)]
pub struct EngineVib {
    playing: bool,
    last_tone: Tone,
    last_update_ms: u64,
    draws: u64,
    lump_rpm: f32,
    /// Held through neutral crossbar and across stop/start
    last_direction: u16,
}

impl EngineVib {
    /// Deterministic jitter draw in [-1, 1) via SplitMix64 [`crate::hash01`]
    fn rand_pm(&mut self) -> f32 {
        self.draws = self.draws.wrapping_add(1);
        crate::hash01(self.draws ^ JITTER_SALT) * 2.0 - 1.0
    }

    /// Step jitter once and mix the tone. Idle lope below 2000rpm, edge
    /// scatter above 6000rpm, pure [`mix`] in the midband. Called at most
    /// once per update window
    /// `in_transit` suppresses edge scatter (makes clean tone during shift to not affect gate forces)
    fn tone_for(&mut self, rpm: u16, magnitude: f32, in_transit: bool) -> Tone {
        let r = rpm as f32;
        self.lump_rpm =
            (self.lump_rpm + self.rand_pm() * LUMP_STEP_RPM).clamp(-LUMP_MAX_RPM, LUMP_MAX_RPM);
        let lump_w =
            ((LUMP_FADE_TOP_RPM - r) / (LUMP_FADE_TOP_RPM - LUMP_FULL_RPM)).clamp(0.0, 1.0);
        let edge_w = if in_transit {
            0.0
        } else {
            ((r - EDGE_START_RPM) / (EDGE_FULL_RPM - EDGE_START_RPM)).clamp(0.0, 1.0)
        };
        // consume the draws even when suppressed to keep the PRNG stream stable
        let rpm_scatter = self.rand_pm() * EDGE_SPAN_RPM;
        let mag_scatter = self.rand_pm() * EDGE_MAG_FRAC;
        let j = (r + lump_w * self.lump_rpm + edge_w * rpm_scatter).max(0.0);
        let m = (magnitude * (1.0 + edge_w * mag_scatter)).clamp(0.0, 1.0);
        mix(j.round() as u16, m)
    }

    /// Decide the ioctl plan for this tick
    ///
    /// Gates: magnitude>0, running, rpm>0, !paused, !tele_stale
    /// First on = Begin, first off = Stop. While on, steps jitter and
    /// remixes every `min_update_ms`; Refresh only if tone changed
    pub fn decide(&mut self, i: &EngineVibInput) -> EngineVibCommand {
        let want_on = i.magnitude > 0.0 && i.rpm > 0 && i.running && !i.paused && !i.tele_stale;

        if !want_on {
            if self.playing {
                self.playing = false;
                self.last_tone = Tone::default();
                self.last_update_ms = 0;
                return EngineVibCommand::Stop;
            }
            return EngineVibCommand::Idle;
        }

        // Crossbar (no owning lane) holds the previous aim
        self.last_direction = i.direction.unwrap_or(self.last_direction);

        // want_on: bring the effect live if it isn't
        if !self.playing {
            self.playing = true;
            let mut tone = self.tone_for(i.rpm, i.magnitude, i.in_transit);
            tone.direction = self.last_direction;
            self.last_tone = tone;
            self.last_update_ms = i.now_ms;
            return EngineVibCommand::Begin { tone };
        }

        // Already playing: at most one jitter step + remix per rate window
        let elapsed = i.now_ms.saturating_sub(self.last_update_ms);
        if elapsed < i.min_update_ms {
            return EngineVibCommand::Idle;
        }
        let mut tone = self.tone_for(i.rpm, i.magnitude, i.in_transit);
        tone.direction = self.last_direction;
        self.last_update_ms = i.now_ms;
        if tone == self.last_tone {
            return EngineVibCommand::Idle;
        }
        self.last_tone = tone;
        EngineVibCommand::Refresh { tone }
    }
}

#[cfg(test)]
mod tests;

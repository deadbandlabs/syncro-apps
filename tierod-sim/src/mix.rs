//! Constant-force mixer, one wheel FF_CONSTANT stream
//!
//! Game constants + game springs from wheel position + own effects, clamped to cap
//! Ramp, periodic, damper, inertia, friction play natively on wheel

use std::time::Instant;

use crate::pid::Pid;

pub const FULL: f32 = 32767.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MixConfig {
    /// Own centring spring, level per unit normalized deflection, 0..1
    pub spring_k: f32,
    /// Hard clamp on output level, fraction of full scale, 0..=1
    pub cap: f32,
    /// Multiplier on the summed level, before the cap
    pub gain: f32,
}

impl Default for MixConfig {
    fn default() -> Self {
        MixConfig {
            spring_k: 0.0,
            cap: 1.0,
            gain: 1.0,
        }
    }
}

/// Mixer output level at `now`, evdev -32767..32767, played at direction 0x4000
/// Positive level pushes -X
/// Centring terms carry deflection sign
pub fn level(pid: &Pid, pos: i32, cfg: &MixConfig, now: Instant) -> i16 {
    if !pid.actuators {
        return 0;
    }
    let game = pid.game_constant(now) + pid.game_springs(pos, now);
    let own = pos as f32 * cfg.spring_k;
    let cap = cfg.cap * FULL;
    ((game as f32 + own) * cfg.gain).clamp(-cap, cap).round() as i16
}

#[cfg(test)]
mod tests;

//! Role-0 attach pulls stick to center with hardware spring/damper if supported,
//! before sim forces start at a clean t=0 from center
//!
//! No timeout guards sim start from an unknown stick position
//! Failure to reach center after timeout logged as `NOT_CENTERED_AFTER`

use std::time::Duration;

use cogbox_sim::Axis;
use evdev::{Device, FFCondition, FFEffect, FFEffectCode, FFEffectKind};

use crate::ffb::condition_with;
use crate::stick::StickReading;

/// Attach pull for presets without defined `recenter_k` (Sequential, gearless)
const PULL_DEFAULT: f32 = 0.15;
/// Off center past this duration = error, logs every 5 min via `WaitLog`
pub(crate) const NOT_CENTERED_AFTER: Duration = Duration::from_secs(5);

/// Attach pull = preset gear-mismatch `recenter_k` or `PULL_DEFAULT`
pub(crate) fn pull_k(recenter_k: f32) -> f32 {
    if recenter_k > 0.0 {
        recenter_k
    } else {
        PULL_DEFAULT
    }
}

/// Centered = 2D magnitude inside `center_deadzone` (not per axis)
pub(crate) fn magnitude(r: StickReading) -> f32 {
    (r.x * r.x + r.y * r.y).sqrt()
}

type MakeKind = fn([FFCondition; 2]) -> FFEffectKind;

/// Hardware pull toward center: using spring and/or damper on both axes, each if supported
/// Dropping erases applied effects (evdev FFEffect::drop -> EVIOCRMFF)
pub(crate) struct Pull {
    effects: Vec<FFEffect>,
}

impl Pull {
    /// Upload and play device-supported effects. Without FF_SPRING or FF_DAMPER
    /// support = empty effects, manual centering
    /// `k` sets coefficient and saturation for both
    pub(crate) fn start(dev: &mut Device, k: f32) -> Self {
        let level = k.clamp(0.0, 1.0);
        let c = FFCondition {
            right_saturation: (level * 65535.0) as u16,
            left_saturation: (level * 65535.0) as u16,
            right_coefficient: (level * 32767.0) as i16,
            left_coefficient: (level * 32767.0) as i16,
            deadband: 0,
            center: 0,
        };
        let kinds: [(FFEffectCode, MakeKind, &str); 2] = [
            (
                FFEffectCode::FF_SPRING,
                |c| FFEffectKind::Spring { condition: c },
                "spring",
            ),
            (
                FFEffectCode::FF_DAMPER,
                |c| FFEffectKind::Damper { condition: c },
                "damper",
            ),
        ];
        let supported =
            kinds.map(|(code, ..)| dev.supported_ff().is_some_and(|ff| ff.contains(code)));
        let mut effects = Vec::new();
        for ((_, make, label), has) in kinds.into_iter().zip(supported) {
            if !has {
                continue;
            }
            match dev.upload_ff_effect(condition_with(Axis::X, c, c, make)) {
                Ok(mut e) => match e.play(i32::MAX) {
                    Ok(()) => effects.push(e),
                    Err(err) => eprintln!("stick: recenter {label} play rejected ({err})"),
                },
                Err(err) => eprintln!("stick: recenter {label} upload rejected ({err})"),
            }
        }
        Pull { effects }
    }

    /// False = no hardware pull, manual centering
    pub(crate) fn active(&self) -> bool {
        !self.effects.is_empty()
    }
}

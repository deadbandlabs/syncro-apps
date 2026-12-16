use std::io;

use cogbox_sim::vib::{EngineVib, EngineVibCommand, EngineVibInput, Tone};
use cogbox_sim::{Axis, DIR_Y, Effect, EffectRequest, Force, Vec2};
use evdev::{
    Device, FFCondition, FFEffect, FFEffectCode, FFEffectData, FFEffectKind, FFEnvelope, FFReplay,
    FFTrigger, FFWaveform,
};

/// Normalized force scale in device units
pub(crate) struct DeviceScale {
    pub s16: f32,
    pub u16: f32,
}

impl DeviceScale {
    pub(crate) const AB9: DeviceScale = DeviceScale {
        s16: 32767.0,
        u16: 65535.0,
    };
}

/// Quantize `[-1, 1]` to signed device units
fn q16(v: f32, s: &DeviceScale) -> i16 {
    (v.clamp(-1.0, 1.0) * s.s16).round() as i16
}

/// Quantize `[0, 1]` to unsigned device units
fn qsat(v: f32, s: &DeviceScale) -> u16 {
    (v.clamp(0.0, 1.0) * s.u16).round() as u16
}

/// Upload + play effect (upload failure logs and skips, play failure logs only)
fn upload_and_play(dev: &mut Device, data: FFEffectData, label: &str) -> Option<FFEffect> {
    match dev.upload_ff_effect(data) {
        Ok(mut e) => {
            if let Err(err) = e.play(i32::MAX) {
                eprintln!("ffb: {label} play rejected ({err})");
            }
            Some(e)
        }
        Err(err) => {
            eprintln!("ffb: {label} upload rejected ({err}); skipping");
            None
        }
    }
}

/// Sim requests FF_SPRING / FF_FRICTION / FF_DAMPER each tick. Shell uploads
/// and updates them as needed. Coefficients use the toward-center convention.
/// Unchanged params skip evdev. Absent slots stay running while sim re-emits
/// Upload happens once per id. Failed uploads get no retry.
#[derive(Default)]
pub(crate) struct Ffb {
    // One FF_CONSTANT slot per direction (X/Y independent cardinals, HW sums)
    consts: Vec<ConstSlot>,
    // One condition slot per (kind, axis), lazy upload, param dedup
    cond: Vec<CondSlot>,
    // FF_PERIODIC engine vibration with gating/rate-limit state and one
    // evdev triangle effect (additional voices exceeds FFB budget)
    engine: EngineVib,
    engine_effect: Option<FFEffect>,
}

/// FF_CONSTANT keyed by direction. `level` dedups, `playing` marks active state
pub(crate) struct ConstSlot {
    dir: u16,
    effect: FFEffect,
    level: i16,
    playing: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum CondKind {
    Spring,
    Friction,
    Damper,
}

/// Identity of a condition effect, independent of current params
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) struct CondId {
    kind: CondKind,
    axis: Axis,
    id: u8,
}

pub(crate) fn cond_id(e: &Effect) -> CondId {
    match e {
        Effect::Spring { axis, id, .. } => CondId {
            kind: CondKind::Spring,
            axis: *axis,
            id: *id,
        },
        Effect::Friction { axis, id, .. } => CondId {
            kind: CondKind::Friction,
            axis: *axis,
            id: *id,
        },
        Effect::Damper { axis, id, .. } => CondId {
            kind: CondKind::Damper,
            axis: *axis,
            id: *id,
        },
        Effect::Constant(_) => unreachable!("cond_id: constant effect"),
    }
}

/// Condition slot. `last` = current params. `effect` None marks failed upload
pub(crate) struct CondSlot {
    id: CondId,
    effect: Option<FFEffect>,
    last: Option<Effect>,
}

/// Sim [`Effect`] resolved for device upload
pub(crate) enum EffectSend {
    /// FF_CONSTANT plays until replaced or released
    Constant { key: (u16, i16), data: FFEffectData },
    /// Condition uploads once per id, updates on change, stays running when absent
    Condition {
        id: CondId,
        source: Effect,
        data: FFEffectData,
    },
}

/// Map sim [`Effect`] to [`EffectSend`]
pub(crate) fn resolve(e: &Effect, s: &DeviceScale) -> EffectSend {
    match e {
        Effect::Constant(f) => EffectSend::Constant {
            key: (f.direction, q16(f.level, s)),
            data: constant(*f, s),
        },
        Effect::Spring { .. } | Effect::Friction { .. } | Effect::Damper { .. } => {
            EffectSend::Condition {
                id: cond_id(e),
                source: *e,
                data: build_condition(e, s),
            }
        }
    }
}

impl Ffb {
    /// Apply effects this tick. Constants play/update while conditions upload once,
    /// update on change, stay running when absent
    pub(crate) fn apply(
        &mut self,
        dev: &mut Device,
        request: &EffectRequest,
        y_turn: Option<bool>,
        scale: &DeviceScale,
    ) -> io::Result<()> {
        // All requested directions, excluded from slot reuse for later effects
        let want_dirs: Vec<u16> = request
            .effects
            .iter()
            .filter_map(|e| match e {
                Effect::Constant(f) => Some(f.direction),
                _ => None,
            })
            .collect();
        for e in &request.effects {
            match resolve(e, scale) {
                EffectSend::Constant { key, data } => {
                    // Refresh level only on this direction's turn. Y turn = DIR_Y, other turn X
                    let allow_update = match y_turn {
                        None => true,
                        Some(true) => key.0 == DIR_Y,
                        Some(false) => key.0 != DIR_Y,
                    };
                    self.apply_constant(dev, key, data, allow_update, &want_dirs)?;
                }
                EffectSend::Condition { id, source, data } => {
                    self.apply_condition(dev, id, source, data)?;
                }
            }
        }
        // Stop constants absent this tick (e.g. X wall releasing in the corridor)
        // Uploaded effect stays in slot for replay without another upload
        for slot in &mut self.consts {
            if slot.playing && !want_dirs.contains(&slot.dir) {
                slot.effect.stop()?;
                slot.playing = false;
            }
        }
        Ok(())
    }

    /// Play or update one FF_CONSTANT, deduped on level. `allow_update=false` skips
    /// level ioctl. New direction re-aims a slot outside `want_dirs` via `update()`,
    /// else uploads new slot (vector rotates direction, cardinal stays fixed)
    pub(crate) fn apply_constant(
        &mut self,
        dev: &mut Device,
        key: (u16, i16),
        data: FFEffectData,
        allow_update: bool,
        want_dirs: &[u16],
    ) -> io::Result<()> {
        let (dir, level) = key;
        if let Some(slot) = self.consts.iter_mut().find(|s| s.dir == dir) {
            if allow_update && slot.level != level {
                slot.effect.update(data)?;
                slot.level = level;
            }
            if !slot.playing {
                slot.effect.play(i32::MAX)?;
                slot.playing = true;
            }
        } else if let Some(slot) = self.consts.iter_mut().find(|s| !want_dirs.contains(&s.dir)) {
            slot.effect.update(data)?;
            slot.dir = dir;
            slot.level = level;
            if !slot.playing {
                slot.effect.play(i32::MAX)?;
                slot.playing = true;
            }
        } else {
            let mut e = dev.upload_ff_effect(data)?;
            e.play(i32::MAX)?;
            self.consts.push(ConstSlot {
                dir,
                effect: e,
                level,
                playing: true,
            });
        }
        Ok(())
    }

    /// Apply one condition with lazy upload once per id, latched failures
    /// Param-change dedup via update, absent ids stay running
    pub(crate) fn apply_condition(
        &mut self,
        dev: &mut Device,
        id: CondId,
        source: Effect,
        data: FFEffectData,
    ) -> io::Result<()> {
        let idx = self.cond.iter().position(|s| s.id == id);
        let slot = match idx {
            Some(i) => &mut self.cond[i],
            None => {
                // First sight of this id uploads and plays
                // Latch success or failure to avoid retries every tick
                let effect = upload_and_play(dev, data, &format!("{id:?}"));
                if effect.is_some() {
                    eprintln!("ffb: up {id:?}: {source:?}");
                }
                self.cond.push(CondSlot {
                    id,
                    effect,
                    last: Some(source),
                });
                return Ok(());
            }
        };
        // Slot exists after failed upload, skip update to avoid ioctls
        let Some(eff) = slot.effect.as_mut() else {
            return Ok(());
        };
        // Unchanged params skip evdev to avoid null updates
        if slot.last == Some(source) {
            return Ok(());
        }
        eff.update(data)?;
        slot.last = Some(source);
        Ok(())
    }

    /// Apply FF_PERIODIC engine vibration for this tick
    /// Map [`Tone`] to the single evdev triangle effect
    /// No-op when device lacks FF_PERIODIC support
    pub(crate) fn apply_engine_vib(
        &mut self,
        dev: &mut Device,
        input: &EngineVibInput,
        scale: &DeviceScale,
    ) -> io::Result<()> {
        if !periodic_supported(dev) {
            return Ok(());
        }
        let tone_data = |t: Tone| {
            periodic_data(
                t.direction,
                FFWaveform::Triangle,
                t.period_ms,
                q16(t.magnitude, scale),
            )
        };
        match self.engine.decide(input) {
            EngineVibCommand::Idle => Ok(()),
            EngineVibCommand::Stop => {
                if let Some(e) = self.engine_effect.as_mut() {
                    e.stop()?;
                }
                Ok(())
            }
            EngineVibCommand::Begin { tone } => {
                match &mut self.engine_effect {
                    // Re-begin after stop re-arms and plays uploaded effect
                    Some(e) => {
                        e.update(tone_data(tone))?;
                        e.play(i32::MAX)?;
                    }
                    // First begin uploads and plays
                    None => {
                        self.engine_effect = upload_and_play(dev, tone_data(tone), "engine-vibe")
                    }
                }
                Ok(())
            }
            EngineVibCommand::Refresh { tone } => {
                if let Some(e) = self.engine_effect.as_mut() {
                    e.update(tone_data(tone))?;
                }
                Ok(())
            }
        }
    }

    /// Stop active effects and preserve tables for same-device replay
    ///
    /// Shutdown calls `release`. Device swaps call [`Ffb::reset`].
    pub(crate) fn release(&mut self) {
        self.stop_all();
    }

    /// Stop all playing effects, ignoring errors (failure must not skip stopping)
    fn stop_all(&mut self) {
        for slot in &mut self.consts {
            if slot.playing {
                let _ = slot.effect.stop();
                slot.playing = false;
            }
        }
        if let Some(e) = self.engine_effect.as_mut() {
            let _ = e.stop();
        }
    }

    /// Clear state after device swap or loss
    ///
    /// Stop effects best-effort, clear tables, rearm engine vibration
    /// Next device starts with `Begin` upload
    pub(crate) fn reset(&mut self) {
        self.stop_all();
        self.consts.clear();
        self.cond.clear();
        self.engine_effect = None;
        self.engine = EngineVib::default();
    }
}

pub(crate) fn constant(f: Force, s: &DeviceScale) -> FFEffectData {
    FFEffectData {
        direction: f.direction,
        trigger: FFTrigger::default(),
        // Length 0 means play until stopped on hid-lgff/iforce
        // TODO: driver-dependent?
        replay: FFReplay {
            length: 0,
            delay: 0,
        },
        kind: FFEffectKind::Constant {
            level: q16(f.level, s),
            // Detent is a hard constant with no envelope
            envelope: default_envelope(),
        },
    }
}

pub(crate) const FREE_AXIS: FFCondition = FFCondition {
    right_saturation: 0,
    left_saturation: 0,
    right_coefficient: 0,
    left_coefficient: 0,
    deadband: 0,
    center: 0,
};

/// Map condition `Effect` to `evdev` `FFEffectData`
pub(crate) fn build_condition(e: &Effect, s: &DeviceScale) -> FFEffectData {
    match e {
        Effect::Spring {
            axis,
            center,
            k,
            sat,
            ..
        } => {
            // Sim center is normalized [-1, 1] and maps to device axis units
            // TODO: i16 used a starting point, with real logical axis range, scale by range/2
            let center_i16 = (*center * 0x7FFF as f32) as i16;
            condition(
                *axis,
                FFCondition {
                    right_saturation: qsat(*sat, s),
                    left_saturation: qsat(*sat, s),
                    right_coefficient: q16(*k, s),
                    left_coefficient: q16(*k, s),
                    deadband: 0,
                    center: center_i16,
                },
                |c| FFEffectKind::Spring { condition: c },
            )
        }
        Effect::Friction { axis, k, sat, .. } => condition(
            *axis,
            FFCondition {
                right_saturation: qsat(*sat, s),
                left_saturation: qsat(*sat, s),
                right_coefficient: q16(*k, s),
                left_coefficient: q16(*k, s),
                deadband: 0,
                center: 0,
            },
            |c| FFEffectKind::Friction { condition: c },
        ),
        // Free axis full deadband
        Effect::Damper { axis, k, sat, .. } => condition_with(
            *axis,
            FFCondition {
                deadband: 0x7FFF,
                ..FREE_AXIS
            },
            FFCondition {
                right_saturation: qsat(*sat, s),
                left_saturation: qsat(*sat, s),
                right_coefficient: q16(*k, s),
                left_coefficient: q16(*k, s),
                deadband: 0,
                center: 0,
            },
            |c| FFEffectKind::Damper { condition: c },
        ),
        Effect::Constant(_) => unreachable!("build_condition: constant effect"),
    }
}

/// 2-axis condition on one axis, other free. `make` wraps active condition
/// into Spring, Friction, or Damper (Convention is slot 0 = X, slot 1 = Y)
pub(crate) fn condition(
    axis: Axis,
    c: FFCondition,
    make: fn([FFCondition; 2]) -> FFEffectKind,
) -> FFEffectData {
    condition_with(axis, FREE_AXIS, c, make)
}

/// [`condition`] with explicit free-axis condition
pub(crate) fn condition_with(
    axis: Axis,
    free: FFCondition,
    c: FFCondition,
    make: fn([FFCondition; 2]) -> FFEffectKind,
) -> FFEffectData {
    let pair = match axis {
        Axis::X => [c, free],
        Axis::Y => [free, c],
    };
    FFEffectData {
        direction: 0, // ignored for per-axis condition effects
        trigger: FFTrigger::default(),
        replay: FFReplay {
            length: 0,
            delay: 0,
        },
        kind: make(pair),
    }
}

/// No-op FF envelope with zero attack/fade and periodic waveform at configured
/// magnitude for the full play interval until stopped
fn default_envelope() -> FFEnvelope {
    FFEnvelope {
        attack_length: 0,
        attack_level: 0,
        fade_length: 0,
        fade_level: 0,
    }
}

/// Build FF_PERIODIC `FFEffectData`
pub(crate) fn periodic_data(
    direction: u16,
    waveform: FFWaveform,
    period_ms: u16,
    magnitude: i16,
) -> FFEffectData {
    // Clamp period to >=1 ms
    let period_ms = period_ms.max(1);
    FFEffectData {
        direction,
        trigger: FFTrigger::default(),
        replay: FFReplay {
            length: 0, // play until stopped
            delay: 0,
        },
        kind: FFEffectKind::Periodic {
            waveform,
            period: period_ms,
            magnitude,
            offset: 0,
            phase: 0,
            envelope: default_envelope(),
        },
    }
}

/// Device supports FF_PERIODIC and FF_TRIANGLE
pub(crate) fn periodic_supported(dev: &Device) -> bool {
    let Some(bits) = dev.supported_ff() else {
        return false;
    };
    bits.contains(FFEffectCode::FF_PERIODIC) && bits.contains(FFEffectCode::FF_TRIANGLE)
}

/// Lane throw direction as kernel FF direction code. `dir` is a unit vector
pub(crate) fn lane_direction(dir: Vec2) -> u16 {
    cogbox_sim::encode(dir, 1.0)
        .map(|f| f.direction)
        .unwrap_or(DIR_Y)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reset_rearms_engine() {
        use cogbox_sim::vib::{EngineVibCommand, EngineVibInput};

        let mut ffb = Ffb::default();

        let on = EngineVibInput {
            running: true,
            paused: false,
            tele_stale: false,
            rpm: 3000,
            magnitude: 0.5,
            direction: Some(0x4000),
            now_ms: 0,
            min_update_ms: 250,
            in_transit: false,
        };
        assert!(matches!(
            ffb.engine.decide(&on),
            EngineVibCommand::Begin { .. }
        ));
        let off = EngineVibInput {
            running: false,
            ..on
        };
        assert!(matches!(ffb.engine.decide(&off), EngineVibCommand::Stop));

        assert!(matches!(
            ffb.engine.decide(&on),
            EngineVibCommand::Begin { .. }
        ));
        ffb.reset();

        assert!(ffb.consts.is_empty());
        assert!(ffb.cond.is_empty());
        assert!(ffb.engine_effect.is_none());
        assert!(matches!(ffb.engine.decide(&off), EngineVibCommand::Idle));
        assert!(matches!(
            ffb.engine.decide(&on),
            EngineVibCommand::Begin { .. }
        ));
    }

    /// FF_DAMPER on requested axis, full deadband on free axis
    #[test]
    fn damper_condition_axes() {
        let e = Effect::Damper {
            axis: Axis::Y,
            id: 0,
            k: 0.5,
            sat: 1.0,
        };
        let d = build_condition(&e, &DeviceScale::AB9);
        let FFEffectKind::Damper { condition: [x, y] } = d.kind else {
            panic!("{:?}", d.kind)
        };
        assert_eq!((x.right_coefficient, x.deadband), (0, 0x7FFF));
        assert_eq!((y.right_coefficient, y.left_coefficient), (16384, 16384));
        assert_eq!((y.right_saturation, y.deadband), (65535, 0));
        assert_eq!(d.replay.length, 0);
    }

    #[test]
    fn q16_qsat_scaling() {
        assert_eq!(q16(0.5, &DeviceScale::AB9), 16384);
        assert_eq!(q16(-1.0, &DeviceScale::AB9), -32767);
        assert_eq!(q16(2048.0 / 32767.0, &DeviceScale::AB9), 2048);
        assert_eq!(qsat(1.0, &DeviceScale::AB9), 65535);

        let s = &DeviceScale::AB9;
        for (v, want) in [
            (2.0, 32767),
            (-2.0, -32767),
            (f32::INFINITY, 32767),
            (f32::NEG_INFINITY, -32767),
        ] {
            assert_eq!(q16(v, s), want, "q16({v})");
        }
        for (v, want) in [
            (2.0, 65535),
            (-1.0, 0),
            (f32::INFINITY, 65535),
            (f32::NEG_INFINITY, 0),
        ] {
            assert_eq!(qsat(v, s), want, "qsat({v})");
        }
        // NaN casts to zero force
        assert_eq!(q16(f32::NAN, s), 0);
        assert_eq!(qsat(f32::NAN, s), 0);
    }

    #[test]
    fn spring_coeff_scaling() {
        let effect = Effect::Spring {
            axis: Axis::X,
            id: 0,
            center: 0.0,
            k: 0.5,
            sat: 1.0,
        };
        match resolve(&effect, &DeviceScale::AB9) {
            EffectSend::Condition { data, .. } => {
                let FFEffectKind::Spring { condition } = data.kind else {
                    panic!("spring kind");
                };
                assert_eq!(condition[0].right_coefficient, 16384);
                assert_eq!(condition[0].left_coefficient, 16384);
                assert_eq!(condition[0].right_saturation, 65535);
                assert_eq!(condition[0].left_saturation, 65535);
            }
            _ => panic!("condition send"),
        }
    }
}

//! FFB wheel on board USB host port, evdev FF mirror and axis read
//!
//! Non-mixed PID blocks map to uploaded evdev effects erased on drop
//! One extra FF_CONSTANT is mixer stream. Drop stops and erases all wheel effects

use std::io;

use syncro_common::fd::is_device_gone;
use syncro_common::select::{Pick, single};

use evdev::{
    AbsoluteAxisCode, Device, EventSummary, FFCondition, FFEffect, FFEffectCode, FFEffectData,
    FFEffectKind, FFEnvelope, FFReplay, FFTrigger, FFWaveform,
};
use tierod_sim::desc::MAX_EFFECTS;
use tierod_sim::pid::{Condition, Envelope, Waveform};
use tierod_sim::{Cmd, Payload, WheelEffect};

const BTN_JOYSTICK: u16 = 0x120;

/// One PID block on the wheel
#[derive(Default)]
enum Slot {
    #[default]
    Empty,
    Uploaded(FFEffect),
    /// Upload rejected, skip until block erased by retype or free
    Rejected,
}

pub struct Wheel {
    pub dev: Device,
    pub name: String,
    abs_min: i32,
    abs_max: i32,
    /// Normalized position -32767..32767
    pub pos: i32,
    /// Button bits from BTN_JOYSTICK upward
    pub buttons: u32,
    slots: Vec<Slot>,
    mix: FFEffect,
    mix_level: i16,
}

fn is_candidate(d: &Device) -> bool {
    d.supported_ff()
        .is_some_and(|ff| ff.contains(FFEffectCode::FF_CONSTANT))
        && d.supported_absolute_axes()
            .is_some_and(|a| a.contains(AbsoluteAxisCode::ABS_X))
}

/// FF_CONSTANT + ABS_X devices, narrowed by `pin` from `--device` VID/PID pair
/// Pin follows device across re-enumeration. Selection rule in `syncro_common::select`
pub fn find(pin: Option<(u16, u16)>) -> Pick<Device> {
    let matches = |d: &Device| {
        let id = d.input_id();
        pin.is_none_or(|p| p == (id.vendor(), id.product()))
    };
    single(
        evdev::enumerate()
            .map(|(_, d)| d)
            .filter(|d| is_candidate(d) && matches(d)),
    )
}

fn envelope(e: Envelope) -> FFEnvelope {
    FFEnvelope {
        attack_length: e.attack_length,
        attack_level: e.attack_level,
        fade_length: e.fade_length,
        fade_level: e.fade_level,
    }
}

/// Wheel axis uses `condition[0]`, second axis unused
fn condition(c: Condition) -> [FFCondition; 2] {
    let axis = FFCondition {
        right_saturation: c.right_saturation,
        left_saturation: c.left_saturation,
        right_coefficient: c.right_coeff,
        left_coefficient: c.left_coeff,
        deadband: c.deadband,
        center: c.center,
    };
    let unused = FFCondition {
        right_saturation: 0,
        left_saturation: 0,
        right_coefficient: 0,
        left_coefficient: 0,
        deadband: 0,
        center: 0,
    };
    [axis, unused]
}

/// tierod-sim effect -> evdev effect data
pub fn ff_effect(w: &WheelEffect) -> FFEffectData {
    let kind = match w.payload {
        Payload::Ramp {
            start,
            end,
            envelope: e,
        } => FFEffectKind::Ramp {
            start_level: start,
            end_level: end,
            envelope: envelope(e),
        },
        Payload::Periodic {
            waveform,
            period_ms,
            magnitude,
            offset,
            phase,
            envelope: e,
        } => FFEffectKind::Periodic {
            waveform: match waveform {
                Waveform::Square => FFWaveform::Square,
                Waveform::Sine => FFWaveform::Sine,
                Waveform::Triangle => FFWaveform::Triangle,
                Waveform::SawUp => FFWaveform::SawUp,
                Waveform::SawDown => FFWaveform::SawDown,
            },
            period: period_ms,
            magnitude,
            offset,
            phase,
            envelope: envelope(e),
        },
        Payload::Damper(c) => FFEffectKind::Damper {
            condition: condition(c),
        },
        Payload::Inertia(c) => FFEffectKind::Inertia {
            condition: condition(c),
        },
        Payload::Friction(c) => FFEffectKind::Friction {
            condition: condition(c),
        },
    };
    FFEffectData {
        direction: w.direction,
        trigger: FFTrigger {
            button: w.trigger_button,
            interval: w.trigger_interval_ms,
        },
        replay: FFReplay {
            length: w.length_ms,
            delay: w.delay_ms,
        },
        kind,
    }
}

/// Mixer stream at 0x4000 (uapi left, positive level pushes -X), infinite.
/// Projecting drivers (ff-memless, hidpp, new-lg4ff, hid-fanatecff) use level * sin(direction),
/// zero at direction 0. hid-pidff passes direction through unchanged
fn constant(level: i16) -> FFEffectData {
    FFEffectData {
        direction: 0x4000,
        trigger: FFTrigger::default(),
        replay: FFReplay {
            length: 0,
            delay: 0,
        },
        kind: FFEffectKind::Constant {
            level,
            envelope: FFEnvelope {
                attack_length: 0,
                attack_level: 0,
                fade_length: 0,
                fade_level: 0,
            },
        },
    }
}

impl Wheel {
    /// Acquires wheel with mixer constant uploaded and playing at level 0
    pub fn new(mut dev: Device) -> io::Result<Self> {
        dev.set_nonblocking(true)?;
        let name = dev.name().unwrap_or("?").to_string();
        let abs = dev.get_abs_state()?[AbsoluteAxisCode::ABS_X.0 as usize];
        let mut mix = dev.upload_ff_effect(constant(0))?;
        mix.play(1)?;
        let mut w = Wheel {
            dev,
            name,
            abs_min: abs.minimum,
            abs_max: abs.maximum,
            pos: 0,
            buttons: 0,
            slots: (0..=MAX_EFFECTS).map(|_| Slot::Empty).collect(),
            mix,
            mix_level: 0,
        };
        w.pos = w.norm(abs.value);
        Ok(w)
    }

    fn norm(&self, v: i32) -> i32 {
        let mid = (self.abs_max as f32 + self.abs_min as f32) / 2.0;
        let half = (self.abs_max as f32 - self.abs_min as f32) / 2.0;
        if half <= 0.0 {
            return 0;
        }
        (((v as f32 - mid) / half) * 32767.0).clamp(-32767.0, 32767.0) as i32
    }

    /// Drains input events, true on axis or button change
    pub fn read(&mut self) -> io::Result<bool> {
        let events: Vec<_> = match self.dev.fetch_events() {
            Ok(evs) => evs.collect(),
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => return Ok(false),
            Err(e) => return Err(e),
        };
        let mut changed = false;
        for ev in events {
            match ev.destructure() {
                EventSummary::AbsoluteAxis(_, AbsoluteAxisCode::ABS_X, v) => {
                    self.pos = self.norm(v);
                    changed = true;
                }
                EventSummary::Key(_, k, v) => {
                    let Some(bit) = k.0.checked_sub(BTN_JOYSTICK).filter(|b| *b < 32) else {
                        continue;
                    };
                    if v != 0 {
                        self.buttons |= 1 << bit;
                    } else {
                        self.buttons &= !(1 << bit);
                    }
                    changed = true;
                }
                _ => {}
            }
        }
        Ok(changed)
    }

    /// Mixer level, one EVIOCSFF per change
    pub fn set_mix(&mut self, level: i16) -> io::Result<()> {
        if level == self.mix_level {
            return Ok(());
        }
        self.mix.update(constant(level))?;
        self.mix_level = level;
        Ok(())
    }

    /// Applies one PID command
    /// Rejected upload/play logged and skipped, other effect types still play
    /// Err only for device loss or failed stop
    pub fn apply(&mut self, cmd: &Cmd) -> io::Result<()> {
        match cmd {
            Cmd::Upload { slot, effect } => {
                let data = ff_effect(effect);
                let i = *slot as usize;
                let r = match &mut self.slots[i] {
                    Slot::Rejected => return Ok(()),
                    Slot::Uploaded(e) => e.update(data),
                    Slot::Empty => self
                        .dev
                        .upload_ff_effect(data)
                        .map(|e| self.slots[i] = Slot::Uploaded(e)),
                };
                if let Err(e) = r {
                    if is_device_gone(&e) {
                        return Err(e);
                    }
                    eprintln!("tierodd: wheel upload slot {slot} rejected ({e}); skipping");
                    self.slots[i] = Slot::Rejected;
                }
            }
            Cmd::Play { slot, loops } => {
                if let Slot::Uploaded(e) = &mut self.slots[*slot as usize]
                    && let Err(err) = e.play(*loops)
                {
                    if is_device_gone(&err) {
                        return Err(err);
                    }
                    eprintln!("tierodd: wheel play slot {slot} rejected ({err})");
                }
            }
            Cmd::Stop { slot } => {
                if let Slot::Uploaded(e) = &mut self.slots[*slot as usize] {
                    e.stop()?;
                }
            }
            Cmd::Erase { slot } => self.slots[*slot as usize] = Slot::Empty,
            Cmd::Gain(g) => self.dev.set_ff_gain(*g)?,
            Cmd::StopAll => {
                for s in &mut self.slots {
                    if let Slot::Uploaded(e) = s {
                        e.stop()?;
                    }
                }
            }
        }
        Ok(())
    }

    /// No-force attach state for next session's new `Pid`
    /// Blocks erased (EVIOCRMFF stops playback, clears `Rejected`), mixer 0, gain full
    pub fn reset(&mut self) {
        self.slots.fill_with(Slot::default);
        let _ = self.set_mix(0);
        let _ = self.dev.set_ff_gain(0xFFFF);
    }
}

impl Drop for Wheel {
    fn drop(&mut self) {
        self.reset();
        let _ = self.mix.stop();
    }
}

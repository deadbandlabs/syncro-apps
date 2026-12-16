//! HID PID effect store, host reports in, wheel commands out
//!
//! Host (hid-pidff / DirectInput) owns effect lifetimes through
//! Create New Effect -> Block Load -> Set * -> Effect Operation -> Block Free
//! This module keeps the block pool and turns each report into commands for the wheel.
//! Constant and Spring are mixed into one constant stream (`mix`), other types upload as-is
//!
//! PID levels -10000..10000 -> evdev -32767..32767.
//! Saturation and deadband 0..10000 -> evdev u16 0..65535.
//! Gain 0..255 folds into levels and condition coefficients/saturations.
//! Game signs pass through unchanged, negation pushes lock wall outward.
//!
//! Mixed effects are timed here, as ff-memless times wheel-side ones: each loop
//! is Start Delay + Duration; Duration 0 or 0xFFFF and Loop Count 255 are
//! INFINITE. Constant forces take an envelope and, with Direction Enable and a
//! nonzero direction, the X projection sin(direction). Direction 0 = signed magnitude
//! on X (some games send 0 and sign the magnitude). Conditions ignore direction.

use std::time::Instant;

use crate::desc::{
    FEAT_BLOCK_LOAD, FEAT_POOL, MAX_EFFECTS, OUT_BLOCK_FREE, OUT_CONDITION, OUT_CONSTANT,
    OUT_DEVICE_CONTROL, OUT_DEVICE_GAIN, OUT_EFFECT_OP, OUT_ENVELOPE, OUT_PERIODIC, OUT_RAMP,
    OUT_SET_EFFECT,
};

const N: usize = MAX_EFFECTS as usize;

/// Effect Type array index (descriptor `EFFECT_TYPES` order, 1-based)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EffectType {
    Constant = 1,
    Ramp,
    Square,
    Sine,
    Triangle,
    SawUp,
    SawDown,
    Spring,
    Damper,
    Inertia,
    Friction,
}

impl EffectType {
    pub fn from_index(i: u8) -> Option<Self> {
        use EffectType::*;
        Some(match i {
            1 => Constant,
            2 => Ramp,
            3 => Square,
            4 => Sine,
            5 => Triangle,
            6 => SawUp,
            7 => SawDown,
            8 => Spring,
            9 => Damper,
            10 => Inertia,
            11 => Friction,
            _ => return None,
        })
    }

    /// Served by the mixer's constant stream, never uploaded to the wheel
    pub fn mixed(self) -> bool {
        matches!(self, EffectType::Constant | EffectType::Spring)
    }
}

/// Block Load Status array index
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoadStatus {
    Success = 1,
    Full = 2,
    Error = 3,
}

/// Device Control array index
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DeviceControl {
    EnableActuators = 1,
    DisableActuators,
    StopAll,
    Reset,
    Pause,
    Continue,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Envelope {
    pub attack_length: u16,
    pub attack_level: u16,
    pub fade_length: u16,
    pub fade_level: u16,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Condition {
    pub center: i16,
    pub right_coeff: i16,
    pub left_coeff: i16,
    pub right_saturation: u16,
    pub left_saturation: u16,
    pub deadband: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Waveform {
    Square,
    Sine,
    Triangle,
    SawUp,
    SawDown,
}

/// Wheel-side effect payload in evdev units, gain folded
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Payload {
    Ramp {
        start: i16,
        end: i16,
        envelope: Envelope,
    },
    Periodic {
        waveform: Waveform,
        period_ms: u16,
        magnitude: i16,
        offset: i16,
        phase: u16,
        envelope: Envelope,
    },
    /// FF_DAMPER / FF_INERTIA / FF_FRICTION, wheel axis = `condition[0]`
    Damper(Condition),
    Inertia(Condition),
    Friction(Condition),
}

/// evdev `ff_effect` fields outside the payload
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelEffect {
    /// 0 = infinite (evdev), PID 0xFFFF -> 0
    pub length_ms: u16,
    pub delay_ms: u16,
    pub trigger_button: u16,
    pub trigger_interval_ms: u16,
    /// evdev direction, 0..0xFFFF for 0..360 degrees
    pub direction: u16,
    pub payload: Payload,
}

/// Wheel I/O command, `slot` is a PID block index
#[derive(Clone, Debug, PartialEq)]
pub enum Cmd {
    /// Upload (or update in place) and keep the kernel id for `slot`
    Upload {
        slot: u8,
        effect: WheelEffect,
    },
    Play {
        slot: u8,
        loops: i32,
    },
    Stop {
        slot: u8,
    },
    /// Stop + EVIOCRMFF, kernel id dropped
    Erase {
        slot: u8,
    },
    /// FF_GAIN, 0..0xFFFF
    Gain(u16),
    /// Stop every uploaded effect (slots stay allocated)
    StopAll,
}

#[derive(Clone, Copy, Debug, Default)]
struct Block {
    used: bool,
    etype: Option<EffectType>,
    /// Effect Operation Start time, None = stopped
    started: Option<Instant>,
    duration_ms: u16,
    trigger_interval_ms: u16,
    delay_ms: u16,
    gain: u8,
    /// Effect Operation loop count, 255 = infinite
    loops: u8,
    trigger_button: u8,
    /// Set Effect Direction Enable, constant force projected on X
    dir_enable: bool,
    direction: u16,
    envelope: Envelope,
    /// PID-scaled raw values (pre gain)
    level: i16,
    ramp: (i16, i16),
    periodic: (u16, i16, u16, u16),
    condition: [Condition; 2],
}

/// PID levels -10000..10000 -> evdev -32767..32767
pub fn level(v: i16) -> i16 {
    (v as i32 * 32767 / 10000).clamp(-32767, 32767) as i16
}

/// PID 0..10000 -> evdev 0..65535
pub fn unsigned(v: u16) -> u16 {
    (v.min(10000) as u32 * 65535 / 10000) as u16
}

/// PID angle 0..35999 (0.01 deg) -> evdev 0..0xFFFF
pub fn angle(v: u16) -> u16 {
    (v.min(35999) as u32 * 0xFFFF / 36000) as u16
}

fn gained(v: i32, gain: u8) -> i32 {
    v * gain as i32 / 255
}

/// Loop Count -> evdev play count, 255 = INFINITE
fn play_count(loops: u8) -> i32 {
    if loops == 255 {
        i32::MAX
    } else {
        loops.max(1) as i32
    }
}

/// ff-memless `apply_envelope` on |v|, sign kept
/// attack_level/attack_length -> fade_level/last fade_length (finite only)
fn envelope(v: i32, e: &Envelope, t: u64, duration: Option<u64>) -> i32 {
    let (to, from, len) = if t < e.attack_length as u64 {
        (e.attack_level, t, e.attack_length)
    } else if let Some(d) = duration
        && e.fade_length > 0
        && t + e.fade_length as u64 > d
    {
        (e.fade_level, d - t, e.fade_length)
    } else {
        return v;
    };
    let to = to.min(0x7FFF) as i64;
    let mag = to + (v.abs() as i64 - to) * from as i64 / len as i64;
    (if v < 0 { -mag } else { mag }) as i32
}

impl Block {
    /// Finite duration in ms, None = INFINITE
    fn duration(&self) -> Option<u64> {
        match self.duration_ms {
            0 | 0xFFFF => None,
            d => Some(d as u64),
        }
    }

    /// Started, last loop not ended, start delays count as live
    fn live(&self, now: Instant) -> bool {
        let Some(started) = self.started else {
            return false;
        };
        let (Some(d), false) = (self.duration(), self.loops == 255) else {
            return true;
        };
        let t = now.saturating_duration_since(started).as_millis() as u64;
        t < (self.delay_ms as u64 + d) * self.loops.max(1) as u64
    }

    /// ms into current loop's playing part
    /// None when stopped, in a start delay, or finished
    fn phase_ms(&self, now: Instant) -> Option<u64> {
        if !self.live(now) {
            return None;
        }
        let t = now.saturating_duration_since(self.started?).as_millis() as u64;
        let delay = self.delay_ms as u64;
        match self.duration() {
            None => t.checked_sub(delay),
            Some(d) => (t % (delay + d)).checked_sub(delay),
        }
    }

    fn mixed_live(&self, now: Instant) -> bool {
        self.used && self.etype.is_some_and(EffectType::mixed) && self.live(now)
    }
}

fn u16le(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}

fn i16le(b: &[u8], i: usize) -> i16 {
    i16::from_le_bytes([b[i], b[i + 1]])
}

/// Effect store, indices 1..=MAX_EFFECTS
pub struct Pid {
    blocks: [Block; N + 1],
    /// Block from the last Create New, answered once by Block Load
    pending: Option<LoadStatus>,
    pending_slot: u8,
    pub device_gain: u8,
    pub actuators: bool,
}

impl Default for Pid {
    fn default() -> Self {
        Pid {
            blocks: [Block::default(); N + 1],
            pending: None,
            pending_slot: 0,
            device_gain: 255,
            actuators: true,
        }
    }
}

impl Pid {
    fn block(&mut self, slot: u8) -> Option<&mut Block> {
        let b = self.blocks.get_mut(slot as usize)?;
        (slot >= 1 && b.used).then_some(b)
    }

    pub fn free_blocks(&self) -> usize {
        self.blocks[1..].iter().filter(|b| !b.used).count()
    }

    /// Feature 17 Create New Effect report `[17, type, byte_count le]`
    /// Allocates lowest free block, Block Load reports result
    pub fn create_new(&mut self, r: &[u8]) {
        let etype = r.get(1).copied().and_then(EffectType::from_index);
        let Some(etype) = etype else {
            self.pending = Some(LoadStatus::Error);
            return;
        };
        match (1..=MAX_EFFECTS).find(|&i| !self.blocks[i as usize].used) {
            Some(slot) => {
                self.blocks[slot as usize] = Block {
                    used: true,
                    etype: Some(etype),
                    gain: 255,
                    ..Block::default()
                };
                self.pending = Some(LoadStatus::Success);
                self.pending_slot = slot;
            }
            None => self.pending = Some(LoadStatus::Full),
        }
    }

    /// Feature 18 answer for last Create New, once
    /// No Create New since last answer (SET lost, pidff ignores SET errors) -> Error
    pub fn block_load(&mut self) -> [u8; 5] {
        let st = self.pending.take().unwrap_or(LoadStatus::Error);
        let idx = if st == LoadStatus::Success {
            self.pending_slot
        } else {
            0
        };
        let free = self.free_blocks() as u16;
        let [f0, f1] = free.to_le_bytes();
        [FEAT_BLOCK_LOAD, idx, st as u8, f0, f1]
    }

    /// Feature 19 RAM pool size = blocks, simultaneous max, device managed
    pub fn pool() -> [u8; 5] {
        [FEAT_POOL, MAX_EFFECTS, 0, MAX_EFFECTS, 0x01]
    }

    /// FF_GAIN for Device Gain (0..255 -> 0..0xFFFF)
    pub fn gain_cmd(&self) -> Cmd {
        Cmd::Gain((self.device_gain as u32 * 0xFFFF / 255) as u16)
    }

    /// Output report (interrupt OUT or control SET_REPORT type 2) arriving at `now`
    /// Short or unknown reports dropped
    pub fn handle_out(&mut self, r: &[u8], now: Instant) -> Vec<Cmd> {
        let mut cmds = Vec::new();
        let Some(&id) = r.first() else {
            return cmds;
        };
        let slot = r.get(1).copied().unwrap_or(0);
        match (id, r.len()) {
            (OUT_SET_EFFECT, 16..) => self.set_effect(slot, r, &mut cmds),
            (OUT_ENVELOPE, 10..) => self.set_envelope(slot, r, &mut cmds),
            (OUT_CONDITION, 15..) => self.set_condition(slot, r, &mut cmds),
            (OUT_PERIODIC, 10..) => self.set_periodic(slot, r, &mut cmds),
            (OUT_CONSTANT, 4..) => self.set_constant(slot, r, &mut cmds),
            (OUT_RAMP, 6..) => self.set_ramp(slot, r, &mut cmds),
            (OUT_EFFECT_OP, 4..) => self.effect_op(slot, r[2], r[3], now, &mut cmds),
            (OUT_BLOCK_FREE, 2..) => self.block_free(slot, &mut cmds),
            (OUT_DEVICE_CONTROL, 2..) => self.device_control(r[1], &mut cmds),
            (OUT_DEVICE_GAIN, 2..) => {
                self.device_gain = r[1];
                cmds.push(self.gain_cmd());
            }
            _ => {}
        }
        cmds
    }

    /// Parameter change on a playing wheel effect, update in place
    /// Mixed blocks skipped, shell recomputes the mix every pass
    fn refresh(&mut self, slot: u8, cmds: &mut Vec<Cmd>) {
        let Some(b) = self.block(slot) else { return };
        if b.started.is_some()
            && let Some(effect) = self.wheel_effect(slot)
        {
            cmds.push(Cmd::Upload { slot, effect });
        }
    }

    fn set_effect(&mut self, slot: u8, r: &[u8], cmds: &mut Vec<Cmd>) {
        let Some(b) = self.block(slot) else { return };
        let etype = EffectType::from_index(r[2]).or(b.etype);
        if b.etype != etype {
            // Retype stops block, host restarts it
            // Wheel effect cannot change type in place
            b.started = None;
            if b.etype.is_some_and(|t| !t.mixed()) {
                cmds.push(Cmd::Erase { slot });
            }
        }
        b.etype = etype;
        b.duration_ms = u16le(r, 3);
        b.trigger_interval_ms = u16le(r, 5);
        b.delay_ms = u16le(r, 9);
        b.gain = r[11];
        b.trigger_button = r[12];
        b.dir_enable = r[13] & 0x02 != 0;
        b.direction = angle(u16le(r, 14));
        self.refresh(slot, cmds);
    }

    fn set_envelope(&mut self, slot: u8, r: &[u8], cmds: &mut Vec<Cmd>) {
        let Some(b) = self.block(slot) else { return };
        b.envelope = Envelope {
            attack_level: level(u16le(r, 2).min(10000) as i16) as u16,
            fade_level: level(u16le(r, 4).min(10000) as i16) as u16,
            attack_length: u16le(r, 6),
            fade_length: u16le(r, 8),
        };
        self.refresh(slot, cmds);
    }

    fn set_condition(&mut self, slot: u8, r: &[u8], cmds: &mut Vec<Cmd>) {
        let Some(b) = self.block(slot) else { return };
        let axis = (r[2] & 0x0F) as usize;
        if axis >= 2 {
            return;
        }
        b.condition[axis] = Condition {
            center: i16le(r, 3),
            right_coeff: i16le(r, 5),
            left_coeff: i16le(r, 7),
            right_saturation: u16le(r, 9),
            left_saturation: u16le(r, 11),
            deadband: u16le(r, 13),
        };
        self.refresh(slot, cmds);
    }

    fn set_periodic(&mut self, slot: u8, r: &[u8], cmds: &mut Vec<Cmd>) {
        let Some(b) = self.block(slot) else { return };
        b.periodic = (u16le(r, 2), i16le(r, 4), u16le(r, 6), u16le(r, 8));
        self.refresh(slot, cmds);
    }

    fn set_constant(&mut self, slot: u8, r: &[u8], cmds: &mut Vec<Cmd>) {
        let Some(b) = self.block(slot) else { return };
        b.level = i16le(r, 2);
        self.refresh(slot, cmds);
    }

    fn set_ramp(&mut self, slot: u8, r: &[u8], cmds: &mut Vec<Cmd>) {
        let Some(b) = self.block(slot) else { return };
        b.ramp = (i16le(r, 2), i16le(r, 4));
        self.refresh(slot, cmds);
    }

    fn effect_op(&mut self, slot: u8, op: u8, loops: u8, now: Instant, cmds: &mut Vec<Cmd>) {
        let Some(b) = self.block(slot) else { return };
        let mixed = b.etype.is_some_and(EffectType::mixed);
        match op {
            1 | 2 => {
                if op == 2 {
                    self.stop_all(cmds);
                }
                // Disabled actuators, no wheel force until Enable
                if !mixed && self.actuators {
                    let Some(effect) = self.wheel_effect(slot) else {
                        return;
                    };
                    cmds.push(Cmd::Upload { slot, effect });
                    cmds.push(Cmd::Play {
                        slot,
                        loops: play_count(loops),
                    });
                }
                let on = self.actuators || mixed;
                if let Some(b) = self.block(slot) {
                    // Start on a playing block restarts its timeline
                    b.started = on.then_some(now);
                    b.loops = loops.max(1);
                }
            }
            3 => {
                let Some(b) = self.block(slot) else { return };
                let was = b.started.take().is_some();
                if !mixed && was {
                    cmds.push(Cmd::Stop { slot });
                }
            }
            _ => {}
        }
    }

    fn block_free(&mut self, slot: u8, cmds: &mut Vec<Cmd>) {
        let Some(b) = self.block(slot) else { return };
        let mixed = b.etype.is_some_and(EffectType::mixed);
        *b = Block::default();
        if !mixed {
            cmds.push(Cmd::Erase { slot });
        }
    }

    fn stop_all(&mut self, cmds: &mut Vec<Cmd>) {
        for b in &mut self.blocks[1..] {
            b.started = None;
        }
        cmds.push(Cmd::StopAll);
    }

    fn device_control(&mut self, c: u8, cmds: &mut Vec<Cmd>) {
        match c {
            1 => self.actuators = true,
            2 => {
                self.actuators = false;
                self.stop_all(cmds);
            }
            3 => self.stop_all(cmds),
            4 => self.reset(cmds),
            // Pause/Continue unmodelled (not sent by pidff)
            _ => {}
        }
    }

    /// Device Control Reset, host reset/deconfigure, free every block
    pub fn reset(&mut self, cmds: &mut Vec<Cmd>) {
        cmds.push(Cmd::StopAll);
        for slot in 1..=MAX_EFFECTS {
            let b = &mut self.blocks[slot as usize];
            if b.used && !b.etype.is_some_and(EffectType::mixed) {
                cmds.push(Cmd::Erase { slot });
            }
            *b = Block::default();
        }
        self.pending = None;
        self.device_gain = 255;
        self.actuators = true;
        cmds.push(self.gain_cmd());
    }

    /// Wheel-side effect for a non-mixed block, None when mixed or untyped
    pub fn wheel_effect(&self, slot: u8) -> Option<WheelEffect> {
        let b = self.blocks.get(slot as usize).filter(|b| b.used)?;
        let g = b.gain;
        let lvl = |v: i16| gained(level(v) as i32, g) as i16;
        let env = b.envelope;
        let cond = |c: &Condition| Condition {
            center: level(c.center),
            right_coeff: gained(level(c.right_coeff) as i32, g) as i16,
            left_coeff: gained(level(c.left_coeff) as i32, g) as i16,
            right_saturation: gained(unsigned(c.right_saturation) as i32, g) as u16,
            left_saturation: gained(unsigned(c.left_saturation) as i32, g) as u16,
            deadband: unsigned(c.deadband),
        };
        let periodic = |waveform| {
            let (mag, off, phase, period) = b.periodic;
            Payload::Periodic {
                waveform,
                period_ms: period,
                magnitude: lvl(mag.min(10000) as i16),
                offset: level(off),
                phase: angle(phase),
                envelope: env,
            }
        };
        use EffectType::*;
        let payload = match b.etype? {
            Constant | Spring => return None,
            Ramp => Payload::Ramp {
                start: lvl(b.ramp.0),
                end: lvl(b.ramp.1),
                envelope: env,
            },
            Square => periodic(Waveform::Square),
            Sine => periodic(Waveform::Sine),
            Triangle => periodic(Waveform::Triangle),
            SawUp => periodic(Waveform::SawUp),
            SawDown => periodic(Waveform::SawDown),
            Damper => Payload::Damper(cond(&b.condition[0])),
            Inertia => Payload::Inertia(cond(&b.condition[0])),
            Friction => Payload::Friction(cond(&b.condition[0])),
        };
        Some(WheelEffect {
            length_ms: if b.duration_ms == 0xFFFF {
                0
            } else {
                b.duration_ms
            },
            delay_ms: b.delay_ms,
            trigger_button: b.trigger_button as u16,
            trigger_interval_ms: b.trigger_interval_ms,
            direction: b.direction,
            payload,
        })
    }

    /// Sum of playing game constants at `now` in evdev units
    /// Timeline, envelope, gain, X projection
    pub fn game_constant(&self, now: Instant) -> i32 {
        self.blocks[1..]
            .iter()
            .filter(|b| b.used && b.etype == Some(EffectType::Constant))
            .filter_map(|b| {
                let t = b.phase_ms(now)?;
                let v = envelope(level(b.level) as i32, &b.envelope, t, b.duration());
                let v = gained(v, b.gain);
                if !b.dir_enable || b.direction == 0 {
                    return Some(v);
                }
                let rad = b.direction as f32 / 65536.0 * std::f32::consts::TAU;
                Some((v as f32 * rad.sin()).round() as i32)
            })
            .sum()
    }

    /// Playing game springs at `pos` (-32767..32767) and `now`
    /// Mean of both coefficients. Positive coefficient pulls to centre
    /// Level carries deflection sign, positive level pushes -X
    /// see `mix::level`
    pub fn game_springs(&self, pos: i32, now: Instant) -> i32 {
        self.blocks[1..]
            .iter()
            .filter(|b| b.used && b.etype == Some(EffectType::Spring))
            .filter(|b| b.phase_ms(now).is_some())
            .map(|b| {
                let c = &b.condition[0];
                let coeff = gained(
                    (level(c.right_coeff) as i32 + level(c.left_coeff) as i32) / 2,
                    b.gain,
                );
                coeff * (pos - level(c.center) as i32) / 32767
            })
            .sum()
    }

    /// A mixed effect running or in a start delay
    /// Mix changes with time, recompute at short period
    pub fn mix_live(&self, now: Instant) -> bool {
        self.blocks[1..].iter().any(|b| b.mixed_live(now))
    }

    /// Unfinished wheel-side effects with play count, re-upload on wheel attach
    /// Restarted whole, elapsed loops not subtracted
    pub fn playing_wheel_effects(&self, now: Instant) -> Vec<(u8, WheelEffect, i32)> {
        (1..=MAX_EFFECTS)
            .filter(|&s| self.blocks[s as usize].live(now))
            .filter_map(|s| {
                Some((
                    s,
                    self.wheel_effect(s)?,
                    play_count(self.blocks[s as usize].loops),
                ))
            })
            .collect()
    }

    /// GET_REPORT answers to load before GADGET_HID_ACTIVATE
    /// Each Input and Feature report GET (f_hid waits 2.5 s on missing ID, hid-pidff retries Pool 20x)
    /// `true` = userspace answers (Block Load)
    pub fn preload(&self) -> Vec<(Vec<u8>, bool)> {
        crate::desc::reports()
            .into_iter()
            .filter(|r| r.kind != crate::desc::Kind::Output)
            .map(|r| match r.id {
                FEAT_POOL => (Pid::pool().to_vec(), false),
                // No Create New yet, Error, all blocks free
                FEAT_BLOCK_LOAD => (Pid::default().block_load().to_vec(), true),
                crate::desc::IN_STATE => (self.state_report().to_vec(), false),
                id => {
                    let mut z = vec![0; r.len];
                    z[0] = id;
                    (z, false)
                }
            })
            .collect()
    }

    /// PID State input report, device paused/enabled bits, no effect detail
    pub fn state_report(&self) -> [u8; 3] {
        let enabled = if self.actuators { 0x02 } else { 0 };
        [crate::desc::IN_STATE, enabled, 0]
    }
}

#[cfg(test)]
mod tests;

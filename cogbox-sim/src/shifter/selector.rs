//! PRNDL selector and handbrake report engines
//!
//! Turn the seated detent tag (or the handbrake axis) into a HID
//! [`GearState`]. Pure state machines, no force output

use std::time::{Duration, Instant};

use syncro_protocol::{
    BTN_SEQ_DOWN, BTN_SEQ_UP, GearState, Position, TAG_DRIVE, TAG_GEAR_SELECT, TAG_NEUTRAL,
    TAG_PARK, Telemetry,
};

use crate::{ChannelConfig, MAX_GEAR_BUTTONS, MAX_REVERSE_GEARS, tele};

/// Host gear may lag a gear-select click this long
/// before telemetry resyncs the tracked gear
pub const GEAR_SELECT_SETTLE: Duration = Duration::from_millis(500);

/// [`GearSelectReport::DriveSeqToggle`] button pulse, same as range/split pulses
pub const GEAR_SELECT_PULSE: Duration = Duration::from_millis(100);

/// What the gear-select side gate reports, param 0x0219
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GearSelectReport {
    /// Drive held, seq up/down while a click is held
    DriveSeq,
    /// Seq up/down only
    Seq,
    /// Absolute gear, tracked from clicks and resynced from telemetry
    Absolute,
    /// `gear_select_button` held instead of Drive, seq up/down (BeamNG M slot)
    ButtonSeq,
    /// As [`Self::DriveSeq`], `gear_select_button` pulsed on gate entry and
    /// exit (ETS2 Automatic/Sequential toggle)
    DriveSeqToggle,
}

impl GearSelectReport {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Seq,
            2 => Self::Absolute,
            3 => Self::ButtonSeq,
            4 => Self::DriveSeqToggle,
            _ => Self::DriveSeq,
        }
    }
}

/// True for tags seated inside the gear-select side gate
fn in_gear_select(tag: i8) -> bool {
    tag == TAG_GEAR_SELECT || tag == BTN_SEQ_UP as i8 || tag == BTN_SEQ_DOWN as i8
}

/// Position for a main-gate tag; `None` for transit and gear-select tags
fn position(tag: i8) -> Option<Position> {
    match tag {
        TAG_PARK => Some(Position::Park),
        TAG_NEUTRAL => Some(Position::NeutralEngaged),
        TAG_DRIVE => Some(Position::Drive),
        g if (1..=MAX_GEAR_BUTTONS as i8).contains(&g) => Some(Position::Gear(g as u8)),
        r if (-(MAX_REVERSE_GEARS as i8)..=-1).contains(&r) => {
            Some(Position::Reverse(r.unsigned_abs()))
        }
        _ => None,
    }
}

/// PRNDL selector: last seated position holds through transit
#[derive(Clone, Copy, Debug, Default)]
pub struct Selector {
    /// Last seated main-gate position, `None` before the first
    last: Option<Position>,
    /// Inside the gear-select gate since the last main-gate seat
    gear_select: bool,
    /// Previous tick's tag, click edges
    prev: i8,
    /// Tracked gear under [`GearSelectReport::Absolute`]
    gear: u8,
    /// Last click, holds telemetry resync for [`GEAR_SELECT_SETTLE`]
    click_at: Option<Instant>,
    /// Gate entry/exit, start of a [`GEAR_SELECT_PULSE`]
    flip_at: Option<Instant>,
}

impl Selector {
    /// Report for seated `tag` (0 = transit)
    pub fn update(
        &mut self,
        tag: i8,
        cfg: &ChannelConfig,
        tele: Option<&Telemetry>,
        now: Instant,
    ) -> GearState {
        let max = cfg.gear_select_max.clamp(1, MAX_GEAR_BUTTONS as u8);
        let host = tele::live(tele)
            .filter(|t| t.gear > 0)
            .map(|t| (t.gear as u8).min(max));
        let edge = tag != self.prev;
        self.prev = tag;
        let was = self.gear_select;

        if let Some(p) = position(tag) {
            self.last = Some(p);
            self.gear_select = false;
        } else if in_gear_select(tag) {
            if !self.gear_select {
                self.gear = host.unwrap_or(1);
                self.click_at = None;
            }
            self.gear_select = true;
            if edge && tag == BTN_SEQ_UP as i8 {
                self.gear = (self.gear + 1).min(max);
                self.click_at = Some(now);
            } else if edge && tag == BTN_SEQ_DOWN as i8 {
                self.gear = self.gear.saturating_sub(1).max(1);
                self.click_at = Some(now);
            }
        }

        if self.gear_select != was {
            self.flip_at = Some(now);
        }
        let report = GearSelectReport::from_u8(cfg.gear_select_report);
        let button = 1u32 << cfg.gear_select_button.min(31);
        let pulse = report == GearSelectReport::DriveSeqToggle
            && self
                .flip_at
                .is_some_and(|t| now.saturating_duration_since(t) < GEAR_SELECT_PULSE);
        let pulse_bits = if pulse { button } else { 0 };

        if !self.gear_select {
            return GearState {
                position: self.last.unwrap_or_default(),
                extra_buttons: pulse_bits,
                ..Default::default()
            };
        }

        if let Some(h) = host {
            let settled = self.click_at.is_none_or(|t| {
                h == self.gear || now.saturating_duration_since(t) >= GEAR_SELECT_SETTLE
            });
            if settled {
                self.gear = h;
                self.click_at = None;
            }
        }
        let (up, down) = (tag == BTN_SEQ_UP as i8, tag == BTN_SEQ_DOWN as i8);
        match report {
            GearSelectReport::DriveSeq | GearSelectReport::DriveSeqToggle => GearState {
                position: Position::Drive,
                seq_up: up,
                seq_down: down,
                extra_buttons: pulse_bits,
                ..Default::default()
            },
            GearSelectReport::ButtonSeq => GearState {
                seq_up: up,
                seq_down: down,
                extra_buttons: button,
                ..Default::default()
            },
            GearSelectReport::Seq => GearState {
                seq_up: up,
                seq_down: down,
                ..Default::default()
            },
            GearSelectReport::Absolute => GearState {
                position: Position::Gear(self.gear),
                ..Default::default()
            },
        }
    }
}

/// Handbrake digital bit with hysteresis
#[derive(Clone, Copy, Debug, Default)]
pub struct HandbrakeLatch {
    on: bool,
}

impl HandbrakeLatch {
    /// Report for axis fraction `axis` (0..=1)
    pub fn update(&mut self, axis: f32, cfg: &ChannelConfig) -> GearState {
        let on_at = cfg.handbrake_on;
        self.on = if on_at <= 0.0 {
            false
        } else if axis >= on_at {
            true
        } else {
            self.on && axis > on_at - cfg.handbrake_hyst
        };
        GearState {
            position: if self.on {
                Position::Handbrake
            } else {
                Position::Neutral
            },
            ..Default::default()
        }
    }
}

#[cfg(test)]
mod tests;

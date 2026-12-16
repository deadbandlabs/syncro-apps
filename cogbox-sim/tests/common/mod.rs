//! Fixtures shared by integration test binaries
#![allow(dead_code)]

use cogbox_sim::*;
use std::time::Duration;
use syncro_protocol::{Mode, Telemetry};

pub const RECENTER_K: f32 = 0x1800 as f32 / 32767.0;

pub fn v(x: f32, y: f32) -> Vec2 {
    Vec2 { x, y }
}

pub fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

pub fn shifter(mode: Mode, cfg: ChannelConfig) -> Shifter {
    Shifter::from_mode(mode, cfg).unwrap()
}

pub fn cfg(channel: Region) -> ChannelConfig {
    ChannelConfig {
        channel,
        ..ChannelConfig::default()
    }
}

pub fn vlane() -> Lane {
    Lane::new(v(0.0, -1.0), v(0.0, 1.0))
}

pub fn vslot() -> Region {
    Region::slot(v(0.0, -1.0), v(0.0, 1.0))
}

pub fn crossbar() -> Lane {
    Lane {
        half_width: 0.2,
        priority: 0,
        ..Lane::new(v(-1.0, 0.0), v(1.0, 0.0))
    }
}

pub fn pocket(x: f32, y: f32, gear: i8) -> Detent {
    Detent {
        strength: 0.5,
        half_width: 0.15,
        gear,
        ..Detent::click(v(x, y))
    }
}

/// Vertical gate leg at `x` with gear-tagged clicks at y = +/-0.85
pub fn click_leg(x: f32, top: i8, bot: i8) -> Lane {
    let click = |y: f32, gear: i8| Detent {
        half_width: 0.15,
        gear,
        ..Detent::click(v(x, y))
    };
    Lane {
        half_width: 0.05,
        priority: 1,
        ..Lane::new(v(x, -1.0), v(x, 1.0)).with_detents(&[click(-0.85, bot), click(0.85, top)])
    }
}

/// Lanes 0 left (1/2), 1 crossbar, 2 right (5/R)
pub fn geared_gate() -> Region {
    Region::gate(&[click_leg(-1.0, 1, 2), crossbar(), click_leg(1.0, 5, -1)])
}

pub fn geared_shifter(assist: Option<(i8, i8)>) -> Shifter {
    let (from, to) = assist.unwrap_or_default();
    let cfg = ChannelConfig {
        assist_enabled: assist.is_some(),
        assist_from: from,
        assist_to: to,
        ..cfg(geared_gate().with_center_spring(RECENTER_K))
    };
    shifter(Mode::HPattern, cfg)
}

/// Zero-velocity force of `r` at `p`
pub fn force_at(r: &Region, p: Vec2) -> Vec2 {
    r.force_2d(&StickState::at(p, Vec2::ZERO), &ModEnv::default())
}

pub fn live(gear: i8) -> Telemetry {
    Telemetry {
        gear,
        running: true,
        ..Default::default()
    }
}

pub fn driving(gear: i8) -> Telemetry {
    Telemetry {
        rpm: 1500,
        speed_kmh: 50.0,
        ..live(gear)
    }
}

/// Levels of X (0xC000) and Y (0x0000) cardinal FF_CONSTANTs if emitted
pub fn cardinals(o: &Outcome) -> (Option<f32>, Option<f32>) {
    let level = |dir: u16| {
        o.request.effects.iter().find_map(|e| match e {
            Effect::Constant(f) if f.direction == dir => Some(f.level),
            _ => None,
        })
    };
    (level(0xC000), level(0x0000))
}

pub fn fric_x(r: &Region, p: Vec2) -> Option<f32> {
    r.requests(p, None).iter().find_map(|e| match e {
        Effect::Friction {
            axis: Axis::X, k, ..
        } => Some(*k),
        _ => None,
    })
}

/// Recenter spring (id 1) stiffness, 0 when absent
pub fn recenter(o: &Outcome) -> f32 {
    o.request
        .effects
        .iter()
        .find_map(|e| match e {
            Effect::Spring { id: 1, k, .. } => Some(*k),
            _ => None,
        })
        .unwrap_or(0.0)
}

/// (axis, center, k) of every spring
pub fn springs(effects: &[Effect]) -> Vec<(Axis, f32, f32)> {
    effects
        .iter()
        .filter_map(|e| match e {
            Effect::Spring {
                axis, center, k, ..
            } => Some((*axis, *center, *k)),
            _ => None,
        })
        .collect()
}

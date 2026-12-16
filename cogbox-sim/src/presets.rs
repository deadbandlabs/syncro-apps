//! Production mode presets and parameter streams

use crate::{ChannelConfig, Detent, Ends, HwEffects, Lane, Region, Vec2, s16};
use std::collections::BTreeSet;
use syncro_protocol::{
    BTN_SEQ_DOWN, BTN_SEQ_UP, Mode, TAG_DRIVE, TAG_GEAR_SELECT, TAG_NEUTRAL, TAG_PARK,
    params as reg,
};

/// Production preset for host-selected mode
/// ff_level always evdev max (32767), override with --lvl
pub fn preset_config(mode: Mode) -> ChannelConfig {
    let mut cfg = match mode {
        Mode::Sequential => sequential(),
        Mode::PRNDL => prndl(),
        Mode::Handbrake => handbrake(),
        // Force-field gate (Channel engine, HPattern wire)
        Mode::HPattern | Mode::Truck => hpattern_gate(),
    };
    cfg.ff_level = 1.0; // full force, override with --lvl
    // Factory defaults, Truck learn mode, others identity
    // Stored `gear_map_mode` values override this seed
    if mode == Mode::Truck {
        cfg.gear_map_mode = 1;
    }
    cfg
}

/// H-pattern, 3-column force-field gate (1,2 | 3,4 | 5,6 + R)
/// Each column is a vertical [`Lane`] with a gear-tagged notch in
/// each end pocket, joined by a horizontal crossbar
pub fn hpattern_gate() -> ChannelConfig {
    let entry = |x: f32, y: f32, gear: i8| Detent {
        strength: 0.35,
        half_width: 0.15,
        k_asym_ratio: 3.0,
        for_gear: gear,
        ..Detent::click(Vec2 { x, y })
    };
    let pocket = |x: f32, y: f32, gear: i8| Detent {
        strength: 0.25,
        half_width: 0.15,
        // torque-lock widens well under load
        hold_half_width: 0.15,
        k_asym_ratio: 3.0,
        hold_k: 1.0,
        hold_friction: 1.0,
        hold_damper: 1.0,
        gear,
        ..Detent::notch(Vec2 { x, y })
    };
    // Slot legs, zero-width cubic centerline, leg actively centers stick on column
    // Wall law in leg matches the sequential shifter slot but with a gear well/pocket added
    // Hardware perp damper (TODO could SW FF_CONSTANT damping work?)
    let leg_hw = HwEffects {
        friction: 0.0,
        damper: s16(0x1000),
        perp_damper: 1.0,
        ..HwEffects::DEFAULT
    };
    let leg = |x: f32, fwd: i8, back: i8| Lane {
        hw: leg_hw,
        wall_k: 6.0,
        damp: 0.0,
        priority: 1, // legs lower than crossbar, never overlap each other
        ..Lane::slot(Vec2 { x, y: -1.0 }, Vec2 { x, y: 1.0 }).with_detents(&[
            entry(x, -0.7, fwd),
            pocket(x, -0.9, fwd),
            entry(x, 0.7, back),
            pocket(x, 0.9, back),
        ])
    };
    // Reverse column, half leg left of gear 1, forward only
    // Reachable through the lockout detent on the crossbar extension below
    let secret = Lane {
        hw: leg_hw,
        wall_k: 6.0,
        damp: 0.0,
        priority: 1,
        ..Lane::slot(Vec2 { x: -1.0, y: -1.0 }, Vec2 { x: -1.0, y: 0.0 })
            .with_detents(&[entry(-1.0, -0.7, -1), pocket(-1.0, -0.9, -1)])
    };
    // Reverse lockout, stiff click on crossbar just left of gear-1
    // Normal cross travel stops against it like an end wall,
    // hard push snaps through into the "secret" reverse lane
    // k_asym, entering stiffer than popping back out
    // Position/width are tuned so the ramp blends OK with the gate's left wall
    let lockout = Detent {
        strength: 0.3,
        half_width: 0.3,
        k_asym_ratio: 2.0,
        // Recenter-safe, lockout is not a gear hold, cannot recenter into reverse
        keep_on_recenter: true,
        ..Detent::click(Vec2 { x: -0.8, y: 0.0 })
    };
    let cross = Lane {
        hw: HwEffects {
            friction: s16(0x1000),
            damper: 0.0,
            ..HwEffects::DEFAULT
        },
        wall_k: 2.0,
        wall_k2: 10.0,
        half_width: 0.2,
        // priority 0 = top, claims intersection, assumed role is connector lane
        priority: 0,
        open_ends: true, // Must use open ends for the walls of legs to properly combine
        ..Lane::new(Vec2 { x: -1.0, y: 0.0 }, Vec2 { x: 0.5, y: 0.0 }).with_detents(&[lockout])
    };
    let channel = Region::gate(&[
        leg(-0.5, 1, 2),
        cross,
        leg(0.0, 3, 4),
        leg(0.5, 5, 6),
        secret, // reverse behind the lockout
    ])
    // Corner radius stays under half the column gap (0.25), the wall normal
    // is a softmax blend over all lanes within ~corner_radius, leg gradients
    // tilt the crossbar wall between slots
    .with_corner_radius(0.2)
    .with_center_spring(s16(0x2500));

    ChannelConfig {
        throw_damp: 0.01,
        // On host/sim gear disagreement, spring the stick back to center
        // (matches gate's X center spring, adds throw-axis pull)
        recenter_k: s16(0x1800),
        channel,
        ..ChannelConfig::default()
    }
}

/// Production sequential shifter, single vertical slot at x=0 with gear-tagged
/// click at each throw end (+/-0.6, detents are the only gear source) and a
/// neutral notch at center
pub fn sequential() -> ChannelConfig {
    let a = Vec2 { x: 0.0, y: -0.65 };
    let b = Vec2 { x: 0.0, y: 0.65 };
    let click = |y: f32, gear: i8| Detent {
        strength: 0.2,
        half_width: 0.15,
        k_asym_ratio: 3.0,
        gear,
        ..Detent::click(Vec2 { x: 0.0, y })
    };
    let detents = [
        click(-0.6, BTN_SEQ_DOWN as i8),
        click(0.6, BTN_SEQ_UP as i8),
        Detent {
            strength: 0.0,
            half_width: 0.05,
            k_asym_ratio: 2.0,
            hold_k: s16(0x3000),
            hold_friction: 1.0,
            hold_damper: 1.0,
            ..Detent::notch(Vec2 { x: 0.0, y: 0.0 })
        },
    ];
    let channel = Region::from_lane(Lane {
        hw: HwEffects {
            friction: s16(0x2000),
            throw_spring_k: s16(0x3000),
            perp_damper: 1.0,
            ..HwEffects::DEFAULT
        },
        wall_k: 6.0,
        wall_k2: 30.0,
        damp: 0.0,
        damp2: 0.0,
        ..Lane::slot(a, b)
            .with_ends(crate::Ends {
                wall_k: 4.0,
                wall_k2: 30.0,
                damp: 0.01,
            })
            .with_detents(&detents)
    });
    ChannelConfig {
        throw_damp: 0.00,
        channel,
        ..ChannelConfig::default()
    }
}

/// Hydraulic-style handbrake:
/// single slot, rest at the forward end `a`, pulled back toward `b`
/// Throw spring rests at `a` plus a constant preload, report HID slider axis
pub fn handbrake() -> ChannelConfig {
    let channel = Region::from_lane(Lane {
        hw: HwEffects {
            friction: s16(0x0800),
            throw_spring_k: s16(0x3000),
            throw_spring_center: -1.0,
            damper: s16(0x1000),
            perp_damper: 1.0,
            ..HwEffects::DEFAULT
        },
        wall_k: 6.0,
        wall_k2: 30.0,
        damp: 0.0,
        damp2: 0.0,
        axis_report: true,
        throw_preload: 0.1,
        ..Lane::slot(Vec2 { x: 0.0, y: -0.65 }, Vec2 { x: 0.0, y: 0.65 }).with_ends(Ends {
            wall_k: 4.0,
            wall_k2: 30.0,
            damp: 0.01,
        })
    });
    ChannelConfig {
        throw_damp: 0.0,
        channel,
        handbrake_on: 0.3,
        ..ChannelConfig::default()
    }
}

/// Gated PRNDL selector, forward = -y, left = -x
///
/// ```text
///  +--P
///  |
///  +--R
///     |N
///      D--S (+/-)
/// ```
///
/// S +/- sequential zone latches, thoigh the D-S connector
/// all other lanes are the unlatched connector type
pub fn prndl() -> ChannelConfig {
    const H: f32 = 0.05;
    const DX: f32 = 0.07;
    const LEAN: Vec2 = Vec2 { x: 0.1, y: -0.05 };
    let (xc, xr, xs) = (-0.4, -0.05, 0.6);
    let (xn, xd) = (xr + DX, xr + 2.0 * DX);
    let (yp, ycl) = (-0.85, -0.5);
    let v = |x, y| Vec2 { x, y };
    let hw = HwEffects {
        friction: 1.0,
        throw_spring_k: 0.0,
        damper: s16(0x4000),
        ..HwEffects::DEFAULT
    };
    let notch = |at: Vec2, gear: i8| Detent {
        strength: 0.3,
        half_width: 0.4,
        gear,
        ..Detent::notch(at)
    };
    let click = |at: Vec2, gear: i8| Detent {
        strength: 0.2,
        half_width: 0.06,
        k_asym_ratio: 3.0,
        gear,
        ..Detent::click(at)
    };
    let conn = |a: Vec2, b: Vec2| Lane {
        hw,
        half_width: 0.0,
        wall_k: 6.0,
        priority: 0,
        ..Lane::new(a, b)
    };
    let lean = |l: Lane, f: Vec2| {
        let sd = l.slot_dir();
        let along = f.dot(sd);
        Lane {
            throw_preload: along.abs(),
            perp_bias: f.dot(sd.perp()),
            hw: HwEffects {
                throw_spring_center: along.signum(),
                ..l.hw
            },
            ..l
        }
    };
    let p_arm = conn(v(xc, yp), v(xr, yp)).with_detents(&[notch(v(-0.12, yp), TAG_PARK)]);
    let spine = conn(v(xc, yp), v(xc, ycl));
    let low_arm = Lane {
        hw: HwEffects { damper: 0.1, ..hw },
        ..conn(v(xc, ycl), v(xr, ycl))
    };
    let leg = |x: f32, y0: f32, y1: f32, tag: i8| {
        conn(v(x, y0), v(x, y1)).with_detents(&[notch(v(x, y0), tag)])
    };
    let r = leg(xr, ycl, -0.04, -1);
    let n = leg(xn, -0.12, 0.26, TAG_NEUTRAL);
    let yd = 0.23;
    let ds = Lane {
        half_width: H,
        ..conn(v(xd, yd), v(xs, yd)).with_detents(&[
            notch(v(xd, yd), TAG_DRIVE),
            Detent {
                strength: 0.0,
                half_width: 0.06,
                hold_k: s16(0x3000),
                hold_friction: 1.0,
                hold_damper: 1.0,
                ..notch(v(xs, yd), TAG_GEAR_SELECT)
            },
        ])
    };
    let s = Lane {
        hw: HwEffects {
            perp_damper: 1.0,
            ..hw
        },
        wall_k: 6.0,
        wall_k2: 30.0,
        damp: 0.0,
        damp2: 0.0,
        priority: 1,
        throw_preload: LEAN.x,
        ..Lane::slot(v(xs, yd - 0.24), v(xs, yd + 0.24))
            .with_ends(Ends {
                wall_k: 4.0,
                wall_k2: 30.0,
                damp: 0.01,
            })
            .with_detents(&[
                click(v(xs, yd - 0.18), BTN_SEQ_UP as i8),
                click(v(xs, yd + 0.18), BTN_SEQ_DOWN as i8),
            ])
    };
    let pattern = [p_arm, spine, low_arm, r, n].map(|l| lean(l, LEAN));
    let into_s = lean(ds, v(LEAN.x, 0.0));
    let [p_arm, spine, low_arm, r, n] = pattern;
    let channel = Region::gate(&[p_arm, spine, low_arm, r, n, into_s, s]).with_corner_radius(0.03);
    ChannelConfig {
        throw_damp: 0.0,
        channel,
        ..ChannelConfig::default()
    }
}

/// Valid gear-map pocket nibbles, forward `0x1..0x8`, reverse `0xC..0xF`
fn pocket_nibbles() -> impl Iterator<Item = u8> {
    (0x1..=0x8).chain(0xC..=0xF)
}

/// Collect readable registry parameters in ascending id order
///
/// Global, lane, and detent params always emit, including zero values
/// Gear-map explicit cells (0x08/0x09) emit only when nonzero
pub fn param_stream(cfg: &ChannelConfig) -> Vec<(u16, f32)> {
    let mut ids: BTreeSet<u16> = BTreeSet::new();
    for d in reg::GLOBAL_PARAMS {
        ids.insert(d.id);
    }
    for lane in 0..reg::WIRE_MAX_LANES {
        for fd in reg::LANE_FIELDS {
            ids.insert(reg::lane_param(lane, fd.field));
        }
        for det in 0..reg::WIRE_MAX_DETENTS {
            for fd in reg::DETENT_FIELDS {
                ids.insert(reg::detent_param(lane, det, fd.field));
            }
        }
    }
    // Serialize nonzero explicit gear-map cells only
    for pocket in pocket_nibbles() {
        for combo in 0..reg::WIRE_MAX_COMBOS {
            for id in [
                reg::gear_map_input_param(pocket, combo),
                reg::gear_map_output_param(pocket, combo),
            ] {
                if let Ok(v) = cfg.param_get(id)
                    && v != 0.0
                {
                    ids.insert(id);
                }
            }
        }
    }
    let mut out = Vec::with_capacity(ids.len());
    for id in ids {
        if let Ok(v) = cfg.param_get(id) {
            out.push((id, v));
        }
    }
    out
}

#[cfg(test)]
mod tests;

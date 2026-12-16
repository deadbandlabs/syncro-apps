use crate::{Axis, Detent, Effect, HwEffects, Lane, ModEnv, Region, StickState, Vec2};

use std::collections::BTreeSet;

use syncro_protocol::params;

use super::{ChannelConfig, ParamError};

fn damper_k(effects: &[Effect], axis: Axis) -> f32 {
    effects
        .iter()
        .find_map(|e| match e {
            Effect::Damper { axis: a, k, .. } if *a == axis => Some(*k),
            _ => None,
        })
        .unwrap_or(0.0)
}

#[test]
fn perp_damper_axis() {
    let k = 0x4000 as f32 / 32767.0;
    let hw = HwEffects {
        perp_damper: k,
        ..HwEffects::DEFAULT
    };
    // (slot direction, damped axis, undamped axis)
    for (dir, damped, free) in [
        (Vec2 { x: 0.0, y: 1.0 }, Axis::X, Axis::Y),
        (Vec2 { x: 1.0, y: 0.0 }, Axis::Y, Axis::X),
    ] {
        let effects = hw.requests(dir, Vec2::ZERO, None);
        assert!(
            (damper_k(&effects, damped) - k).abs() < 1e-6,
            "damped {dir:?}"
        );
        assert!(damper_k(&effects, free).abs() < 1e-9, "free {dir:?}");
    }
}

fn defaults() -> ChannelConfig {
    crate::ChannelConfig::default()
}

#[test]
fn unknown_id_reject() {
    let mut m = defaults();
    for id in [
        params::lane_param(5, params::LF_A_X), // lane past live count
        params::lane_param(0, u8::MAX),        // unknown lane field
        0x9900,                                // unknown group
        0x0099,                                // unknown low byte in group 0x00
        // Gear-map pocket nibbles 0 and 9..=B, combos past 3
        params::gear_map_input_param(0x0, 0),
        params::gear_map_input_param(0x9, 0),
        params::gear_map_input_param(0xA, 0),
        params::gear_map_input_param(0xB, 0),
        params::gear_map_input_param(3, 4),
        params::gear_map_output_param(0x1, 0xF),
    ] {
        assert_eq!(m.param_get(id), Err(ParamError::UnknownId), "get {id:#06x}");
        assert_eq!(
            m.param_set(id, 5.0),
            Err(ParamError::UnknownId),
            "set {id:#06x}"
        );
    }
}

fn resolve(id: u16) -> (params::ParamKind, f32, f32, u8) {
    super::resolve_registered(id).unwrap_or_else(|| panic!("id {id:#06x}: no field"))
}

/// Global, live-lane, live-detent and gear-map ids
fn registered_ids() -> BTreeSet<u16> {
    use params as reg;

    let mut m = defaults();
    let mut ids: BTreeSet<u16> = reg::GLOBAL_PARAMS.iter().map(|d| d.id).collect();
    for lane in 0..reg::WIRE_MAX_LANES {
        let accepted = |m: &mut ChannelConfig, id| m.param_set(id, 0.0).is_ok();
        if !accepted(&mut m, reg::lane_param(lane, reg::LANE_FIELDS[0].field)) {
            continue;
        }
        ids.extend(
            reg::LANE_FIELDS
                .iter()
                .map(|fd| reg::lane_param(lane, fd.field)),
        );
        for det in 0..reg::WIRE_MAX_DETENTS {
            if accepted(
                &mut m,
                reg::detent_param(lane, det, reg::DETENT_FIELDS[0].field),
            ) {
                ids.extend(
                    reg::DETENT_FIELDS
                        .iter()
                        .map(|fd| reg::detent_param(lane, det, fd.field)),
                );
            }
        }
    }
    // Gear-map cells with valid pocket nibbles, combos 0..=3
    for group in [0x08u16, 0x09] {
        for pocket in [0x1, 0x2, 0x3, 0x4, 0x5, 0x6, 0x7, 0x8, 0xC, 0xD, 0xE, 0xF] {
            ids.extend((0u16..=3).map(|combo| (group << 8) | (pocket << 4) | combo));
        }
    }
    ids
}

fn is_gear_map(id: u16) -> bool {
    matches!(id >> 8, 0x08 | 0x09)
}

#[test]
fn registry_matches_plane() {
    use params::ParamKind;

    // Probe values stay exact after field conversion
    fn probe(kind: ParamKind, min: f32, max: f32) -> f32 {
        match kind {
            ParamKind::F32 => 0.5, // inside every F32 row's band, incl. mount_shift's 0..=0.5
            ParamKind::Bool => 1.0,
            ParamKind::Enum => min, // exact discriminant (detent=Click)
            ParamKind::DurationMs => 5.0,
            _ if (min..=max).contains(&100.0) => 100.0,
            _ => min,
        }
    }

    let mut m = defaults();
    let ids = registered_ids();

    for id in 0x0000u16..=0xFFFF {
        if id == params::PARAM_TEST_UNKNOWN {
            continue;
        }
        if m.param_get(id).is_ok() {
            assert!(ids.contains(&id), "reachable id {id:#06x} not in registry");
        }
    }

    for &id in &ids {
        let (kind, min, max, flags) = resolve(id);
        if flags & params::FLAG_READONLY != 0 {
            continue;
        }
        // Gear-map ids use exact values, valid forward gear
        let v = if is_gear_map(id) {
            7.0
        } else {
            probe(kind, min, max)
        };
        match m.param_set(id, v) {
            Ok(()) => assert_eq!(m.param_get(id), Ok(v), "id {id:#06x} round-trip"),
            Err(e) => panic!("registered id {id:#06x} rejected probe {v}: {e:?}"),
        }
    }
}

#[test]
fn registry_bounds() {
    let out = Err(ParamError::OutOfRange);
    for id in registered_ids() {
        let (kind, min, max, flags) = resolve(id);
        if flags & params::FLAG_READONLY != 0 {
            continue;
        }
        let mut m = defaults();

        // Registry max 127 is not a valid gear (see `gear_map_cells`)
        if !is_gear_map(id) {
            for bound in [min, max] {
                match m.param_set(id, bound) {
                    Ok(()) => {
                        let got = m.param_get(id).unwrap();
                        assert!(
                            (got - bound).abs() < 1e-3,
                            "id {id:#06x} ({kind:?}) bound {bound} got {got}"
                        );
                    }
                    Err(e) => panic!("id {id:#06x} bound {bound}: {e:?}"),
                }
            }
        }

        // NaN is out-of-range whatever the probe was
        assert_eq!(m.param_set(id, f32::NAN), out, "id {id:#06x} NaN");

        if flags & params::FLAG_SOFT_RANGE != 0 {
            for bad in [f32::INFINITY, f32::NEG_INFINITY] {
                assert_eq!(m.param_set(id, bad), out, "soft id {id:#06x} {bad}");
            }
            for v in [max + 1.0, min - 1.0] {
                assert_eq!(m.param_set(id, v), Ok(()), "soft id {id:#06x} {v}");
                assert_eq!(m.param_get(id), Ok(v), "soft id {id:#06x} {v}");
            }
            continue;
        }
        if !min.is_finite() || !max.is_finite() {
            continue;
        }
        for bad in [min - 1.0, max + 1.0, f32::INFINITY] {
            let before = m.param_get(id);
            assert_eq!(m.param_set(id, bad), out, "id {id:#06x} set {bad}");
            assert_eq!(m.param_get(id), before, "id {id:#06x} mutated by {bad}");
        }
    }
}

#[test]
fn detent_count_truncates() {
    let ys = [-0.5, -0.2, 0.2, 0.5];
    let ds: [Detent; 4] = std::array::from_fn(|i| Detent {
        strength: 0.1 * (i + 1) as f32,
        ..Detent::click(Vec2 { x: 0.0, y: ys[i] })
    });
    let lane = Lane::slot(Vec2 { x: 0.0, y: -1.0 }, Vec2 { x: 0.0, y: 1.0 }).with_detents(&ds);
    let mut m = ChannelConfig {
        channel: Region::from_lane(lane),
        ..ChannelConfig::default()
    };
    let dcount = params::lane_param(0, params::LF_DETENT_COUNT);
    let strength = |m: &ChannelConfig, d| {
        m.param_get(params::detent_param(0, d, params::DF_STRENGTH))
            .unwrap()
    };

    assert_eq!(m.param_get(dcount).unwrap(), 4.0);
    assert!((strength(&m, 2) - 0.3).abs() < 1e-6);
    assert!((strength(&m, 3) - 0.4).abs() < 1e-6);

    m.param_set(dcount, 2.0).unwrap();
    assert_eq!(m.param_get(dcount).unwrap(), 2.0);
    assert_eq!(strength(&m, 2), 0.0, "cleared past count");
    assert_eq!(strength(&m, 3), 0.0, "cleared past count");
    assert!((strength(&m, 0) - 0.1).abs() < 1e-6, "kept below count");

    let max = crate::MAX_DETENTS as f32;
    for n in [0.0, max] {
        m.param_set(dcount, n).unwrap();
        assert_eq!(m.param_get(dcount).unwrap(), n);
    }
    assert_eq!(m.param_set(dcount, max + 1.0), Err(ParamError::OutOfRange));
}

#[test]
fn lane_count_grow_finite() {
    let lane = |ax, ay, bx, by| Lane {
        a: Vec2 { x: ax, y: ay },
        b: Vec2 { x: bx, y: by },
        ..Lane::DEFAULT
    };
    let mut m = ChannelConfig {
        channel: Region::gate(&[
            lane(-0.5, -1.0, -0.5, 1.0),
            lane(-0.5, 0.0, 0.5, 0.0),
            lane(0.5, -1.0, 0.5, 1.0),
        ]),
        ..ChannelConfig::default()
    };

    assert_eq!(m.param_get(params::REGION_LANE_COUNT).unwrap(), 3.0);
    m.param_set(params::REGION_LANE_COUNT, 4.0).unwrap();
    assert_eq!(m.param_get(params::REGION_LANE_COUNT).unwrap(), 4.0);

    for (x, y) in [(0.0, 0.0), (0.05, 0.05), (0.2, 0.0), (0.0, 0.5)] {
        let p = Vec2 { x, y };
        let f = m
            .channel
            .force_2d(&StickState::at(p, Vec2::ZERO), &ModEnv::default());
        assert!(f.x.is_finite() && f.y.is_finite(), "NaN at {p:?}: {f:?}");
    }

    for n in [0.0, 9.0] {
        assert_eq!(
            m.param_set(params::REGION_LANE_COUNT, n),
            Err(ParamError::OutOfRange),
            "lane count {n}"
        );
    }
}

#[test]
fn gear_map_cells() {
    let mut m = defaults();
    let input = params::gear_map_input_param(3, 0);
    // Reverse pocket nibble 0xE is base -2
    let output = params::gear_map_output_param(0xE, 2);
    for id in [input, output] {
        assert_eq!(m.param_get(id), Ok(0.0), "{id:#06x} unset");
        // 0 clears, -128 is GEAR_BLOCKED, then forward and reverse to the ceilings
        for v in [7.0, 0.0, -128.0, 1.0, 22.0, -1.0, -4.0, -2.0] {
            assert_eq!(m.param_set(id, v), Ok(()), "{id:#06x} set {v}");
            assert_eq!(m.param_get(id), Ok(v), "{id:#06x} get {v}");
        }
        for v in [
            23.0,
            -5.0,
            -127.0,
            127.0,
            200.0,
            5.5,
            -1.5,
            22.5,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NAN,
        ] {
            assert_eq!(
                m.param_set(id, v),
                Err(ParamError::OutOfRange),
                "{id:#06x} set {v}"
            );
        }
    }
}

#[test]
fn param_roundtrip_all() {
    let mk_lane = |ax, ay, bx, by| Lane {
        a: Vec2 { x: ax, y: ay },
        b: Vec2 { x: bx, y: by },
        ..Lane::DEFAULT
    };
    let mut configs = [
        ChannelConfig {
            channel: Region::gate(&[
                mk_lane(-0.5, -1.0, -0.5, 1.0),
                mk_lane(-0.5, 0.0, 0.5, 0.0),
                mk_lane(0.5, -1.0, 0.5, 1.0),
            ]),
            ..ChannelConfig::default()
        },
        ChannelConfig {
            channel: Region::from_lane(mk_lane(0.0, -1.0, 0.0, 1.0)),
            ..ChannelConfig::default()
        },
    ];
    for m in configs.iter_mut() {
        let count = m.param_get(params::REGION_LANE_COUNT).unwrap() as u8;
        let mut ids: Vec<u16> = params::GLOBAL_PARAMS.iter().map(|d| d.id).collect();
        for f in params::LANE_FIELDS {
            ids.extend((0..count).map(|l| params::lane_param(l, f.field)));
        }
        for f in params::DETENT_FIELDS {
            ids.extend((0..count).flat_map(|l| {
                (0..crate::MAX_DETENTS as u8).map(move |d| params::detent_param(l, d, f.field))
            }));
        }
        for id in ids {
            let Ok(v) = m.param_get(id) else { continue };
            m.param_set(id, v)
                .unwrap_or_else(|e| panic!("id {id:#06x} set {v}: {e:?}"));
            assert_eq!(m.param_get(id), Ok(v), "id {id:#06x} round-trip");
        }
    }
}

mod common;

use cogbox_sim::*;
use common::*;
use std::time::Instant;

fn frictions(effects: &[Effect]) -> Vec<(Axis, f32)> {
    effects
        .iter()
        .filter_map(|e| match e {
            Effect::Friction { axis, k, .. } => Some((*axis, *k)),
            _ => None,
        })
        .collect()
}

fn diag_shifter(throw_damp: f32) -> Shifter {
    shifter(
        Mode::HPattern,
        ChannelConfig {
            throw_damp,
            ..cfg(Region::from_lane(Lane::slot(v(-0.7, -0.7), v(0.7, 0.7))))
        },
    )
}

#[test]
fn hw_requests_both_axes() {
    let r = HwEffects::default().requests(v(0.0, 1.0), Vec2::ZERO, None);
    assert_eq!(r.len(), 6);
    for axis in [Axis::X, Axis::Y] {
        let n_damp = r
            .iter()
            .filter(|e| matches!(e, Effect::Damper { axis: a, .. } if *a == axis))
            .count();
        let n_spring = springs(&r).iter().filter(|s| s.0 == axis).count();
        let n_fric = frictions(&r).iter().filter(|f| f.0 == axis).count();
        assert_eq!((n_fric, n_damp, n_spring), (1, 1, 1), "{axis:?}");
    }
    // Vertical slot, no notch, X spring is a k=0 cancel
    let spring_x_k = springs(&r)
        .into_iter()
        .find_map(|(axis, _, k)| (axis == Axis::X).then_some(k));
    assert!(spring_x_k.is_none_or(|k| k.abs() < 1e-9), "X spring k=0");
}

#[test]
fn hw_damper_notch_override() {
    let sat = 0x6000 as f32 / 65535.0;
    let e = HwEffects {
        damper: 0.0,
        damper_sat: sat,
        ..HwEffects::default()
    };
    let dampers = |notch: Option<&Detent>| -> Vec<(f32, f32)> {
        e.requests(v(0.0, 1.0), Vec2::ZERO, notch)
            .iter()
            .filter_map(|e| match e {
                Effect::Damper { k, sat, .. } => Some((*k, *sat)),
                _ => None,
            })
            .collect()
    };

    let off = dampers(None);
    assert_eq!(off.len(), 2);
    assert!(
        off.iter()
            .all(|(k, s)| k.abs() < 1e-9 && (*s - sat).abs() < 1e-6)
    );

    let hold = 0x4000 as f32 / 32767.0;
    let notch = Detent {
        hold_damper: hold,
        strength: 0.5,
        half_width: 0.1,
        ..Detent::notch(Vec2::ZERO)
    };
    let on = dampers(Some(&notch));
    assert_eq!(on.len(), 2);
    assert!(
        on.iter()
            .all(|(k, s)| (*k - hold).abs() < 1e-6 && (*s - sat).abs() < 1e-6)
    );
}

#[test]
fn notch_overrides_spring_fric() {
    let hold_k = 0x3000 as f32 / 32767.0;
    let hold_friction = 0x2000 as f32 / 32767.0;
    let notch = Detent {
        hold_k,
        hold_friction,
        strength: 0.7,
        half_width: 0.2,
        ..Detent::notch(v(0.0, 0.55))
    };
    let mut s = shifter(Mode::HPattern, cfg(vslot().with_detents(&[notch])));
    let t = Instant::now();

    // Inside notch window [0.35, 0.75]
    let o_in = s.update(0.0, 0.55, None, t);
    let springs_in = springs(&o_in.request.effects);
    let frics_in = frictions(&o_in.request.effects);
    assert_eq!(frics_in.len(), 2, "friction X and Y: {frics_in:?}");
    assert!(
        springs_in.iter().any(|(axis, center, k)| *axis == Axis::Y
            && (*center - 0.55).abs() < 1e-5
            && (*k - hold_k).abs() < 1e-6),
        "inside: Y hold spring: {springs_in:?}"
    );
    assert!(
        frics_in
            .iter()
            .all(|(_, k)| (*k - hold_friction).abs() < 1e-6),
        "inside: hold_friction: {frics_in:?}"
    );

    let o_out = s.update(0.0, 0.0, None, t + ms(1));
    let springs_out = springs(&o_out.request.effects);
    let frics_out = frictions(&o_out.request.effects);
    assert_eq!(frics_out.len(), 2, "friction X and Y: {frics_out:?}");
    assert!(
        springs_out.iter().any(|(axis, center, k)| *axis == Axis::Y
            && center.abs() < 1e-5
            && (*k - HwEffects::DEFAULT.throw_spring_k).abs() < 1e-6),
        "outside: default Y spring: {springs_out:?}"
    );
    assert!(
        frics_out
            .iter()
            .all(|(_, k)| (*k - HwEffects::DEFAULT.friction).abs() < 1e-6),
        "outside: default friction: {frics_out:?}"
    );
}

#[test]
fn torque_lead_stronger() {
    let run = |lead_ms: u64| -> f32 {
        let mut s = shifter(
            Mode::HPattern,
            ChannelConfig {
                torque_lead: ms(lead_ms),
                ..cfg(vslot())
            },
        );
        let t = Instant::now();
        s.update(0.06, 0.0, None, t);
        let o = s.update(0.09, 0.0, None, t + ms(5)); // moving into the wall
        o.request.constant().map(|f| f.level).unwrap_or(0.0)
    };
    let no_lead = run(0).abs();
    let lead = run(12).abs();
    assert!(no_lead > 0.0 && no_lead < 1.0, "unsaturated: {no_lead}");
    assert!(lead > no_lead, "lead={lead} vs {no_lead}");
}

#[test]
fn reconfigure_swaps_config() {
    let mut s = shifter(Mode::HPattern, cfg(vslot()));
    let t = Instant::now();
    let level = |o: &Outcome| o.request.constant().expect("wall force at cx=0.5").level;
    let before = s.update(0.5, 0.0, None, t);
    // Friction, damper and spring on X and Y
    assert_eq!(before.request.conditions().count(), 6);

    let fric = 0x1111 as f32 / 32767.0;
    let mut slot = Lane::slot(v(0.0, -1.0), v(0.0, 1.0));
    slot.hw.friction = fric;
    s.reconfigure(ChannelConfig {
        ff_level: 12345.0 / 32767.0,
        ..cfg(Region::from_lane(slot))
    });
    let o = s.update(0.5, 0.0, None, t + ms(1));
    let ratio = level(&o) / level(&before);
    let want = (12345.0 / 32767.0) / ChannelConfig::default().ff_level;
    assert!(
        (ratio - want).abs() < 1e-3,
        "ff_level rescale: {ratio} vs {want}"
    );
    assert!(o.request.conditions().any(
        |e| matches!(e, Effect::Friction { axis: Axis::X, k, .. } if (*k - fric).abs() < 1e-6)
    ));
}

/// X and Y use fixed cardinals (X=0xC000, Y=0x0000) with signed levels,
/// no per-tick direction step reaches motor servo
#[test]
fn per_axis_cardinal_constants() {
    let cx = 0.30; // outside the 0.15 corridor
    let mut s = shifter(
        Mode::HPattern,
        ChannelConfig {
            throw_damp: 0.05, // nonzero Y force
            ..cfg(Region::from_lane(vlane()))
        },
    );
    let t = Instant::now();
    s.update(cx, 0.0, None, t);
    let dirs = |o: &Outcome| -> Vec<u16> {
        o.request
            .effects
            .iter()
            .filter_map(|e| match e {
                Effect::Constant(f) => Some(f.direction),
                _ => None,
            })
            .collect()
    };
    // Warm velocity EMA
    let mut o1 = s.update(cx, 0.01, None, t + ms(1));
    for i in 2..=6u64 {
        o1 = s.update(cx, 0.01 * i as f32, None, t + ms(i));
    }
    let d1 = dirs(&o1);
    assert!(d1.contains(&0xC000), "X on 0xC000: {d1:?}");
    assert!(d1.contains(&0x0000), "Y on 0x0000: {d1:?}");

    let d2 = dirs(&s.update(cx, 0.20, None, t + ms(7)));
    assert!(d2.contains(&0xC000), "X cardinal under cy motion: {d2:?}");
}

#[test]
fn encode_dir_codes() {
    // Up maps off 0x8000
    let dir = |x: f32, y: f32| encode(v(x, y), 1.0).unwrap().direction;
    assert_eq!(dir(0.0, 1.0), 0x0000);
    assert_eq!(dir(-1.0, 0.0), 0x4000);
    assert_eq!(dir(0.0, -1.0), UP_SAFE);
    assert_eq!(dir(1.0, 0.0), 0xC000);
    assert!(encode(Vec2::ZERO, 1.0).is_none(), "below deadband");
    assert!((encode(v(0.0, 0.5), 1.0).unwrap().level - 0.5).abs() < 1e-6);
    assert!((encode(v(0.0, 9.0), 1.0).unwrap().level - 1.0).abs() < 1e-6);
    for i in -50..=50 {
        let x = i as f32 * 0.001;
        assert_ne!(dir(x, -1.0), UP_SINGULARITY, "x={x}");
    }
}

#[test]
fn diagonal_encode_policies() {
    // Vector policy emits one constant, encode() of cardinal pair vector
    let ff = ChannelConfig::default().ff_level;
    let t = Instant::now();
    let drive = |vector: bool| {
        let mut s = diag_shifter(0.1);
        if vector {
            s.set_encode(EncodePolicy::Vector);
        }
        s.update(0.0, 0.0, None, t);
        s.update(0.05, 0.05, None, t + ms(1))
    };

    let (fx, fy) = cardinals(&drive(false));
    let (lx, ly) = (fx.expect("X constant"), fy.expect("Y constant"));
    let ratio = lx.abs() / ly.abs().max(1.0);
    assert!(ratio > 0.5 && ratio < 2.0, "45 deg: fx={lx} fy={ly}");

    let o = drive(true);
    let consts: Vec<Force> = o
        .request
        .effects
        .iter()
        .filter_map(|e| match e {
            Effect::Constant(f) => Some(*f),
            _ => None,
        })
        .collect();
    assert_eq!(consts.len(), 1, "one constant");
    let want = encode(v(lx / ff, ly / ff), ff).unwrap();
    assert_eq!(consts[0].direction, want.direction);
    assert!(
        (consts[0].level - want.level).abs() <= 1.0 / 32767.0,
        "vector level {} vs cardinal {}",
        consts[0].level,
        want.level
    );
}

#[test]
fn diagonal_wall_sign() {
    // (0.3, -0.3) lower-right of 45 deg slot
    let mut s = diag_shifter(0.0);
    let t = Instant::now();
    s.update(0.0, 0.0, None, t);
    let (fx, fy) = cardinals(&s.update(0.3, -0.3, None, t + ms(1)));
    let fx = fx.expect("X constant");
    let fy = fy.expect("Y constant");
    assert!(fx < 0.0, "X left: {fx}");
    assert!(fy > 0.0, "Y up: {fy}");
}

#[test]
fn pocket_notch_hw_spring() {
    let hold_k = 0x2000 as f32 / 32767.0;
    let center_k = 0x1000 as f32 / 32767.0;
    let pocket = Detent {
        strength: 0.3,
        half_width: 0.15,
        hold_half_width: 0.08,
        hold_k,
        ..Detent::notch(v(-0.6, -0.85))
    };
    let leg = Lane {
        half_width: 0.05,
        priority: 1,
        ..Lane::new(v(-0.6, -1.0), v(-0.6, 1.0)).with_detents(&[pocket])
    };
    let cross = Lane {
        a: v(-0.6, 0.0),
        b: v(0.6, 0.0),
        ..crossbar()
    };
    let gate = Region::gate(&[leg, cross]).with_center_spring(center_k);
    let springs_at = |p: Vec2| springs(&gate.requests(p, gate.active_notch(p)));

    let s_in = springs_at(v(-0.6, -0.85));
    assert!(
        s_in.iter().any(|(a, c, k)| *a == Axis::X
            && (*c + 0.6).abs() < 1e-5
            && (*k - hold_k).abs() < 1e-6),
        "pocket X hold: {s_in:?}"
    );
    assert!(
        s_in.iter().any(|(a, c, k)| *a == Axis::Y
            && (*c + 0.85).abs() < 1e-5
            && (*k - hold_k).abs() < 1e-6),
        "pocket Y hold: {s_in:?}"
    );

    // Ridge at dist 0.10, above hold_half_width 0.08
    for (p, tag) in [(v(-0.6, -0.75), "ridge"), (v(0.0, 0.0), "crossbar")] {
        let s = springs_at(p);
        assert!(
            s.iter()
                .any(|(a, c, k)| *a == Axis::X && c.abs() < 1e-5 && (*k - center_k).abs() < 1e-6),
            "{tag}: X center spring: {s:?}"
        );
        assert!(
            s.iter().any(|(a, _, k)| *a == Axis::Y && k.abs() < 1e-9),
            "{tag}: Y k=0 cancel: {s:?}"
        );
    }
}

mod common;

use cogbox_sim::*;
use common::*;
use std::time::Instant;

#[test]
fn assist_mask_geometry() {
    let g = geared_gate();
    // 2->1 pockets at +/-0.85 plus detent half_width 0.15
    let m = g
        .assist_region(2, 1)
        .map(|r| r.mask)
        .expect("both gears on gate");
    assert_eq!(m.count, 1);
    let l = m.lanes[0];
    assert!(
        (l.a.x + 1.0).abs() < 1e-4 && (l.a.y + 1.0).abs() < 1e-4,
        "a: {:?}",
        l.a
    );
    assert!(
        (l.b.x + 1.0).abs() < 1e-4 && (l.b.y - 1.0).abs() < 1e-4,
        "b: {:?}",
        l.b
    );
    assert_eq!(l.half_width, 0.05, "leg width");
    assert_eq!(l.wall_k, Lane::DEFAULT.wall_k, "leg wall law");
    assert!(!l.open_ends, "sealed caps");
    assert_eq!(l.center_k, 0.0);
    assert_eq!(l.detents, [Detent::DISABLED; MAX_DETENTS], "force-only");

    let m = g.assist_region(2, 5).map(|r| r.mask).unwrap();
    assert_eq!(m.count, 3, "leg -> crossbar -> leg");
    let (s1, s2, s3) = (m.lanes[0], m.lanes[1], m.lanes[2]);
    assert!(
        (s1.a.x + 1.0).abs() < 1e-4 && (s1.a.y + 1.0).abs() < 1e-4,
        "s1.a: {:?}",
        s1.a
    );
    assert!(
        (s1.b.x + 1.0).abs() < 1e-4 && s1.b.y.abs() < 1e-4,
        "s1.b: {:?}",
        s1.b
    );
    assert!(
        s2.a.y.abs() < 1e-4 && s2.b.y.abs() < 1e-4,
        "s2: {:?} -> {:?}",
        s2.a,
        s2.b
    );
    assert!((s2.b.x - 1.0).abs() < 1e-4, "s2.b: {:?}", s2.b);
    assert!(
        (s3.b.x - 1.0).abs() < 1e-4 && (s3.b.y - 1.0).abs() < 1e-4,
        "s3.b: {:?}",
        s3.b
    );
    assert_eq!(s2.half_width, 0.2, "crossbar width");
    assert!(
        g.assist_region(2, 3).map(|r| r.mask).is_none(),
        "gear 3 off gate"
    );
    assert!(g.assist_region(0, 1).map(|r| r.mask).is_none(), "neutral");
    assert!(
        g.assist_region(2, 2).map(|r| r.mask).is_none(),
        "degenerate pair"
    );
}

#[test]
fn assist_region_walls() {
    let g = geared_gate();
    let m = g.assist_region(2, 5).unwrap();
    let g1 = v(-1.0, 0.85); // off-pair
    let rev = v(1.0, -0.85); // off-pair
    for p in [g1, rev] {
        assert!(force_at(&g, p).len() < 0.1, "unmasked free at {p:?}");
        assert!(force_at(&m, p).len() > 0.5, "masked walls at {p:?}");
    }
    assert!(
        force_at(&m, g1).y < 0.0,
        "gear 1 down: {:?}",
        force_at(&m, g1)
    );
    let wrong_half = v(-1.0, 0.45);
    assert!(force_at(&g, wrong_half).len() < 0.1, "unmasked leg free");
    assert!(force_at(&m, wrong_half).len() > 0.1, "wrong half walled");

    for p in [
        v(-1.0, -0.85),
        v(1.0, 0.85),
        v(-1.0, 0.0),
        v(0.0, 0.0),
        v(1.0, 0.0),
    ] {
        assert!(force_at(&m, p).len() < 0.1, "path free at {p:?}");
    }

    let m = g.assist_region(2, 1).unwrap();
    assert_eq!(m.count, 1, "pair's leg alone");
    for x in [-0.85, -0.5, -0.25, 0.0, 0.25, 0.5, 0.95] {
        let f = force_at(&m, v(x, 0.6)); // off-path, past the other slot
        assert!(f.x < 0.0, "pull-home sign: x={x} f={f:?}");
        assert!(f.x.abs() > f.y.abs(), "no foreign pull: x={x} f={f:?}");
    }
}

#[test]
fn assist_notch_anchor() {
    let notch = |x: f32, y: f32, gear: i8| Detent {
        strength: 0.25,
        half_width: 0.15,
        hold_k: 0x2000 as f32 / 32767.0,
        gear,
        ..Detent::notch(v(x, y))
    };
    let leg = |x: f32, top: i8, bot: i8| Lane {
        half_width: 0.0,
        priority: 1,
        ..Lane::new(v(x, -1.0), v(x, 1.0))
            .with_detents(&[notch(x, -0.85, bot), notch(x, 0.85, top)])
    };
    let g = Region::gate(&[leg(-1.0, 1, 2), crossbar(), leg(1.0, 5, -1)]);
    let rev = v(1.0, -0.85); // shoved into the reverse pocket
    let pair = v(-1.0, -0.85);
    assert_eq!(
        g.active_notch(rev).unwrap().at.x,
        1.0,
        "unassisted: R holds"
    );
    let m = g.assist_region(2, 1).unwrap();
    let held = m.active_notch(rev).expect("hold live under shove");
    assert_eq!(held.at.x, -1.0, "home pocket pulls");
    assert_eq!(
        m.active_notch(pair).unwrap().at.x,
        -1.0,
        "pair pocket holds"
    );
}

#[test]
fn assist_mask_hw() {
    let hw = |friction: f32| HwEffects {
        friction,
        ..HwEffects::DEFAULT
    };
    let leg = |x: f32, top: i8, bot: i8, fric: f32| Lane {
        half_width: 0.0,
        hw: hw(fric),
        ..click_leg(x, top, bot)
    };
    let (left, cross, right) = (
        0x1111 as f32 / 32767.0,
        0x2222 as f32 / 32767.0,
        0x3333 as f32 / 32767.0,
    );
    let g = Region::gate(&[
        leg(-1.0, 1, 2, left),
        Lane {
            hw: hw(cross),
            ..crossbar()
        },
        leg(1.0, 5, 6, right),
    ]);
    let masked = g.assist_region(2, 1).unwrap();
    let out = v(0.5, 0.0);
    assert!(
        (fric_x(&g, out).unwrap() - cross).abs() < 1e-6,
        "unmasked: crossbar hw"
    );
    assert!(
        (fric_x(&masked, out).unwrap() - left).abs() < 1e-6,
        "mask: leg hw"
    );
    // Zero-width mask has no interior, leg hw spans whole column
    assert!((fric_x(&masked, v(-1.0, 0.1)).unwrap() - left).abs() < 1e-6);
    let cross_masked = g.assist_region(2, 5).unwrap();
    assert_eq!(
        fric_x(&cross_masked, out),
        fric_x(&g, out),
        "on-path corridor hw"
    );
}

#[test]
fn assist_pair_decode() {
    let mut s = geared_shifter(Some((2, 5)));
    let t = Instant::now();
    s.update(0.0, 0.0, None, t);
    assert_eq!(s.update(-1.0, -0.85, None, t).gear, 2, "from-pocket");
    s.update(0.0, 0.0, None, t);
    assert_eq!(s.update(1.0, 0.85, None, t).gear, 5, "to-pocket");
    s.update(0.0, 0.0, None, t);
    let o = s.update(-1.0, 0.85, None, t);
    assert!(o.force.len() > 0.5, "off-pair walled: {:?}", o.force);
    assert_eq!(o.gear, 0, "off-pair: neutral");
    let mut s = geared_shifter(None);
    s.update(0.0, 0.0, None, t);
    assert_eq!(s.update(-1.0, 0.85, None, t).gear, 1, "unassisted");

    // 2 and R bottom pockets, throw distances tie at zero
    let mut s = geared_shifter(Some((2, -1)));
    s.update(0.0, 0.0, None, t);
    assert_eq!(s.update(1.0, -0.85, None, t).gear, -1, "R pocket");
    s.update(0.0, 0.0, None, t);
    assert_eq!(s.update(-1.0, -0.85, None, t).gear, 2, "2 pocket");
}

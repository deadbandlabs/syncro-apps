mod common;

use cogbox_sim::*;
use common::*;
use std::time::Instant;

/// Left leg, crossbar, right leg
fn h_lanes() -> [Lane; 3] {
    [
        Lane::new(v(-0.6, -0.65), v(-0.6, 0.65)),
        Lane::new(v(-0.6, 0.0), v(0.6, 0.0)),
        Lane::new(v(0.6, -0.65), v(0.6, 0.65)),
    ]
}

fn h_gate() -> Region {
    Region::gate(&h_lanes())
}

fn corner_fixture() -> (Lane, Lane) {
    let cross = Lane {
        wall_k: 6.0,
        wall_k2: 30.0,
        half_width: 0.2,
        open_ends: true, // cap would punch through leg wall
        ..Lane::new(v(-0.5, 0.0), v(0.5, 0.0))
    };
    let leg = Lane {
        wall_k: 6.0,
        wall_k2: 30.0,
        half_width: 0.075,
        open_ends: true, // no end caps
        ..Lane::new(v(-0.5, -0.6), v(-0.5, 0.6))
    };
    (leg, cross)
}

/// Lanes 0, 2, 3 zero-width legs at x = -0.5, 0, 0.5, 1 crossbar
fn slot_gate() -> Region {
    let leg = |x: f32| Lane {
        priority: 1,
        ..Lane::slot(v(x, -1.0), v(x, 1.0))
    };
    let cross = Lane {
        a: v(-0.5, 0.0),
        b: v(0.5, 0.0),
        open_ends: true,
        ..crossbar()
    };
    Region::gate(&[leg(-0.5), cross, leg(0.0), leg(0.5)])
}

#[test]
fn hw_tracks_lane() {
    let gate = h_gate();
    let reqs = gate.requests(v(-0.6, 0.0), None);
    assert!(
        reqs.iter()
            .any(|e| matches!(e, Effect::Friction { axis: Axis::X, .. }))
    );
    assert!(
        reqs.iter()
            .any(|e| matches!(e, Effect::Friction { axis: Axis::Y, .. }))
    );
    assert!(!reqs.iter().any(|e| matches!(e, Effect::Spring { .. })));

    // Each leg applies own hw
    let leg = |x: f32, fric: f32| Lane {
        hw: HwEffects {
            friction: fric,
            ..HwEffects::DEFAULT
        },
        half_width: 0.05,
        ..Lane::new(v(x, -1.0), v(x, 1.0))
    };
    let (lo, hi) = (0x1000 as f32 / 32767.0, 0x7000 as f32 / 32767.0);
    let gate = Region::gate(&[leg(-0.6, lo), leg(0.6, hi)]);
    let fric = |p| fric_x(&gate, p).unwrap();
    assert!((fric(v(-0.6, 0.5)) - lo).abs() < 1e-6);
    assert!((fric(v(0.6, 0.5)) - hi).abs() < 1e-6);
}

#[test]
fn free_inside_corridors() {
    // T-junctions on two lanes, union SDF zero there
    let gate = h_gate();
    let inside = [
        v(-0.6, 0.0), // left T-junction
        v(0.0, 0.0),  // crossbar center
        v(0.6, 0.0),  // right T-junction
        v(-0.6, 0.4), // left leg, off-center
        v(0.3, 0.05), // crossbar, inside half_width 0.15
    ];
    for &p in &inside {
        let f = force_at(&gate, p);
        assert!(f.len() < 1e-6, "inside at {p:?}: {f:?}");
    }
}

#[test]
fn outside_pushes_nearest() {
    let gate = h_gate();
    assert_eq!(gate.corner_radius, 0.0);

    let f = force_at(&gate, v(-0.85, 0.0));
    assert!(f.x > 0.0 && f.y.abs() < 1e-6, "outside left leg: {f:?}");
    let f = force_at(&gate, v(0.85, 0.0));
    assert!(f.x < 0.0, "outside right leg: {f:?}");
    let f = force_at(&gate, v(0.0, 0.35));
    assert!(f.y < 0.0 && f.x.abs() < 1e-5, "above crossbar: {f:?}");
    let f = force_at(&gate, v(0.0, -0.35));
    assert!(f.y > 0.0, "below crossbar: {f:?}");

    // Crossbar at 0.4 nearer than either leg at 0.6
    let f = force_at(&gate, v(0.0, 0.4));
    assert!(f.y < 0.0, "dead center: {f:?}");
    let ratio = f.x.abs() / f.y.abs().max(1e-9);
    assert!(ratio < 0.3, "dead center x/y ratio {ratio}");

    let f_near = force_at(&gate, v(-0.75, 0.0)); // 0.15 past wall
    let f_far = force_at(&gate, v(-0.95, 0.0)); // 0.35 past wall
    assert!(
        f_far.len() > f_near.len(),
        "deeper = stronger: near={}, far={}",
        f_near.len(),
        f_far.len()
    );
}

#[test]
fn corner_radius_blend() {
    let hard = h_gate();
    let rounded = h_gate().with_corner_radius(0.2);

    // Outside left leg (edge 0.03), above crossbar (edge 0.07)
    // Softmax weights ~0.55/0.45
    let corner = v(-0.42, 0.22);
    let f_hard = force_at(&hard, corner);
    let f_rounded = force_at(&rounded, corner);

    assert!(f_hard.x < 0.0 && f_hard.y.abs() < 1e-5, "hard: {f_hard:?}");
    assert!(f_rounded.x < 0.0, "rounded left: {f_rounded:?}");
    assert!(f_rounded.y < 0.0, "rounded down: {f_rounded:?}");

    // Angle difference wrapped to [0, pi]
    let hard_angle = f_hard.y.atan2(f_hard.x);
    let rounded_angle = f_rounded.y.atan2(f_rounded.x);
    let mut delta = (rounded_angle - hard_angle).abs();
    if delta > std::f32::consts::PI {
        delta = std::f32::consts::TAU - delta;
    }
    assert!(
        delta > 0.15 && delta < 1.5,
        "rotation: hard={hard_angle} rounded={rounded_angle}"
    );
}

#[test]
fn crossbar_centers_legs_free() {
    let [left, cross, right] = h_lanes();
    let g = Region::gate(&[
        Lane {
            priority: 1,
            ..left
        },
        Lane {
            center_k: 0.5,
            ..cross
        },
        Lane {
            priority: 1,
            ..right
        },
    ]);
    let f = force_at(&g, v(0.3, 0.0));
    assert!(f.x < 0.0 && f.y.abs() < 1e-5, "crossbar -x: {f:?}");
    let f = force_at(&g, v(-0.3, 0.0));
    assert!(f.x > 0.0, "crossbar +x: {f:?}");
    let f = force_at(&g, v(-0.6, 0.4));
    assert!(f.len() < 1e-6, "leg free: {f:?}");
    let f = force_at(&g, v(-0.6, 0.0));
    assert!(f.x > 0.0, "junction +x: {f:?}");

    // Priority 0 crossbar outranks centered leg at junction
    let mut g = g;
    g.lanes[0].center_k = 0.5;
    let f = force_at(&g, v(-0.6, 0.0));
    assert!(f.x > 0.0 && f.y.abs() < 1e-5, "priority: {f:?}");
}

#[test]
fn corner_arc_monotonic() {
    let (leg, cross) = corner_fixture();
    let g = Region::gate(&[leg, cross]).with_corner_radius(0.08);

    // Corner vertex (-0.425, 0.2), overshoot 0.03
    // y=0.23 for x >= -0.395, x=-0.395 for y >= 0.23
    let mut path: Vec<Vec2> = (0..=10)
        .map(|i| v(-0.20 - 0.195 * i as f32 / 10.0, 0.23))
        .collect();
    path.extend((1..=10).map(|i| v(-0.395, 0.23 + 0.02 * i as f32)));

    let apex = force_at(&g, path[10]);
    assert!(apex.x < 0.0 && apex.y < 0.0, "apex diagonal: {apex:?}");

    let pure_mag = force_at(&g, path[0]).len(); // cross only
    let mut prev_angle = f32::INFINITY;
    for &p in &path {
        let f = force_at(&g, p);
        assert!(
            f.len() >= 0.9 * pure_mag && f.len() <= 1.1 * pure_mag,
            "magnitude at {p:?}: |f|={:.4} pure={:.4}",
            f.len(),
            pure_mag
        );
        // -pi/2 (cross normal) -> -3pi/4 (apex) -> -pi (leg normal), one atan2 branch
        let angle = f.y.atan2(f.x);
        assert!(
            angle <= prev_angle + 1e-4,
            "rotation at {p:?}: {angle} > {prev_angle}"
        );
        prev_angle = angle;
    }
}

#[test]
fn corner_no_side_kick() {
    // Leg centerline nearer (0.20 vs 0.21), cross edge nearer (0.01 vs 0.125)
    let (leg, cross) = corner_fixture();
    let g = Region::gate(&[leg, cross]);
    let f = force_at(&g, v(-0.30, 0.21));
    assert!(f.y < 0.0, "down into cross: {f:?}");
    assert!(f.x.abs() < f.y.abs() && f.len() < 0.2, "side kick: {f:?}");
}

#[test]
fn connector_lane_detect() {
    let g = geared_gate();
    assert!(g.in_connector(v(0.0, 0.0)), "crossbar center");
    assert!(!g.in_connector(v(-1.0, -0.85)), "gear pocket");
    assert!(!g.in_connector(v(-0.5, -0.85)), "gap between legs");
    assert_eq!(g.gear_lane_at(v(-1.0, -0.85)), Some(0));
    assert_eq!(g.gear_lane_at(v(1.0, -0.85)), Some(2));
    assert_eq!(g.gear_lane_at(v(0.0, 0.0)), None);
}

#[test]
fn locked_region_walls_back() {
    let g = geared_gate();
    let p = v(1.0, -0.85);
    let locked = force_at(&g.locked_to(Some(0)), p);
    let free = force_at(&g, p);
    assert!(free.len() < 0.1, "full gate free: {free:?}");
    assert!(locked.len() > 0.5, "locked walls: {locked:?}");
    assert!(
        locked.x < 0.0 && locked.x.abs() > locked.y.abs(),
        "toward active lane (-x): {locked:?}"
    );
}

#[test]
fn lane_jump_blocked() {
    let g = geared_gate();
    let mut latch = GateLatch::new();
    latch.update(&g, v(0.0, 0.0));
    assert_eq!(latch.active(), None);
    latch.update(&g, v(-1.0, -0.85));
    assert_eq!(latch.active(), Some(0));
    latch.update(&g, v(1.0, -0.85));
    assert_eq!(latch.active(), Some(0), "no direct switch");
    latch.update(&g, v(0.0, 0.0));
    assert_eq!(latch.active(), None);
    latch.update(&g, v(1.0, -0.85));
    assert_eq!(latch.active(), Some(2), "switch via connector");

    let mut s = geared_shifter(None);
    let t = Instant::now();
    s.update(0.0, 0.0, None, t);
    assert_eq!(s.update(-1.0, -0.85, None, t).gear, 2, "left-bottom");
    assert_ne!(s.update(1.0, -0.85, None, t).gear, -1, "lane jump blocked");
    s.update(0.0, 0.0, None, t);
    assert_eq!(s.update(1.0, -0.85, None, t).gear, -1, "R via neutral");
}

#[test]
fn slot_leg_lock() {
    // Zero-width legs have no interior, owner is nearest lockable lane
    let g = slot_gate();
    for x in [-0.5, -0.49, -0.4, -0.28] {
        assert_eq!(g.gear_lane_at(v(x, -0.9)), Some(0), "x={x}");
    }
    // Midpoint between legs, tie, no owner
    assert_eq!(g.gear_lane_at(v(-0.25, -0.9)), None);
    assert_eq!(g.gear_lane_at(v(-0.25, 0.0)), None);

    // Past crossbar wall between columns, crossbar still strongest
    assert_eq!(g.gear_lane_at(v(-0.25, -0.3)), None);
    let mut latch = GateLatch::new();
    latch.update(&g, v(-0.25, 0.0));
    latch.update(&g, v(-0.25, -0.3));
    assert_eq!(latch.active(), None, "mid-gap wall poke");

    let mut latch = GateLatch::new();
    latch.update(&g, v(-0.5, -0.9));
    assert_eq!(latch.active(), Some(0));
    latch.update(&g, v(-0.1, -0.9));
    assert_eq!(latch.active(), Some(0), "sideways shove");
    latch.update(&g, v(-0.2, 0.0));
    assert_eq!(latch.active(), None);
    latch.update(&g, v(0.0, -0.9));
    assert_eq!(latch.active(), Some(2));

    // Fast diagonal exit ends 0.03 off centerline
    assert_eq!(
        g.gear_lane_at(v(-0.47, -0.5)),
        Some(0),
        "0.03 off centerline"
    );
    let mut latch = GateLatch::new();
    latch.update(&g, v(-0.4, 0.0));
    assert_eq!(latch.active(), None);
    latch.update(&g, v(-0.47, -0.5));
    assert_eq!(latch.active(), Some(0), "fast diagonal locks");
}

#[test]
fn border_slide_no_kick() {
    // Slide along crossbar lower wall to x=-0.5 slot mouth then descend,
    // early capture collapses locked_to to slot, lateral step
    let g = slot_gate();
    assert_eq!(g.gear_lane_at(v(-0.35, -0.21)), None, "0.15 from slot");

    let mut path: Vec<Vec2> = (0..28).map(|i| v(-0.20 - 0.01 * i as f32, -0.21)).collect();
    path.extend((1..=30).map(|i| v(-0.47, -0.21 - 0.01 * i as f32)));
    let mut latch = GateLatch::new();
    latch.update(&g, v(-0.2, 0.0));
    let fx: Vec<f32> = path
        .iter()
        .map(|&p| {
            latch.update(&g, p);
            force_at(&g.locked_to(latch.active()), p).x
        })
        .collect();
    for (i, w) in fx.windows(2).enumerate() {
        let step = (w[1] - w[0]).abs();
        assert!(step < 0.1, "lateral step {step:.3} at {:?}", path[i + 1]);
    }
    assert_eq!(latch.active(), Some(0), "descent captures");
}

#[test]
fn wall_less_gate_lock() {
    // No wall_k, lock alone confines decode and force to captured column
    let well = |dx: f32, y: f32, gear: i8| Detent {
        strength: 1.4,
        half_width: 1.7, // window opens at |y| = 0.3
        gear,
        ..Detent::simple(v(dx, y))
    };
    let free = |a: Vec2, b: Vec2, half_width: f32, priority: u8| Lane {
        wall_k: 0.0,
        wall_k2: 0.0,
        half_width,
        priority,
        open_ends: true,
        ..Lane::new(a, b)
    };
    let leg = |x: f32, dx: f32, fwd: i8, back: i8| {
        free(v(x, -2.0), v(x, 2.0), 0.55, 1)
            .with_detents(&[well(dx, -2.0, fwd), well(dx, 2.0, back)])
    };
    let cfg = ChannelConfig {
        throw_damp: 0.0,
        recenter_k: RECENTER_K, // arms the mismatch release
        recenter_timeout: ms(50),
        grind_frac: 0.0,
        grind_press: ms(0),
        channel: Region::gate(&[
            free(v(-1.2, 0.0), v(1.2, 0.0), 0.3, 0),
            leg(-0.5, -2.0, 1, 2),
            leg(0.0, 0.0, 3, 4),
            leg(0.5, 2.0, 5, 6),
        ]),
        ..ChannelConfig::default()
    };
    let mut s = shifter(Mode::HPattern, cfg);
    let t = Instant::now();
    let o = s.update(-0.5, -0.6, None, t);
    assert_eq!(o.gear, 1, "left-forward well");
    assert!(
        o.force.x < -0.9 && o.force.y < -0.9,
        "corner shove: {:?}",
        o.force
    );
    let o = s.update(0.5, -0.6, None, t);
    assert_eq!(o.gear, 1, "no column crossing at depth");
    assert!(o.force.x < -0.9, "pull to latched column: {:?}", o.force);
    assert_eq!(s.update(0.0, 0.0, None, t).gear, 0, "connector unlocks");
    let o = s.update(0.5, 0.6, None, t);
    assert_eq!(o.gear, 6, "right-back well");
    assert!(
        o.force.x > 0.9 && o.force.y > 0.9,
        "corner shove: {:?}",
        o.force
    );

    // Sim gear 6 against host 2, no walls, dropped well has zero force
    let wrong = Some(&live(2));
    let o = s.update(0.5, 0.6, wrong, t);
    assert!(o.force.y > 0.9, "grace window: well holds");
    let o = s.update(0.5, 0.6, wrong, t + ms(60));
    assert!(o.force.len() < 1e-6, "mismatch drops well: {:?}", o.force);
}

#[test]
fn factory_gate_seats() {
    let mut s = shifter(Mode::HPattern, presets::hpattern_gate());
    let t0 = Instant::now();
    let mut k = 0;
    for (x, y, gear) in [
        (-0.5, -0.9, 1),
        (-0.5, 0.9, 2),
        (0.0, -0.9, 3),
        (0.0, 0.9, 4),
        (0.5, -0.9, 5),
        (0.5, 0.9, 6),
    ] {
        // Crossbar at the column, then down the leg into the pocket
        let mut seated = 0;
        for (px, py) in [(x, 0.0), (x, y * 0.5), (x, y)] {
            k += 1;
            seated = s.update(px, py, None, t0 + ms(k)).gear;
        }
        assert_eq!(seated, gear, "pocket ({x}, {y})");
    }
}

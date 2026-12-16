mod common;

use cogbox_sim::*;
use common::*;
use std::time::Instant;

/// Channel a=(0,-0.7), b=(0,0.7), throw = y + 0.7
fn detent_f(det: Detent, y: f32) -> Vec2 {
    let a = v(0.0, -0.7);
    let sd = segment_dir(a, v(0.0, 0.7));
    let frame = LaneFrame { a, sd, len: 1.4 };
    detent_force(&frame, det, v(0.0, y), Vec2::ZERO, &ModEnv::default())
}

/// Normalized throw-axis force after a 1 ms move `y0 -> y1`
fn throw_fy(detents: &[Detent], y0: f32, y1: f32) -> f32 {
    let cfg = ChannelConfig {
        throw_damp: 0.002,
        ..cfg(vslot().with_detents(detents))
    };
    let ff = cfg.ff_level;
    let mut s = shifter(Mode::HPattern, cfg);
    let t = Instant::now();
    s.update(0.0, y0, None, t);
    cardinals(&s.update(0.0, y1, None, t + ms(1))).1.unwrap() / ff
}

/// Zero-velocity force of a lone lane at `p`
fn wall_at(lane: Lane, p: Vec2) -> Vec2 {
    force_at(&Region::from_lane(lane), p)
}

/// Wall-perp force at mid-lane perp offset `cx` moving at perp velocity `dcx`
fn perp_force(lane: Lane, cx: f32, dcx: f32) -> f32 {
    let sd = lane.slot_dir();
    let perp = sd.perp();
    let s = StickState {
        pos: lane.a + sd.scale(0.5) + perp.scale(cx),
        vel: perp.scale(dcx),
    };
    Region::from_lane(lane)
        .force_2d(&s, &ModEnv::default())
        .dot(perp)
}

#[test]
fn lane_wall_force() {
    let lane = Lane {
        half_width: 0.15,
        wall_k: 6.0,
        wall_k2: 0.0,
        damp: 0.0,
        damp2: 0.0,
        open_ends: false,
        ..vlane()
    };
    assert_eq!(wall_at(lane, v(0.1, 0.5)), Vec2::ZERO);
    assert_eq!(wall_at(lane, v(0.0, -0.9)), Vec2::ZERO);
    let f = wall_at(lane, v(0.5, 0.0));
    assert!(f.x < 0.0 && f.y.abs() < 1e-6);
    let f2 = wall_at(lane, v(0.9, 0.0));
    assert!(f2.x < f.x, "deeper = stronger");
    // k2=0, 6 * 0.05 at overshoot 0.05
    let just_past = v(0.20, 0.0);
    assert!((wall_at(lane, just_past).x - -(6.0 * 0.05)).abs() < 1e-5);

    let steep = Lane {
        wall_k2: 15.0,
        ..lane
    };
    let k2_term = |o: f32| steep.wall_k2 * o.powi(steep.exp);
    for (x, o) in [(0.20, 0.05), (0.65, 0.5)] {
        let p = v(x, 0.0);
        let extra = wall_at(lane, p).x - wall_at(steep, p).x;
        assert!(
            (extra - k2_term(o)).abs() < 1e-4,
            "k2 term at overshoot {o}: {extra} vs {}",
            k2_term(o)
        );
    }
    // 15 * 0.05^2 = 0.0375 against linear 0.3
    let near = v(0.20, 0.0);
    assert!(wall_at(steep, near).x > 1.2 * wall_at(lane, near).x);
    // 15 * 0.5^2 = 3.75 against linear 3.0
    let deep = v(0.65, 0.0);
    assert!(wall_at(steep, deep).x < 2.0 * wall_at(lane, deep).x);
}

#[test]
fn lane_force_rotation_invariant() {
    let base = Lane {
        half_width: 0.15,
        wall_k: 6.0,
        wall_k2: 30.0,
        damp: 0.05,
        damp2: 0.0,
        open_ends: false,
        ..vlane()
    };
    for deg in [0.0_f32, 30.0, 45.0, 90.0, 135.0] {
        let (s, c) = deg.to_radians().sin_cos();
        let rot = Lane {
            a: v(-s, -c),
            b: v(s, c),
            ..base
        };
        for &cx in &[0.10_f32, 0.20, 0.50, -0.20, -0.50] {
            for &dcx in &[0.0_f32, 5.0, -5.0] {
                let want = perp_force(base, cx, dcx);
                let got = perp_force(rot, cx, dcx);
                assert!(
                    (want - got).abs() < 1e-4,
                    "deg={deg} cx={cx} dcx={dcx}: vertical={want} rotated={got}"
                );
            }
        }
    }

    let horiz = Lane {
        a: v(-1.0, 0.0),
        b: v(1.0, 0.0),
        ..base
    };
    assert_eq!(perp_force(horiz, 0.10, 0.0), 0.0, "inside corridor");
    assert!(perp_force(horiz, 0.50, 0.0) < 0.0, "outside corridor");
}

#[test]
fn slot_pd_damping() {
    // Negative means inward at +cx
    let lane = Lane {
        damp: 0.10_f32,
        ..Lane::SLOT_DEFAULT
    };
    let spring = perp_force(lane, 0.15, 0.0);
    assert!(spring < 0.0, "spring inward: {spring}");
    assert!(perp_force(lane, 0.15, 5.0) < spring, "outbound adds");
    assert!(perp_force(lane, 0.15, -5.0) > spring, "inbound bleeds");
    assert!(
        perp_force(lane, 0.02, -50.0) > 0.0,
        "fast inbound: damper dominates"
    );
}

#[test]
fn release_lead() {
    // At x=0.2 edge distance 0.05, wall drops when 0.05 + vn * lead <= 0,
    // wall_k2 0, magnitude stays linear
    let lane = Lane {
        half_width: 0.15,
        wall_k: 2.0,
        wall_k2: 0.0,
        ..vlane()
    };
    let base = Region::from_lane(lane);
    let f =
        |ch: Region, p: Vec2, vel: Vec2| ch.force_2d(&StickState::at(p, vel), &ModEnv::default());

    let zero = base.with_release_lead(0.0);
    for (p, vel) in [
        (v(0.2, 0.0), Vec2::ZERO),
        (v(0.5, 0.0), Vec2::ZERO),
        (v(-0.2, 0.0), Vec2::ZERO),
        (v(0.0, 0.2), Vec2::ZERO),
        (v(0.0, -0.2), Vec2::ZERO),
        (v(0.2, 0.0), v(-10.0, 0.0)),
    ] {
        assert_eq!(
            f(base, p, vel),
            f(zero, p, vel),
            "lead 0 identity at {p:?} v={vel:?}"
        );
    }

    let lead = base.with_release_lead(0.010);
    let at = v(0.2, 0.0);
    // 0.05 - 10 * 0.010 < 0, end-stops zero at y=0
    let fast = v(-10.0, 0.0);
    assert!(f(lead, at, fast).len() < 1e-6, "fast exit zeroes wall");
    assert!(f(base, at, fast).len() > 1e-6, "no-lead control");
    // Deeper 0.05 + 5 * 0.010 > 0, slow exit 0.05 - 2 * 0.010 > 0
    for (vx, row) in [(5.0, "deeper"), (-2.0, "slow exit")] {
        let (fl, f0) = (f(lead, at, v(vx, 0.0)), f(base, at, v(vx, 0.0)));
        assert!(fl.x < 0.0, "{row}: wall pushes back: {}", fl.x);
        assert!(
            (fl.x - f0.x).abs() < 1e-4 && (fl.y - f0.y).abs() < 1e-4,
            "{row}: lead={fl:?} no-lead={f0:?}"
        );
    }
}

#[test]
fn detent_shape() {
    // Window +/-0.2 around throw 0, mid-window peak sin(pi * 0.1/0.2) = 1
    let shape = |base: Detent| Detent {
        strength: 1.0,
        half_width: 0.2,
        ..base
    };
    let at = v(0.0, -0.7);
    for (det, below_sign, row) in [
        (shape(Detent::click(at)), -1.0, "click"),
        (shape(Detent::notch(at)), 1.0, "notch"),
    ] {
        let below = detent_f(det, -0.85).y;
        assert!(below * below_sign > 0.0, "{row} below: {below}");
        let above = detent_f(det, -0.55).y;
        assert!(above * below_sign < 0.0, "{row} above: {above}");
        let line = detent_f(det, -0.7).len();
        assert!(line < 1e-5, "{row} at line: {line}");
        let edge = detent_f(det, -0.5).len();
        assert!(edge < 1e-5, "{row} at edge: {edge}");
        let mid = detent_f(det, -0.6).len();
        assert!(mid > 0.9, "{row} mid-window: {mid}");
        assert_eq!(detent_f(det, -0.4), Vec2::ZERO, "{row} outside low");
        assert_eq!(detent_f(det, 0.4), Vec2::ZERO, "{row} outside high");
    }
    assert_eq!(detent_f(Detent::DISABLED, -0.7), Vec2::ZERO, "disabled");
}

#[test]
fn detent_damping_sign() {
    // Nonzero throw 0.5, a.sd offset errors change force, window [0.3, 0.7]
    let notch = Detent {
        damp: 0.05,
        strength: 1.0,
        half_width: 0.2,
        ..Detent::notch(v(0.0, 0.5))
    };
    // 0.35 -> 0.45, +v, bell ~0.85
    let (fy, bare) = (throw_fy(&[notch], 0.35, 0.45), throw_fy(&[], 0.35, 0.45));
    assert!(fy < bare, "opposes +v: damped={fy} bare={bare}");
    // 0.7 = center + half_width, bell 0
    let (fy, bare) = (throw_fy(&[notch], 0.45, 0.7), throw_fy(&[], 0.45, 0.7));
    assert!((fy - bare).abs() < 0.05, "zero at edge: {fy} vs {bare}");

    // Click at 0.2, window [0.0, 0.4]
    let off = Detent {
        strength: 1.0,
        half_width: 0.2,
        ..Detent::click(v(0.0, 0.2))
    };
    assert_eq!(off.damp, 0.0);
    let on = Detent { damp: 0.05, ..off };
    let (f_off, f_on) = (throw_fy(&[off], 0.15, 0.25), throw_fy(&[on], 0.15, 0.25));
    assert!(f_off > f_on, "damp 0 less negative: off={f_off} on={f_on}");
}

#[test]
fn end_force_nonunit_segment() {
    // seg_len 1.4 for this fixture
    let ends = Ends {
        wall_k: 8.0,
        wall_k2: 0.12,
        damp: 0.01,
    };
    let (a, b) = (v(0.0, -0.7), v(0.0, 0.7));
    let seg_len = a.distance(b);
    assert!((seg_len - 1.4).abs() < 1e-6, "seg_len = {seg_len}");
    let sd = segment_dir(a, b);
    let frame = LaneFrame {
        a,
        sd,
        len: seg_len,
    };
    let f = |y: f32| end_force(&frame, ends, v(0.0, y), Vec2::ZERO, &ModEnv::default());

    // Linear term dominates small overshoot
    assert_eq!(f(-0.7 + 0.001), Vec2::ZERO);
    let bot = f(-0.7 - 0.001);
    assert!(bot.y > 0.0, "bottom +y: {}", bot.y);
    assert!(f(-0.7 - 0.002).y > bot.y * 1.9, "bottom doubles");

    assert_eq!(f(0.7 - 0.001), Vec2::ZERO);
    let top = f(0.7 + 0.001);
    assert!(top.y < 0.0, "top -y: {}", top.y);
    assert!(f(0.7 + 0.002).y < top.y * 1.9, "top doubles");

    assert!(f(a.y).y >= 0.0, "at a: {}", f(a.y).y);
    assert!(f(b.y).y <= 0.0, "at b: {}", f(b.y).y);
}

#[test]
fn simple_detent_pull() {
    // Simple detent pulls unit to detent point, at.y gates window, at.x sets aim
    let simple = |at: Vec2| {
        Region::from_lane(Lane {
            wall_k: 0.0,
            wall_k2: 0.0,
            half_width: 0.3,
            ..Lane::new(v(0.0, -2.0), v(0.0, 2.0)).with_detents(&[Detent {
                strength: 1.0,
                half_width: 1.7, // window opens at y = -0.3
                ..Detent::simple(at)
            }])
        })
    };

    let straight = simple(v(0.0, -2.0));
    assert_eq!(
        force_at(&straight, v(0.0, 0.0)),
        Vec2::ZERO,
        "outside window"
    );
    for y in [-0.35, -0.55, -1.0] {
        let got = force_at(&straight, v(0.0, y));
        assert!(
            got.x.abs() < 1e-3 && (got.y + 1.0).abs() < 1e-3,
            "const shove at y={y}: {got:?}"
        );
    }

    let at = v(-2.0, -2.0);
    let aimed = simple(at);
    for (x, y) in [(-0.4_f32, -0.6_f32), (0.2, -0.35), (0.0, -1.0)] {
        let got = force_at(&aimed, v(x, y));
        let (dx, dy) = (at.x - x, at.y - y);
        let len = (dx * dx + dy * dy).sqrt();
        assert!(
            (got.x - dx / len).abs() < 1e-3 && (got.y - dy / len).abs() < 1e-3,
            "unit pull at ({x},{y}): {got:?}"
        );
    }
    assert!(
        force_at(&aimed, v(0.4, -0.6)).x < force_at(&aimed, v(-0.4, -0.6)).x,
        "lateral pull grows with offset"
    );
}

#[test]
fn recenter_drops_gear_detents() {
    // force_2d_skipping_detents is recenter path
    let env = ModEnv::default();
    let at = |x: f32, y: f32| StickState::at(v(x, y), Vec2::ZERO);

    let ch = Region::from_lane(vlane().with_detents(&[pocket(0.0, 0.85, 1)]));
    let in_click = at(0.0, 0.9);
    assert!(
        ch.force_2d(&in_click, &env) != ch.force_2d_skipping_detents(&in_click, &env),
        "pocket dropped"
    );
    let at_wall = at(0.3, 0.0);
    assert!(ch.force_2d(&at_wall, &env).len() > 0.1, "wall live");
    assert_eq!(
        ch.force_2d(&at_wall, &env),
        ch.force_2d_skipping_detents(&at_wall, &env),
        "wall kept"
    );

    let ch = Region::from_lane(vlane().with_detents(&[
        Detent {
            keep_on_recenter: true,
            ..pocket(0.0, 0.7, 0)
        },
        Detent {
            strength: 0.5,
            half_width: 0.15,
            gear: 1,
            ..Detent::notch(v(0.0, 0.9))
        },
    ]));
    let in_click = at(0.0, 0.72);
    let without = ch.force_2d_skipping_detents(&in_click, &env);
    assert_eq!(ch.force_2d(&in_click, &env), without, "flagged click kept");
    assert!(
        without != ch.force_2d_skipping_detents(&at(0.0, 0.0), &env),
        "flagged click nonzero"
    );
    let in_pocket = at(0.0, 0.95);
    assert!(
        ch.force_2d(&in_pocket, &env) != ch.force_2d_skipping_detents(&in_pocket, &env),
        "unflagged pocket dropped"
    );
}

#[test]
fn gear_exit_boost_cap() {
    let entry = Detent {
        strength: 0.35,
        half_width: 0.15,
        k_asym_ratio: 3.0,
        for_gear: 1,
        ..Detent::click(v(0.0, -0.7))
    };
    let neutral = Detent {
        strength: 0.3,
        half_width: 0.05,
        ..Detent::notch(v(0.0, 0.0))
    };
    let pocket = Detent {
        strength: 0.25,
        half_width: 0.15,
        gear: 1,
        ..Detent::notch(v(0.0, -0.9))
    };
    let r = Region::lane(v(0.0, -1.0), v(0.0, 1.0)).with_detents(&[entry, neutral, pocket]);
    // [entry, neutral, pocket]
    let boost = |mult: f32, cap: f32| {
        let b = r.boost_gear_exits(mult, cap);
        let d = b.lanes[0].detents;
        [d[0].strength, d[1].strength, d[2].strength]
    };
    assert_eq!(boost(2.0, 1.0), [0.7, 0.3, 0.5], "under cap");
    assert_eq!(boost(6.0, 1.0), [1.0, 0.3, 1.0], "full budget caps");
    assert_eq!(boost(0.5, 1.0), [0.35, 0.3, 0.25], "sub-1 mult floors");
    assert_eq!(boost(6.0, 0.5), [0.5, 0.3, 0.5], "runtime cap");
    assert_eq!(boost(6.0, 0.2), [0.35, 0.3, 0.25], "preset past cap");

    let lockout = Detent {
        strength: 0.3,
        half_width: 0.3,
        k_asym_ratio: 2.0,
        ..Detent::click(v(-0.8, 0.0))
    };
    let cross = Region::lane(v(-1.0, 0.0), v(0.5, 0.0)).with_detents(&[lockout]);
    let scaled = cross.boost_gear_exits(2.0, 1.0);
    assert_eq!(scaled.lanes[0].detents[0].strength, 0.3, "lockout unscaled");
    assert_eq!(scaled.lanes[0].detents[0].k_asym_ratio, 2.0);
}

#[test]
fn overlap_walls_max() {
    // Capped side wall overlaps end-stop past endpoint
    let lane = Lane {
        wall_k: 6.0,
        wall_k2: 0.0,
        half_width: 0.1,
        open_ends: false,
        ends: Ends {
            wall_k: 6.0,
            wall_k2: 0.0,
            damp: 0.0,
        },
        ..Lane::new(v(-0.5, 0.0), v(0.5, 0.0))
    };
    let g = Region::from_lane(lane);
    let p = v(0.62, 0.22); // past the right end, above the side wall

    let no_ends = Lane {
        ends: Ends {
            wall_k: 0.0,
            ..lane.ends
        },
        ..lane
    };
    let side = wall_at(no_ends, p);
    let end = end_force(&lane.frame(), lane.ends, p, Vec2::ZERO, &ModEnv::default());
    let stronger = side.len().max(end.len());
    let summed = (side.x + end.x).hypot(side.y + end.y);
    assert!(side.len() > 0.0 && end.len() > 0.0, "both walls active");

    let f = force_at(&g, p);
    assert!(
        (f.len() - stronger).abs() < 1e-4,
        "max({:.3},{:.3})={stronger:.3}, got {:.3}",
        side.len(),
        end.len(),
        f.len()
    );
    assert!(
        f.len() < summed - 1e-3,
        "sum {summed:.3}, got {:.3}",
        f.len()
    );
}

/// Vertical corridor a=(0,-0.5) b=(0,0.5) with `throw_preload`, rest at `center`
fn preload_lane(center: f32) -> Lane {
    Lane {
        throw_preload: 0.2,
        hw: HwEffects {
            throw_spring_center: center,
            ..HwEffects::DEFAULT
        },
        ..Lane::new(v(0.0, -0.5), v(0.0, 0.5))
    }
}

/// Preload pushes toward the spring rest from both sides
/// full past the ramp, zero at rest
#[test]
fn preload_toward_rest() {
    let fy = |center, y| wall_at(preload_lane(center), v(0.0, y)).y;
    assert!((fy(-1.0, 0.3) + 0.2).abs() < 1e-6, "rest a: full toward a");
    assert!(fy(-1.0, -0.5).abs() < 1e-6, "rest a: zero at a");
    assert!((fy(1.0, -0.3) - 0.2).abs() < 1e-6, "rest b: full toward b");
    assert!(fy(0.0, 0.0).abs() < 1e-6, "rest mid: zero at mid");
    let off = Lane {
        throw_preload: 0.0,
        ..preload_lane(-1.0)
    };
    assert!(wall_at(off, v(0.0, 0.3)).y.abs() < 1e-6, "preload 0: none");
}

/// `perp_bias` acts along `slot_dir().perp()` inside the corridor, signed
#[test]
fn perp_bias_signed() {
    let lane = |bias| Lane {
        perp_bias: bias,
        ..Lane::new(v(0.0, -0.5), v(0.0, 0.5))
    };
    // slot_dir +y, perp() = -x
    assert!(
        (wall_at(lane(0.1), v(0.0, 0.0)).x + 0.1).abs() < 1e-6,
        "+bias -> -x"
    );
    assert!(
        (wall_at(lane(-0.1), v(0.0, 0.0)).x - 0.1).abs() < 1e-6,
        "-bias -> +x"
    );
    assert!(
        wall_at(lane(0.0), v(0.0, 0.0)).x.abs() < 1e-6,
        "bias 0: none"
    );
}

/// Throw spring centers on the lane rest point, not the origin
#[test]
fn throw_spring_rest_center() {
    let y_center = |center| {
        let r = Region::from_lane(preload_lane(center));
        springs(&r.requests(v(0.0, 0.0), None))
            .into_iter()
            .find_map(|(axis, c, _)| (axis == Axis::Y).then_some(c))
            .expect("Y spring")
    };
    assert!((y_center(-1.0) + 0.5).abs() < 1e-6, "rest a");
    assert!(y_center(0.0).abs() < 1e-6, "rest mid");
    assert!((y_center(1.0) - 0.5).abs() < 1e-6, "rest b");
}

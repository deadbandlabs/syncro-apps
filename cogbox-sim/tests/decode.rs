mod common;

use cogbox_sim::*;
use common::*;
use std::f32::consts::FRAC_1_SQRT_2;
use std::time::Instant;
use syncro_protocol::Telemetry;

fn three_col_gate() -> Region {
    Region::gate(&[
        click_leg(-1.0, 1, 2),
        crossbar(),
        click_leg(0.0, 3, 4),
        click_leg(1.0, 5, -1),
    ])
}

#[test]
fn diagonal_slot_gears() {
    let slot = Lane::slot(v(-0.7, -0.7), v(0.7, 0.7));
    let sd = slot.slot_dir();
    assert!((sd.x - FRAC_1_SQRT_2).abs() < 0.01, "slot_dir.x = {}", sd.x);
    assert!((sd.y - FRAC_1_SQRT_2).abs() < 0.01, "slot_dir.y = {}", sd.y);

    // Strength 0 isolates projection, detent line at throw 0.707
    let pocket = Detent {
        strength: 0.0,
        half_width: 0.3,
        gear: -1,
        ..Detent::click(v(0.5, 0.5))
    };
    let mut s = shifter(
        Mode::HPattern,
        ChannelConfig {
            throw_damp: 0.05,
            ..cfg(Region::from_lane(slot.with_detents(&[pocket])))
        },
    );
    let t = Instant::now();
    assert_eq!(s.update(0.55, 0.55, None, t).gear, -1, "along slot");
    // Throw 0.42 inside window, short of line
    assert_eq!(s.update(0.3, 0.3, None, t).gear, 0, "short of line");
    assert_eq!(s.update(0.3, -0.3, None, t).gear, 0, "perpendicular");
}

#[test]
fn gear_same_lane_slot() {
    let click = |y: f32, gear: i8| Detent {
        strength: 0.0,
        half_width: 0.15,
        gear,
        ..Detent::click(v(0.0, y))
    };
    let detents = [click(-0.6, 1), click(0.6, -1)];
    for ch in [
        Region::from_lane(vlane()).with_detents(&detents),
        vslot().with_detents(&detents),
    ] {
        let mut s = shifter(Mode::HPattern, cfg(ch));
        let t = Instant::now();
        for (y, gear) in [(0.0, 0), (-0.8, 1), (0.0, 0), (0.8, -1)] {
            assert_eq!(s.update(0.0, y, None, t).gear, gear, "y={y}");
        }
    }
}

#[test]
fn click_line_notch_edge() {
    let click = Detent {
        strength: 0.0,
        half_width: 0.15,
        gear: 1,
        ..Detent::click(v(0.0, -0.6))
    };
    let notch = Detent {
        strength: 0.0,
        half_width: 0.15,
        gear: -1,
        ..Detent::notch(v(0.0, 0.6))
    };
    let ch = vslot().with_detents(&[click, notch]);
    for (y, gear, row) in [
        (-0.5, 0, "click entry ramp"),
        (-0.65, 1, "past click line"),
        (0.5, -1, "notch window edge"),
        (0.4, 0, "short of notch window"),
    ] {
        assert_eq!(ch.gear_at(v(0.0, y)), gear, "{row}");
    }
}

#[test]
fn offset_slot_frame() {
    let click = |y: f32, gear: i8| Detent {
        strength: 0.0,
        half_width: 0.15,
        gear,
        ..Detent::click(v(0.8, y))
    };
    let ch =
        Region::slot(v(0.8, -0.65), v(0.8, 0.65)).with_detents(&[click(-0.6, 1), click(0.6, -1)]);
    let center = force_at(&ch, v(0.8, 0.0));
    assert!(
        center.x.abs() < 1e-3 && center.y.abs() < 1e-3,
        "on-slot center: {center:?}"
    );
    let outside = force_at(&ch, v(0.9, 0.0));
    assert!(outside.x < 0.0, "+x side: {}", outside.x);

    let mut s = shifter(Mode::HPattern, cfg(ch));
    let t = Instant::now();
    assert_eq!(s.update(0.8, 0.0, None, t).gear, 0, "slot center neutral");
    assert_eq!(s.update(0.8, -0.8, None, t).gear, 1, "offset pocket");
}

#[test]
fn gear_at_columns() {
    let ch = three_col_gate();
    assert!(ch.any_gear_detents());
    for (x, y, gear) in [
        (-1.0, 1.0, 1),
        (-1.0, -1.0, 2),
        (0.0, 1.0, 3),
        (0.0, -1.0, 4),
        (1.0, 1.0, 5),
        (1.0, -1.0, -1),
        (0.0, 0.0, 0),
        (0.0, 0.5, 0),
        // Column midpoint -0.5
        (-0.6, 1.0, 1),
        (-0.4, 1.0, 3),
    ] {
        assert_eq!(ch.gear_at(v(x, y)), gear, "({x},{y})");
    }
}

#[test]
fn no_gear_between_columns() {
    // Columns 0.5 apart, production spacing
    let cross = Lane {
        a: v(-0.25, 0.0),
        b: v(0.25, 0.0),
        ..crossbar()
    };
    let gate = Region::gate(&[click_leg(-0.25, 1, 2), cross, click_leg(0.25, 3, 4)]);
    let mut s = shifter(Mode::HPattern, cfg(gate));
    let t = Instant::now();
    s.update(0.0, 0.0, None, t);
    assert_eq!(s.update(0.0, -0.85, None, t).gear, 0, "midway");
    s.update(0.0, 0.0, None, t);
    assert_eq!(s.update(0.1, -0.85, None, t).gear, 4, "capture margin");
    s.update(0.0, 0.0, None, t);
    assert_eq!(s.update(0.25, -0.85, None, t).gear, 4, "on column");
}

#[test]
fn reverse_veto_speed() {
    let ch = three_col_gate();

    let vetoed = ch.without_reverse();
    assert_eq!(vetoed.count, ch.count, "lanes/indices stay put");
    assert_eq!(vetoed.gear_at(v(1.0, -1.0)), 0, "R pocket gone");
    assert_eq!(vetoed.gear_at(v(1.0, 1.0)), 5, "5 intact");
    assert_eq!(vetoed.gear_at(v(-1.0, 1.0)), 1, "1 intact");

    let tele = |speed: f32, gear: i8| Telemetry {
        speed_kmh: speed,
        ..live(gear)
    };
    let assisted = |assist_enabled: bool| {
        shifter(
            Mode::HPattern,
            ChannelConfig {
                assist_enabled,
                ..cfg(ch)
            },
        )
    };
    let t = Instant::now();
    let at_r = |s: &mut Shifter, tl: Telemetry| {
        s.update(1.0, 0.0, Some(&tl), t);
        s.update(1.0, -1.0, Some(&tl), t).gear
    };
    let mut s = assisted(true);
    assert_eq!(at_r(&mut s, tele(5.0, 0)), -1, "standstill: R engages");
    assert_eq!(at_r(&mut s, tele(50.0, 3)), 0, "rolling forward: vetoed");
    assert_eq!(at_r(&mut s, tele(50.0, -1)), -1, "game in reverse: exempt");
    assert_eq!(at_r(&mut assisted(false), tele(50.0, 3)), -1, "assist off");
}

#[test]
fn from_mode_implemented() {
    for m in Mode::ALL {
        let s = Shifter::from_mode(m, ChannelConfig::default());
        assert_eq!(s.map(|s| s.mode()), Some(m), "{m:?}");
    }
}

/// Axis lane: throw 0 at `a`, 1 at `b`, onto the slider; no axis lane = 0
#[test]
fn axis_lane_slider() {
    let lane = Lane {
        axis_report: true,
        ..Lane::slot(v(0.0, -0.5), v(0.0, 0.5))
    };
    let mut s = shifter(Mode::Handbrake, cfg(Region::from_lane(lane)));
    let t = Instant::now();
    let slider = |s: &mut Shifter, y| s.update(0.0, y, None, t).report.unwrap().handbrake_axis;
    assert_eq!(slider(&mut s, -0.5), 0, "at a");
    assert_eq!(slider(&mut s, 0.5), u16::MAX, "at b");
    assert_eq!(slider(&mut s, 0.9), u16::MAX, "past b clamps");

    let plain = Lane {
        axis_report: false,
        ..lane
    };
    let mut s = shifter(Mode::Handbrake, cfg(Region::from_lane(plain)));
    assert_eq!(slider(&mut s, 0.5), 0, "no axis lane");
}

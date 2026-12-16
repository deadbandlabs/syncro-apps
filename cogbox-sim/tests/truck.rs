mod common;

use cogbox_sim::*;
use common::*;
use std::time::Instant;
use syncro_protocol::{Telemetry, params};

const DIRECT: Combo = Combo {
    range_high: false,
    split_od: false,
};

const RANGE_HIGH: Combo = Combo {
    range_high: true,
    split_od: false,
};

/// Pocket 3 detent, stick seats at y=-0.8
fn pocket3() -> Detent {
    Detent {
        half_width: 0.15,
        gear: 3,
        ..Detent::click(v(0.0, -0.6))
    }
}

fn pocket3_slot() -> Region {
    vslot().with_detents(&[pocket3()])
}

/// gear_map_mode 1 = learn
fn truck_learner(recenter_k: f32) -> Shifter {
    shifter(
        Mode::Truck,
        ChannelConfig {
            recenter_k,
            gear_map_mode: 1,
            ..cfg(pocket3_slot())
        },
    )
}

/// Host edge neutral -> `host` at height `y`, held past learner settle
fn shift_edge(s: &mut Shifter, at: &mut Instant, y: f32, tl: impl Fn(i8) -> Telemetry, host: i8) {
    s.update(0.0, y, Some(&tl(0)), *at);
    *at += ms(1);
    s.update(0.0, y, Some(&tl(host)), *at);
    *at += ms(160);
    s.update(0.0, y, Some(&tl(host)), *at);
    *at += ms(1);
}

fn trust(s: &mut Shifter, at: &mut Instant, tl: impl Fn(i8) -> Telemetry, host: i8) {
    shift_edge(s, at, -0.8, &tl, host);
    shift_edge(s, at, -0.8, &tl, host);
}

fn cell(s: &Shifter, combo: Combo) -> Option<i8> {
    s.gear_map().measured(3, combo)
}

/// (host gear, confirmations)
fn seen(s: &Shifter, combo: Combo) -> Option<(i8, u8)> {
    s.gear_map().observed(3, combo)
}

/// `gear` None = no telemetry
fn seat(s: &mut Shifter, at: &mut Instant, after: u64, gear: Option<i8>) -> Outcome {
    *at += ms(after);
    s.update(0.0, -0.8, gear.map(live).as_ref(), *at)
}

fn run(
    s: &mut Shifter,
    at: &mut Instant,
    n: usize,
    step: u64,
    y: f32,
    tl: &Telemetry,
) -> Vec<Outcome> {
    (0..n)
        .map(|_| {
            let o = s.update(0.0, y, Some(tl), *at);
            *at += ms(step);
            o
        })
        .collect()
}

#[test]
fn tele_gap_drops_state() {
    // Pending sample, pre-gap gear 6 would use adjacent-step shortcut from 7
    let mut s = truck_learner(0.0);
    let mut at = Instant::now();
    trust(&mut s, &mut at, live, 7);
    assert_eq!(cell(&s, DIRECT), Some(7));
    seat(&mut s, &mut at, 0, Some(0));
    seat(&mut s, &mut at, 1, Some(6));
    seat(&mut s, &mut at, 200, None);
    assert_eq!(cell(&s, DIRECT), Some(7), "pending: gap keeps trusted cell");
    seat(&mut s, &mut at, 1, Some(6));
    seat(&mut s, &mut at, 160, Some(6));
    assert_eq!(cell(&s, DIRECT), None, "pending: pre-gap gear dropped");
    assert_eq!(seen(&s, DIRECT), Some((6, 1)), "pending: one confirm");

    // Candidate, gap may mask car change
    let mut s = truck_learner(0.0);
    let mut at = Instant::now();
    shift_edge(&mut s, &mut at, -0.8, live, 7);
    assert_eq!(seen(&s, DIRECT), Some((7, 1)));
    seat(&mut s, &mut at, 0, None);
    assert_eq!(seen(&s, DIRECT), None, "candidate: gap drops it");
    seat(&mut s, &mut at, 1, Some(0));
    seat(&mut s, &mut at, 1, Some(7));
    seat(&mut s, &mut at, 160, Some(7));
    assert_eq!(seen(&s, DIRECT), Some((7, 1)), "candidate: restarts at one");

    let mut s = shifter(
        Mode::HPattern,
        ChannelConfig {
            recenter_k: 1.0,
            recenter_timeout: ms(50),
            ..cfg(pocket3_slot())
        },
    );
    let t0 = Instant::now();
    let mut tick =
        |t: u64, tl: Option<Telemetry>| recenter(&s.update(0.0, -0.8, tl.as_ref(), t0 + ms(t)));
    tick(0, Some(driving(3)));
    tick(1, Some(driving(5)));
    assert!(tick(100, None) <= 0.0, "timer: blind");
    assert!(
        tick(101, Some(driving(5))) <= 0.0,
        "timer: first frame back"
    );
    assert!(
        tick(200, Some(driving(5))) > 0.0,
        "timer: refusal recenters"
    );
}

#[test]
fn input_lost_drops_pending() {
    // Daemon calls input_lost instead of update while stick unplugged
    let mut s = truck_learner(0.0);
    let mut at = Instant::now();
    trust(&mut s, &mut at, live, 7);
    s.set_combo(RANGE_HIGH);
    shift_edge(&mut s, &mut at, -0.8, live, 9);
    assert_eq!(seen(&s, RANGE_HIGH), Some((9, 1)));
    s.set_combo(DIRECT);
    seat(&mut s, &mut at, 0, Some(0));
    seat(&mut s, &mut at, 1, Some(6));
    s.input_lost();
    assert_eq!(seen(&s, RANGE_HIGH), None, "candidates dropped");

    seat(&mut s, &mut at, 1000, Some(6));
    assert_eq!(cell(&s, DIRECT), Some(7), "pre-unplug gear not settled");
    assert_eq!(seen(&s, DIRECT), Some((7, 2)));
}

#[test]
fn param_edit_holds_map() {
    let mut s = truck_learner(0.0);
    s.set_combo(RANGE_HIGH);
    let mut at = Instant::now();
    shift_edge(&mut s, &mut at, -0.8, live, 7);
    assert_eq!(cell(&s, RANGE_HIGH), None, "one edge untrusted");
    shift_edge(&mut s, &mut at, -0.8, live, 7);
    assert_eq!(cell(&s, RANGE_HIGH), Some(7), "two edges trusted");

    let tuned = ChannelConfig {
        grind_hz: 40.0,
        gear_map_mode: 1,
        ..cfg(pocket3_slot())
    };
    s.reconfigure(tuned);
    assert_eq!(cell(&s, RANGE_HIGH), Some(7), "force edit keeps map");

    s.reset_learned();
    assert_eq!(cell(&s, RANGE_HIGH), None, "reset clears map");
    assert_eq!(
        s.gear_map().effective(3, DIRECT, tuned.explicit_tables()),
        None,
        "reset: no identity"
    );

    trust(&mut s, &mut at, live, 7);
    let retag = ChannelConfig {
        channel: vslot().with_detents(&[Detent {
            gear: 4,
            ..pocket3()
        }]),
        ..tuned
    };
    s.reconfigure(retag);
    assert_eq!(cell(&s, RANGE_HIGH), None, "retag drops map");
}

#[test]
fn wrong_cell_relearns_no_grind() {
    let mut s = truck_learner(1.0);
    s.set_combo(RANGE_HIGH);
    let mut at = Instant::now();
    trust(&mut s, &mut at, driving, 7);
    assert_eq!(cell(&s, RANGE_HIGH), Some(7));

    for o in run(&mut s, &mut at, 250, 1, -0.8, &driving(9)) {
        assert_eq!(recenter(&o), 0.0, "settling: no recenter");
    }
    assert_eq!(cell(&s, RANGE_HIGH), None);

    s.update(0.0, -0.8, Some(&driving(0)), at);
    at += ms(1);
    s.update(0.0, -0.8, Some(&driving(9)), at);
    at += ms(160);
    let o = s.update(0.0, -0.8, Some(&driving(9)), at);
    assert_eq!(recenter(&o), 0.0, "relearned: no recenter");
    assert_eq!(cell(&s, RANGE_HIGH), Some(9), "cell follows the game");
}

#[test]
fn learn_truck_mode1_only() {
    // Mode tags are UI hints, H-pattern config can carry Truck map params
    let mut explicit = ChannelConfig::default().explicit;
    explicit.input[2][0] = Some(9);
    let hpattern = ChannelConfig {
        gear_map_mode: 1,
        explicit,
        ..cfg(pocket3_slot())
    };
    let mode0 = ChannelConfig {
        gear_map_mode: 0,
        ..cfg(pocket3_slot())
    };
    let id_default = params::gear_map_input_param(3, 0);
    let id_rh = params::gear_map_input_param(3, 0b10);
    for (mode, cfg, row) in [
        (Mode::HPattern, hpattern, "hpattern"),
        (Mode::Truck, mode0, "truck mode 0"),
    ] {
        let mut s = shifter(mode, cfg);
        s.reconfigure(cfg);
        // Learn mode would teach (3, range high) -> 7
        s.set_combo(RANGE_HIGH);
        let mut at = Instant::now();
        trust(&mut s, &mut at, live, 7);
        let m = s.gear_map();
        assert_eq!(m.measured_cells(), 0, "{row}: no learning");
        assert!(m.identity_fallback(), "{row}: identity");
        assert_eq!(
            m.effective(3, DIRECT, cfg.explicit_tables()),
            Some(3),
            "{row}: default identity"
        );
        assert_eq!(
            m.effective(3, RANGE_HIGH, cfg.explicit_tables()),
            None,
            "{row}: range high unmapped"
        );
        assert_eq!(
            cfg.explicit_tables().output_at(3, DIRECT),
            None,
            "{row}: explicit ignored"
        );
        assert_eq!(
            m.effective_input_param(id_default, cfg.explicit_tables()),
            3,
            "{row}: readback default"
        );
        assert_eq!(
            m.effective_input_param(id_rh, cfg.explicit_tables()),
            0,
            "{row}: readback range high"
        );
    }

    let s = shifter(Mode::Truck, hpattern);
    assert!(!s.gear_map().identity_fallback());
    assert_eq!(
        s.gear_map().effective(3, DIRECT, &hpattern.explicit),
        Some(9)
    );
}

#[test]
fn grind_respects_map() {
    let mut s = truck_learner(1.0);
    s.set_combo(RANGE_HIGH);
    let mut at = Instant::now();
    trust(&mut s, &mut at, driving, 7);
    assert_eq!(cell(&s, RANGE_HIGH), Some(7), "learned: cell trusted");
    let o = s.update(0.0, -0.8, Some(&driving(7)), at);
    assert_eq!(o.gear, 3, "learned: gear is the pocket");
    assert_eq!(recenter(&o), 0.0, "learned: no recenter");

    let mut s = truck_learner(1.0);
    s.set_combo(RANGE_HIGH);
    let t0 = Instant::now();
    for t in [1, 200] {
        let o = s.update(0.0, -0.8, Some(&driving(7)), t0 + ms(t));
        assert_eq!(o.gear, 3, "unlearned t={t}: gear is the pocket");
        assert_eq!(recenter(&o), 0.0, "unlearned t={t}: no recenter");
    }

    // Both cells trusted, only pending combo suppresses
    let split_od = Combo {
        range_high: false,
        split_od: true,
    };
    let mut s = truck_learner(1.0);
    let mut at = Instant::now();
    s.set_combo(split_od);
    trust(&mut s, &mut at, driving, 4);
    assert_eq!(cell(&s, split_od), Some(4), "split: od cell trusted");
    s.set_combo(DIRECT);
    at += ms(1);
    trust(&mut s, &mut at, driving, 3);
    assert_eq!(cell(&s, DIRECT), Some(3), "split: direct cell trusted");
    s.update(0.0, -0.8, Some(&driving(3)), at);
    s.set_combo(split_od);
    at += ms(1);
    for o in run(&mut s, &mut at, 40, 5, -0.8, &driving(3)) {
        assert_eq!(recenter(&o), 0.0, "split pending: no recenter");
        assert_eq!(o.gear, 3, "split pending: gear is the pocket");
    }
    let o = s.update(0.0, -0.8, Some(&driving(4)), at);
    assert_eq!(o.gear, 3, "split agreed: gear is the pocket");
    assert_eq!(recenter(&o), 0.0, "split agreed: no recenter");
}

#[test]
fn grind_hz_effective_gear() {
    // Pocket 2 -> gear 9 under range high, ratios 0.8 (gear 2) and 0.35 (gear 9)
    // rpm per centi-km/h -> 64 and 44 Hz at 3200 rpm, 60 km/h
    // Gate not slot, gear_lane_at stays stable
    let mut s = shifter(
        Mode::Truck,
        ChannelConfig {
            recenter_k: 1.0,
            grind_hz: 40.0,
            gear_map_mode: 1,
            ..cfg(Region::gate(&[click_leg(0.0, 1, 2), crossbar()]))
        },
    );
    s.set_combo(RANGE_HIGH);
    let tl = |rpm: u16, gear: i8| Telemetry {
        rpm,
        speed_kmh: 60.0,
        throttle: 100,
        ..live(gear)
    };

    let mut at = Instant::now();
    run(&mut s, &mut at, 300, 10, 0.0, &tl(4800, 2));
    at += ms(5);
    run(&mut s, &mut at, 300, 10, 0.0, &tl(2100, 9));

    let pk_y = -0.9;
    shift_edge(&mut s, &mut at, pk_y, |g| tl(3200, g), 9);
    shift_edge(&mut s, &mut at, pk_y, |g| tl(3200, g), 9);
    assert_eq!(s.gear_map().measured(2, RANGE_HIGH), Some(9));

    // Host edge on crossbar, no pending sample
    let grind = tl(3200, 5);
    run(&mut s, &mut at, 5, 1, 0.0, &grind);
    run(&mut s, &mut at, 60, 1, pk_y, &grind);
    let fy: Vec<f32> = run(&mut s, &mut at, 80, 1, pk_y, &grind)
        .iter()
        .map(|o| o.force.y)
        .collect();

    // Downward crossings of mean over 80 ms
    let mean = fy.iter().sum::<f32>() / fy.len() as f32;
    let crossings = fy
        .windows(2)
        .filter(|w| w[0] > mean && w[1] <= mean)
        .count();
    let hz = crossings as f32 / (fy.len() as f32 * 0.001);
    let (hz9, hz2) = (44.0, 64.0);
    assert!((hz - hz9).abs() < 15.0, "grind {hz} Hz vs gear-9 {hz9}");
    assert!((hz - hz2).abs() > 10.0, "grind {hz} Hz vs gear-2 {hz2}");
}

mod common;

use cogbox_sim::*;
use common::*;
use std::time::{Duration, Instant};
use syncro_protocol::{Mode, Telemetry};

/// 200 Hz
const TICK_MS: u64 = 5;
/// Covers damper decay (3/2 ms taus), 60 ms assist seat, 50 ms recenter timeout
const SETTLE: Duration = Duration::from_millis(100);
/// Twice `PREEMPT_DWELL_MIN` (0.2 s)
const LEARN: Duration = Duration::from_millis(400);

const SPLIT_OD: Combo = Combo {
    range_high: false,
    split_od: true,
};

/// Entry click at y=0.6 linked to `for_gear` (0 = unlinked), gear-1 pocket at 0.85
fn entry_pocket(for_gear: i8) -> [Detent; 2] {
    [
        Detent {
            strength: 0.35,
            half_width: 0.15,
            for_gear,
            ..Detent::click(v(0.0, 0.6))
        },
        pocket(0.0, 0.85, 1),
    ]
}

fn pocket_leg(x: f32, top: i8, bot: i8) -> Lane {
    Lane {
        half_width: 0.05,
        priority: 1,
        ..Lane::new(v(x, -1.0), v(x, 1.0))
            .with_detents(&[pocket(x, -0.85, bot), pocket(x, 0.85, top)])
    }
}

fn h4() -> Region {
    Region::gate(&[pocket_leg(-1.0, 1, 2), crossbar(), pocket_leg(1.0, 3, 4)])
}

/// Clean sample for ratio learner, clutch engaged at full throttle
fn loaded(gear: i8, speed: u16, rpm: u16) -> Telemetry {
    Telemetry {
        throttle: 255,
        speed_kmh: speed as f32,
        rpm,
        ..live(gear)
    }
}

fn preempt_cfg() -> ChannelConfig {
    ChannelConfig {
        recenter_k: RECENTER_K,
        recenter_timeout: ms(10_000), // reactive path off
        grind_press: ms(50),
        grind_preempt: 0.02,
        ..cfg(Region::from_lane(vlane().with_detents(&entry_pocket(0))))
    }
}

fn truck_pocket3() -> Region {
    vslot().with_detents(&[pocket(0.0, -0.6, 3)])
}

/// Pocket 3 maps to gear 3 direct, gear 4 split
fn split_truck() -> Shifter {
    let mut explicit = ChannelConfig::default().explicit;
    explicit.input[2][0] = Some(3);
    explicit.input[2][1] = Some(4);
    shifter(
        Mode::Truck,
        ChannelConfig {
            recenter_k: 1.0,
            explicit,
            ..cfg(truck_pocket3())
        },
    )
}

/// Manual clock, one `TICK_MS` per update
struct Ticks {
    t0: Instant,
    ms: u64,
}

impl Ticks {
    fn new() -> Self {
        Ticks {
            t0: Instant::now(),
            ms: 0,
        }
    }

    fn run_at(
        &mut self,
        s: &mut Shifter,
        x: f32,
        y: f32,
        te: &Telemetry,
        dur: Duration,
    ) -> Vec<Outcome> {
        (0..dur.as_millis() as u64 / TICK_MS)
            .map(|_| {
                self.ms += TICK_MS;
                s.update(x, y, Some(te), self.t0 + ms(self.ms))
            })
            .collect()
    }

    fn run(&mut self, s: &mut Shifter, y: f32, te: &Telemetry, dur: Duration) -> Vec<Outcome> {
        self.run_at(s, 0.0, y, te, dur)
    }

    fn settle(&mut self, s: &mut Shifter, y: f32, te: &Telemetry) -> Outcome {
        self.run(s, y, te, SETTLE).pop().unwrap()
    }

    /// Gear 1 learns 100 rpm/kmh, gear 2 cruises at 100 km/h where gear 1
    /// predicts 10000 rpm against 7000, 30% slip
    fn learn_g1_cruise_g2(&mut self, s: &mut Shifter) {
        self.run(s, 0.0, &loaded(1, 40, 4000), LEARN);
        self.run(s, 0.0, &loaded(2, 100, 7000), LEARN);
    }
}

/// Pending combo freezes mismatch and suppresses seated gear
fn flip_holds(
    s: &mut Shifter,
    tk: &mut Ticks,
    y: f32,
    te: &Telemetry,
    grinding: impl Fn(&Outcome) -> bool,
) {
    let before = tk.run(s, y, te, ms(TICK_MS));
    assert!(grinding(&before[0]), "grinding before flip");
    s.set_combo(SPLIT_OD);
    for o in tk.run(s, y, te, SETTLE) {
        assert!(grinding(&o), "flip cancelled grind");
    }
}

#[test]
fn mismatch_recenter_spring() {
    let cfg = ChannelConfig {
        recenter_k: RECENTER_K,
        recenter_timeout: ms(50),
        channel: Region::gate(&[
            pocket_leg(0.0, 1, 2),
            Lane {
                half_width: 0.2,
                priority: 0,
                open_ends: true, // cap would punch through leg walls
                ..Lane::new(v(0.0, 0.0), v(1.0, 0.0))
            },
            pocket_leg(1.0, 3, 4),
        ])
        .with_center_spring(RECENTER_K),
        ..ChannelConfig::default()
    };
    let mut s = shifter(Mode::HPattern, cfg);
    let t = Instant::now();
    let g1 = Some(&live(1));
    let wrong = Some(&live(3));

    let o = s.update(0.0, 0.95, g1, t);
    assert_eq!(o.gear, 1, "top pocket");
    assert!(recenter(&o).abs() < 1e-9, "agreement: off");
    let o = s.update(0.0, 0.95, wrong, t);
    assert!(recenter(&o).abs() < 1e-9, "grace window: off");
    let o = s.update(0.0, 0.95, wrong, t + ms(60));
    assert!((recenter(&o) - RECENTER_K).abs() < 1e-6, "mismatch: on");
    let o = s.update(0.0, 0.95, g1, t + ms(70));
    assert!(recenter(&o).abs() < 1e-9, "agreement restored: off");
}

#[test]
fn grind_shove_turbo() {
    // Shove is grind_frac 0.5 x buzz 50-100% x pocket depth^2 0.444
    // y=0.95 bounds force.y to [-0.22, -0.11]
    let cfg = ChannelConfig {
        recenter_k: RECENTER_K,
        recenter_timeout: ms(50),
        grind_frac: 0.5,
        grind_hz: 25.0,
        grind_press: ms(50),
        channel: Region::from_lane(vlane().with_detents(&[
            pocket(0.0, 0.85, 1),
            // Structural click in shove path
            Detent {
                keep_on_recenter: true,
                ..pocket(0.0, 0.9, 0)
            },
        ])),
        ..ChannelConfig::default()
    };
    let mut s = shifter(Mode::HPattern, cfg);
    let t = Instant::now();
    let wrong = Some(&live(3));

    assert_eq!(s.update(0.0, 0.95, Some(&live(1)), t).gear, 1, "agreement");
    assert_eq!(s.update(0.0, 0.95, wrong, t).gear, 1, "grace window");
    // Mismatch held = t - 50 ms, button flips every 50 ms
    for (at, gear) in [(60, 0), (120, 1)] {
        let o = s.update(0.0, 0.95, wrong, t + ms(at));
        assert_eq!(o.gear, gear, "turbo at {at} ms");
        let fy = o.force.y;
        assert!((-0.24..-0.09).contains(&fy), "shove at {at} ms: {fy}");
    }
    assert_eq!(
        s.update(0.0, 0.95, wrong, t + ms(170)).gear,
        0,
        "turbo at 170 ms"
    );

    // Ejected into entry click window, latch holds every detent off
    s.update(0.0, 0.8, wrong, t + ms(200));
    let o = s.update(0.0, 0.8, wrong, t + ms(230));
    assert_eq!(o.gear, 0, "ejected: neutral");
    assert!(o.force.y.abs() < 0.05, "latched: click off: {}", o.force.y);

    let neutral = Some(&live(0));
    s.update(0.0, 0.8, neutral, t + ms(240));
    let o = s.update(0.0, 0.8, neutral, t + ms(270));
    assert!(
        o.force.y.abs() > 0.05,
        "agreement: detents back: {}",
        o.force.y
    );
}

#[test]
fn preempt_deny_turbo() {
    let cfg = preempt_cfg();
    let turbo = 2 * cfg.grind_press; // one release + one re-press
    let cruise = loaded(2, 100, 7000);
    let mut s = shifter(Mode::HPattern, cfg);
    let mut tk = Ticks::new();
    tk.learn_g1_cruise_g2(&mut s);

    let o = tk.settle(&mut s, 0.78, &cruise);
    assert_eq!(o.gear, 0, "short of pocket");
    assert!(
        o.force.y < 0.0,
        "denied entry: click resists: {}",
        o.force.y
    );

    tk.settle(&mut s, 0.95, &cruise);
    let seat = tk.run(&mut s, 0.95, &cruise, turbo);
    assert!(seat.iter().any(|o| o.gear == 0), "denied seat: released");
    assert!(seat.iter().any(|o| o.gear == 1), "denied seat: re-pressed");
    assert!(seat.iter().all(|o| o.force.y < 0.0), "shove to center");

    // At 60 km/h gear 1 predicts 6000 rpm, 5950 inside release
    let matched = loaded(2, 60, 5950);
    tk.settle(&mut s, 0.95, &matched);
    let held = tk.run(&mut s, 0.95, &matched, turbo);
    assert!(
        held.iter().all(|o| o.gear == 1),
        "rev-matched: const button"
    );

    let o = tk.settle(&mut s, 0.95, &loaded(1, 60, 6000));
    assert_eq!(o.gear, 1);
    assert!(o.force.y > 0.0, "accepted: pocket holds: {}", o.force.y);

    // Gear 1 never measured, ratio estimated from gear 2
    let mut s = shifter(Mode::HPattern, cfg);
    let mut tk = Ticks::new();
    tk.run(&mut s, 0.0, &cruise, LEARN);
    tk.settle(&mut s, 0.95, &cruise);
    let held = tk.run(&mut s, 0.95, &cruise, turbo);
    assert!(held.iter().all(|o| o.gear == 1), "unlearned ratio: no deny");
}

#[test]
fn seq_lever_no_preempt() {
    // Deny requires recenter_k, 0 in every sequential preset
    let cfg = ChannelConfig {
        recenter_k: 0.0,
        channel: Region::from_lane(vlane().with_detents(&[pocket(0.0, 0.85, 1)])),
        ..preempt_cfg()
    };
    let cruise = loaded(2, 100, 7000);
    let mut s = shifter(Mode::HPattern, cfg);
    let mut tk = Ticks::new();
    tk.learn_g1_cruise_g2(&mut s);
    tk.settle(&mut s, 0.95, &cruise);
    for o in tk.run(&mut s, 0.95, &cruise, 2 * cfg.grind_press) {
        assert_eq!(o.gear, 1, "no turbo");
        assert!(o.force.y > 0.0, "pocket holds: {}", o.force.y);
    }
}

#[test]
fn range_flip_force_const() {
    // Seated pocket entry click uses applied combo, pocket 1 maps gear 1
    // low range and gear 2 high, cell index = split | range << 1
    let mut explicit = ChannelConfig::default().explicit;
    explicit.input[0][0] = Some(1);
    explicit.input[0][2] = Some(2);
    let cfg = ChannelConfig {
        recenter_k: RECENTER_K,
        recenter_timeout: ms(10_000), // reactive path off
        grind_preempt: 0.02,
        entry_chatter: 0.0,
        explicit,
        ..cfg(vslot().with_detents(&entry_pocket(1)))
    };
    let mut s = shifter(Mode::Truck, cfg);
    let mut tk = Ticks::new();
    tk.learn_g1_cruise_g2(&mut s); // gear 1 = 100 rpm/kmh, gear 2 = 70
    // Gear 2 at 40 km/h predicts 2800 rpm against 4000
    // 43% slip saturates entry resistance
    let cruise = loaded(1, 40, 4000);
    // Past pocket click 0.85, inside widened entry window 0.30..0.90
    let probe = 0.88;
    let before = tk.settle(&mut s, probe, &cruise);
    assert_eq!(before.gear, 1, "seated");

    s.set_combo(Combo {
        range_high: true,
        split_od: false,
    });
    for o in tk.run(&mut s, probe, &cruise, SETTLE) {
        assert_eq!(o.gear, 1, "flip held pocket");
        assert!(
            (o.force.y - before.force.y).abs() < 0.01,
            "seated force {} -> {}",
            before.force.y,
            o.force.y
        );
    }
}

#[test]
fn split_flip_holds_recenter() {
    // Host refuses with stick in pocket 3
    let mut s = shifter(
        Mode::Truck,
        ChannelConfig {
            recenter_k: 1.0,
            recenter_timeout: ms(50),
            ..cfg(truck_pocket3())
        },
    );
    let mut tk = Ticks::new();
    tk.settle(&mut s, -0.8, &driving(0));
    flip_holds(&mut s, &mut tk, -0.8, &driving(0), |o| recenter(o) > 0.0);
}

#[test]
fn split_flip_holds_preempt() {
    let mut s = shifter(
        Mode::Truck,
        ChannelConfig {
            channel: vslot().with_detents(&entry_pocket(0)),
            ..preempt_cfg()
        },
    );
    let mut tk = Ticks::new();
    let cruise = loaded(2, 100, 7000);
    tk.learn_g1_cruise_g2(&mut s);
    tk.settle(&mut s, 0.95, &cruise);
    flip_holds(&mut s, &mut tk, 0.95, &cruise, |o| o.force.y < 0.0);
}

#[test]
fn split_kick_pulse() {
    // Confirm kick is perp to throw, X on vertical slot
    let mut s = split_truck();
    let mut tk = Ticks::new();
    let o = tk.settle(&mut s, -0.8, &driving(3));
    assert!(o.force.x.abs() < 0.01, "settled: {}", o.force.x);

    s.set_combo(SPLIT_OD);
    for o in tk.run(&mut s, -0.8, &driving(3), SETTLE) {
        assert!(o.force.x.abs() < 0.01, "pending: {}", o.force.x);
    }

    // `SPLIT_KICK_DUR` = 35 ms
    let pulse = tk.run(&mut s, -0.8, &driving(4), ms(35));
    let peak = pulse.iter().map(|o| o.force.x.abs()).fold(0.0, f32::max);
    assert!(peak > 0.1, "confirm kick: {peak}");
    let o = tk.settle(&mut s, -0.8, &driving(4));
    assert!(o.force.x.abs() < 0.01, "kick decayed: {}", o.force.x);
}

#[test]
fn pocket_move_no_kick() {
    let mut s = split_truck();
    let mut tk = Ticks::new();
    s.set_combo(SPLIT_OD);
    tk.settle(&mut s, 0.0, &driving(0));
    for o in tk.run(&mut s, -0.8, &driving(4), SETTLE) {
        assert!(o.force.x.abs() < 0.01, "pocket move kicked: {}", o.force.x);
    }
}

#[test]
fn assist_window_masks_gate() {
    let redline = Telemetry {
        speed_kmh: 100.0,
        rpm_percent: 95,
        ..live(0)
    };
    let cfg = ChannelConfig {
        assist_enabled: true,
        ..cfg(h4())
    };
    // Seat 2, exit near redline (window 2->3), poke pocket 4 for 20 ms
    // Poke stays inside 60 ms seat confirm that would close window
    let poke = |cfg: ChannelConfig| {
        let mut s = shifter(Mode::HPattern, cfg);
        let mut tk = Ticks::new();
        let seated = tk.run_at(&mut s, -1.0, -0.85, &redline, SETTLE);
        assert_eq!(seated.last().unwrap().gear, 2);
        tk.run_at(&mut s, 0.0, 0.0, &redline, ms(TICK_MS));
        tk.run_at(&mut s, 1.0, -0.85, &redline, ms(20))
            .pop()
            .unwrap()
    };
    let o = poke(cfg);
    assert_eq!(o.gear, 0, "window open: neutral");
    assert!(o.force.y > 0.0, "walled toward path: {:?}", o.force);
    let o = poke(ChannelConfig {
        assist_enabled: false,
        ..cfg
    });
    assert_eq!(o.gear, 4, "assist off: engages");
}

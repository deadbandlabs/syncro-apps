use super::*;

/// 20 ms assist tick
const DT: f32 = 0.02;
const TICK: Duration = Duration::from_millis(20);
const TIMEOUT: Duration = Duration::from_millis(300);
/// Ticks to fill [`ASSIST_SEAT_MS`], first records pocket then adds `DT`
const SEAT_TICKS: usize = (ASSIST_SEAT_MS / (DT * 1000.0)) as usize + 1;

fn at(speed: f32, frac: f32) -> Telemetry {
    Telemetry {
        speed_kmh: speed,
        rpm_percent: (frac * 100.0).round() as u8,
        running: true,
        ..Default::default()
    }
}

struct Rig {
    a: ShiftAssist,
    now: Instant,
}

impl Rig {
    fn new() -> Self {
        Rig {
            a: ShiftAssist::default(),
            now: Instant::now(),
        }
    }

    fn tick(&mut self, gear: i8, t: &Telemetry) -> Option<(i8, i8)> {
        let out = self.a.update(gear, Some(t), DT, self.now, TIMEOUT);
        self.now += TICK;
        out
    }

    /// Constant speed counts as accelerating at trend 0
    fn seat(&mut self, gear: i8, t: &Telemetry) {
        for _ in 0..SEAT_TICKS {
            assert_eq!(self.tick(gear, t), None, "seated: no window");
        }
    }
}

/// `decel` steps speed by 2 * [`ASSIST_TREND_KMH`] for trend past threshold
fn exit(from: i8, frac: f32, brake: u8, decel: bool) -> Option<(i8, i8)> {
    let mut r = Rig::new();
    r.seat(from, &at(100.0, frac));
    let speed = if decel {
        100.0 + 2.0 * ASSIST_TREND_KMH
    } else {
        100.0
    };
    r.tick(
        0,
        &Telemetry {
            brake,
            ..at(speed, frac)
        },
    )
}

#[test]
fn seat_confirm_arms() {
    let up = RPM_FRAC_UP + 0.01;
    let mut r = Rig::new();
    for _ in 0..SEAT_TICKS - 1 {
        r.tick(2, &at(100.0, up));
    }
    assert_eq!(r.tick(0, &at(100.0, up)), None, "unconfirmed seat: no arm");
    assert_eq!(r.a.settled, 0, "unconfirmed seat: settled 0");

    r.seat(2, &at(100.0, up));
    assert_eq!(
        r.tick(0, &at(100.0, up)),
        Some((2, 3)),
        "confirmed exit arms"
    );
}

#[test]
fn direction_thresholds() {
    let up = RPM_FRAC_UP + 0.01;
    let band = RPM_FRAC_UP - 0.01; // early-upshift rescue band
    let low = RPM_FRAC_LO - 0.01;
    assert_eq!(
        exit(3, up, 0, false),
        Some((3, 4)),
        "above UP, accelerating"
    );
    assert_eq!(exit(3, up, 0, true), Some((3, 2)), "above UP, decelerating");
    assert_eq!(exit(3, band, 0, false), Some((3, 4)), "band, off brake");
    assert_eq!(
        exit(3, band, ASSIST_BRAKE_ON - 1, false),
        Some((3, 4)),
        "band, brake below veto"
    );
    assert_eq!(
        exit(3, band, ASSIST_BRAKE_ON, false),
        Some((3, 2)),
        "band, brake vetoes"
    );
    assert_eq!(exit(3, band, 0, true), Some((3, 2)), "band, decelerating");
    assert_eq!(exit(3, low, 0, false), Some((3, 2)), "below LO");
    assert_eq!(exit(1, low, 0, false), None, "1->N has no corridor");
}

#[test]
fn window_expires_timeout() {
    let up = at(100.0, RPM_FRAC_UP + 0.01);
    let mut r = Rig::new();
    r.seat(2, &up);
    let t0 = r.now;
    assert_eq!(r.tick(0, &up), Some((2, 3)));
    while r.now < t0 + TIMEOUT {
        assert_eq!(r.tick(0, &up), Some((2, 3)), "held inside timeout");
    }
    assert_eq!(r.tick(0, &up), None, "expired at timeout");
    assert_eq!(r.tick(0, &up), None, "no re-arm without new seat");
}

#[test]
fn latch_holds_to_landing() {
    // Pair fixed at arm, telemetry now below
    let mut r = Rig::new();
    r.seat(2, &at(100.0, RPM_FRAC_UP + 0.01));
    assert_eq!(r.tick(0, &at(100.0, RPM_FRAC_UP + 0.01)), Some((2, 3)));
    let down = Telemetry {
        brake: ASSIST_BRAKE_ON,
        ..at(40.0, RPM_FRAC_LO - 0.01)
    };
    assert_eq!(r.tick(5, &down), Some((2, 3)), "clip ignored");
    assert_eq!(r.tick(0, &down), Some((2, 3)), "still up");
    for _ in 0..SEAT_TICKS - 1 {
        assert_eq!(r.tick(3, &down), Some((2, 3)), "landing not yet confirmed");
    }
    assert_eq!(r.tick(3, &down), None, "confirmed landing releases");
}

#[test]
fn clutch_freezes_direction() {
    // Exit-tick sag inverts the direction
    let clutched = |t: Telemetry| Telemetry {
        clutch: ASSIST_CLUTCH_ON,
        ..t
    };
    let mut r = Rig::new();
    r.seat(4, &at(100.0, RPM_FRAC_UP + 0.01));
    r.tick(4, &clutched(at(100.0, RPM_FRAC_UP + 0.01)));
    assert!(r.a.frozen.is_some(), "press freezes");
    r.tick(4, &clutched(at(90.0, RPM_FRAC_LO - 0.01)));
    assert_eq!(
        r.tick(0, &clutched(at(90.0, RPM_FRAC_LO - 0.01))),
        Some((4, 5)),
        "sagged exit: frozen direction kept"
    );

    // Brake excluded from freeze
    let mut r = Rig::new();
    r.seat(3, &at(100.0, RPM_FRAC_UP - 0.01));
    r.tick(3, &clutched(at(100.0, RPM_FRAC_UP - 0.01)));
    let braking = Telemetry {
        brake: ASSIST_BRAKE_ON,
        ..clutched(at(100.0, RPM_FRAC_UP - 0.01))
    };
    assert_eq!(r.tick(0, &braking), Some((3, 2)), "brake vetoes rescue");
}

#[test]
fn pegged_clutch_no_freeze() {
    // Clutch from start is not a live clutch
    let pegged = |frac: f32| Telemetry {
        clutch: u8::MAX,
        ..at(100.0, frac)
    };
    let mut r = Rig::new();
    r.seat(4, &pegged(RPM_FRAC_UP + 0.01));
    assert!(!r.a.clutch_live && r.a.frozen.is_none());
    assert_eq!(r.tick(0, &pegged(RPM_FRAC_LO - 0.01)), Some((4, 3)));
}

#[test]
fn freeze_expires() {
    let clutch_held = |frac: f32| Telemetry {
        clutch: ASSIST_CLUTCH_ON,
        ..at(100.0, frac)
    };
    let max_ticks = (ASSIST_FREEZE_MAX_MS / (DT * 1000.0)) as usize;
    let mut r = Rig::new();
    r.seat(4, &at(100.0, RPM_FRAC_UP + 0.01));
    r.tick(4, &clutch_held(RPM_FRAC_UP + 0.01));
    for _ in 1..max_ticks {
        r.tick(4, &clutch_held(RPM_FRAC_LO - 0.01));
    }
    assert!(r.a.frozen.is_some(), "freeze holds up to the max age");
    r.tick(4, &clutch_held(RPM_FRAC_LO - 0.01));
    assert!(r.a.frozen.is_none(), "freeze expires past the max age");
    assert_eq!(
        r.tick(0, &clutch_held(RPM_FRAC_LO - 0.01)),
        Some((4, 3)),
        "freeze gone: live inputs"
    );
}

#[test]
fn stopped_game_resets() {
    let up = at(100.0, RPM_FRAC_UP + 0.01);
    let mut r = Rig::new();
    r.seat(2, &up);
    assert_eq!(r.tick(0, &up), Some((2, 3)));
    let stopped = Telemetry {
        running: false,
        ..up
    };
    assert_eq!(r.tick(0, &stopped), None, "window dropped");
    assert!(!r.a.clutch_live && r.a.settled == 0, "state reset");
}

const MARGIN: f32 = 0.02;
const SPEED_MIN: f32 = 10.0;
/// Exact binary below learner dt cap, dwell sums stay exact
const LEARN_DT: f32 = 0.0625;

/// Gear 1 at 100 rpm per km/h
fn learned_g1(n: usize) -> GearRatios {
    let mut r = GearRatios::new();
    let t = Telemetry {
        gear: 1,
        throttle: u8::MAX,
        speed_kmh: 40.0,
        rpm: 4000,
        running: true,
        ..Default::default()
    };
    for _ in 0..n {
        r.observe(&t, LEARN_DT);
    }
    r
}

fn confident() -> GearRatios {
    learned_g1((PREEMPT_DWELL_MIN / LEARN_DT).ceil() as usize)
}

/// Gear 2 at 100 km/h, gear 1 predicts 10000 rpm
fn cruise(slip: f32) -> Telemetry {
    Telemetry {
        gear: 2,
        throttle: u8::MAX,
        speed_kmh: 100.0,
        rpm: (10000.0 * (1.0 - slip)).round() as u16,
        running: true,
        ..Default::default()
    }
}

fn deny(r: &GearRatios, t: &Telemetry) -> PreemptDeny {
    let mut d = PreemptDeny::default();
    d.update(r, Some(t), MARGIN, SPEED_MIN);
    d
}

#[test]
fn deny_hysteresis() {
    let r = confident();
    let past = MARGIN + 0.001;
    let dead_band = MARGIN * (1.0 + PREEMPT_RELEASE_FRAC) / 2.0;
    let released = MARGIN * PREEMPT_RELEASE_FRAC - 0.001;

    let mut d = PreemptDeny::default();
    d.update(&r, Some(&cruise(dead_band)), MARGIN, SPEED_MIN);
    assert!(!d.denied(1), "dead band never starts a deny");
    d.update(&r, Some(&cruise(past)), MARGIN, SPEED_MIN);
    assert!(d.denied(1), "slip past margin denies");
    assert!((d.slip_frac(1) - past).abs() < 1e-3, "slip exported");
    d.update(&r, Some(&cruise(dead_band)), MARGIN, SPEED_MIN);
    assert!(d.denied(1), "dead band: deny held");
    d.update(&r, Some(&cruise(released)), MARGIN, SPEED_MIN);
    assert!(!d.denied(1), "below release fraction: re-allowed");
}

fn after(r: &GearRatios, t: &Telemetry) -> PreemptDeny {
    let mut d = deny(r, &cruise(0.3));
    assert!(d.denied(1), "baseline: 30% slip denies");
    d.update(r, Some(t), MARGIN, SPEED_MIN);
    d
}

#[test]
fn deny_lifts() {
    let r = confident();
    let big = cruise(0.3);
    let clutch = |c: u8| Telemetry { clutch: c, ..big };
    assert!(
        after(&r, &clutch(CLUTCH_ENGAGED_MAX)).denied(1),
        "clutch at max: engaged"
    );
    assert!(
        !after(&r, &clutch(CLUTCH_ENGAGED_MAX + 1)).denied(1),
        "clutched: lifted"
    );

    // 30% slip at speed floor and below
    let slow = |speed: f32| Telemetry {
        speed_kmh: speed,
        rpm: (100.0 * speed * 0.7).round() as u16,
        ..big
    };
    assert!(after(&r, &slow(SPEED_MIN)).denied(1), "at speed floor");
    assert!(
        !after(&r, &slow(SPEED_MIN - 0.5)).denied(1),
        "below speed floor"
    );

    assert!(
        !after(&r, &Telemetry { gear: 1, ..big }).denied(1),
        "host engaged"
    );
    let mut d = after(&r, &big);
    d.update(&r, Some(&big), 0.0, SPEED_MIN);
    assert!(!d.denied(1), "margin 0 = off");

    let mut d = after(&r, &big);
    d.seat(1, false, Instant::now());
    d.update(
        &r,
        Some(&Telemetry {
            running: false,
            ..big
        }),
        MARGIN,
        SPEED_MIN,
    );
    assert!(!d.denied(1) && d.seated.is_none(), "stopped game clears");
    let mut d = after(&r, &big);
    d.update(&r, None, MARGIN, SPEED_MIN);
    assert!(!d.denied(1), "no telemetry clears");
}

#[test]
fn deny_needs_dwell() {
    let n = (PREEMPT_DWELL_MIN / LEARN_DT).ceil() as usize;
    let d = deny(&learned_g1(n - 1), &cruise(0.3));
    assert!(!d.denied(1), "one sample short: no deny");
    assert!(d.slip_frac(1) > MARGIN, "slip exported");
    let d = deny(&learned_g1(n), &cruise(0.3));
    assert!(d.denied(1), "dwell met: deny");
    assert!(
        d.slip_frac(3) > MARGIN && !d.denied(3),
        "unlearned gear 3: slip exported, not denied"
    );
}

#[test]
fn seat_hold_latch() {
    let r = confident();
    let t0 = Instant::now();
    let mut d = deny(&r, &cruise(0.3));

    assert_eq!(
        d.seat(1, false, t0),
        Some(Duration::ZERO),
        "denied seat starts"
    );
    let held = d.seat(1, false, t0 + TICK);
    assert_eq!(held, Some(TICK), "held time grows");
    assert_eq!(
        d.seated_for(t0 + 2 * TICK),
        Some(2 * TICK),
        "read-only view"
    );
    assert!(d.holding());

    assert_eq!(d.seat(0, false, t0 + 2 * TICK), None);
    assert!(d.holding(), "out of pocket, short of connector");
    d.seat(0, true, t0 + 3 * TICK);
    assert!(!d.holding(), "connector releases");

    d.seat(1, false, t0 + 4 * TICK);
    d.update(&r, Some(&cruise(0.0)), MARGIN, SPEED_MIN);
    assert_eq!(
        d.seat(1, false, t0 + 5 * TICK),
        None,
        "re-allowed: no grind"
    );
    assert!(!d.holding(), "valid seat releases");
}

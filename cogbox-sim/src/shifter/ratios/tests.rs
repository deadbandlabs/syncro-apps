use super::*;

/// Exact in binary below [`MAX_DT`], dwell and outlier clocks stay exact
const DT: f32 = 0.0625;

fn sample(gear: i8, speed: f32, rpm: u16) -> Telemetry {
    Telemetry {
        gear,
        throttle: u8::MAX,
        speed_kmh: speed,
        rpm,
        running: true,
        ..Default::default()
    }
}

/// One sample seeds a new car learner
fn takes(t: Telemetry) -> bool {
    let mut r = GearRatios::new();
    r.observe(&t, DT);
    r.measured(t.gear).is_some()
}

#[test]
fn learn_guess() {
    let mut r = GearRatios::new();
    assert_eq!(r.ratio(3), None, "nothing observed: no guess");
    for _ in 0..16 {
        r.observe(&sample(2, 80.0, 4000), DT);
        r.observe(&sample(4, 160.0, 4000), DT);
    }
    assert_eq!(
        r.measured(2),
        Some((50.0, 1.0)),
        "g2: ratio, dwell = 16 x DT"
    );
    assert_eq!(r.measured(4).map(|m| m.0), Some(25.0));
    assert!(r.measured(3).is_none(), "g3 never observed");
    // Guess step (25/50)^(1/2) per gear from nearest measured
    let g3 = r.ratio(3).expect("g3 guessed from adjacent gears");
    assert!((g3 - 50.0 * 0.5f32.sqrt()).abs() < 1e-3, "g3 guess: {g3}");
    assert_eq!(r.predict_rpm(4, 100.0), Some(2500.0));
}

#[test]
fn sample_gate() {
    let ok = sample(3, 50.0, 4000);
    assert!(takes(ok), "clean sample");
    assert!(
        takes(Telemetry {
            clutch: CLUTCH_ENGAGED_MAX,
            ..ok
        }),
        "clutch at engaged max"
    );
    assert!(
        !takes(Telemetry {
            clutch: CLUTCH_ENGAGED_MAX + 1,
            ..ok
        }),
        "clutch slipping"
    );
    assert!(
        takes(Telemetry {
            throttle: ON_THROTTLE_MIN,
            ..ok
        }),
        "light throttle"
    );
    assert!(
        !takes(Telemetry {
            throttle: ON_THROTTLE_MIN - 1,
            ..ok
        }),
        "coasting"
    );
    assert!(
        takes(Telemetry {
            speed_kmh: SPEED_FLOOR,
            ..ok
        }),
        "at speed floor"
    );
    assert!(
        !takes(Telemetry {
            speed_kmh: SPEED_FLOOR - 0.5,
            ..ok
        }),
        "below speed floor"
    );
    assert!(!takes(Telemetry { rpm: 0, ..ok }), "no rpm");
    assert!(
        !takes(Telemetry {
            running: false,
            ..ok
        }),
        "stopped"
    );
    assert!(!takes(Telemetry { paused: true, ..ok }), "paused");
    assert!(
        takes(Telemetry {
            gear: MAX_GEARS as i8,
            ..ok
        }),
        "top extended gear"
    );
    let mut r = GearRatios::new();
    r.observe(
        &Telemetry {
            gear: MAX_GEARS as i8 + 1,
            ..ok
        },
        DT,
    );
    assert!(
        r.ratio(MAX_GEARS as i8 + 1).is_none(),
        "past ceiling: unpredictable"
    );
    assert!(r.ratio(1).is_none(), "past ceiling sample recorded nothing");
}

#[test]
fn outlier_band() {
    let mut r = GearRatios::new();
    r.observe(&sample(3, 50.0, 4000), DT); // seed 80 rpm per km/h
    let inside = (4000.0 * (1.0 + OUTLIER_FRAC - 0.01)) as u16;
    let outside = (4000.0 * (1.0 + OUTLIER_FRAC + 0.01)) as u16;
    r.observe(&sample(3, 50.0, outside), DT);
    assert_eq!(
        r.measured(3),
        Some((80.0, DT)),
        "outlier rejected, no dwell"
    );
    r.observe(&sample(3, 50.0, inside), DT);
    let (est, dwell) = r.measured(3).unwrap();
    assert!(
        est > 80.0 && dwell == 2.0 * DT,
        "inside band: estimate {est}"
    );
}

#[test]
fn outliers_reseed() {
    // Outlier seed rejects true samples until RESEED_OUTLIER_S
    let n = (RESEED_OUTLIER_S / DT) as usize;
    let mut r = GearRatios::new();
    r.observe(&sample(3, 50.0, 6000), DT); // seed 120
    for _ in 0..n - 1 {
        r.observe(&sample(3, 50.0, 4000), DT);
    }
    assert_eq!(
        r.measured(3),
        Some((120.0, DT)),
        "below reseed window: rejected"
    );
    r.observe(&sample(3, 50.0, 4000), DT);
    assert_eq!(
        r.measured(3),
        Some((80.0, DT)),
        "re-seeded, dwell restarted"
    );

    // Burst below reseed window, accepted sample clears outlier clock
    for _ in 0..n - 1 {
        r.observe(&sample(3, 50.0, 6000), DT);
    }
    r.observe(&sample(3, 50.0, 4000), DT);
    assert_eq!(r.measured(3), Some((80.0, 2.0 * DT)), "burst never biased");
    assert_eq!(
        r.gears[2].outlier_s, 0.0,
        "accepted sample clears the clock"
    );
}

#[test]
fn reset_holds_floor() {
    // Between truck and car speed floors
    let crawl = sample(3, (SPEED_FLOOR_TRUCK + SPEED_FLOOR) / 2.0, 1200);
    let mut r = GearRatios::range_split();
    r.observe(&crawl, DT);
    assert!(r.measured(3).is_some(), "truck floor admits a crawl");
    r.reset();
    assert!(r.measured(3).is_none(), "reset clears measurements");
    r.observe(&crawl, DT);
    assert!(r.measured(3).is_some(), "truck floor kept on reset");
    assert!(!takes(crawl), "car floor rejects a crawl");
}

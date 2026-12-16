use super::*;

const MAG: f32 = 0x4000 as f32 / 32767.0;

// rpm 4000 in wrap band outside both jitter zones, tone from pure `mix`
fn input(running: bool) -> EngineVibInput {
    EngineVibInput {
        running,
        paused: false,
        tele_stale: false,
        rpm: 4000,
        magnitude: MAG,
        direction: None,
        now_ms: 0,
        min_update_ms: 500,
        in_transit: false,
    }
}

fn at(rpm: u16, now_ms: u64) -> EngineVibInput {
    EngineVibInput {
        rpm,
        now_ms,
        ..input(true)
    }
}

#[test]
fn rpm_period() {
    assert_eq!(period_ms(800), 150);
    assert_eq!(period_ms(3000), 40);
    assert_eq!(period_ms(19000), 6); // integer division
    assert_eq!(period_ms(65535), 1);
    assert_eq!(period_ms(0), 0);
}

#[test]
fn freq_bounded() {
    // Wrapped band top ~68 Hz at extreme rpm
    for rpm in [8000u16, 10000, 15000, 19000] {
        let t = mix(rpm, MAG);
        let hz = 1000.0 / t.period_ms as f32;
        assert!(hz > 20.0 && hz < 70.0, "rpm {rpm} hz {hz}");
    }
}

fn gated_off() -> [(&'static str, EngineVibInput); 5] {
    let on = input(true);
    [
        (
            "magnitude 0",
            EngineVibInput {
                magnitude: 0.0,
                ..on
            },
        ),
        ("rpm 0", EngineVibInput { rpm: 0, ..on }),
        ("not running", input(false)),
        ("paused", EngineVibInput { paused: true, ..on }),
        (
            "stale",
            EngineVibInput {
                tele_stale: true,
                ..on
            },
        ),
    ]
}

#[test]
fn gates_stop_once() {
    for (case, i) in gated_off() {
        let mut s = EngineVib::default();
        assert_eq!(s.decide(&i), EngineVibCommand::Idle, "{case}");

        let mut s = EngineVib::default();
        s.decide(&input(true)); // Begin
        assert_eq!(s.decide(&i), EngineVibCommand::Stop, "{case}");
        assert_eq!(s.decide(&i), EngineVibCommand::Idle, "{case} repeat");
    }

    let mut s = EngineVib::default();
    let (EngineVibCommand::Begin { tone } | EngineVibCommand::Refresh { tone }) =
        s.decide(&input(true))
    else {
        panic!("no tone");
    };
    assert!((tone.magnitude - mix(4000, MAG).magnitude).abs() < 0.001);

    assert_eq!(mix(0, 2048.0 / 32767.0), Tone::default(), "mix rpm 0");
    assert_eq!(mix(3000, 0.0), Tone::default(), "mix magnitude 0");
}

#[test]
fn rate_limit() {
    let mut s = EngineVib::default();
    s.decide(&at(4000, 0)); // Begin
    assert!(matches!(s.decide(&at(4000, 0)), EngineVibCommand::Idle));

    let mut n_refresh: u32 = 0;
    let mut last_refresh_now: u64 = 0;
    for now in 1u64..=2000 {
        let rpm = (4000 + now) as u16;
        match s.decide(&at(rpm, now)) {
            EngineVibCommand::Refresh { tone } => {
                n_refresh += 1;
                assert!(now.saturating_sub(last_refresh_now) >= 500 || last_refresh_now == 0);
                last_refresh_now = now;
                assert!((tone.magnitude - mix(rpm, MAG).magnitude).abs() < 0.001);
            }
            EngineVibCommand::Idle => {}
            c => panic!("unexpected {c:?} at now={now}"),
        }
    }
    // 2000 ms at 500 ms cap, ~4 refreshes
    assert!((2..=5).contains(&n_refresh), "refreshes {n_refresh}");

    type Change = fn(EngineVibInput) -> EngineVibInput;
    let changes: [(&str, Change); 2] = [
        ("magnitude", |i| EngineVibInput {
            magnitude: 0x6000 as f32 / 32767.0,
            ..i
        }),
        ("direction", |i| EngineVibInput {
            direction: Some(0xC000),
            ..i
        }),
    ];
    for (case, change) in changes {
        let mut s = EngineVib::default();
        s.decide(&at(4000, 0)); // Begin
        let early = change(at(4000, 100));
        assert_eq!(
            s.decide(&early),
            EngineVibCommand::Idle,
            "{case} inside window"
        );
        let late = change(at(4000, 600));
        match s.decide(&late) {
            EngineVibCommand::Refresh { tone } => {
                assert_eq!(
                    tone.direction,
                    late.direction.unwrap_or(0),
                    "{case} direction"
                );
                let mag = mix(4000, late.magnitude).magnitude;
                assert!((tone.magnitude - mag).abs() < 0.001, "{case} magnitude");
            }
            c => panic!("{case}: Refresh expected, got {c:?}"),
        }
    }
}

#[test]
fn dir_hold() {
    // Connector input has no owning lane, direction None
    let mut s = EngineVib::default();
    let i = EngineVibInput {
        direction: Some(0xC000),
        ..input(true)
    };
    s.decide(&i); // Begin
    let neutral = EngineVibInput {
        direction: None,
        now_ms: 600,
        ..input(true)
    };
    assert_eq!(s.decide(&neutral), EngineVibCommand::Idle);
    s.decide(&EngineVibInput {
        paused: true,
        now_ms: 700,
        ..input(true)
    }); // Stop
    match s.decide(&EngineVibInput {
        direction: None,
        now_ms: 800,
        ..input(true)
    }) {
        EngineVibCommand::Begin { tone } => assert_eq!(tone.direction, 0xC000),
        c => panic!("unexpected {c:?}"),
    }
}

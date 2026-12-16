use super::*;

const UNMAPPED: u16 = FUNCTION_INPUT_UNMAPPED;

fn codes_all(range_hi: u16, range_lo: u16, split_up: u16, split_down: u16) -> [u16; FN_INPUTS] {
    let mut c = [0u16; FN_INPUTS];
    c[0] = range_hi;
    c[1] = range_lo;
    c[2] = split_up;
    c[3] = split_down;
    c
}

fn tog(range_high: bool, split_od: bool) -> Combo {
    Combo {
        range_high,
        split_od,
    }
}

fn ms(n: u64) -> Duration {
    Duration::from_millis(n)
}

fn set_key(bitmap: &mut [u8; KEY_BITMAP_BYTES], code: u16, pressed: bool) {
    let byte = (code as usize) / 8;
    let bit = (code as usize) % 8;
    if pressed {
        bitmap[byte] |= 1 << bit;
    } else {
        bitmap[byte] &= !(1 << bit);
    }
}

/// One tick from new state with no edge history and low latch
fn once(bitmap: &[u8; KEY_BITMAP_BYTES], codes: &[u16; FN_INPUTS]) -> Combo {
    map_range_split(bitmap, codes, [false; 4], Combo::default()).0
}

fn step(
    bitmap: &[u8; KEY_BITMAP_BYTES],
    codes: &[u16; FN_INPUTS],
    prev: &mut [bool; 4],
    state: &mut Combo,
) -> Combo {
    let (t, cur) = map_range_split(bitmap, codes, *prev, *state);
    *prev = cur;
    *state = t;
    t
}

#[test]
fn level_tracks_held() {
    let mut bitmap = [0u8; KEY_BITMAP_BYTES];
    let codes = codes_all(10, UNMAPPED, 20, UNMAPPED);

    set_key(&mut bitmap, 10, true);
    set_key(&mut bitmap, 20, true);
    assert_eq!(once(&bitmap, &codes), tog(true, true));

    set_key(&mut bitmap, 10, false);
    set_key(&mut bitmap, 20, false);
    assert_eq!(once(&bitmap, &codes), tog(false, false));

    let all_pressed = [0xFFu8; KEY_BITMAP_BYTES];
    let unmapped = [UNMAPPED; FN_INPUTS];
    assert_eq!(once(&all_pressed, &unmapped), tog(false, false));
}

#[test]
fn latch_edges_only() {
    let mut bitmap = [0u8; KEY_BITMAP_BYTES];
    let codes = codes_all(10, 11, 20, 21);
    let (mut prev, mut state) = ([false; 4], Combo::default());

    set_key(&mut bitmap, 10, true);
    assert!(step(&bitmap, &codes, &mut prev, &mut state).range_high);
    for _ in 0..3 {
        assert!(
            step(&bitmap, &codes, &mut prev, &mut state).range_high,
            "held retrigger"
        );
    }

    set_key(&mut bitmap, 10, false);
    assert!(
        step(&bitmap, &codes, &mut prev, &mut state).range_high,
        "release drops latch"
    );

    set_key(&mut bitmap, 11, true);
    assert!(!step(&bitmap, &codes, &mut prev, &mut state).range_high);
    set_key(&mut bitmap, 11, false);
    step(&bitmap, &codes, &mut prev, &mut state);

    // Lo pressed with hi held, only lo edges so latch drops and stays down
    set_key(&mut bitmap, 10, true);
    assert!(step(&bitmap, &codes, &mut prev, &mut state).range_high);
    set_key(&mut bitmap, 11, true);
    assert!(!step(&bitmap, &codes, &mut prev, &mut state).range_high);
    for _ in 0..3 {
        assert!(
            !step(&bitmap, &codes, &mut prev, &mut state).range_high,
            "hi re-latched, lo held"
        );
    }
    set_key(&mut bitmap, 11, false);
    assert!(
        !step(&bitmap, &codes, &mut prev, &mut state).range_high,
        "hi re-latched, lo released"
    );

    set_key(&mut bitmap, 10, false);
    step(&bitmap, &codes, &mut prev, &mut state);
    set_key(&mut bitmap, 10, true);
    assert!(
        step(&bitmap, &codes, &mut prev, &mut state).range_high,
        "new hi press"
    );
}

#[test]
fn simultaneous_rise_low() {
    let mut bitmap = [0u8; KEY_BITMAP_BYTES];
    let codes = codes_all(10, 11, UNMAPPED, UNMAPPED);

    set_key(&mut bitmap, 10, true);
    set_key(&mut bitmap, 11, true);
    assert!(!once(&bitmap, &codes).range_high);
}

#[test]
fn unmapped_hi_pins_low() {
    let mut bitmap = [0u8; KEY_BITMAP_BYTES];
    let codes = codes_all(UNMAPPED, 11, UNMAPPED, UNMAPPED);

    set_key(&mut bitmap, 11, true);
    assert!(!once(&bitmap, &codes).range_high);
}

#[test]
fn axes_independent() {
    let mut bitmap = [0u8; KEY_BITMAP_BYTES];
    let codes = codes_all(10, 11, 20, UNMAPPED);
    let (mut prev, mut state) = ([false; 4], Combo::default());

    set_key(&mut bitmap, 10, true);
    set_key(&mut bitmap, 20, true);
    let t = step(&bitmap, &codes, &mut prev, &mut state);
    assert_eq!(t, tog(true, true));

    set_key(&mut bitmap, 10, false);
    set_key(&mut bitmap, 20, false);
    let t = step(&bitmap, &codes, &mut prev, &mut state);
    assert_eq!(t, tog(true, false));

    set_key(&mut bitmap, 11, true);
    let t = step(&bitmap, &codes, &mut prev, &mut state);
    assert_eq!(t, tog(false, false));
}

#[test]
fn latch_step_source() {
    let codes = codes_all(10, 11, UNMAPPED, UNMAPPED);
    let idle = [0u8; KEY_BITMAP_BYTES];
    let mut hi = idle;
    set_key(&mut hi, 10, true);
    let key = (1, Some(4));

    let mut rs = RangeSplitInput {
        state: tog(true, true),
        prev: [true, false, true, false],
        key: Some(key),
    };
    assert_eq!(rs.step(None), tog(false, false), "source gone");
    assert_eq!(rs.prev, [false; 4], "source gone edges");
    assert_eq!(rs.key, None, "source gone key");

    let mut rs = RangeSplitInput {
        state: tog(true, false),
        prev: [false; 4],
        key: Some(key),
    };
    assert_eq!(
        rs.step(Some((key, &idle, &codes))),
        tog(true, false),
        "same key"
    );
    assert_eq!(rs.prev, [false; 4], "same key edges");
    assert_eq!(rs.key, Some(key), "same key");

    // New event number on same role clears edge history, held hi rises
    let replug = (1, Some(9));
    let mut rs = RangeSplitInput {
        state: tog(false, false),
        prev: [true, false, false, false],
        key: Some(key),
    };
    assert!(rs.step(Some((replug, &hi, &codes))).range_high);
    assert!(rs.prev[0], "new key retrigger");
    assert_eq!(rs.key, Some(replug));
}

#[test]
fn non_truck_ignores_map() {
    let c = ChannelConfig {
        direct_gear_report: true,
        extended_gear_report: true,
        ..ChannelConfig::default()
    };
    let m = GearMap::new();
    let d = Combo::default();
    assert_eq!(gear_report(3, d, &m, &c, false), (3, false));
    assert_eq!(
        gear_report(BTN_SEQ_UP as i8, d, &m, &c, false),
        (BTN_SEQ_UP as i8, false)
    );
    // Truck uses both, unknown cell reports neutral
    assert_eq!(
        gear_report(3, d, &GearMap::range_split(), &c, true),
        (0, true)
    );
}

#[test]
fn gear_priority() {
    let mut ex = ExplicitTables::EMPTY;
    let d = Combo::default();
    let m = GearMap::new();
    ex.set_input(3, d, Some(7));
    assert_eq!(
        reported_gear(3, d, &m, &ex, true),
        7,
        "output unset: direct"
    );
    ex.set_output(3, d, Some(9));
    assert_eq!(reported_gear(3, d, &m, &ex, true), 9, "output over direct");
    ex.set_output(3, d, Some(GEAR_BLOCKED));
    assert_eq!(reported_gear(3, d, &m, &ex, true), 0, "blocked output");

    let m = GearMap::range_split();
    assert_eq!(reported_gear(3, d, &m, &ex, true), 0, "direct unknown");
    ex.set_input(3, d, Some(GEAR_BLOCKED));
    assert_eq!(reported_gear(3, d, &m, &ex, true), 0, "direct blocked");

    // Sequential codes have no gear-map slot
    let ex = ExplicitTables::EMPTY;
    let m = GearMap::new();
    for base in [3, -1, BTN_SEQ_UP as i8] {
        assert_eq!(
            reported_gear(base, d, &m, &ex, false),
            base,
            "identity {base}"
        );
    }
}

#[test]
fn report_state_slots() {
    let want = |position, [range_h, range_l, split_od, split_dir]: [bool; 4]| GearState {
        position,
        range_h,
        range_l,
        split_od,
        split_dir,
        ..Default::default()
    };
    let ext = |rep| build_report_state(rep, true, [false; 4]);
    let plain = |rep, m: [bool; 4]| build_report_state(rep, false, m);
    let (n, f, t) = (Position::Neutral, false, true);

    // Extended gears 19-22 on four modifier bits at neutral position
    assert_eq!(ext(19), want(n, [t, f, f, f]), "19");
    assert_eq!(ext(20), want(n, [f, t, f, f]), "20");
    assert_eq!(ext(21), want(n, [f, f, t, f]), "21");
    assert_eq!(ext(22), want(n, [f, f, f, t]), "22");
    // Past last slot there is no wire form
    let past = (MAX_GEAR_BUTTONS + EXTENDED_GEARS) as i8 + 1;
    assert_eq!(ext(past - 1), want(n, [f, f, f, t]), "last slot");
    assert_eq!(ext(past), want(n, [f; 4]), "past last slot");
    let top = MAX_GEAR_BUTTONS as u8;
    assert_eq!(
        ext(top as i8),
        want(Position::Gear(top), [f; 4]),
        "top button"
    );
    assert_eq!(ext(5), want(Position::Gear(5), [f; 4]), "extended 5");

    // Without extended, 19 has no button and modifiers pass through
    let gear5 = Position::Gear(5);
    assert_eq!(plain(19, [t, f, f, f]), want(n, [t, f, f, f]), "plain 19");
    assert_eq!(plain(5, [t, f, t, f]), want(gear5, [t, f, t, f]), "plain 5");
    assert_eq!(
        plain(-2, [f; 4]),
        want(Position::Reverse(2), [f; 4]),
        "reverse"
    );
    assert_eq!(plain(0, [t, f, f, f]), want(n, [t, f, f, f]), "neutral");

    let seq_up = GearState {
        seq_up: true,
        ..Default::default()
    };
    let seq_down = GearState {
        seq_down: true,
        ..Default::default()
    };
    assert_eq!(plain(BTN_SEQ_UP as i8, [f; 4]), seq_up, "seq up");
    assert_eq!(plain(BTN_SEQ_DOWN as i8, [f; 4]), seq_down, "seq down");
}

#[test]
fn hold_tracks_axes() {
    let cases = [
        (true, true, tog(true, false), [true, false, false, true]),
        (true, true, tog(false, true), [false, true, true, false]),
        (true, false, tog(false, true), [false, true, false, false]),
        (false, true, tog(true, false), [false, false, false, true]),
        (false, false, tog(true, true), [false; 4]),
    ];
    for (range_present, split_present, toggles, expected) in cases {
        assert_eq!(
            RangeSplitReport::default().report(
                range_present,
                split_present,
                false,
                0,
                toggles,
                Instant::now(),
            ),
            expected,
        );
    }
}

#[test]
fn axis_pulse() {
    // Hi-only axis uses first tick as baseline, each edge restarts pulse
    let t0 = Instant::now();
    let mut axis = AxisReport::default();
    assert_eq!(axis.report(true, 1, true, t0), [false, false]);
    let t1 = t0 + ms(1);
    assert_eq!(axis.report(true, 1, false, t1), [true, false]);
    let t2 = t1 + ms(90);
    assert_eq!(axis.report(true, 1, true, t2), [true, false]);
    assert_eq!(
        axis.report(true, 1, true, t1 + ms(100)),
        [true, false],
        "second edge restart",
    );
    assert_eq!(axis.report(true, 1, true, t2 + ms(100)), [false, false]);

    let mut axis = AxisReport::default();
    assert_eq!(axis.report(true, 2, false, t0), [false, false]);
    assert_eq!(axis.report(true, 2, true, t1), [true, false]);
    let t2 = t1 + ms(1);
    assert_eq!(axis.report(true, 2, false, t2), [false, true]);
    assert_eq!(axis.report(true, 2, false, t2 + ms(100)), [false, false]);
}

#[test]
fn split_routes_range_absent() {
    let t0 = Instant::now();
    let mut report = RangeSplitReport::default();
    let mut tick = |n, t| report.report(false, true, false, 2, t, t0 + ms(n));
    assert_eq!(tick(0, tog(true, false)), [false; 4]);
    assert_eq!(tick(1, tog(false, true)), [false, false, true, false]);
    assert_eq!(tick(2, tog(true, false)), [false, false, false, true]);
}

#[test]
fn reconfig_resets_baseline() {
    let t0 = Instant::now();
    let mut report = RangeSplitReport::default();
    let mut tick = |n, extended, mode, t| report.report(true, false, extended, mode, t, t0 + ms(n));
    assert_eq!(
        tick(0, false, 0, tog(true, false)),
        [true, false, false, false]
    );
    assert_eq!(tick(1, false, 1, tog(true, false)), [false; 4]);
    assert_eq!(
        tick(2, false, 1, tog(false, false)),
        [true, false, false, false]
    );

    assert_eq!(tick(3, true, 1, tog(true, false)), [false; 4]);
    assert_eq!(
        tick(4, false, 1, tog(true, false)),
        [false; 4],
        "extended-to-normal baseline",
    );
}

#[test]
fn reconnect_clears_pulses() {
    let t0 = Instant::now();
    let mut report = RangeSplitReport::default();
    let mut tick = |n, present, t| report.report(present, false, false, 1, t, t0 + ms(n));
    tick(0, true, tog(false, false));
    assert_eq!(tick(1, true, tog(true, false)), [true, false, false, false]);
    assert_eq!(tick(2, false, tog(false, false)), [false; 4]);
    assert_eq!(tick(3, true, tog(true, false)), [false; 4]);
}

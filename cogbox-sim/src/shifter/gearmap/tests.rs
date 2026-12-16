use super::*;

const NONE: ExplicitTables = ExplicitTables::EMPTY;

const RANGE_HIGH: Combo = Combo {
    range_high: true,
    split_od: false,
};
const SPLIT_OD: Combo = Combo {
    range_high: false,
    split_od: true,
};
const BOTH: Combo = Combo {
    range_high: true,
    split_od: true,
};
const DEFAULT: Combo = Combo {
    range_high: false,
    split_od: false,
};

fn confirm(m: &mut GearMap, base: i8, combo: Combo, host: i8) {
    assert!(!m.record(base, combo, host));
    assert!(m.record(base, combo, host));
}

/// Cell trusted by settle-tick observe
fn shift(
    l: &mut GearLearner,
    m: &mut GearMap,
    base: i8,
    combo: Combo,
    host: i8,
    t: &mut Instant,
) -> bool {
    *t += Duration::from_millis(1);
    assert!(!l.observe(m, base, combo, host, *t));
    *t += SETTLE;
    l.observe(m, base, combo, host, *t)
}

fn learn(l: &mut GearLearner, m: &mut GearMap, base: i8, combo: Combo, host: i8, t: &mut Instant) {
    assert!(!shift(l, m, base, combo, host, t));
    *t += Duration::from_millis(1);
    assert!(!l.observe(m, base, combo, 0, *t));
    assert!(shift(l, m, base, combo, host, t));
}

fn armed(m: &mut GearMap, t0: Instant) -> GearLearner {
    let mut l = GearLearner::new();
    assert!(!l.observe(m, 4, RANGE_HIGH, 9, t0));
    assert!(l.pending_at(4, RANGE_HIGH));
    l
}

fn pending(m: &GearMap, t0: Instant) -> ComboApply {
    let mut ca = ComboApply::new();
    assert_eq!(ca.update(m, &NONE, 3, DEFAULT, 3, t0), Some(DEFAULT));
    assert_eq!(ca.update(m, &NONE, 3, SPLIT_OD, 3, t0), None);
    ca
}

fn assert_no_candidates(m: &GearMap) {
    let pockets = (1..=MAX_GEAR_TAG as i8).chain(-(MAX_REVERSE_GEARS as i8)..=-1);
    for base in pockets {
        for combo in [DEFAULT, RANGE_HIGH, SPLIT_OD, BOTH] {
            assert_eq!(m.observed(base, combo), None, "candidate {base} {combo:?}");
        }
    }
}

#[test]
fn record_trust() {
    let mut m = GearMap::range_split();
    assert_eq!(m.effective(2, DEFAULT, &NONE), None, "learn mode: identity");
    assert!(!m.record(3, RANGE_HIGH, 7));
    assert_eq!(m.measured(3, RANGE_HIGH), None, "records 1");
    assert_eq!(m.effective(3, RANGE_HIGH, &NONE), None, "records 1");
    assert!(m.record(3, RANGE_HIGH, 7));
    assert_eq!(m.effective(3, RANGE_HIGH, &NONE), Some(7), "records 2");

    assert!(!m.record(3, RANGE_HIGH, 9));
    assert_eq!(m.measured(3, RANGE_HIGH), None, "contradiction: cleared");
    assert!(m.record(3, RANGE_HIGH, 9));
    assert_eq!(m.measured(3, RANGE_HIGH), Some(9), "replacement: trusted");

    let cells = [(DEFAULT, 10), (RANGE_HIGH, 12), (SPLIT_OD, 14), (BOTH, 16)];
    for (combo, host) in cells {
        confirm(&mut m, 2, combo, host);
    }
    for (combo, host) in cells {
        assert_eq!(
            m.effective(2, combo, &NONE),
            Some(host),
            "combo {combo:?}: trusted"
        );
    }

    confirm(&mut m, -1, DEFAULT, -3);
    assert_eq!(
        m.effective(-1, DEFAULT, &NONE),
        Some(-3),
        "reverse: trusted"
    );

    m.record(5, DEFAULT, 5);
    m.drop_candidates();
    assert_eq!(m.observed(2, BOTH), Some((16, 2)), "trusted: kept on drop");
    assert_eq!(m.observed(5, DEFAULT), None, "candidate: dropped");
    assert!(!m.record(5, DEFAULT, 5), "dropped candidate: one record");

    m.reset();
    assert_eq!(m.effective(2, DEFAULT, &NONE), None, "reset: identity");
}

#[test]
fn record_reject() {
    // Trusted cell accepts record + repeat
    let mut m = GearMap::new();
    for b in [0i8, 9, -5, 19, 127, -128] {
        // Sign-matched host isolates pocket-range check
        let host = if b < 0 { -1 } else { 3 };
        assert!(!m.record(b, DEFAULT, host), "pocket {b}");
        assert!(!m.record(b, DEFAULT, host), "pocket {b} repeat");
    }
    assert_no_candidates(&m);

    // Neutral, past MAX_GEARS, sign mismatch, past MAX_REVERSE_GEARS
    let max = MAX_GEARS as i8;
    let max_r = MAX_REVERSE_GEARS as i8;
    for (base, host) in [
        (3, 0),
        (3, max + 1),
        (3, i8::MAX),
        (4, -2),
        (3, -19),
        (-1, 5),
        (-1, -max_r - 1),
        (-1, i8::MIN),
    ] {
        assert!(!m.record(base, DEFAULT, host), "{base} -> {host}");
        assert_eq!(m.observed(base, DEFAULT), None, "{base} -> {host}");
    }

    confirm(&mut m, 4, BOTH, max);
    confirm(&mut m, -2, BOTH, -max_r);
}

#[test]
fn pending_drop() {
    let t0 = Instant::now();
    let ms = |n| t0 + Duration::from_millis(n);
    let settle = t0 + SETTLE;

    // Pocket move, splitter flip and return inside window all drop pending
    for (base, combo) in [(5, RANGE_HIGH), (4, SPLIT_OD)] {
        let mut m = GearMap::new();
        let mut l = armed(&mut m, t0);
        assert!(!l.observe(&mut m, base, combo, 9, ms(50)));
        assert!(!l.observe(&mut m, 4, RANGE_HIGH, 9, ms(100)));
        assert!(!l.observe(&mut m, 4, RANGE_HIGH, 9, settle));
        assert_eq!(
            m.observed(4, RANGE_HIGH),
            None,
            "after move {base} {combo:?}"
        );
        assert_eq!(m.observed(base, combo), None, "after move {base} {combo:?}");
    }

    let mut m = GearMap::new();
    let mut l = armed(&mut m, t0);
    assert!(!l.observe(&mut m, 4, RANGE_HIGH, 0, ms(10)));
    assert!(!l.pending_at(4, RANGE_HIGH), "host neutral: no pending");
    assert!(!l.observe(&mut m, 4, RANGE_HIGH, 0, ms(11) + SETTLE));
    assert_eq!(
        m.observed(4, RANGE_HIGH),
        None,
        "host neutral: no candidate"
    );

    // base 0 guard reachable only through pending_at
    let mut m = GearMap::new();
    let mut l = GearLearner::new();
    assert!(!l.observe(&mut m, 0, RANGE_HIGH, 9, t0));
    assert!(!l.pending_at(0, RANGE_HIGH), "stick neutral");
    assert!(!l.observe(&mut m, 0, RANGE_HIGH, 9, ms(1) + SETTLE));
    assert_no_candidates(&m);

    let mut m = GearMap::new();
    let mut l = armed(&mut m, t0);
    l.reset();
    assert!(!l.pending_at(4, RANGE_HIGH), "after reset");
    assert!(!l.observe(&mut m, 4, RANGE_HIGH, 9, settle));
    assert_eq!(m.observed(4, RANGE_HIGH), None, "after reset");

    let mut m = GearMap::new();
    let mut l = armed(&mut m, t0);
    assert!(!l.observe(&mut m, 4, RANGE_HIGH, 10, ms(50)));
    assert!(!l.observe(&mut m, 4, RANGE_HIGH, 10, settle));
    assert_eq!(m.observed(4, RANGE_HIGH), None, "second edge: first settle");
    assert!(!l.observe(&mut m, 4, RANGE_HIGH, 10, ms(50) + SETTLE));
    assert_eq!(
        m.observed(4, RANGE_HIGH),
        Some((10, 1)),
        "second edge: settles"
    );
}

#[test]
fn monotonic_shortcut() {
    // Adjacent host step needs one confirmation
    let mut m = GearMap::range_split();
    let mut l = GearLearner::new();
    let mut t = Instant::now();

    // No prior record for gear 1 to step from
    learn(&mut l, &mut m, 1, DEFAULT, 1, &mut t);
    for (base, combo, host) in [(1, SPLIT_OD, 2), (2, DEFAULT, 3), (2, SPLIT_OD, 4)] {
        assert!(
            shift(&mut l, &mut m, base, combo, host, &mut t),
            "up {host}: one confirm"
        );
    }
    assert!(
        !shift(&mut l, &mut m, 3, SPLIT_OD, 6, &mut t),
        "skip 4 -> 6"
    );
    assert!(shift(&mut l, &mut m, 3, DEFAULT, 5, &mut t), "down 6 -> 5");
    l.reset();
    assert!(!shift(&mut l, &mut m, 4, DEFAULT, 6, &mut t), "after reset");

    let mut m = GearMap::range_split();
    let mut l = GearLearner::new();
    learn(&mut l, &mut m, 1, DEFAULT, 1, &mut t);
    assert!(!shift(&mut l, &mut m, -1, DEFAULT, -1, &mut t), "1 -> R1");
}

#[test]
fn combo_apply_resolve() {
    let mut m = GearMap::range_split();
    confirm(&mut m, 3, SPLIT_OD, 10);
    let t0 = Instant::now();
    let ms = |n| t0 + Duration::from_millis(n);

    // Split stays pending with stale host
    let mut ca = pending(&m, t0);
    for n in [0, 500, 1000] {
        assert_eq!(
            ca.update(&m, &NONE, 3, SPLIT_OD, 3, ms(n)),
            None,
            "stale host {n}ms"
        );
    }
    assert_eq!(
        ca.update(&m, &NONE, 3, SPLIT_OD, 10, ms(1000)),
        Some(SPLIT_OD)
    );
    assert_eq!(
        ca.update(&m, &NONE, 3, SPLIT_OD, 10, ms(1000)),
        Some(SPLIT_OD)
    );

    let mut ca = pending(&m, t0);
    assert_eq!(
        ca.update(&m, &NONE, 4, SPLIT_OD, 3, t0),
        Some(SPLIT_OD),
        "pocket move: resolves"
    );

    let mut ca = pending(&m, t0);
    ca.reset(SPLIT_OD);
    assert_eq!(
        ca.update(&m, &NONE, 3, SPLIT_OD, 3, t0),
        Some(SPLIT_OD),
        "reset: resolves"
    );

    let empty = GearMap::new();
    let mut ca = pending(&empty, t0);
    for host in [10, 10, 42] {
        assert_eq!(
            ca.update(&empty, &NONE, 3, SPLIT_OD, host, t0),
            None,
            "unlearned {host}"
        );
    }
}

#[test]
fn combo_apply_flicker() {
    // Pocket move counts as LEAVE absence, shorter depth flicker does not
    let m = GearMap::new();
    let t0 = Instant::now();
    let ms = |n| t0 + Duration::from_millis(n);

    let mut ca = pending(&m, t0);
    assert_eq!(
        ca.update(&m, &NONE, 0, SPLIT_OD, 3, ms(8)),
        None,
        "flicker out"
    );
    assert_eq!(
        ca.update(&m, &NONE, 3, SPLIT_OD, 3, ms(16)),
        None,
        "flicker back"
    );
    assert_eq!(
        ca.update(&m, &NONE, 3, SPLIT_OD, 3, ms(400)),
        None,
        "seated"
    );

    let mut ca = pending(&m, t0);
    assert_eq!(
        ca.update(&m, &NONE, 0, SPLIT_OD, 3, ms(10)),
        None,
        "left: pending"
    );
    let back = ms(10) + LEAVE;
    assert_eq!(
        ca.update(&m, &NONE, 3, SPLIT_OD, 3, back),
        Some(SPLIT_OD),
        "re-entry: resolves"
    );
}

#[test]
fn explicit_tables() {
    let mut ex = ExplicitTables::EMPTY;
    let mut m = GearMap::range_split();
    confirm(&mut m, 3, RANGE_HIGH, 7);
    ex.set_input(3, RANGE_HIGH, Some(5));
    assert_eq!(
        m.effective(3, RANGE_HIGH, &ex),
        Some(5),
        "input over learned"
    );
    assert_eq!(m.measured(3, RANGE_HIGH), Some(7), "learned: kept");
    ex.set_input(3, RANGE_HIGH, Some(GEAR_BLOCKED));
    assert_eq!(
        m.effective(3, RANGE_HIGH, &ex),
        None,
        "blocked over learned"
    );
    ex.set_input(3, RANGE_HIGH, None);
    assert_eq!(m.effective(3, RANGE_HIGH, &ex), Some(7), "cleared: learned");

    let m = GearMap::new();
    assert_eq!(m.effective(3, DEFAULT, &ex), Some(3));
    ex.set_input(3, DEFAULT, Some(GEAR_BLOCKED));
    assert_eq!(m.effective(3, DEFAULT, &ex), None, "blocked over identity");

    // Output falls back to pocket identity per combo
    assert_eq!(m.effective_output(3, RANGE_HIGH, &ex), Some(3));
    assert_eq!(m.effective_output(-2, DEFAULT, &ex), Some(-2));
    ex.set_output(3, RANGE_HIGH, Some(10));
    assert_eq!(m.effective_output(3, RANGE_HIGH, &ex), Some(10));
    assert_eq!(
        m.effective_output(3, DEFAULT, &ex),
        Some(3),
        "other combo: identity"
    );
    ex.set_output(3, DEFAULT, Some(GEAR_BLOCKED));
    assert_eq!(m.effective_output(3, DEFAULT, &ex), None, "blocked output");
}

#[test]
fn measured_cells_reset() {
    let mut ex = ExplicitTables::EMPTY;
    let mut m = GearMap::new();
    ex.set_input(4, RANGE_HIGH, Some(7));
    ex.set_output(2, DEFAULT, Some(5));
    assert_eq!(m.measured_cells(), 0);
    assert!(!m.record(3, RANGE_HIGH, 7));
    assert_eq!(m.measured_cells(), 0);
    assert!(m.record(3, RANGE_HIGH, 7));
    assert_eq!(m.measured_cells(), 1);
    confirm(&mut m, 5, DEFAULT, 5);
    assert_eq!(m.measured_cells(), 2);
    m.reset();
    assert_eq!(m.measured_cells(), 0);
    assert_eq!(m.effective(3, DEFAULT, &ex), Some(3));
    assert_eq!(m.effective(3, RANGE_HIGH, &ex), None);
    assert_eq!(ex.input_at(4, RANGE_HIGH), Some(7));
    assert_eq!(ex.output_at(2, DEFAULT), Some(5));
    assert_eq!(m.effective(4, RANGE_HIGH, &ex), Some(7));
}

#[test]
fn settle_boundary() {
    let mut m = GearMap::new();
    let mut l = GearLearner::new();
    let t0 = Instant::now();

    assert!(!l.pending_at(4, RANGE_HIGH));
    assert!(!l.observe(&mut m, 4, RANGE_HIGH, 9, t0));
    assert!(l.pending_at(4, RANGE_HIGH));
    assert!(!l.pending_at(5, RANGE_HIGH));
    assert!(!l.pending_at(4, SPLIT_OD));

    let before_settle = t0 + SETTLE - Duration::from_millis(1);
    assert!(!l.observe(&mut m, 4, RANGE_HIGH, 9, before_settle));
    assert!(l.pending_at(4, RANGE_HIGH));
    assert_eq!(m.observed(4, RANGE_HIGH), None);

    assert!(!l.observe(&mut m, 4, RANGE_HIGH, 9, t0 + SETTLE));
    assert!(!l.pending_at(4, RANGE_HIGH));
    assert_eq!(m.observed(4, RANGE_HIGH), Some((9, 1)));
}

#[test]
fn dwell_no_learn() {
    let mut m = GearMap::new();
    let mut l = GearLearner::new();
    let t0 = Instant::now();
    for i in 0..50 {
        l.observe(
            &mut m,
            3,
            RANGE_HIGH,
            5,
            t0 + Duration::from_millis(i * 100),
        );
    }
    assert_eq!(m.measured(3, RANGE_HIGH), None);
    assert_eq!(m.measured_cells(), 0);
}

#[test]
fn mode_toggle_holds_cells() {
    let mut m = GearMap::range_split();
    confirm(&mut m, 3, RANGE_HIGH, 7);
    confirm(&mut m, 3, DEFAULT, 5);
    assert_eq!(m.effective(3, RANGE_HIGH, &NONE), Some(7));
    assert_eq!(m.effective(3, DEFAULT, &NONE), Some(5));

    // Identity mode ignores learned cells
    m.set_identity(true);
    assert_eq!(m.measured(3, RANGE_HIGH), Some(7));
    assert_eq!(m.measured(3, DEFAULT), Some(5));
    assert_eq!(m.effective(3, RANGE_HIGH, &NONE), None);
    assert_eq!(m.effective(3, DEFAULT, &NONE), Some(3));

    m.set_identity(false);
    assert_eq!(m.effective(3, RANGE_HIGH, &NONE), Some(7));
}

#[test]
fn input_param_tiers() {
    let mut ex = ExplicitTables::EMPTY;
    use syncro_protocol::params::gear_map_input_param;

    // gear_map_mode 0 uses identity tiers
    let m = GearMap::new();
    let id_default = gear_map_input_param(3, 0);
    let id_rh = gear_map_input_param(3, 0b10);
    assert_eq!(m.effective_input_param(id_default, &ex), 3);
    assert_eq!(m.effective_input_param(id_rh, &ex), 0);
    ex.set_input(3, DEFAULT, Some(5));
    assert_eq!(m.effective_input_param(id_default, &ex), 5);
    ex.set_input(3, DEFAULT, Some(GEAR_BLOCKED));
    assert_eq!(m.effective_input_param(id_default, &ex), GEAR_BLOCKED);
    assert_eq!(
        m.effective_input_param(gear_map_input_param(0x0, 0), &ex),
        0
    );
    assert_eq!(m.effective_input_param(gear_map_input_param(3, 4), &ex), 0);

    // gear_map_mode 1 uses learned cell, explicit input overrides
    let mut ex = ExplicitTables::EMPTY;
    let mut m = GearMap::range_split();
    confirm(&mut m, 3, RANGE_HIGH, 7);
    assert_eq!(m.effective_input_param(id_rh, &ex), 7);
    ex.set_input(3, RANGE_HIGH, Some(9));
    assert_eq!(m.effective_input_param(id_rh, &ex), 9);
    assert_eq!(m.effective_input_param(id_default, &ex), 0);
}

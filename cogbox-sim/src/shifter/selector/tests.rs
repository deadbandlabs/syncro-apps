use std::time::{Duration, Instant};

use syncro_protocol::{
    BTN_RANGE_H, BTN_SEQ_DOWN, BTN_SEQ_UP, GearState, Position, TAG_DRIVE, TAG_GEAR_SELECT,
    TAG_NEUTRAL, TAG_PARK, Telemetry,
};

use super::{GEAR_SELECT_PULSE, GEAR_SELECT_SETTLE, HandbrakeLatch, Selector};
use crate::ChannelConfig;

const UP: i8 = BTN_SEQ_UP as i8;
const DOWN: i8 = BTN_SEQ_DOWN as i8;

fn gear_select_cfg(report: u8) -> ChannelConfig {
    ChannelConfig {
        gear_select_report: report,
        gear_select_max: 4,
        ..ChannelConfig::default()
    }
}

fn host(gear: i8) -> Telemetry {
    Telemetry {
        gear,
        running: true,
        ..Default::default()
    }
}

/// Feed `tags` one tick apart, return the last report
fn run(s: &mut Selector, cfg: &ChannelConfig, tags: &[i8], t: Option<&Telemetry>) -> GearState {
    let t0 = Instant::now();
    let mut last = GearState::default();
    for (i, &tag) in tags.iter().enumerate() {
        last = s.update(tag, cfg, t, t0 + Duration::from_millis(i as u64));
    }
    last
}

fn pos(s: &mut Selector, tags: &[i8]) -> Position {
    run(s, &ChannelConfig::default(), tags, None).position
}

#[test]
fn position_holds_through_transit() {
    let mut s = Selector::default();
    assert_eq!(pos(&mut s, &[0]), Position::Neutral, "before first seat");
    assert_eq!(
        pos(&mut s, &[TAG_PARK, 0]),
        Position::Park,
        "P then transit"
    );
    assert_eq!(
        pos(&mut s, &[-1, 0]),
        Position::Reverse(1),
        "R then transit"
    );
    assert_eq!(
        pos(&mut s, &[TAG_NEUTRAL, 0]),
        Position::NeutralEngaged,
        "N then transit"
    );
    assert_eq!(
        pos(&mut s, &[TAG_DRIVE, 0]),
        Position::Drive,
        "D then transit"
    );
    assert_eq!(
        pos(&mut s, &[2, 0]),
        Position::Gear(2),
        "fixed 2 then transit"
    );
}

#[test]
fn gear_select_seq_modes() {
    // Ticks 1 ms apart, all inside GEAR_SELECT_PULSE of gate entry
    let at = |report, tags: &[i8]| {
        let mut s = Selector::default();
        let r = run(&mut s, &gear_select_cfg(report), tags, None);
        (r.position, r.seq_up, r.seq_down, r.extra_buttons)
    };
    let (d, n, g) = (Position::Drive, Position::Neutral, TAG_GEAR_SELECT);
    let b = 1u32 << BTN_RANGE_H;
    assert_eq!(
        at(0, &[TAG_DRIVE, g, UP]),
        (d, true, false, 0),
        "drive+seq up"
    );
    assert_eq!(
        at(0, &[TAG_DRIVE, g, DOWN]),
        (d, false, true, 0),
        "drive+seq down"
    );
    assert_eq!(
        at(0, &[TAG_DRIVE, g]),
        (d, false, false, 0),
        "drive+seq idle"
    );
    assert_eq!(
        at(1, &[TAG_DRIVE, g, UP]),
        (n, true, false, 0),
        "seq only up"
    );
    assert_eq!(
        at(1, &[TAG_DRIVE, g]),
        (n, false, false, 0),
        "seq only idle"
    );
    assert_eq!(at(3, &[TAG_DRIVE, g]), (n, false, false, b), "button idle");
    assert_eq!(at(3, &[TAG_DRIVE, g, UP]), (n, true, false, b), "button up");
    assert_eq!(
        at(3, &[g, TAG_DRIVE]),
        (d, false, false, 0),
        "button released in D"
    );
    assert_eq!(
        at(4, &[TAG_DRIVE, g]),
        (d, false, false, b),
        "toggle entry pulse"
    );
    assert_eq!(
        at(4, &[TAG_DRIVE, TAG_DRIVE]),
        (d, false, false, 0),
        "toggle no flip"
    );

    // Entry pulse, expiry, then a fresh exit pulse
    let cfg = gear_select_cfg(4);
    let t0 = Instant::now();
    let mut s = Selector::default();
    let mut bits = |tag, dt| s.update(tag, &cfg, None, t0 + dt).extra_buttons;
    let p = GEAR_SELECT_PULSE;
    bits(TAG_DRIVE, Duration::ZERO);
    assert_eq!(bits(g, Duration::ZERO), b, "entry");
    assert_eq!(bits(g, p), 0, "entry pulse ends");
    assert_eq!(bits(TAG_DRIVE, 2 * p), b, "exit");
    assert_eq!(bits(TAG_DRIVE, 3 * p), 0, "exit pulse ends");
}

#[test]
fn gear_select_absolute_counts_edges() {
    let cfg = gear_select_cfg(2);
    let m = TAG_GEAR_SELECT;
    let gear = |tags: &[i8]| run(&mut Selector::default(), &cfg, tags, None).position;
    assert_eq!(
        gear(&[TAG_DRIVE, m]),
        Position::Gear(1),
        "entry without host"
    );
    assert_eq!(
        gear(&[m, UP, UP, UP, m, UP]),
        Position::Gear(3),
        "held click counts once"
    );
    assert_eq!(
        gear(&[m, UP, m, UP, m, UP, m, UP, m, UP]),
        Position::Gear(4),
        "clamp max"
    );
    assert_eq!(gear(&[m, DOWN, m, DOWN]), Position::Gear(1), "clamp 1");
    assert_eq!(
        gear(&[m, UP, m, TAG_DRIVE, m]),
        Position::Gear(1),
        "re-entry restarts"
    );
}

#[test]
fn gear_select_absolute_host_resync() {
    let cfg = gear_select_cfg(2);
    let t0 = Instant::now();
    let mut s = Selector::default();
    let h3 = host(3);
    let at = |s: &mut Selector, tag, t: &Telemetry, dt: Duration| {
        s.update(tag, &cfg, Some(t), t0 + dt).position
    };
    let ms = Duration::from_millis;
    assert_eq!(
        at(&mut s, TAG_GEAR_SELECT, &h3, ms(0)),
        Position::Gear(3),
        "entry from host"
    );
    assert_eq!(
        at(&mut s, UP, &h3, ms(1)),
        Position::Gear(4),
        "click leads host"
    );
    assert_eq!(
        at(&mut s, TAG_GEAR_SELECT, &h3, ms(2)),
        Position::Gear(4),
        "inside settle"
    );
    let late = GEAR_SELECT_SETTLE + ms(2);
    assert_eq!(
        at(&mut s, TAG_GEAR_SELECT, &h3, late),
        Position::Gear(3),
        "refused shift resyncs"
    );
    assert_eq!(
        at(&mut s, TAG_GEAR_SELECT, &host(9), late + ms(1)),
        Position::Gear(4),
        "host clamps to max"
    );
}

#[test]
fn handbrake_bit_hysteresis() {
    let cfg = ChannelConfig {
        handbrake_on: 0.5,
        handbrake_hyst: 0.1,
        ..ChannelConfig::default()
    };
    let mut h = HandbrakeLatch::default();
    let mut on = |axis| h.update(axis, &cfg).position == Position::Handbrake;
    assert!(!on(0.45), "below on");
    assert!(on(0.5), "at on");
    assert!(on(0.41), "inside hysteresis");
    assert!(!on(0.4), "at release");
    assert!(!on(0.45), "below on after release");

    let off = ChannelConfig {
        handbrake_on: 0.0,
        ..cfg
    };
    assert!(
        !h.update(1.0, &off).position.eq(&Position::Handbrake),
        "on=0 disables"
    );
}

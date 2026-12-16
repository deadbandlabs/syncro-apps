//! Param stream replays each factory configuration

use super::{param_stream, preset_config};
use crate::shifter::gearmap;
use crate::{Detent, Lane, ModEnv, Region, Shifter, StickState, Vec2, segment_dir};
use std::time::{Duration, Instant};
use syncro_protocol::preset::{PresetBlob, encode_preset_blob, preset_blob_len};
use syncro_protocol::{
    BTN_SEQ_DOWN, BTN_SEQ_UP, Mode, TAG_DRIVE, TAG_GEAR_SELECT, TAG_NEUTRAL, TAG_PARK,
    params as reg,
};

fn detent_of(r: &Region, gear: i8) -> (Lane, Detent) {
    r.active()
        .iter()
        .find_map(|l| l.detents.iter().find(|d| d.gear == gear).map(|d| (*l, *d)))
        .unwrap_or_else(|| panic!("no detent for gear {gear}"))
}

fn empty_connector(r: &Region) -> Lane {
    let prio = r.active().iter().map(|l| l.priority).min().expect("lane");
    *r.active()
        .iter()
        .find(|l| l.priority == prio && l.detent_count == 0)
        .expect("empty connector lane")
}

fn make_blob(mode: u8, name: &[u8], entries: &[(u16, f32)]) -> Vec<u8> {
    let mut buf = vec![0u8; preset_blob_len(entries.len() as u16)];
    let n = encode_preset_blob(mode, name, entries, &mut buf).unwrap();
    buf.truncate(n);
    buf
}

#[test]
fn factory_expressible() {
    for mode in Mode::ALL {
        let cfg = preset_config(mode);
        let mut replay = preset_config(mode);
        for (id, v) in param_stream(&cfg) {
            replay
                .param_set(id, v)
                .unwrap_or_else(|e| panic!("{mode:?}: replay {id:#06x} = {v}: {e:?}"));
        }
        assert_eq!(replay, cfg, "{mode:?}: not expressible");
    }
}

/// Default PRNDL layout
/// P -> R -> N -> D -> S(M, +, -), and back to D
#[test]
fn prndl_layout_walk() {
    let r = preset_config(Mode::PRNDL).channel;
    let (_, park) = detent_of(&r, TAG_PARK);
    let transit = empty_connector(&r);
    let (_, reverse) = detent_of(&r, -1);
    let (_, neutral) = detent_of(&r, TAG_NEUTRAL);
    let (_, drive) = detent_of(&r, TAG_DRIVE);
    let (_, select) = detent_of(&r, TAG_GEAR_SELECT);
    let (s_lane, up) = detent_of(&r, BTN_SEQ_UP as i8);
    let (_, down) = detent_of(&r, BTN_SEQ_DOWN as i8);
    let sd = s_lane.slot_dir();
    let past_click = |d: Detent| {
        let side = (d.at - select.at).dot(sd).signum();
        d.at + sd.scale(side * d.half_width * 0.5)
    };
    let mut s = Shifter::from_mode(Mode::PRNDL, preset_config(Mode::PRNDL)).unwrap();
    let t0 = Instant::now();
    let mut i = 0u64;
    let mut tag = |x, y| {
        i += 1;
        s.update(x, y, None, t0 + Duration::from_millis(i)).gear
    };
    assert_eq!(tag(park.at.x, park.at.y), TAG_PARK, "P");
    let mid = transit.a.mid(transit.b);
    assert_eq!(tag(mid.x, mid.y), 0, "transit");
    assert_eq!(tag(reverse.at.x, reverse.at.y), -1, "R");
    assert_eq!(tag(neutral.at.x, neutral.at.y), TAG_NEUTRAL, "N");
    assert_eq!(tag(drive.at.x, drive.at.y), TAG_DRIVE, "D");
    assert_eq!(tag(select.at.x, select.at.y), TAG_GEAR_SELECT, "M");
    let up_past = past_click(up);
    let down_past = past_click(down);
    assert_eq!(tag(up_past.x, up_past.y), BTN_SEQ_UP as i8, "+");
    assert_eq!(tag(down_past.x, down_past.y), BTN_SEQ_DOWN as i8, "-");
    assert_eq!(tag(select.at.x, select.at.y), TAG_GEAR_SELECT, "back to M");
    assert_eq!(tag(drive.at.x, drive.at.y), TAG_DRIVE, "back to D");
}

/// S latches: off its centerline away from the D-S connector
/// Force points back to S, not toward the nearby main-gate lanes
#[test]
fn prndl_s_gate_latched() {
    let r = preset_config(Mode::PRNDL).channel;
    let (_, down) = detent_of(&r, BTN_SEQ_DOWN as i8);
    let (ds, drive) = detent_of(&r, TAG_DRIVE);
    let (_, select) = detent_of(&r, TAG_GEAR_SELECT);
    let toward_d = segment_dir(select.at, drive.at);
    let shift = drive.half_width - ds.half_width;
    assert!(shift > 0.0, "D window reaches past connector");
    let probe = down.at + toward_d.scale(shift);
    let mut s = Shifter::from_mode(Mode::PRNDL, preset_config(Mode::PRNDL)).unwrap();
    let t0 = Instant::now();
    let ms = Duration::from_millis;
    s.update(select.at.x, select.at.y, None, t0);
    s.update(down.at.x, down.at.y, None, t0 + ms(1));
    let f = s.update(probe.x, probe.y, None, t0 + ms(2)).force;
    let back = segment_dir(probe, down.at);
    assert!(f.dot(back) > 0.0, "S wall pushes toward centerline: {f:?}");
}

/// D-S connector leans into S past the D detent window, not back to the pattern
#[test]
fn prndl_connector_leans_into_s() {
    let r = preset_config(Mode::PRNDL).channel;
    let (_, drive) = detent_of(&r, TAG_DRIVE);
    let (_, select) = detent_of(&r, TAG_GEAR_SELECT);
    let toward_s = segment_dir(drive.at, select.at);
    let span = select.at.distance(drive.at) - drive.half_width;
    assert!(span > 0.0, "connector spans D window");
    let probe = drive.at + toward_s.scale(drive.half_width + span * 0.5);
    let f = r.force_2d(&StickState::at(probe, Vec2::ZERO), &ModEnv::default());
    assert!(f.dot(toward_s) > 0.0, "connector pushes toward S: {f:?}");
}

#[test]
fn stream_order() {
    let stream = param_stream(&preset_config(Mode::Sequential));
    assert!(!stream.is_empty());
    for w in stream.windows(2) {
        assert!(
            w[0].0 < w[1].0,
            "not ascending: {:#06x}, {:#06x}",
            w[0].0,
            w[1].0
        );
    }
    // Lane count precedes lane groups it sizes
    let count_pos = stream
        .iter()
        .position(|&(id, _)| id == reg::REGION_LANE_COUNT)
        .expect("REGION_LANE_COUNT in stream");
    let first_lane = stream
        .iter()
        .position(|&(id, _)| id >= 0x1000)
        .expect("lane group in stream");
    assert!(count_pos < first_lane);
}

#[test]
fn factory_gear_map_mode() {
    for (mode, want) in [(Mode::Truck, 1), (Mode::HPattern, 0), (Mode::Sequential, 0)] {
        let c = preset_config(mode);
        assert_eq!(c.gear_map_mode, want, "factory {mode:?} gear_map_mode");
    }
}

/// Gear-map mode and nonzero cells kept across blob recall over factory Truck
/// seed, unset cells out of the stream
#[test]
fn truck_gear_map_recall() {
    let mut cfg = preset_config(Mode::Truck);
    let fwd = reg::gear_map_input_param(0x3, 0);
    let rev_blocked = reg::gear_map_input_param(0xF, 0b10);
    let out = reg::gear_map_output_param(0x2, 0b01);
    let unset = reg::gear_map_input_param(0x4, 0);
    let blocked = reg::GEAR_BLOCKED as f32;
    cfg.param_set(reg::GEAR_MAP_MODE, 0.0).unwrap();
    cfg.param_set(fwd, 7.0).unwrap();
    cfg.param_set(rev_blocked, blocked).unwrap();
    cfg.param_set(out, 4.0).unwrap();

    let stream = param_stream(&cfg);
    let value = |id| stream.iter().find(|e| e.0 == id).map(|e| e.1);
    // Global params serialize at zero
    assert_eq!(value(reg::GEAR_MAP_MODE), Some(0.0), "mode 0");
    assert_eq!(value(fwd), Some(7.0));
    assert_eq!(value(rev_blocked), Some(blocked), "raw blocked");
    assert_eq!(value(out), Some(4.0));
    assert_eq!(value(unset), None, "unset omitted");
    assert!(stream.windows(2).all(|w| w[0].0 < w[1].0), "ascending");

    let blob = make_blob(Mode::Truck as u8, b"map", &stream);
    let parsed = PresetBlob::parse(&blob).expect("blob parse");
    let mut rebuilt = preset_config(Mode::Truck);
    assert_eq!(rebuilt.param_get(reg::GEAR_MAP_MODE).unwrap(), 1.0);
    for (id, v) in parsed.entries() {
        rebuilt.param_set(id, v).unwrap();
    }
    assert_eq!(
        rebuilt.param_get(reg::GEAR_MAP_MODE).unwrap(),
        0.0,
        "identity override"
    );
    assert_eq!(rebuilt.param_get(unset).unwrap(), 0.0, "unset");

    let (s3, s_rev1, s2) = (
        gearmap::slot(3).unwrap(),
        gearmap::slot(-1).unwrap(),
        gearmap::slot(2).unwrap(),
    );
    assert_eq!(rebuilt.explicit.input[s3][0], Some(7));
    assert_eq!(
        rebuilt.explicit.input[s_rev1][0b10],
        Some(reg::GEAR_BLOCKED)
    );
    assert_eq!(rebuilt.explicit.output[s2][0b01], Some(4));
}

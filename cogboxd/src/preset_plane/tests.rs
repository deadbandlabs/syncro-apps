use super::*;
use crate::outbox::MAX_QUEUED;
use crate::test_support::{TempDir, open_store};
use syncro_protocol::params::{FF_LEVEL, MOUNT_SHIFT};
use syncro_protocol::preset::{Crc32, PRESET_NAME_MAX};
use syncro_protocol::{PKT_PARAM_VALUE, TELEMETRY_LEN};

fn make_plane(td: &TempDir) -> PresetPlane {
    PresetPlane::new(
        PresetSelection::new(None, None, false),
        open_store(td),
        PersistWriter::spawn(open_store(td)),
    )
}

fn hpattern() -> (Shifter, ChannelConfig) {
    let cfg = cogbox_sim::presets::preset_config(Mode::HPattern);
    (
        Shifter::from_mode(Mode::HPattern, cfg).expect("hpattern builds"),
        cfg,
    )
}

/// Reports queued so far
fn queued(out: &Outbox) -> usize {
    MAX_QUEUED - out.budget()
}

fn drained(out: &mut Outbox) -> Vec<[u8; TELEMETRY_LEN]> {
    let mut bytes = Vec::new();
    out.drain(&mut bytes);
    bytes
        .chunks(TELEMETRY_LEN)
        .map(|c| c.try_into().unwrap())
        .collect()
}

/// What host computes for BEGIN + these sets, then puts in COMMIT
fn stream_crc(sets: &[(u16, f32)]) -> u32 {
    let mut crc = Crc32::new();
    for &(id, v) in sets {
        crc.update(&id.to_le_bytes());
        crc.update(&v.to_le_bytes());
    }
    crc.finalize()
}

/// BEGIN, two ParamSets, COMMIT to slot 3, Persisted, RECALL slot 3
///
/// Outbox order from host view, report sequence asserted exactly
#[test]
fn begin_set_commit_recall() {
    let td = TempDir::new("plane_flow");
    let mut plane = make_plane(&td);
    let mut out = Outbox::default();
    let (mut shifter, mut mode_cfg) = hpattern();
    let mut preset_changed = false;
    let ep = EncodePolicy::default();
    let sets = [(MOUNT_SHIFT, 0.5f32), (FF_LEVEL, 0.25f32)];

    plane.begin(&mut out, Mode::HPattern, 1);
    // live param plane absorbs into the staged session; mirror those calls
    for (i, &(id, val)) in sets.iter().enumerate() {
        let r = plane
            .staging_mut()
            .as_mut()
            .expect("staging open")
            .absorb_set(id, val, 2 + i as u8);
        assert!(out.try_push(r.encode()));
    }

    let mut cmd = PresetCommit {
        slot: 3,
        count: sets.len() as u16,
        crc32: stream_crc(&sets),
        name_len: 0,
        name: [0u8; PRESET_NAME_MAX],
        seq: 10,
    };
    cmd.set_name(b"flow");
    plane.commit(
        &mut out,
        &cmd,
        &mut shifter,
        &mut mode_cfg,
        &mut preset_changed,
        ep,
    );
    assert!(preset_changed, "commit installed the shifter");
    let committed = mode_cfg;

    // Writer finishes asynchronously, poll until Persisted reply is queued
    // 30 s guard for hangs, CI runner fsync can take seconds per job
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
    while queued(&out) < 5 && std::time::Instant::now() < deadline {
        plane.poll_done(&mut out);
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
    plane.recall(
        &mut out,
        3,
        11,
        &mut shifter,
        &mut mode_cfg,
        &mut preset_changed,
        ep,
    );

    let reports = drained(&mut out);
    assert_eq!(
        reports.len(),
        6,
        "begun, 2 params, applied, persisted, applied"
    );

    let begun = PresetStatus::parse(&reports[0]).expect("begun");
    assert_eq!(
        (begun.event, begun.status),
        (PresetEvent::Begun, PresetStatusCode::Ok)
    );
    for r in &reports[1..3] {
        assert_eq!(r[0], PKT_PARAM_VALUE, "param value report");
    }
    let applied = PresetStatus::parse(&reports[3]).expect("applied");
    assert_eq!(
        (applied.event, applied.status, applied.slot, applied.seq),
        (PresetEvent::Applied, PresetStatusCode::Ok, 3, 10)
    );
    let persisted = PresetStatus::parse(&reports[4]).expect("persisted");
    assert_eq!(
        (persisted.event, persisted.status),
        (PresetEvent::Persisted, PresetStatusCode::Ok)
    );
    let recalled = PresetStatus::parse(&reports[5]).expect("recall applied");
    assert_eq!(
        (recalled.event, recalled.status, recalled.seq),
        (PresetEvent::Applied, PresetStatusCode::Ok, 11)
    );

    // recalled config is the committed one
    assert_eq!(mode_cfg, committed, "recall restored the committed config");
    assert_eq!(mode_cfg.ff_level, 0.25, "staged set reached the recall");
}

#[test]
fn commit_without_staging() {
    let td = TempDir::new("plane_nostaging");
    let mut plane = make_plane(&td);
    let mut out = Outbox::default();
    let (mut shifter, mut mode_cfg) = hpattern();
    let mut preset_changed = false;
    let cmd = PresetCommit {
        slot: 1,
        count: 0,
        crc32: 0,
        name_len: 0,
        name: [0u8; PRESET_NAME_MAX],
        seq: 4,
    };
    plane.commit(
        &mut out,
        &cmd,
        &mut shifter,
        &mut mode_cfg,
        &mut preset_changed,
        EncodePolicy::default(),
    );
    assert!(!preset_changed, "nothing installed");
    let reports = drained(&mut out);
    assert_eq!(reports.len(), 1);
    let s = PresetStatus::parse(&reports[0]).expect("status");
    assert_eq!(
        (s.event, s.status),
        (PresetEvent::Applied, PresetStatusCode::NoStaging)
    );
}

#[test]
fn factory_preset_sparse() {
    use syncro_protocol::params::OSC_ENABLED;

    for mode in [Mode::HPattern, Mode::Sequential] {
        let (cfg, blob) = factory_preset(mode);
        let parsed = PresetBlob::parse(&blob).unwrap();
        assert_eq!(parsed.mode, mode as u8);
        assert_eq!(parsed.count, 0);
        assert_eq!(cfg.param_get(OSC_ENABLED).unwrap(), 1.0);
        let (_, recalled) = config_from_blob(&blob).unwrap();
        assert_eq!(recalled, cfg);
    }
}

#[test]
fn reply_fail_zero_meta() {
    let mut out = Outbox::default();
    Reply {
        slot: 3,
        seq: 7,
        event: PresetEvent::Applied,
    }
    .fail(&mut out, PresetStatusCode::BadSlot);
    let reports = drained(&mut out);
    assert_eq!(reports.len(), 1);
    let s = PresetStatus::parse(&reports[0]).expect("one status report");
    assert_eq!((s.mode, s.count, s.crc32, s.name_len), (0, 0, 0, 0));
    assert_eq!(s.name, [0u8; PRESET_NAME_MAX]);
    assert_eq!((s.slot, s.seq), (3, 7));
}

use super::*;
use crate::test_support::make_blob;
use syncro_protocol::params::{
    FF_LEVEL, GEAR_BLOCKED, OSC_ENABLED, PARAM_TEST_UNKNOWN, THROW_DAMP, gear_map_input_param,
};
use syncro_protocol::preset::{PRESET_NAME_MAX, PresetBlob};

fn host_crc(entries: &[(u16, f32)]) -> u32 {
    let mut c = Crc32::new();
    for (id, val) in entries {
        c.update(&id.to_le_bytes());
        c.update(&val.to_le_bytes());
    }
    c.finalize()
}

fn commit_cmd(count: u16, crc32: u32) -> PresetCommit {
    let mut cmd = PresetCommit {
        slot: 0,
        count,
        crc32,
        name_len: 0,
        name: [0u8; PRESET_NAME_MAX],
        seq: 0,
    };
    cmd.set_name(b"bench");
    cmd
}

#[test]
fn begin_factory_oscguard() {
    let mut session = PresetSession::begin(Mode::HPattern);
    let factory = preset_config(Mode::HPattern);
    let ff = factory.param_get(FF_LEVEL).unwrap();
    assert_eq!(session.absorb_get(FF_LEVEL, 0).value, ff, "factory");

    let osc = |blob: &[u8]| {
        config_from_blob(blob)
            .unwrap()
            .1
            .param_get(OSC_ENABLED)
            .unwrap()
    };
    for mode in [Mode::HPattern, Mode::Sequential] {
        let mut session = PresetSession::begin(mode);
        assert_eq!(
            session.absorb_get(OSC_ENABLED, 0).value,
            1.0,
            "{mode:?} begin"
        );
        let sparse = make_blob(mode as u8, b"factory", &[]);
        assert_eq!(osc(&sparse), 1.0, "{mode:?} sparse blob");
    }
    let off = make_blob(Mode::HPattern as u8, b"no guard", &[(OSC_ENABLED, 0.0)]);
    assert_eq!(osc(&off), 0.0, "explicit disable");
}

#[test]
fn commit_ok() {
    let mut s = PresetSession::begin(Mode::HPattern);
    s.absorb_set(FF_LEVEL, 0.5, 0);
    s.absorb_set(THROW_DAMP, 2.0, 0);
    let crc = host_crc(&[(FF_LEVEL, 0.5), (THROW_DAMP, 2.0)]);

    let (cfg, blob) = s.commit(&commit_cmd(2, crc)).unwrap();
    assert_eq!(cfg.param_get(FF_LEVEL).unwrap(), 0.5);
    assert_eq!(cfg.param_get(THROW_DAMP).unwrap(), 2.0);

    let parsed = PresetBlob::parse(&blob).unwrap();
    assert_eq!(parsed.mode, Mode::HPattern as u8);
    assert_eq!(parsed.name, b"bench");
    assert_eq!(parsed.entry(0), Some((FF_LEVEL, 0.5)));
    assert_eq!(parsed.entry(1), Some((THROW_DAMP, 2.0)));
}

#[test]
fn commit_mismatch() {
    let crc = host_crc(&[(FF_LEVEL, 0.5)]);
    // Wrong entry count, then wrong CRC
    for cmd in [commit_cmd(3, crc), commit_cmd(1, crc ^ 1)] {
        let mut s = PresetSession::begin(Mode::HPattern);
        s.absorb_set(FF_LEVEL, 0.5, 0);
        assert_eq!(
            s.commit(&cmd).unwrap_err(),
            PresetStatusCode::StreamMismatch
        );
    }
}

#[test]
fn rejected_set_blocks_commit() {
    let mut s = PresetSession::begin(Mode::HPattern);
    let reply = s.absorb_set(PARAM_TEST_UNKNOWN, 0.5, 0);
    assert_eq!(reply.status, 1);
    let crc = host_crc(&[(PARAM_TEST_UNKNOWN, 0.5)]);

    let err = s.commit(&commit_cmd(1, crc)).unwrap_err();
    assert_eq!(err, PresetStatusCode::InvalidParams);
}

#[test]
fn absorb_set() {
    let mut s = PresetSession::begin(Mode::HPattern);
    assert_eq!(s.absorb_set(FF_LEVEL, 0.25, 0).status, 0);
    assert_eq!(s.absorb_get(FF_LEVEL, 0).value, 0.25, "staged");

    // Duplicate ids preserve insertion order, config uses last value
    s.absorb_set(FF_LEVEL, 0.75, 0);
    let crc = host_crc(&[(FF_LEVEL, 0.25), (FF_LEVEL, 0.75)]);
    let (cfg, blob) = s.commit(&commit_cmd(2, crc)).unwrap();
    let parsed = PresetBlob::parse(&blob).unwrap();
    assert_eq!(parsed.entry(0), Some((FF_LEVEL, 0.25)));
    assert_eq!(parsed.entry(1), Some((FF_LEVEL, 0.75)));
    assert_eq!(cfg.param_get(FF_LEVEL).unwrap(), 0.75);

    let mut s = PresetSession::begin(Mode::HPattern);
    let entries = vec![(FF_LEVEL, 0.5); PresetSession::MAX_ENTRIES];
    for &(id, v) in &entries {
        assert_eq!(s.absorb_set(id, v, 0).status, 0);
    }
    assert_eq!(s.absorb_set(FF_LEVEL, 0.5, 0).status, 3, "over cap");
    let cmd = commit_cmd(entries.len() as u16, host_crc(&entries));
    assert_eq!(s.commit(&cmd).unwrap_err(), PresetStatusCode::InvalidParams);
}

#[test]
fn blob_config() {
    let entries = &[(FF_LEVEL, 0.5f32)];
    let buf = make_blob(Mode::HPattern as u8, b"test", entries);
    let (mode, cfg) = config_from_blob(&buf).expect("blob parse");
    assert_eq!(mode, Mode::HPattern);
    assert_eq!(cfg.param_get(FF_LEVEL).unwrap(), 0.5);

    let bad_mode = make_blob(0xEE, b"x", entries);
    assert_eq!(
        config_from_blob(&bad_mode).unwrap_err(),
        BlobError::UnknownMode
    );

    let partial = make_blob(Mode::HPattern as u8, b"test", &[(PARAM_TEST_UNKNOWN, 0.5)]);
    let err = config_from_blob(&partial).unwrap_err();
    assert_eq!(err, BlobError::InvalidParams { rejected: 1 });
}

#[test]
fn idle_resets_on_activity() {
    let mut s = PresetSession::begin(Mode::HPattern);
    std::thread::sleep(Duration::from_millis(30));
    assert!(s.idle_for() >= Duration::from_millis(30));

    s.absorb_set(FF_LEVEL, 0.5, 0);
    assert!(s.idle_for() < Duration::from_millis(30));

    std::thread::sleep(Duration::from_millis(30));
    s.absorb_get(FF_LEVEL, 0);
    assert!(s.idle_for() < Duration::from_millis(30));
}

/// Staging has no running shifter, group 0x08 returns raw explicit value
#[test]
fn gear_map_get_raw() {
    let mut s = PresetSession::begin(Mode::Truck);
    let id = gear_map_input_param(3, 0);
    assert_eq!(s.absorb_get(id, 0).value, 0.0, "unset reads 0");
    s.absorb_set(id, 7.0, 0);
    assert_eq!(s.absorb_get(id, 0).value, 7.0);
    s.absorb_set(id, GEAR_BLOCKED as f32, 0);
    let reply = s.absorb_get(id, 0);
    assert_eq!(reply.status, ParamStatus::Ok as u8);
    assert_eq!(reply.value, GEAR_BLOCKED as f32);
}

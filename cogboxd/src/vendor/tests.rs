use super::*;
use syncro_protocol::PKT_PRESET_STATUS;
use syncro_protocol::preset::PRESET_NAME_MAX;
use syncro_protocol::{CMD_DEV_SCAN, Cmd};

fn telemetry() -> Telemetry {
    Telemetry {
        gear: 3,
        ..Default::default()
    }
}

fn commit() -> PresetCommit {
    let mut c = PresetCommit {
        slot: 3,
        count: 2,
        crc32: 0xAABBCCDD,
        name_len: 0,
        name: [0u8; PRESET_NAME_MAX],
        seq: 0x44,
    };
    c.set_name(b"x");
    c
}

fn save() -> PresetSave {
    let mut s = PresetSave {
        slot: 4,
        name_len: 0,
        name: [0u8; PRESET_NAME_MAX],
        seq: 0x55,
    };
    s.set_name(b"y");
    s
}

const RESET: PresetResetSlot = PresetResetSlot {
    slot: 6,
    mode: Mode::Sequential,
    seq: 0x81,
};
const CMD_A: Cmd = Cmd {
    sub: CMD_DEV_SCAN,
    seq: 1,
    arg: 0,
};
/// Unknown sub-command absorbed and left to consumer
const CMD_B: Cmd = Cmd {
    sub: 0x7F,
    seq: 0x42,
    arg: 0xDEADBEEF,
};

/// Every report kind; list kinds twice, order check
fn every_kind() -> Vec<[u8; TELEMETRY_LEN]> {
    vec![
        telemetry().encode(),
        ModeSelect {
            mode: Mode::Sequential,
        }
        .encode(),
        ParamSet {
            id: 0x1234,
            value: 2.5,
            seq: 0x11,
        }
        .encode(),
        ParamSet {
            id: 2,
            value: 2.0,
            seq: 2,
        }
        .encode(),
        ParamGet {
            id: 0x5678,
            seq: 0x22,
        }
        .encode(),
        PresetBegin {
            mode: Mode::Sequential,
            seq: 0x33,
        }
        .encode(),
        commit().encode(),
        save().encode(),
        PresetRecall { slot: 1, seq: 0x66 }.encode(),
        PresetInfo { slot: 0, seq: 0x01 }.encode(),
        PresetInfo { slot: 2, seq: 0x02 }.encode(),
        PresetAbort { seq: 0x77 }.encode(),
        RESET.encode(),
        PresetClearLast { seq: 0x82 }.encode(),
        PresetDeleteSlot { slot: 7, seq: 0x83 }.encode(),
        PresetStateGet { seq: 0x91 }.encode(),
        PresetStateGet { seq: 0x92 }.encode(),
        CMD_A.encode(),
        CMD_B.encode(),
    ]
}

fn absorb_all(pkts: &[[u8; TELEMETRY_LEN]]) -> Vendor {
    let mut v = Vendor::default();
    for p in pkts {
        v.absorb(p);
    }
    v
}

/// Every accumulator empty; excludes `bad_version`
fn untouched(v: &Vendor) -> bool {
    v.tele.is_none()
        && v.mode.is_none()
        && v.sets.is_empty()
        && v.gets.is_empty()
        && v.preset_begin.is_none()
        && v.preset_commit.is_none()
        && v.preset_recall.is_none()
        && v.preset_info.is_empty()
        && v.preset_save.is_none()
        && v.preset_abort.is_none()
        && v.preset_reset_slot.is_none()
        && v.preset_clear_last.is_none()
        && v.preset_delete_slot.is_none()
        && v.preset_state_gets.is_empty()
        && v.cmd.is_none()
}

#[test]
fn report_demux() {
    let v = absorb_all(&every_kind());
    assert_eq!(v.tele, Some(telemetry()));
    assert_eq!(v.mode, Some(Mode::Sequential));
    assert_eq!(v.sets, vec![(0x1234, 2.5, 0x11), (2, 2.0, 2)]);
    assert_eq!(v.gets, vec![(0x5678, 0x22)]);
    assert_eq!(v.preset_begin, Some((Mode::Sequential, 0x33)));
    assert_eq!(v.preset_commit, Some(commit()));
    assert_eq!(v.preset_save, Some(save()));
    assert_eq!(v.preset_recall, Some((1, 0x66)));
    assert_eq!(v.preset_info, vec![(0, 0x01), (2, 0x02)]);
    assert_eq!(v.preset_abort, Some(0x77));
    assert_eq!(v.preset_reset_slot, Some(RESET));
    assert_eq!(v.preset_clear_last, Some(0x82));
    assert_eq!(v.preset_delete_slot, Some((7, 0x83)));
    assert_eq!(v.preset_state_gets, vec![0x91, 0x92]);
    assert_eq!(v.cmd, Some(CMD_B), "last CMD kept");
    assert!(!v.bad_version);
}

#[test]
fn wrong_version_stores_nothing() {
    for mut buf in every_kind() {
        buf[1] = 0xFF;
        let v = absorb_all(&[buf]);
        assert!(v.bad_version, "type {:#04x} unflagged", buf[0]);
        assert!(untouched(&v), "type {:#04x} stored", buf[0]);
    }
}

#[test]
fn preset_status_ignored() {
    let mut buf = [0u8; TELEMETRY_LEN];
    buf[0] = PKT_PRESET_STATUS;
    buf[1] = PROTO_VERSION;
    let v = absorb_all(&[buf]);
    assert!(untouched(&v));
    assert!(!v.bad_version);
}

#[test]
fn telemetry_mode_separate() {
    let v = absorb_all(&[telemetry().encode()]);
    assert_eq!(v.tele, Some(telemetry()));
    assert!(v.mode.is_none());
    assert!(!v.bad_version);

    let mode = ModeSelect {
        mode: Mode::Sequential,
    };
    let v = absorb_all(&[mode.encode()]);
    assert_eq!(v.mode, Some(Mode::Sequential));
    assert!(v.tele.is_none());
    assert!(!v.bad_version);
}

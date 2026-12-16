use super::*;
use cogbox_sim::{ChannelConfig, Combo, Detent, Region};
use syncro_protocol::ParamStatus;
use syncro_protocol::params::{
    BF_STATUS, BF_VENDOR, FF_LEVEL, FUNCTION_INPUT_UNMAPPED, GEAR_BLOCKED, PARAM_TEST_UNKNOWN,
    WIRE_MAX_ROLES, binding_param, function_input_param, gear_map_input_param,
    gear_map_output_param,
};

/// No held nodes, resolved bindings report unattached
const NO_HELD: [Option<u8>; WIRE_MAX_ROLES as usize] = [None; WIRE_MAX_ROLES as usize];

fn many_devs() -> Vec<ScannedDev> {
    (0..40)
        .map(|i| ScannedDev {
            event_num: i,
            name: format!("d{i}"),
            vendor: 1,
            product: 2,
            caps: 0,
        })
        .collect()
}

#[test]
fn scan_reply_budget_trailer() {
    let binding = Bindings::default();
    let devs = many_devs();

    for budget in 0..8usize {
        let reply = build_scan_reply(&devs, &binding, &NO_HELD, 7, budget);
        let len = reply.len();
        if budget < 2 {
            assert_eq!(len, 2, "budget {budget}: trailer only");
        } else {
            assert!(len <= budget, "budget {budget}: reply {len}");
        }
        let status = CmdStatus::parse(&reply[len - 1]).expect("status last");
        assert_eq!(status.sub, CMD_DEV_SCAN);
        assert_eq!(status.seq, 7);
        assert_eq!(status.status, CmdStatusCode::Ok as u8);
        let end = DevInfo::parse(&reply[len - 2]).expect("end marker");
        assert!(end.is_end());
        let entry_count = len.saturating_sub(2) as u8;
        assert_eq!(end.idx, entry_count);
        assert_eq!(end.total, entry_count);
        assert_eq!(status.detail, entry_count as u32);
    }
}

#[test]
fn button_reply_truncated() {
    let codes: Vec<u16> = (0..500).collect();
    let pressed = vec![false; codes.len()];

    let budget = 5;
    let reply = build_dev_buttons_reply(1, &codes, &pressed, 0x11, budget);
    assert!(reply.len() <= budget, "over budget");

    let pkts: Vec<DevButtons> = reply[..reply.len() - 1]
        .iter()
        .map(|p| DevButtons::parse(p).expect("dev buttons packet"))
        .collect();
    let total = pkts[0].total;
    assert!(pkts.iter().all(|p| p.total == total));

    let end = pkts.last().unwrap();
    assert_eq!(end.idx, total);
    assert_eq!(end.count, 0);

    // Truncation caps streamed codes at data-packet budget
    const TRAILER: usize = 2;
    let data_packets = budget.saturating_sub(TRAILER).min(u8::MAX as usize);
    let cap = data_packets * DEV_BUTTONS_MAX_PER_PKT;
    let streamed: usize = pkts[..pkts.len() - 1]
        .iter()
        .map(|p| p.count as usize)
        .sum();
    assert_eq!(streamed, cap);

    let status = CmdStatus::parse(reply.last().unwrap()).expect("status");
    assert_eq!(status.sub, CMD_DEV_BUTTONS);
    assert_eq!(status.seq, 0x11);
    assert_eq!(status.detail, (pkts.len() - 1) as u32);
}

#[test]
fn scan_reply_no_evict() {
    let mut outbox = Outbox::default();
    assert!(outbox.try_push([0xAA; syncro_protocol::TELEMETRY_LEN]));

    let binding = Bindings::default();
    let reply = build_scan_reply(&many_devs(), &binding, &NO_HELD, 1, outbox.budget());
    assert!(outbox.try_admit(&reply), "reply over budget");

    let mut bytes = Vec::new();
    outbox.drain(&mut bytes);
    assert_eq!(
        &bytes[..syncro_protocol::TELEMETRY_LEN],
        &[0xAAu8; syncro_protocol::TELEMETRY_LEN][..]
    );
}

#[test]
fn busy_atomic() {
    let mut outbox = Outbox::default();
    for _ in 0..(crate::outbox::MAX_QUEUED - 1) {
        assert!(outbox.try_push([0; syncro_protocol::TELEMETRY_LEN]));
    }
    assert_eq!(outbox.budget(), 1);
    send_busy(&mut outbox, CMD_DEV_SCAN, 9);
    assert_eq!(outbox.budget(), 0, "busy dropped");

    let mut outbox = Outbox::default();
    assert!(outbox.try_push([0xAA; syncro_protocol::TELEMETRY_LEN]));
    for _ in 1..crate::outbox::MAX_QUEUED {
        assert!(outbox.try_push([0; syncro_protocol::TELEMETRY_LEN]));
    }
    assert_eq!(outbox.budget(), 0);
    send_busy(&mut outbox, CMD_DEV_SCAN, 9);
    assert_eq!(outbox.budget(), 0, "busy admitted");

    let mut bytes = Vec::new();
    outbox.drain(&mut bytes);
    assert_eq!(bytes[0], 0xAA, "sentinel evicted");
}

/// One `apply_params` scenario; replies in set-then-get order
#[derive(Default)]
struct ParamCase {
    name: &'static str,
    pre: Vec<(u16, f32)>,
    sets: Vec<(u16, f32, u8)>,
    gets: Vec<(u16, u8)>,
    any_set: bool,
    binding_changed: bool,
    fn_input_changed: bool,
    statuses: Vec<ParamStatus>,
    values: Vec<f32>,
}

#[test]
fn param_batch() {
    use ParamStatus as P;
    let ff_lo = 10000.0 / 32767.0;
    let ff_hi = 20000.0 / 32767.0;
    let cases: Vec<ParamCase> = vec![
        ParamCase {
            name: "sim set acks applied value",
            sets: vec![(FF_LEVEL, ff_lo, 0x5A)],
            any_set: true,
            statuses: vec![P::Ok],
            values: vec![ff_lo],
            ..Default::default()
        },
        ParamCase {
            name: "unknown id fails",
            sets: vec![(PARAM_TEST_UNKNOWN, 1.0, 0)],
            statuses: vec![P::UnknownId],
            values: vec![1.0],
            ..Default::default()
        },
        ParamCase {
            name: "get returns current value",
            pre: vec![(FF_LEVEL, ff_lo)],
            gets: vec![(FF_LEVEL, 0x33)],
            statuses: vec![P::Ok],
            values: vec![ff_lo],
            ..Default::default()
        },
        ParamCase {
            name: "order preserved, last kept",
            sets: vec![(FF_LEVEL, ff_lo, 1), (FF_LEVEL, ff_hi, 2)],
            any_set: true,
            statuses: vec![P::Ok, P::Ok],
            values: vec![ff_lo, ff_hi],
            ..Default::default()
        },
        ParamCase {
            name: "binding vendor set stores and replies stored value",
            sets: vec![(binding_param(1, BF_VENDOR), 1234.0, 0x10)],
            binding_changed: true,
            statuses: vec![P::Ok],
            values: vec![1234.0],
            ..Default::default()
        },
        ParamCase {
            name: "binding status write rejected read-only",
            sets: vec![(binding_param(0, BF_STATUS), 1.0, 0)],
            statuses: vec![P::OutOfRange],
            values: vec![0.0],
            ..Default::default()
        },
        ParamCase {
            name: "binding status get returns current status",
            gets: vec![(binding_param(0, BF_STATUS), 0x77)],
            statuses: vec![P::Ok],
            values: vec![0.0],
            ..Default::default()
        },
        ParamCase {
            name: "mixed sim and binding batch preserves order and flags",
            sets: vec![
                (FF_LEVEL, ff_hi, 1),
                (binding_param(2, BF_VENDOR), 900.0, 2),
            ],
            any_set: true,
            binding_changed: true,
            statuses: vec![P::Ok, P::Ok],
            values: vec![ff_hi, 900.0],
            ..Default::default()
        },
        ParamCase {
            name: "function input set stores and replies stored value",
            sets: vec![(function_input_param(1, 3), 304.0, 0x20)],
            fn_input_changed: true,
            statuses: vec![P::Ok],
            values: vec![304.0],
            ..Default::default()
        },
        ParamCase {
            name: "function input out-of-range role rejected",
            sets: vec![(function_input_param(WIRE_MAX_ROLES, 0), 1.0, 0)],
            statuses: vec![P::OutOfRange],
            values: vec![1.0],
            ..Default::default()
        },
        ParamCase {
            name: "function input NaN rejected, stored value kept",
            pre: vec![(function_input_param(0, 0), 42.0)],
            sets: vec![(function_input_param(0, 0), f32::NAN, 0)],
            statuses: vec![P::OutOfRange],
            values: vec![42.0],
            ..Default::default()
        },
        ParamCase {
            name: "function input get returns current code",
            gets: vec![(function_input_param(2, 0), 0x99)],
            statuses: vec![P::Ok],
            values: vec![FUNCTION_INPUT_UNMAPPED as f32],
            ..Default::default()
        },
    ];

    for case in cases {
        let name = case.name;
        let mut cfg = ChannelConfig::default();
        let mut binding = Bindings::default();
        for &(id, val) in &case.pre {
            match syncro_protocol::params::decode(id) {
                ParamAddr::Binding { role, field } => {
                    assert!(binding.set_field(role, field, val), "{name}: pre {id:#x}");
                }
                ParamAddr::FunctionInput { role, slot } => {
                    assert!(binding.set_fn_input(role, slot, val), "{name}: pre {id:#x}");
                }
                _ => cfg.param_set(id, val).unwrap(),
            }
        }
        let outcome = apply_params(
            &mut cfg,
            &mut binding,
            &NO_HELD,
            &case.sets,
            &case.gets,
            None,
        );
        assert_eq!(outcome.any_set, case.any_set, "{name}: any_set");
        assert_eq!(
            outcome.binding_changed, case.binding_changed,
            "{name}: binding_changed"
        );
        assert_eq!(
            outcome.fn_input_changed, case.fn_input_changed,
            "{name}: fn_input_changed"
        );
        let want_ids: Vec<u16> = case
            .sets
            .iter()
            .map(|s| s.0)
            .chain(case.gets.iter().map(|g| g.0))
            .collect();
        let want_seqs: Vec<u8> = case
            .sets
            .iter()
            .map(|s| s.2)
            .chain(case.gets.iter().map(|g| g.1))
            .collect();
        assert_eq!(outcome.replies.len(), want_ids.len(), "{name}: reply count");
        for (i, r) in outcome.replies.iter().enumerate() {
            assert_eq!(r.id, want_ids[i], "{name}: reply {i} id");
            assert_eq!(r.seq, want_seqs[i], "{name}: reply {i} seq");
            assert_eq!(r.status, case.statuses[i] as u8, "{name}: reply {i} status");
            assert!(
                (r.value - case.values[i]).abs() < 0.001,
                "{name}: reply {i} value {} != {}",
                r.value,
                case.values[i]
            );
        }
    }
}

#[test]
fn dev_buttons_stream() {
    let codes: Vec<u16> = (0..30).collect();
    let mut pressed = vec![false; 30];
    pressed[0] = true;
    pressed[24] = true;
    let pkts = build_dev_buttons_stream(1, &codes, &pressed);
    assert_eq!(pkts.len(), 3);
    assert_eq!(pkts[0].role, 1);
    assert_eq!(pkts[0].idx, 0);
    assert_eq!(pkts[0].total, 2);
    assert_eq!(pkts[0].count, 24);
    assert_eq!(&pkts[0].codes[..5], &[0, 1, 2, 3, 4]);
    assert_eq!(pkts[0].pressed, 1);
    // Pressed bits are packet-local, code 24 is bit 0 of second packet
    assert_eq!(pkts[1].idx, 1);
    assert_eq!(pkts[1].total, 2);
    assert_eq!(pkts[1].count, 6);
    assert_eq!(pkts[1].codes[6], 0);
    assert_eq!(pkts[1].pressed, 1);
    assert!(!pkts[1].is_end());
    assert_eq!(pkts[2].idx, 2);
    assert_eq!(pkts[2].total, 2);
    assert_eq!(pkts[2].count, 0);
    assert_eq!(pkts[2].pressed, 0);
    assert!(pkts[2].is_end());

    let pkts = build_dev_buttons_stream(0, &[], &[]);
    assert_eq!(pkts.len(), 1);
    assert_eq!(pkts[0].idx, 0);
    assert_eq!(pkts[0].total, 0);
    assert_eq!(pkts[0].count, 0);
    assert_eq!(pkts[0].pressed, 0);
    assert!(pkts[0].is_end());

    let codes: Vec<u16> = (0..5).collect();
    let pkts = build_dev_buttons_stream(0, &codes, &[true]);
    assert_eq!(pkts.len(), 2);
    assert_eq!(pkts[0].count, 5);
    assert_eq!(pkts[0].pressed, 1);
    assert_eq!(pkts[1].pressed, 0);
    let pkts = build_dev_buttons_stream(0, &codes[..3], &[]);
    assert_eq!(pkts[0].pressed, 0);
    assert_eq!(pkts[1].pressed, 0);

    let codes: Vec<u16> = (0..40).collect();
    let pkts = build_dev_buttons_stream(1, &codes, &[true; 40]);
    let end = pkts.last().unwrap();
    assert!(end.is_end());
    assert_eq!(end.count, 0);
    assert_eq!(end.pressed, 0);
    assert_ne!(pkts[0].pressed, 0);
}

fn truck_gear3(gear_map_mode: u8) -> (Shifter, ChannelConfig) {
    let click = Detent {
        half_width: 0.15,
        gear: 3,
        ..Detent::click(Vec2 { x: 0.0, y: -0.6 })
    };
    let ch = Region::slot(Vec2 { x: 0.0, y: -1.0 }, Vec2 { x: 0.0, y: 1.0 }).with_detents(&[click]);
    let cfg = ChannelConfig {
        channel: ch,
        gear_map_mode,
        ..ChannelConfig::default()
    };
    (Shifter::from_mode(Mode::Truck, cfg).unwrap(), cfg)
}

fn learn_cell(s: &mut Shifter, combo: Combo, host_gear: i8) {
    s.set_combo(combo);
    let live = |gear: i8| Telemetry {
        running: true,
        paused: false,
        gear,
        ..Default::default()
    };
    let mut at = Instant::now();
    for _ in 0..2 {
        s.update(0.0, -0.8, Some(&live(0)), at);
        at += Duration::from_millis(1);
        s.update(0.0, -0.8, Some(&live(host_gear)), at);
        at += Duration::from_millis(160);
        s.update(0.0, -0.8, Some(&live(host_gear)), at);
        at += Duration::from_millis(1);
    }
}

fn live_get(
    cfg: &mut ChannelConfig,
    s: &mut Shifter,
    sets: &[(u16, f32, u8)],
    id: u16,
) -> ParamValue {
    let mut out = apply_params(
        cfg,
        &mut Bindings::default(),
        &NO_HELD,
        sets,
        &[(id, 0)],
        Some(s),
    );
    assert_eq!(out.replies.len(), sets.len() + 1);
    out.replies.pop().unwrap()
}

/// Group 0x08 returns effective map, group 0x09 raw config
#[test]
fn gear_map_get_tiers() {
    let id = gear_map_input_param(3, 0);
    let id_rh = gear_map_input_param(3, 0b10);
    let ok = ParamStatus::Ok as u8;

    let (mut s, mut cfg) = truck_gear3(1);
    let r = live_get(&mut cfg, &mut s, &[(id, 7.0, 0)], id);
    assert_eq!(r.value, 7.0, "same-batch effective");
    assert_eq!(cfg.param_get(id).unwrap(), 7.0, "raw explicit");

    // Blocked distinct from unset (0)
    let r = live_get(&mut cfg, &mut s, &[(id, GEAR_BLOCKED as f32, 0)], id);
    assert_eq!((r.value, r.status), (GEAR_BLOCKED as f32, ok), "blocked");
    assert_eq!(
        cfg.param_get(id).unwrap(),
        GEAR_BLOCKED as f32,
        "blocked raw"
    );

    let id_out = gear_map_output_param(3, 0);
    cfg.param_set(id_out, 9.0).unwrap();
    s.reconfigure(cfg);
    assert_eq!(
        live_get(&mut cfg, &mut s, &[], id_out).value,
        9.0,
        "0x09 raw"
    );

    let r = live_get(&mut cfg, &mut s, &[], gear_map_input_param(0, 0));
    let unknown = ParamStatus::UnknownId as u8;
    assert_eq!((r.value, r.status), (0.0, unknown), "pocket 0");

    let (mut s, mut cfg) = truck_gear3(0);
    assert!(s.gear_map().identity_fallback());
    assert_eq!(
        live_get(&mut cfg, &mut s, &[], id).value,
        3.0,
        "mode 0 identity"
    );
    assert_eq!(
        live_get(&mut cfg, &mut s, &[], id_rh).value,
        0.0,
        "mode 0 other combo"
    );

    let (mut s, mut cfg) = truck_gear3(1);
    let combo = Combo {
        range_high: true,
        split_od: false,
    };
    learn_cell(&mut s, combo, 7);
    assert_eq!(s.gear_map().measured(3, combo), Some(7), "cell learned");
    assert_eq!(
        live_get(&mut cfg, &mut s, &[], id_rh).value,
        7.0,
        "learned effective"
    );
    assert_eq!(cfg.param_get(id_rh).unwrap(), 0.0, "learned raw unset");
}

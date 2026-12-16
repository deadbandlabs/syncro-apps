use super::*;
use crate::test_support::role_cfg;
use syncro_protocol::params::{FN_RANGE_SPLIT, FN_REVERSE_LOCKOUT};
use syncro_protocol::{DEV_CAP_ABS_X, DEV_CAP_ABS_Y, DEV_CAP_FF_CONSTANT, DEV_CAP_KEYS};

const MAIN: u32 = DEV_CAP_ABS_X | DEV_CAP_ABS_Y | DEV_CAP_FF_CONSTANT;
const ACC: u32 = DEV_CAP_KEYS;

fn dev(event_num: u8, vendor: u16, product: u16, caps: u32) -> ScannedDev {
    ScannedDev {
        event_num,
        name: format!("dev{event_num}"),
        vendor,
        product,
        caps,
    }
}

const N: usize = WIRE_MAX_ROLES as usize;

/// One `resolve` scenario, arrays padded with Auto / None / Unbound / FN_NONE
struct ResolveCase {
    name: &'static str,
    roles: [RoleConfig; N],
    devs: Vec<ScannedDev>,
    bound: [Option<u8>; N],
    status: [BindStatus; N],
    functions: [u8; N],
    fn_assigned: bool,
}

fn rc(mode: MatchMode, vendor: u16, product: u16) -> RoleConfig {
    role_cfg(mode, vendor, product, FN_NONE)
}

fn pad<T: Copy>(head: &[T], fill: T) -> [T; N] {
    let mut a = [fill; N];
    a[..head.len()].copy_from_slice(head);
    a
}

fn resolve_cases() -> Vec<ResolveCase> {
    use BindStatus as S;
    let auto = RoleConfig::default;
    let mut cases = Vec::new();
    let mut push = |name: &'static str,
                    roles: &[RoleConfig],
                    devs: Vec<ScannedDev>,
                    bound: &[Option<u8>],
                    status: &[S],
                    functions: &[u8],
                    fn_assigned: bool| {
        cases.push(ResolveCase {
            name,
            roles: pad(roles, auto()),
            devs,
            bound: pad(bound, None),
            status: pad(status, S::Unbound),
            functions: pad(functions, FN_NONE),
            fn_assigned,
        });
    };
    push(
        "auto binds main; accessory auto unbound",
        &[],
        vec![dev(0, 1, 2, MAIN), dev(3, 4, 5, ACC)],
        &[Some(0)],
        &[S::Bound],
        &[FN_FFB_STICK],
        true,
    );
    push(
        "pinned accessory binds its VID/PID",
        &[auto(), rc(MatchMode::Pinned, 4, 5)],
        vec![dev(0, 1, 2, MAIN), dev(3, 4, 5, ACC)],
        &[Some(0), Some(3)],
        &[S::Bound, S::Bound],
        &[FN_FFB_STICK],
        true,
    );
    for (name, devs) in [
        (
            "two mains ascending",
            vec![dev(2, 1, 2, MAIN), dev(5, 3, 4, MAIN)],
        ),
        (
            "two mains descending",
            vec![dev(5, 3, 4, MAIN), dev(2, 1, 2, MAIN)],
        ),
    ] {
        push(name, &[], devs, &[], &[S::Ambiguous], &[], false);
    }
    push(
        "accessories only: role 0 unbound",
        &[],
        vec![dev(1, 1, 2, ACC), dev(4, 3, 4, ACC)],
        &[],
        &[],
        &[],
        false,
    );
    push("no devices", &[], vec![], &[], &[], &[], false);
    push(
        "pinned role 0 over event order",
        &[rc(MatchMode::Pinned, 0xAAAA, 0xBBBB)],
        vec![dev(0, 0x1111, 0x2222, MAIN), dev(5, 0xAAAA, 0xBBBB, MAIN)],
        &[Some(5)],
        &[S::Bound],
        &[FN_FFB_STICK],
        true,
    );
    for (name, role0, devs) in [
        (
            "pinned role 0 absent waits",
            rc(MatchMode::Pinned, 0xAAAA, 0xBBBB),
            vec![dev(0, 0x1111, 0x2222, MAIN)],
        ),
        (
            "pinned role 0 present but not main waits",
            rc(MatchMode::Pinned, 0x1111, 0x2222),
            vec![dev(0, 0x1111, 0x2222, ACC)],
        ),
    ] {
        push(name, &[role0], devs, &[], &[S::WaitingPinned], &[], false);
    }
    push(
        "pinned role 0 main binds",
        &[rc(MatchMode::Pinned, 0x1111, 0x2222)],
        vec![dev(2, 0x1111, 0x2222, MAIN)],
        &[Some(2)],
        &[S::Bound],
        &[FN_FFB_STICK],
        true,
    );
    push(
        "disabled role 0 frees its device for a pinned accessory",
        &[
            rc(MatchMode::Disabled, 0, 0),
            rc(MatchMode::Pinned, 0x1111, 0x2222),
        ],
        vec![dev(0, 0x1111, 0x2222, MAIN), dev(3, 4, 5, ACC)],
        &[None, Some(0)],
        &[S::Unbound, S::Bound],
        &[],
        false,
    );
    push(
        "role 0 claim: invisible to role 1",
        &[
            rc(MatchMode::Pinned, 0x1111, 0x2222),
            rc(MatchMode::Pinned, 0x3333, 0x4444),
        ],
        vec![dev(0, 0x1111, 0x2222, MAIN), dev(1, 0x3333, 0x4444, ACC)],
        &[Some(0), Some(1)],
        &[S::Bound, S::Bound],
        &[FN_FFB_STICK],
        true,
    );
    push(
        "pinned accessory binds without main class",
        &[
            rc(MatchMode::Disabled, 0, 0),
            rc(MatchMode::Pinned, 0x3333, 0x4444),
        ],
        vec![dev(0, 0x1111, 0x2222, MAIN), dev(3, 0x3333, 0x4444, ACC)],
        &[None, Some(3)],
        &[S::Unbound, S::Bound],
        &[],
        false,
    );
    push(
        "accessory auto roles: unbound with accessories present",
        &[],
        vec![
            dev(0, 1, 2, MAIN),
            dev(1, 3, 4, ACC),
            dev(2, 5, 6, ACC),
            dev(3, 7, 8, ACC),
        ],
        &[Some(0)],
        &[S::Bound],
        &[FN_FFB_STICK],
        true,
    );
    for (name, role0) in [
        (
            "auto-assign never overwrites existing function",
            RoleConfig {
                function: FN_REVERSE_LOCKOUT,
                ..auto()
            },
        ),
        (
            "pinned role 0 never overwrites existing function",
            RoleConfig {
                function: FN_REVERSE_LOCKOUT,
                ..rc(MatchMode::Pinned, 0x1111, 0x2222)
            },
        ),
    ] {
        push(
            name,
            &[role0],
            vec![dev(2, 0x1111, 0x2222, MAIN)],
            &[Some(2)],
            &[S::Bound],
            &[FN_REVERSE_LOCKOUT],
            false,
        );
    }
    cases
}

#[test]
fn resolve_table() {
    for case in resolve_cases() {
        let mut t = Bindings {
            cfg: BindingConfig {
                roles: case.roles,
                fn_inputs: [[FUNCTION_INPUT_UNMAPPED; WIRE_MAX_FUNCTION_INPUTS as usize]; N],
            },
            ..Default::default()
        };
        let fn_assigned = t.resolve(&case.devs, None);
        let name = case.name;
        assert_eq!(t.bound, case.bound, "{name}: bound");
        assert_eq!(t.status, case.status, "{name}: status");
        let functions: [u8; N] = std::array::from_fn(|r| t.cfg.roles[r].function);
        assert_eq!(functions, case.functions, "{name}: functions");
        assert_eq!(fn_assigned, case.fn_assigned, "{name}: fn_assigned");
        t.resolve(&case.devs, None);
        assert_eq!(t.bound, case.bound, "{name}: re-resolve bound");
        assert_eq!(t.status, case.status, "{name}: re-resolve status");
    }
}

#[test]
fn set_field_rejects() {
    let mut t = Bindings::default();

    assert!(!t.set_field(WIRE_MAX_ROLES, BF_MATCH, 1.0));
    assert!(!t.set_field(0, BF_STATUS, 1.0));
    assert!(!t.set_field(0, BF_MATCH, 7.0));
    assert!(!t.set_field(0, BF_VENDOR, f32::NAN));
    assert!(!t.set_field(0, 0x7, 1.0));
    assert_eq!(t.get_field(0, 0x7, None), None);

    assert!(t.set_field(0, BF_MATCH, 2.0));
    assert_eq!(t.get_field(0, BF_MATCH, None), Some(2.0));
    assert_eq!(t.cfg.roles[0].match_mode, MatchMode::Disabled);

    assert!(t.set_field(0, BF_VENDOR, 1234.0));
    assert!(t.set_field(0, BF_PRODUCT, 5678.0));
    assert!(t.set_field(0, BF_FUNCTION, 3.0));
    assert!(!t.set_field(0, BF_VENDOR, 70000.0));
    assert!(!t.set_field(0, BF_PRODUCT, -1.0));
    assert!(!t.set_field(0, BF_FUNCTION, 16.0));
    assert!(!t.set_field(0, BF_VENDOR, 1234.5));
    assert!(!t.set_field(0, BF_VENDOR, f32::INFINITY));
    assert_eq!(t.get_field(0, BF_VENDOR, None), Some(1234.0));
    assert_eq!(t.get_field(0, BF_PRODUCT, None), Some(5678.0));
    assert_eq!(t.get_field(0, BF_FUNCTION, None), Some(3.0));
    assert!(t.set_field(0, BF_VENDOR, 65535.0));
    assert!(t.set_field(0, BF_FUNCTION, 15.0));

    assert!(t.set_field(0, BF_MATCH, 0.0));
    assert!(t.set_field(0, BF_VENDOR, 123.0));
    t.resolve(&[dev(0, 123, 0, MAIN)], None);
    assert_eq!(
        t.get_field(0, BF_STATUS, None),
        Some(BindStatus::Unbound as u8 as f32)
    );
    assert_eq!(
        t.get_field(0, BF_STATUS, Some(0)),
        Some(BindStatus::Bound as u8 as f32)
    );
}

/// `(bound_role, claimed, pinned)` from `d` in the scan reply
fn annotated(t: &Bindings, d: &ScannedDev, held: &[Option<u8>; N]) -> (u8, bool, bool) {
    let mut info = DevInfo {
        event_num: d.event_num,
        vendor: d.vendor,
        product: d.product,
        ..Default::default()
    };
    t.annotate(d, held, &mut info);
    let flag = |f| info.flags & f != 0;
    (
        info.bound_role,
        flag(DEV_FLAG_CLAIMED),
        flag(DEV_FLAG_PINNED),
    )
}

#[test]
fn annotate_flags() {
    let mut t = Bindings::default();
    let main = dev(0, 1, 2, MAIN);
    let other = dev(7, 3, 4, 0);
    t.resolve(&[main.clone(), other.clone()], None);
    let mut held = [None; N];
    assert_eq!(
        annotated(&t, &main, &held),
        (0, false, false),
        "selected, not held"
    );
    held[0] = Some(main.event_num);
    assert_eq!(annotated(&t, &main, &held), (0, true, false), "held");
    let none = (DEV_ROLE_NONE, false, false);
    assert_eq!(annotated(&t, &other, &held), none, "other device");

    t.cfg.roles[0] = rc(MatchMode::Pinned, 1, 2);
    t.resolve(std::slice::from_ref(&main), None);
    assert_eq!(
        annotated(&t, &main, &held),
        (0, true, true),
        "pinned and held"
    );
}

#[test]
fn role0_needs_attach() {
    let mut t = Bindings::default();
    let d = dev(3, 1, 2, MAIN);
    t.resolve(std::slice::from_ref(&d), None);

    assert_eq!(t.bound[0], Some(3));
    assert_eq!(t.status[0], BindStatus::Bound);
    assert_eq!(t.reported_status(0, None), BindStatus::Unbound);

    assert_eq!(t.reported_status(0, Some(3)), BindStatus::Bound);

    assert_eq!(t.reported_status(0, Some(9)), BindStatus::Unbound);

    assert_eq!(t.bound[0], Some(3));
    assert_eq!(t.reported_status(0, None), BindStatus::Unbound);
}

#[test]
fn held_stick_reserved() {
    let mut t = Bindings::default();
    t.resolve(&[dev(5, 0xAAAA, 0xBBBB, MAIN)], None);
    let held0 = Some(5);
    assert_eq!(t.reported_status(0, held0), BindStatus::Bound);

    t.resolve(&[dev(5, 0xAAAA, 0xBBBB, MAIN)], held0);
    assert_eq!(t.bound[0], Some(5));
    assert_eq!(t.reported_status(0, held0), BindStatus::Bound);

    // event5 held until preset boundary, accessory pinned to it waits
    t.cfg.roles[1] = rc(MatchMode::Pinned, 0xAAAA, 0xBBBB);
    let devs = [dev(2, 0x1111, 0x2222, MAIN), dev(5, 0xAAAA, 0xBBBB, MAIN)];
    t.resolve(&devs, held0);
    // Two FFB candidates, role 0 ambiguous
    assert_eq!(t.bound[0], None);
    assert_eq!(t.status[0], BindStatus::Ambiguous);
    assert_eq!(t.bound[1], None, "accessory: FFB stick still held");
    assert_eq!(t.status[1], BindStatus::WaitingPinned);

    t.resolve(&devs, None);
    assert_eq!(t.bound[1], Some(5), "released node: accessory bound");
}

#[test]
fn unplugged_pin_wants_device() {
    let mut t = Bindings::default();
    t.cfg.roles[1] = RoleConfig {
        function: FN_RANGE_SPLIT,
        ..rc(MatchMode::Pinned, 3, 4)
    };

    t.resolve(&[dev(3, 3, 4, ACC)], None);
    assert_eq!(t.bound[1], Some(3));
    assert!(t.accessory_wants_device(1));

    t.resolve(&[], None);
    assert_eq!(t.bound[1], None);
    assert_eq!(t.status[1], BindStatus::WaitingPinned);
    assert!(t.accessory_wants_device(1));

    t.cfg.roles[1].function = FN_NONE;
    assert!(!t.accessory_wants_device(1));
    t.cfg.roles[1].function = FN_RANGE_SPLIT;
    t.cfg.roles[1].match_mode = MatchMode::Disabled;
    assert!(!t.accessory_wants_device(1));

    t.cfg.roles[1].match_mode = MatchMode::Auto;
    assert!(!t.accessory_wants_device(1));

    // Role 0 attaches separately
    t.cfg.roles[0].match_mode = MatchMode::Pinned;
    t.cfg.roles[0].function = FN_FFB_STICK;
    assert!(!t.accessory_wants_device(0));
}

#[test]
fn unheld_reports_outcome() {
    let mut t = Bindings::default();
    t.resolve(&[dev(2, 1, 2, MAIN), dev(5, 3, 4, MAIN)], None);
    assert_eq!(t.reported_status(0, None), BindStatus::Ambiguous);

    let mut t = Bindings::default();
    t.cfg.roles[0] = rc(MatchMode::Pinned, 0xAAAA, 0xBBBB);
    t.resolve(&[dev(0, 0x1111, 0x2222, MAIN)], None);
    assert_eq!(t.reported_status(0, None), BindStatus::WaitingPinned);
}

/// Catches: `--device VID:PID` lost after re-enumeration (event numbers swap),
/// CLI pin written into persisted config, saved pin winning over CLI,
/// accessory claiming CLI stick
#[test]
fn cli_role0_pin() {
    let mut t = Bindings::default();
    t.cfg.roles[0] = rc(MatchMode::Pinned, 9, 9); // saved UI pin
    t.cfg.roles[1] = rc(MatchMode::Pinned, 3, 4);
    t.set_cli_role0(Some((1, 2)));
    let wheel = |ev| dev(ev, 7, 7, MAIN);
    let stick = |ev| dev(ev, 1, 2, MAIN);
    let saved = t.cfg;

    assert!(t.resolve(&[wheel(1), stick(2), dev(3, 3, 4, ACC)], None));
    assert_eq!(t.bound[..2], [Some(2), Some(3)], "CLI pin by VID/PID");
    let pin = |r: RoleConfig| (r.match_mode, r.vendor, r.product);
    assert_eq!(
        pin(t.cfg.roles[0]),
        pin(saved.roles[0]),
        "saved pin untouched"
    );

    t.resolve(&[stick(1), wheel(2)], None);
    assert_eq!(t.bound[0], Some(1), "event numbers swapped");

    t.resolve(&[wheel(1)], None);
    assert_eq!(t.bound[0], None, "stick gone");
    assert_eq!(t.status[0], BindStatus::WaitingPinned, "stick gone");

    t.cfg.roles[1] = rc(MatchMode::Pinned, 1, 2);
    t.resolve(&[stick(4)], None);
    assert_eq!(t.bound[..2], [Some(4), None], "accessory pin on CLI stick");
}

/// Literal wire/disk values that on-device files and hosts depend on
/// A round trip cannot catch a reorder
#[test]
fn wire_discriminants() {
    for (m, b) in [
        (MatchMode::Auto, 0),
        (MatchMode::Pinned, 1),
        (MatchMode::Disabled, 2),
    ] {
        assert_eq!(m as u8, b);
        assert_eq!(MatchMode::from_u8(b), Some(m));
    }
    assert_eq!(MatchMode::from_u8(3), None);
    for (s, b) in [
        (BindStatus::Unbound, 0),
        (BindStatus::Bound, 1),
        (BindStatus::WaitingPinned, 2),
        (BindStatus::Ambiguous, 3),
    ] {
        assert_eq!(s as u8, b);
    }
    assert_eq!(
        (FN_FFB_STICK, FN_RANGE_SPLIT, FN_REVERSE_LOCKOUT),
        (0, 1, 2)
    );
    // FN_NONE is the top BF_FUNCTION nibble value
    assert_eq!((FN_NONE, BF_FUNCTION_MAX), (0xF, 0xF));

    let mut cfg = BindingConfig::default();
    cfg.roles[1] = role_cfg(MatchMode::Pinned, 0x1234, 0xABCD, FN_RANGE_SPLIT);
    cfg.fn_inputs[0][1] = 0x0130;
    let buf = encode_binding(&cfg);
    assert_eq!(&buf[..6], b"BIND\x02\x04", "magic, version, role count");
    assert_eq!(&buf[12..18], &[1, 1, 0x34, 0x12, 0xCD, 0xAB], "role 1");
    assert_eq!(
        &buf[FN_INPUT_OFFSET + 2..FN_INPUT_OFFSET + 4],
        &[0x30, 0x01]
    );
    assert_eq!(FN_INPUT_OFFSET, 30);
}

#[test]
fn encode_round_trip() {
    let roles = [
        role_cfg(MatchMode::Auto, 0, 0, FN_NONE),
        role_cfg(MatchMode::Pinned, 0x1111, 0x2222, 1),
        role_cfg(MatchMode::Disabled, 0x3333, 0x4444, 0),
        role_cfg(MatchMode::Pinned, 0xFFFF, 0x0001, 1),
    ];
    let mut map =
        [[FUNCTION_INPUT_UNMAPPED; WIRE_MAX_FUNCTION_INPUTS as usize]; WIRE_MAX_ROLES as usize];
    map[0][0] = 0x019;
    map[1][4] = 0x130;
    map[2][15] = FUNCTION_INPUT_UNMAPPED;
    map[3][1] = 0x2c0;
    let cfg = BindingConfig {
        roles,
        fn_inputs: map,
    };
    let buf = encode_binding(&cfg);
    assert_eq!(buf.len(), BINDING_FILE_LEN);
    assert_eq!(decode_binding(&buf), Some(cfg));
}

#[test]
fn decode_rejects() {
    let buf = encode_binding(&BindingConfig::default()).to_vec();
    // `fix_crc` isolates field check from CRC check
    let corrupt = |at: usize, val: u8, fix_crc: bool| {
        let mut bad = buf.clone();
        bad[at] = val;
        if fix_crc {
            let crc = crc32(&bad[0..CRC_OFFSET]);
            bad[CRC_OFFSET..CRC_OFFSET + 4].copy_from_slice(&crc.to_le_bytes());
        }
        decode_binding(&bad)
    };

    assert!(decode_binding(&buf[..buf.len() - 1]).is_none());
    assert!(corrupt(0, b'X', false).is_none());
    assert!(corrupt(4, 1, true).is_none(), "version");
    assert!(corrupt(5, 3, true).is_none(), "role count");
    assert!(corrupt(ROLES_OFFSET, buf[ROLES_OFFSET] ^ 0xFF, false).is_none());
    assert!(corrupt(FN_INPUT_OFFSET, buf[FN_INPUT_OFFSET] ^ 0xFF, false).is_none());
    assert!(corrupt(ROLES_OFFSET, 7, true).is_none(), "match mode");

    let mut cfg = BindingConfig::default();
    cfg.roles[2].function = 20;
    assert!(decode_binding(&encode_binding(&cfg)).is_none(), "function");

    cfg.roles[2].function = BF_FUNCTION_MAX;
    let back = decode_binding(&encode_binding(&cfg)).expect("in-range decode");
    assert_eq!(back.roles[2].function, BF_FUNCTION_MAX);
}

#[test]
fn set_config_keeps_bound() {
    let mut t = Bindings::default();
    t.resolve(&[dev(0, 1, 2, MAIN)], None);
    assert_eq!(t.bound[0], Some(0));
    assert_eq!(t.status[0], BindStatus::Bound);

    let mut new_roles = [RoleConfig::default(); WIRE_MAX_ROLES as usize];
    new_roles[0].match_mode = MatchMode::Disabled;
    t.cfg.roles = new_roles;
    assert_eq!(t.cfg.roles[0].match_mode, MatchMode::Disabled);
    assert_eq!(t.bound[0], Some(0));
    assert_eq!(t.status[0], BindStatus::Bound);
}

#[test]
fn fn_input_fields() {
    let mut t = Bindings::default();
    assert_eq!(
        t.cfg.fn_inputs,
        [[FUNCTION_INPUT_UNMAPPED; WIRE_MAX_FUNCTION_INPUTS as usize]; WIRE_MAX_ROLES as usize],
        "default is unmapped everywhere"
    );

    assert!(t.set_fn_input(1, 3, 0x130 as f32));
    assert_eq!(t.get_fn_input(1, 3), Some(0x130 as f32));
    assert!(t.set_fn_input(2, 0, FUNCTION_INPUT_UNMAPPED as f32));
    assert_eq!(t.get_fn_input(2, 0), Some(FUNCTION_INPUT_UNMAPPED as f32));

    assert!(!t.set_fn_input(WIRE_MAX_ROLES, 0, 1.0));
    assert!(!t.set_fn_input(0, WIRE_MAX_FUNCTION_INPUTS, 1.0));
    assert_eq!(t.get_fn_input(WIRE_MAX_ROLES, 0), None);
    assert_eq!(t.get_fn_input(0, WIRE_MAX_FUNCTION_INPUTS), None);

    assert!(t.set_fn_input(0, 0, 42.0));
    assert!(!t.set_fn_input(0, 0, f32::NAN));
    assert_eq!(t.get_fn_input(0, 0), Some(42.0));

    assert!(!t.set_fn_input(0, 1, 70000.0));
    assert_eq!(t.get_fn_input(0, 1), Some(FUNCTION_INPUT_UNMAPPED as f32));
    assert!(!t.set_fn_input(0, 1, 12.5));
    assert!(t.set_fn_input(0, 1, 65535.0));
    assert_eq!(t.get_fn_input(0, 1), Some(65535.0));
}

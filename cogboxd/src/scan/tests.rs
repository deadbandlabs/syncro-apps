use super::*;

const FIXTURES: &[(&str, u32, DevClass)] = &[
    (
        "ffb stick",
        DEV_CAP_ABS_X | DEV_CAP_ABS_Y | DEV_CAP_FF_CONSTANT | DEV_CAP_KEYS,
        DevClass::MainCandidate,
    ),
    (
        "analog stick no ff",
        DEV_CAP_ABS_X | DEV_CAP_ABS_Y | DEV_CAP_KEYS,
        DevClass::Accessory,
    ),
    (
        "ff no xy",
        DEV_CAP_FF_CONSTANT | DEV_CAP_KEYS,
        DevClass::Accessory,
    ),
    (
        "x only with ff",
        DEV_CAP_ABS_X | DEV_CAP_FF_CONSTANT,
        DevClass::Accessory,
    ),
    ("button box", DEV_CAP_KEYS, DevClass::Accessory),
    ("mouse", DEV_CAP_REL | DEV_CAP_KEYS, DevClass::Accessory),
    ("pedals", DEV_CAP_ABS_OTHER, DevClass::Accessory),
    ("power button", 0, DevClass::Other),
];

#[test]
fn classify_table() {
    for (label, caps, expected) in FIXTURES {
        assert_eq!(
            classify(*caps),
            *expected,
            "fixture {label}: caps={caps:#b}"
        );
    }
}

#[test]
fn parse_helpers() {
    assert_eq!(event_num(Path::new("/dev/input/event0")), Some(0));
    assert_eq!(event_num(Path::new("/dev/input/event12")), Some(12));
    assert_eq!(event_num(Path::new("/dev/input/mouse0")), None);
    assert_eq!(event_num(Path::new("/dev/input/event999")), None);
    assert_eq!(event_num(Path::new("/dev/input/eventX")), None);

    // Rightmost word covers bits 0..31, 0x1fff0000 contains bit 82
    let has = |s: &str, bit: u32, w: u32| bitmap_bits(s, w).contains(&bit);
    assert!(has("1 1fff0000 0 0", 0x52, 32));
    assert!(!has("1 1fff0000 0 0", 79, 32));
    assert!(!has("1 1fff0000 0 0", 93, 32));
    assert!(has("1", 0, 32));
    assert!(has("ff", 7, 32));
    assert!(has("10000", 16, 32));
    assert!(has("1", 0, 64));
    assert!(!has("zz ff", 40, 32));
    // ABS_OTHER is any axis except 0 and 1
    let other = |s: &str, w: u32| bitmap_bits(s, w).iter().any(|b| *b > 1);
    assert!(other("ff", 32));
    assert!(!other("3", 32));
    assert!(!other("0", 32));
}

// Target-board sysfs snapshots at W=32
struct Fixture {
    event_num: u8,
    name: &'static str,
    vendor: u16,
    product: u16,
    abs: &'static str,
    key: &'static str,
    rel: &'static str,
    ff: &'static str,
    caps: u32,
    class: DevClass,
}

const BOARD_FIXTURES: &[Fixture] = &[
    Fixture {
        event_num: 0,
        name: "Elgato Stream Deck XL",
        vendor: 0x0fd9,
        product: 0x006c,
        abs: "0",
        key: "10000 0 0 0 0 0 0 0",
        rel: "0",
        ff: "0",
        caps: DEV_CAP_KEYS,
        class: DevClass::Accessory,
    },
    Fixture {
        event_num: 1,
        name: "Winwing WINWING Orion Throttle Base II + F15EX HANDLE L + F15EX HANDLE R",
        vendor: 0x4098,
        product: 0xbd64,
        abs: "ff",
        key: "ffffffff ffffffff 0 0 0 0 0 0 0 0 0 0 0 0 ffff 0 0 0 0 0 0 0 0 0",
        rel: "0",
        ff: "0",
        caps: DEV_CAP_ABS_X | DEV_CAP_ABS_Y | DEV_CAP_ABS_OTHER | DEV_CAP_KEYS,
        class: DevClass::Accessory,
    },
    Fixture {
        event_num: 2,
        name: "Unknown SimHub Controller Remapper Bridge",
        vendor: 0x8888,
        product: 0x9778,
        abs: "3003f",
        key: "ffffffff ffffffff 0 0 0 0 0 0 0 0 0 0 0 0 ffff0000 0 0 0 0 0 0 0 0 0",
        rel: "0",
        ff: "0",
        caps: DEV_CAP_ABS_X | DEV_CAP_ABS_Y | DEV_CAP_ABS_OTHER | DEV_CAP_KEYS,
        class: DevClass::Accessory,
    },
    Fixture {
        event_num: 3,
        name: "Unknown SimHub Controller Remapper Bridge",
        vendor: 0x8888,
        product: 0x9778,
        abs: "0",
        key: "0",
        rel: "0",
        ff: "0",
        caps: 0,
        class: DevClass::Other,
    },
    Fixture {
        event_num: 4,
        name: "Saitek Saitek Pro Flight Quadrant",
        vendor: 0x06a3,
        product: 0x0c2d,
        abs: "7",
        key: "1ff 0 0 0 0 0 0 0 0 0",
        rel: "0",
        ff: "0",
        caps: DEV_CAP_ABS_X | DEV_CAP_ABS_Y | DEV_CAP_ABS_OTHER | DEV_CAP_KEYS,
        class: DevClass::Accessory,
    },
    Fixture {
        event_num: 5,
        name: "Gudsen MOZA AB9 FFB Base",
        vendor: 0x346e,
        product: 0x1000,
        abs: "300ff",
        key: "ffffffff ffffffff 0 0 0 0 0 0 0 0 0 0 0 0 ffff 0 0 0 0 0 0 0 0 0",
        rel: "0",
        ff: "1 1fff0000 0 0",
        caps: DEV_CAP_ABS_X
            | DEV_CAP_ABS_Y
            | DEV_CAP_ABS_OTHER
            | DEV_CAP_FF_CONSTANT
            | DEV_CAP_KEYS,
        class: DevClass::MainCandidate,
    },
];

fn write_sysfs_dev(
    root: &Path,
    event_num: u8,
    name: &str,
    vendor: u16,
    product: u16,
    [abs, key, rel, ff]: [&str; 4],
) {
    let dev = root.join(format!("event{event_num}/device"));
    std::fs::create_dir_all(dev.join("id")).unwrap();
    std::fs::create_dir_all(dev.join("capabilities")).unwrap();
    std::fs::write(dev.join("name"), name).unwrap();
    std::fs::write(dev.join("id/vendor"), format!("{vendor:04x}")).unwrap();
    std::fs::write(dev.join("id/product"), format!("{product:04x}")).unwrap();
    std::fs::write(dev.join("capabilities/abs"), abs).unwrap();
    std::fs::write(dev.join("capabilities/key"), key).unwrap();
    std::fs::write(dev.join("capabilities/rel"), rel).unwrap();
    std::fs::write(dev.join("capabilities/ff"), ff).unwrap();
}

#[test]
fn scan_sysfs_no_open() {
    let td = crate::test_support::TempDir::new("scan-in");
    let root = &td.0;
    for fx in BOARD_FIXTURES {
        let bitmaps = [fx.abs, fx.key, fx.rel, fx.ff];
        write_sysfs_dev(root, fx.event_num, fx.name, fx.vendor, fx.product, bitmaps);
    }

    let devs = scan_in(root, 32);
    assert_eq!(devs.len(), BOARD_FIXTURES.len(), "board devices");

    // `scan_in` sorts by event number
    for (d, fx) in devs.iter().zip(BOARD_FIXTURES) {
        let ev = fx.event_num;
        assert_eq!(d.event_num, ev);
        assert_eq!(d.name, fx.name, "name on event{ev}");
        assert_eq!(d.vendor, fx.vendor, "vendor on event{ev}");
        assert_eq!(d.product, fx.product, "product on event{ev}");
        assert_eq!(d.caps, fx.caps, "caps on event{ev}: got {:#b}", d.caps);
        assert_eq!(classify(d.caps), fx.class, "class on event{ev}");
    }
}

#[test]
fn scan_skips_bad_nodes() {
    let td = crate::test_support::TempDir::new("scan-skip");
    let root = &td.0;

    write_sysfs_dev(root, 0, "Keep", 1, 2, ["0"; 4]);
    write_sysfs_dev(root, 1, "", 3, 4, ["0"; 4]);
    std::fs::remove_file(root.join("event1/device/name")).unwrap();

    let devs = scan_in(root, 32);
    assert_eq!(devs.len(), 1, "unnamed node skipped");
    assert_eq!(devs[0].event_num, 0);
    assert_eq!(devs[0].name, "Keep");

    assert!(scan_in(Path::new("/sys/class/input/does-not-exist-xyz"), 32).is_empty());
}

/// Exact-name filter drops board user button and retains key-bit peripherals
#[test]
fn scan_hides_platform_keys() {
    let td = crate::test_support::TempDir::new("scan-gpio-keys");
    let root = &td.0;
    // KEY_PROG1 = 148 = bit 20 of word 4 at W=32
    let user_btn = ["0", "100000 0 0 0 0", "0", "0"];
    write_sysfs_dev(root, 0, "gpio-keys", 0, 0, user_btn);
    write_sysfs_dev(root, 1, "gpio-keys-polled", 0, 0, user_btn);
    let pad = ["3", "ffff0000 0 0 0 0 0 0 0 0 0", "0", "0"];
    write_sysfs_dev(root, 2, "Generic USB Gamepad", 0x0079, 0x0006, pad);
    write_sysfs_dev(root, 3, "gpio-keys extra", 0, 0, user_btn);

    let devs = scan_in(root, 32);
    let names: Vec<&str> = devs.iter().map(|d| d.name.as_str()).collect();
    assert_eq!(
        names,
        ["Generic USB Gamepad", "gpio-keys extra"],
        "exact match only"
    );
    assert_eq!(classify(devs[0].caps), DevClass::Accessory);
}

#[test]
fn buttons_from_key_bitmap() {
    let td = crate::test_support::TempDir::new("scan-buttons");
    let caps = td.0.join("event7/device/capabilities");
    std::fs::create_dir_all(&caps).unwrap();
    // 0x10031 sets bits 0, 4, 5, 16
    std::fs::write(caps.join("key"), "10031").unwrap();
    assert_eq!(enumerate_buttons_in(&td.0, 7, 32), vec![0, 4, 5, 16]);

    // "1 ff" at W=32 sets bits 0..7 and 32
    std::fs::write(caps.join("key"), "1 ff").unwrap();
    assert_eq!(
        enumerate_buttons_in(&td.0, 7, 32),
        vec![0, 1, 2, 3, 4, 5, 6, 7, 32]
    );

    let none = crate::test_support::TempDir::new("scan-buttons-miss");
    assert!(
        enumerate_buttons_in(&none.0, 0, 32).is_empty(),
        "missing node"
    );
}

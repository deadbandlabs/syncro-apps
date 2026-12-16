use super::*;
use syncro_protocol::params::{FN_FFB_STICK, FN_RANGE_SPLIT, FN_REVERSE_LOCKOUT};

fn roles(fns: &[(usize, u8)]) -> [RoleConfig; WIRE_MAX_ROLES as usize] {
    let mut r = [RoleConfig::default(); WIRE_MAX_ROLES as usize];
    for &(i, f) in fns {
        r[i].function = f;
    }
    r
}

/// `_IOR('E', 0x02, struct input_id)`, `_IOR('E', 0x18, 96 B)`
#[test]
fn ioctls_match_kernel() {
    assert_eq!(EVIOCGID, 0x8008_4502);
    assert_eq!(EVIOCGKEY, 0x8060_4518);
}

#[test]
fn code_pressed_table() {
    // Key 0x2ff in byte 95 bit 7
    let mut high = vec![0u8; KEY_BITMAP_BYTES];
    high[95] = 0x80;
    let cases: Vec<(&[u8], u16, bool)> = vec![
        // Byte 0 bit 0, byte 1 bit 1
        (&[0x01, 0x02, 0x00], 0x000, true),
        (&[0x01, 0x02, 0x00], 0x009, true),
        (&[0x01, 0x02, 0x00], 0x001, false),
        (&[0x01, 0x02, 0x00], 0x008, false),
        // Higher codes are out of range
        (&[0xFF], 0, true),
        (&[0xFF], 7, true),
        (&[0xFF], 8, false),
        (&[0xFF], 0x2ff, false),
        (&[], 0, false),
        (&[], 0x2ff, false),
        (&high, 0x2ff, true),
        (&high, 0x2fe, false),
    ];
    for (bitmap, code, want) in cases {
        assert_eq!(code_pressed(bitmap, code), want, "code {code:#x}");
    }
    high[95] = 0x00;
    assert!(!code_pressed(&high, 0x2ff));
}

#[test]
fn sync_skips_ffb_unbound() {
    let mut fds = AccessoryFds::default();
    let bound = [None; WIRE_MAX_ROLES as usize];
    fds.sync(&bound, &roles(&[]), Instant::now());
    for slot in &fds.slots {
        assert!(slot.held.is_none());
    }

    let mut bound = [None; WIRE_MAX_ROLES as usize];
    bound[0] = Some(3);
    bound[1] = Some(5);
    let roles = roles(&[(0, FN_FFB_STICK)]);
    fds.sync(&bound, &roles, Instant::now());
    assert!(fds.slots[0].held.is_none(), "ffb role: no fd");
    assert_eq!(fds.slots[0].failures, 0, "ffb role: no attempt");
    assert!(fds.slots[0].retry_at.is_none());
    assert!(fds.slots[1].held.is_none(), "unbound role: no fd");
    assert_eq!(fds.slots[1].failures, 0, "unbound role: no attempt");
}

#[test]
fn wants_fd_table() {
    assert!(wants_fd(1, Some(3), 1));
    assert!(wants_fd(1, Some(3), FN_FFB_STICK));
    assert!(!wants_fd(1, None, 1));
    assert!(!wants_fd(1, Some(3), FN_NONE));
    assert!(!wants_fd(0, Some(3), 1));
    assert!(!wants_fd(0, Some(3), FN_FFB_STICK));
    assert!(wants_fd(2, Some(7), FN_RANGE_SPLIT));
    assert!(wants_fd(2, Some(7), FN_REVERSE_LOCKOUT));
}

#[test]
fn backoff_cap() {
    assert_eq!(backoff(1), REOPEN_INTERVAL);
    assert_eq!(backoff(2), REOPEN_INTERVAL * 2);
    assert_eq!(backoff(4), REOPEN_INTERVAL * 8);
    assert_eq!(backoff(9), REOPEN_BACKOFF_MAX);
    assert_eq!(backoff(u32::MAX), REOPEN_BACKOFF_MAX);
}

#[test]
fn sync_one_open_per_call() {
    let mut fds = AccessoryFds::default();
    let mut bound = [None; WIRE_MAX_ROLES as usize];
    let fns: Vec<(usize, u8)> = (1..WIRE_MAX_ROLES as usize)
        .map(|role| {
            bound[role] = Some(200 + role as u8);
            (role, FN_RANGE_SPLIT)
        })
        .collect();
    let roles = roles(&fns);

    let t0 = Instant::now();
    fds.sync(&bound, &roles, t0);
    let tried = (1..WIRE_MAX_ROLES as usize)
        .filter(|&r| fds.slots[r].failures > 0)
        .count();
    assert_eq!(tried, 1);

    fds.sync(&bound, &roles, t0);
    let tried = (1..WIRE_MAX_ROLES as usize)
        .filter(|&r| fds.slots[r].failures > 0)
        .count();
    assert_eq!(tried, 2);
}

#[test]
fn sync_retry_interval() {
    let mut fds = AccessoryFds::default();
    let mut bound = [None; WIRE_MAX_ROLES as usize];
    bound[1] = Some(201);
    let split = roles(&[(1, FN_RANGE_SPLIT)]);

    let t0 = Instant::now();
    fds.sync(&bound, &split, t0);
    assert_eq!(fds.slots[1].failures, 1);

    fds.sync(&bound, &split, t0);
    assert_eq!(fds.slots[1].failures, 1);

    fds.sync(&bound, &split, t0 + REOPEN_INTERVAL);
    assert_eq!(fds.slots[1].failures, 2);

    assert!(fds.slots[1].retry_at.is_some());
    fds.sync(&bound, &roles(&[]), t0);
    assert!(fds.slots[1].retry_at.is_none());
    assert_eq!(fds.slots[1].failures, 0);
    assert!(!fds.slots[1].logged);
}

#[test]
fn key_state_transient_keeps_fd() {
    // /dev/null fails EVIOCGKEY with ENOTTY
    // release path requires real device, untested
    let mut fds = AccessoryFds::default();
    let path = CString::new("/dev/null").unwrap();
    let fd = unsafe {
        libc::open(
            path.as_ptr(),
            libc::O_RDONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
        )
    };
    assert!(fd >= 0);
    // SAFETY: fresh fd from open, uniquely owned.
    let fd = unsafe { OwnedFd::from_raw_fd(fd) };
    fds.slots[1].held = Some(HeldFd { event_num: 5, fd });
    assert_eq!(fds.held()[1], Some(5));

    assert_eq!(fds.key_state(1), None);
    assert_eq!(fds.held()[1], Some(5), "fd kept");
    assert!(fds.slots[1].retry_at.is_none(), "no reopen");

    let mut none = AccessoryFds::default();
    assert_eq!(none.key_state(1), None, "unbound role");
    assert_eq!(none.key_state(0), None);
    assert_eq!(none.key_state(WIRE_MAX_ROLES), None);
}

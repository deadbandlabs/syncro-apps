use super::*;

const HOOK: &str = include_str!("../../../apps/tierod/gadget-functions");

/// Decode `\xNN` escapes in hook `PID_DESC='...'` lines
fn hook_desc() -> Vec<u8> {
    let start = HOOK.find("PID_DESC=").expect("PID_DESC in hook");
    let block = &HOOK[start..];
    let end = block
        .find("\nhid_function")
        .expect("PID_DESC followed by hid_function");
    block[..end]
        .split("\\x")
        .skip(1)
        .map(|h| u8::from_str_radix(&h[..2], 16).expect("hex escape"))
        .collect()
}

/// `VENDOR_DESC='...'` line in hook
fn vendor_desc(hook: &str) -> &str {
    hook.lines()
        .find(|l| l.starts_with("VENDOR_DESC="))
        .expect("VENDOR_DESC in hook")
}

/// Hook VENDOR_DESC equals cogbox hook's (SimHub plugin)
#[test]
fn vendor_desc_matches_cogbox() {
    let cogbox = include_str!("../../../apps/cogbox/gadget-functions");
    assert_eq!(vendor_desc(HOOK), vendor_desc(cogbox));
}

fn report(kind: Kind, id: u8) -> Report {
    *reports()
        .iter()
        .find(|r| r.kind == kind && r.id == id)
        .unwrap_or_else(|| panic!("{kind:?} {id} missing"))
}

#[test]
fn hook_matches_builder() {
    assert_eq!(hook_desc(), report_desc(), "report_desc");
    let ffb = format!("hid_function \"$G/functions/hid.ffb\" {REPORT_LENGTH} ");
    assert!(HOOK.contains(&ffb), "report_length");
}

/// Output report lengths parser checks are id + fields padded to whole bytes
/// Input/Feature IDs, lengths in pid `preload_covers_get_ids`
#[test]
fn report_lengths() {
    assert_eq!(report(Kind::Output, OUT_SET_EFFECT).len, 16);
    assert_eq!(report(Kind::Output, OUT_ENVELOPE).len, 10);
    assert_eq!(report(Kind::Output, OUT_CONDITION).len, 15);
    assert_eq!(report(Kind::Output, OUT_PERIODIC).len, 10);
    assert_eq!(report(Kind::Output, OUT_CONSTANT).len, 4);
    assert_eq!(report(Kind::Output, OUT_RAMP).len, 6);
    assert_eq!(report(Kind::Output, OUT_EFFECT_OP).len, 4);
    assert_eq!(report(Kind::Output, OUT_BLOCK_FREE).len, 2);
    assert_eq!(report(Kind::Output, OUT_DEVICE_CONTROL).len, 2);
    assert_eq!(report(Kind::Output, OUT_DEVICE_GAIN).len, 2);
}

/// report_length bounds all IN/OUT reports (ep0 data cap 64)
#[test]
fn reports_fit_report_length() {
    let all = reports();
    let max = all.iter().map(|r| r.len).max().expect("reports");
    assert_eq!(max, REPORT_LENGTH);
}

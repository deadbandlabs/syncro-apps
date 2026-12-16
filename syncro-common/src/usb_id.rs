//! `VID:PID` device selector for `--device` (cogboxd, tierodd)

/// Hex `VID:PID` (e.g. `346e:1000`, optional `0x` prefixes)
pub fn parse(s: &str) -> Option<(u16, u16)> {
    let (v, p) = s.split_once(':')?;
    // from_str_radix rejects empty and > 0xffff
    let hex = |h: &str| u16::from_str_radix(h.strip_prefix("0x").unwrap_or(h), 16).ok();
    Some((hex(v)?, hex(p)?))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Catches: decimal parse, path or garbage pin accepted, overflow wrap
    #[test]
    fn vid_pid() {
        assert_eq!(parse("346e:1000"), Some((0x346e, 0x1000)));
        assert_eq!(parse("0x1FC9:0x804C"), Some((0x1fc9, 0x804c)));
        for bad in [
            "",
            "346e",
            "346e:",
            ":1000",
            "/dev/input/event2",
            "1:2:3",
            "g000:1000",
            "10000:1",
            "-1:1",
        ] {
            assert_eq!(parse(bad), None, "{bad:?}");
        }
    }
}

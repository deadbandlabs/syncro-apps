//! XFER_INFO blob: `KEY=VAL\n` text for host Device page
//!
//! Sources (missing skipped):
//! * `/run/boot-state`
//! * `/etc/os-release` (quotes stripped),
//! * `/usr/lib/syncro/app-release` (app identity)
//! * xferd keys
//! * last install (`INSTALL*`, see [`crate::install`])

use std::fmt::Write;
use std::fs;
use std::path::Path;

use syncro_protocol::{CRATE_VERSION, INFO_KEY_APP, INFO_KEY_APP_VERSION, XFER_PROTO_VERSION};

pub fn build(
    boot_state: &Path,
    os_release: &Path,
    app_release: &Path,
    spool_free: Option<u64>,
    install: &str,
) -> Vec<u8> {
    let mut s = String::new();
    kv_lines(&mut s, boot_state);
    kv_lines(&mut s, os_release);
    app_lines(&mut s, app_release);
    let _ = writeln!(s, "XFERD_VERSION={}", env!("CARGO_PKG_VERSION"));
    let _ = writeln!(s, "XFER_PROTO_VERSION={XFER_PROTO_VERSION}");
    let _ = writeln!(s, "PROTO_CRATE_VERSION={CRATE_VERSION}");
    if let Some(f) = spool_free {
        let _ = writeln!(s, "SPOOL_FREE={f}");
    }
    s += install;
    // info_reply truncates past u16::MAX
    s.into_bytes()
}

fn kv_lines(out: &mut String, path: &Path) {
    let Ok(text) = fs::read_to_string(path) else {
        return;
    };
    for line in text.lines() {
        let line = line.trim();
        if line.starts_with('#') {
            continue;
        }
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        if k.is_empty() || k.contains(char::is_whitespace) {
            continue;
        }
        let v = unquote(v.trim());
        let _ = writeln!(out, "{k}={v}");
    }
}

/// Republish `app-release` NAME/VERSION as wire APP/APP_VERSION keys
fn app_lines(out: &mut String, path: &Path) {
    let Ok(text) = fs::read_to_string(path) else {
        return;
    };
    for line in text.lines() {
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let key = match k.trim() {
            "NAME" => INFO_KEY_APP,
            "VERSION" => INFO_KEY_APP_VERSION,
            _ => continue,
        };
        let _ = writeln!(out, "{key}={}", unquote(v.trim()));
    }
}

fn unquote(v: &str) -> &str {
    v.trim_matches(|c| c == '"' || c == '\'')
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn app_release_info_keys() {
        let dir = std::env::temp_dir().join(format!("xferd-info-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let app = dir.join("app-release");
        let boot = dir.join("boot-state");
        let osr = dir.join("os-release");
        fs::write(&app, "NAME=tierod\nVERSION=\"7b0112d3\"\n").unwrap();

        let text = String::from_utf8(build(&boot, &osr, &app, None, "")).unwrap();
        assert!(text.contains("APP=tierod"), "{text}");
        assert!(text.contains("APP_VERSION=7b0112d3"), "{text}");
        fs::remove_file(&app).unwrap();
        let text = String::from_utf8(build(&boot, &osr, &app, None, "")).unwrap();
        assert!(!text.contains("APP="), "{text}");
        fs::remove_dir_all(&dir).ok();
    }
}

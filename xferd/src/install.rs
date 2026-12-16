//! RAUC handoff state
//! `xferd-install.path` fires `xferd-install.service`, which installs,
//! deletes the bundle, and reboots for OS bundles
//! xferd reads [`RUN_DIR`] files for Busy and XFER_INFO, writes downgrade flag
//! Successful install drops USB (by reboot or gadget restart)
//! host checks XFER_INFO versions after reconnect

use std::fs::{self, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::path::Path;

use syncro_protocol::xfer::XferKind;

/// Shared with `xferd-install`
pub const RUN_DIR: &str = "/run/xferd";
/// Present = `DBL_ALLOW_DOWNGRADE=1` for the next install
const DOWNGRADE: &str = "allow-downgrade";

pub fn is_bundle(kind: XferKind, name: &str) -> bool {
    kind == XferKind::Firmware && name.ends_with(".raucb")
}

/// Lock held by `xferd-install` through reboot, kernel frees on death
/// Push OPEN replies as `Busy`
pub fn locked(dir: &Path) -> bool {
    let Ok(f) = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(false)
        .open(dir.join("install.lock"))
    else {
        return false;
    };
    // SAFETY: valid fd; lock dropped with `f`
    unsafe { libc::flock(f.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) != 0 }
}

/// Bundle landed not yet picked up, or picked up with no result yet
/// Script deletes the bundle under the lock
fn running(dir: &Path, firmware: &Path) -> bool {
    let landed = fs::read_dir(firmware).is_ok_and(|mut it| {
        it.any(|e| e.is_ok_and(|e| is_bundle(XferKind::Firmware, &e.file_name().to_string_lossy())))
    });
    landed || (locked(dir) && !dir.join("install.rc").exists())
}

pub fn set_downgrade(dir: &Path, allow: bool) -> io::Result<()> {
    let f = dir.join(DOWNGRADE);
    if allow {
        fs::create_dir_all(dir)?;
        return fs::write(f, "");
    }
    match fs::remove_file(f) {
        Err(e) if e.kind() != io::ErrorKind::NotFound => Err(e),
        _ => Ok(()),
    }
}

/// XFER_INFO lines: `INSTALL=running|ok|failed`, `INSTALL_PROGRESS`,
/// `INSTALL_ERROR`, empty before the first install
pub fn info(dir: &Path, firmware: &Path) -> String {
    let running = running(dir, firmware);
    let log = match fs::read_to_string(dir.join("install.log")) {
        Ok(log) => log,
        Err(_) if running => String::new(),
        Err(_) => return String::new(),
    };
    // rauc CLI (no D-Bus) progress: "%3d%% <step>"
    let pct = |l: &str| {
        l.trim()
            .split_once("% ")
            .and_then(|(p, _)| p.parse::<u8>().ok())
    };
    let progress = log.lines().rev().find_map(pct).unwrap_or(0);
    let rc = fs::read_to_string(dir.join("install.rc"));
    let state = match rc.as_deref().map(str::trim) {
        _ if running => "running",
        Ok("0") => "ok",
        _ => "failed",
    };
    let mut s = format!("INSTALL={state}\nINSTALL_PROGRESS={progress}\n");
    if state == "failed" {
        // Handler `<< error X` logs as "Error: X", else last rauc message
        let mut msgs = log.lines().rev().map(str::trim).filter(|l| {
            !l.is_empty()
                && pct(l).is_none()
                && !matches!(*l, "started" | "finished")
                && !l.starts_with("Installing `")
        });
        let err = match rc {
            Err(_) => "interrupted",
            Ok(_) => (msgs.clone().find(|l| l.starts_with("Error: ")))
                .or(msgs.next())
                .unwrap_or("rauc failed"),
        };
        s += &format!("INSTALL_ERROR={err}\n");
    }
    s
}

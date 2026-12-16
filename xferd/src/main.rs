//! xferd: XFER file mover on `/run/syncro/hid/xfer` (usage page 0xFF01)
//!
//! Owns hid.xfer only. IPC with cogboxd/tierodd is the spool dir only
//! (`<spool>/<kind>/<name>`, RAM tmpfs).
//!
//! CMD programs run on a worker thread, one at a time; HID loop keeps serving
//! (Note: expect `dbl-provision sign` is ~9 s).
//!
//! While a session or CMD is active, holds SW3 via [`BTN_HOLD`] ensuring
//! a press (e.g. for `sign-fsbl`) does not change USB mode.
//!
//! Usage: `xferd [--device /run/syncro/hid/xfer] [--spool /tmp/syncro-xfer] [--link-stats]`

mod daemon;
mod info;
mod install;
mod spool;

use std::fs::{self, File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};
use std::sync::mpsc;
use std::time::{Duration, Instant};

use daemon::{Config, Daemon};
use syncro_common::fd::set_nonblocking;
use syncro_common::signal;
use syncro_protocol::xfer::{XFER_REPORT_LEN, XferStatus};

const DEFAULT_DEVICE: &str = "/run/syncro/hid/xfer";
const DEFAULT_SPOOL: &str = "/tmp/syncro-xfer";
/// Idle poll cap; OUT report wakes poll(2) at once
const IDLE_WAIT_MS: i32 = 1000;
/// Session poll cap; engine timers want ~1 ms
const BUSY_WAIT_MS: i32 = 1;
/// skip SW3 actions with file in /run/userbtn/hold.d for syncro-os userbtn-default
const BTN_HOLD: &str = "/run/userbtn/hold.d/xferd";

fn main() {
    if let Err(e) = run() {
        eprintln!("xferd: {e}");
        std::process::exit(1);
    }
}

fn run() -> io::Result<()> {
    let mut device = PathBuf::from(DEFAULT_DEVICE);
    let mut spool = PathBuf::from(DEFAULT_SPOOL);
    let mut link_stats = false;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut val = || {
            args.next().ok_or_else(|| {
                io::Error::new(io::ErrorKind::InvalidInput, format!("{a} needs a value"))
            })
        };
        match a.as_str() {
            "--device" => device = val()?.into(),
            "--spool" => spool = val()?.into(),
            "--link-stats" => link_stats = true,
            "-h" | "--help" => {
                println!(
                    "usage: xferd [--device {DEFAULT_DEVICE}] [--spool {DEFAULT_SPOOL}] [--link-stats]"
                );
                return Ok(());
            }
            _ => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    format!("unknown arg {a}"),
                ));
            }
        }
    }

    signal::install();

    let mut hid = OpenOptions::new().read(true).write(true).open(&device)?;
    set_nonblocking(&hid)?;
    let mut cfg = Config::device(spool.clone());
    cfg.link_stats = link_stats;
    let mut d = Daemon::new(cfg)?;
    eprintln!("xferd: {} spool {}", device.display(), spool.display());

    let t0 = Instant::now();
    let now = || t0.elapsed().as_millis() as u32; // wraps ~49 days; engine wrap-safe
    let mut buf = [0u8; XFER_REPORT_LEN];
    // Worker -> loop: CMD result
    let (done_tx, done_rx) = mpsc::channel::<(XferStatus, String)>();
    // Stale leftover
    set_btn_hold(false);
    let mut held = false;
    while signal::running() {
        let want_out = !d.outbox().is_empty();
        let wait = if d.busy() || want_out {
            BUSY_WAIT_MS
        } else {
            IDLE_WAIT_MS
        };
        let (readable, writable) = wait_fd(&hid, want_out, wait)?;
        if readable {
            // f_hid: one report per read
            loop {
                match hid.read(&mut buf) {
                    Ok(0) => break,
                    Ok(n) => d.on_report(&buf[..n], now()),
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                    Err(e) => return Err(e),
                }
            }
        }
        if let Ok((st, text)) = done_rx.try_recv() {
            d.cmd_done(st, &text, now());
        }
        // Before a CMD spawns
        if d.busy() != held {
            held = !held;
            set_btn_hold(held);
        }
        if let Some(job) = d.take_cmd() {
            let tx = done_tx.clone();
            // Not joined: exit kills worker, child program runs to completion
            let spawned = std::thread::Builder::new()
                .name("xferd-cmd".into())
                .spawn(move || {
                    let out = Command::new(job.prog)
                        .args(&job.args)
                        .stdin(Stdio::null())
                        .output();
                    let (st, text) = cmd_result(job.prog, out);
                    eprintln!(
                        "xferd: cmd {} {}: {} {text}",
                        job.prog,
                        job.args.join(" "),
                        st.name()
                    );
                    let _ = tx.send((st, text));
                });
            if let Err(e) = spawned {
                d.cmd_done(XferStatus::Io, &format!("spawn worker: {e}"), now());
            }
        }
        d.tick(now());
        if writable || readable || d.busy() {
            flush(&mut hid, &mut d)?;
        }
    }
    eprintln!("xferd: stopping");
    if held {
        set_btn_hold(false);
    }
    Ok(())
}

fn set_btn_hold(on: bool) {
    let p = Path::new(BTN_HOLD);
    let r = if on {
        p.parent()
            .map_or(Ok(()), fs::create_dir_all)
            .and_then(|()| fs::write(p, ""))
    } else {
        match fs::remove_file(p) {
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
            r => r,
        }
    };
    if let Err(e) = r {
        eprintln!(
            "xferd: {BTN_HOLD} {}: {e}",
            if on { "set" } else { "clear" }
        );
    }
}

/// Ok: stdout, stderr. Failure: stderr, stdout, exit status. Empty parts dropped
fn out_text(o: &Output) -> String {
    let out = String::from_utf8_lossy(&o.stdout);
    let err = String::from_utf8_lossy(&o.stderr);
    let status = o.status.to_string();
    let mut parts: Vec<&str> = if o.status.success() {
        vec![out.trim(), err.trim()]
    } else {
        vec![err.trim(), out.trim(), status.as_str()]
    };
    parts.retain(|p| !p.is_empty());
    parts.join("\n")
}

/// CMD reply status and text for a `prog` run
fn cmd_result(prog: &str, run: io::Result<Output>) -> (XferStatus, String) {
    match run {
        Ok(o) if o.status.success() => (XferStatus::Ok, out_text(&o)),
        Ok(o) => (XferStatus::Io, out_text(&o)),
        Err(e) => (XferStatus::Io, format!("{prog}: {e}")),
    }
}

/// Write queued IN reports until would-block
fn flush(hid: &mut File, d: &mut Daemon) -> io::Result<()> {
    while let Some(r) = d.outbox().front() {
        match hid.write(r) {
            Ok(_) => {
                d.outbox().pop_front();
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            // Host not attached; drop, host retries
            Err(e) if e.raw_os_error() == Some(libc::ESHUTDOWN) => {
                d.outbox().clear();
                break;
            }
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

fn wait_fd(f: &File, want_out: bool, timeout_ms: i32) -> io::Result<(bool, bool)> {
    let mut p = libc::pollfd {
        fd: f.as_raw_fd(),
        events: libc::POLLIN | if want_out { libc::POLLOUT } else { 0 },
        revents: 0,
    };
    // SAFETY: one valid pollfd
    let n = unsafe { libc::poll(&mut p, 1, timeout_ms) };
    if n < 0 {
        let e = io::Error::last_os_error();
        if e.kind() == io::ErrorKind::Interrupted {
            return Ok((false, false));
        }
        return Err(e);
    }
    if n == 0 {
        return Ok((false, false));
    }
    if p.revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL) != 0 {
        // fd not open: exit, systemd restarts
        if p.revents & libc::POLLNVAL != 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "poll: POLLNVAL",
            ));
        }
        // ERR/HUP: transient USB detach; back off, read/write surface error
        std::thread::sleep(Duration::from_millis(100));
    }
    Ok((
        p.revents & libc::POLLIN != 0,
        p.revents & libc::POLLOUT != 0,
    ))
}

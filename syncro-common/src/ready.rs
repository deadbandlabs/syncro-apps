//! App ready path, quiet wait for `/run/syncro/hid/<role>` node

use std::io;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

/// Retry period while gadget node missing or unusable
pub const WAIT_RETRY: Duration = Duration::from_secs(1);
/// Quiet window for transient absence (gadget rebinding)
const WAIT_QUIET: Duration = Duration::from_secs(30);
/// Repeat period of waiting line
const WAIT_REPEAT: Duration = Duration::from_secs(300);

/// Log throttle for one wait episode, from attempt times only
pub struct WaitLog {
    since: Option<Instant>,
    logged: Option<Instant>,
    quiet: Duration,
}

/// Default quiet window WAIT_QUIET
impl Default for WaitLog {
    fn default() -> Self {
        Self::quiet(WAIT_QUIET)
    }
}

impl WaitLog {
    /// Transient failures stay quiet for `quiet`, then log every WAIT_REPEAT
    pub fn quiet(quiet: Duration) -> Self {
        Self {
            since: None,
            logged: None,
            quiet,
        }
    }

    /// Failed attempt at `now`, true = log
    /// Transient errors (node absent, function unbound) quiet for `quiet`
    pub fn fail(&mut self, now: Instant, transient: bool) -> bool {
        let since = *self.since.get_or_insert(now);
        let due = match self.logged {
            None => !transient || now.saturating_duration_since(since) >= self.quiet,
            Some(t) => now.saturating_duration_since(t) >= WAIT_REPEAT,
        };
        if due {
            self.logged = Some(now);
        }
        due
    }

    /// Success starts new episode at next failure
    pub fn ok(&mut self) {
        self.since = None;
        self.logged = None;
    }
}

/// Absent node or unbound function, expected while gadget (re)binds
pub fn is_transient(e: &io::Error) -> bool {
    e.kind() == io::ErrorKind::NotFound
        || matches!(e.raw_os_error(), Some(libc::ESHUTDOWN | libc::ENODEV))
}

/// Run command, stdout on exit 0, Err otherwise
pub fn run_cmd(prog: &str, args: &[&str]) -> io::Result<String> {
    let out = Command::new(prog)
        .args(args)
        .stdin(Stdio::null())
        .stderr(Stdio::inherit())
        .output()?;
    if !out.status.success() {
        return Err(io::Error::other(format!("{prog}: {}", out.status)));
    }
    Ok(String::from_utf8_lossy(&out.stdout).into_owned())
}

/// `usb-mode` (no args) output `0` requests flip, gadget only, hub off
fn wants_host(out: &str) -> bool {
    out.trim().parse::<usize>() == Ok(0)
}

/// First activation in process flips gadget-only (0) to host mode (1)
/// Mux select unchanged, gadget bound and activated
#[derive(Default)]
pub struct HostMode {
    done: bool,
}

impl HostMode {
    /// Call after every successful activation
    pub fn activated(
        &mut self,
        tag: &str,
        run: &mut impl FnMut(&str, &[&str]) -> io::Result<String>,
    ) {
        if std::mem::replace(&mut self.done, true) {
            return;
        }
        match run("usb-mode", &[]) {
            Err(e) => eprintln!("{tag}: usb-mode unavailable ({e}); mode unchanged"),
            Ok(out) if !wants_host(&out) => {
                eprintln!("{tag}: usb-mode {:?}, unchanged", out.trim())
            }
            // Own scope lets `gpioset -z` line holder outlive this unit's cgroup
            Ok(_) => match run(
                "systemd-run",
                &["--scope", "--collect", "--quiet", "usb-mode", "1"],
            ) {
                Ok(_) => eprintln!("{tag}: usb-mode 0 -> 1 (host ports on)"),
                Err(e) => eprintln!("{tag}: usb-mode 1 failed ({e}); mode unchanged"),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Fake runner records command lines, `usb-mode` prints `mode`
    fn fake<'a>(
        calls: &'a mut Vec<String>,
        mode: &'a str,
    ) -> impl FnMut(&str, &[&str]) -> io::Result<String> + 'a {
        move |prog, args| {
            calls.push(format!("{prog} {}", args.join(" ")).trim().to_string());
            match (prog, mode) {
                ("usb-mode", "missing") => Err(io::ErrorKind::NotFound.into()),
                ("usb-mode", m) => Ok(format!("{m}\n")),
                _ => Ok(String::new()),
            }
        }
    }

    const FLIP: &str = "systemd-run --scope --collect --quiet usb-mode 1";

    /// Second activation (rebind, mode-2 round trip) spawns no usb-mode
    #[test]
    fn flips_once_per_process() {
        let mut calls = Vec::new();
        let mut run = fake(&mut calls, "0");
        let mut h = HostMode::default();
        h.activated("t", &mut run);
        h.activated("t", &mut run);
        drop(run);
        assert_eq!(calls, ["usb-mode", FLIP]);
    }

    /// No flip on host (1), peer (2),  or empty/garbage
    #[test]
    fn no_flip_paths() {
        for mode in ["1", "2", "", "garbage", "-0x", "0 1", "missing"] {
            let mut calls = Vec::new();
            let mut run = fake(&mut calls, mode);
            let mut h = HostMode::default();
            h.activated("t", &mut run);
            h.activated("t", &mut run);
            drop(run);
            assert_eq!(calls, ["usb-mode"], "mode {mode:?}");
        }
    }

    /// Attempts every WAIT_RETRY over `secs`, returns log decision count
    fn episode(log: &mut WaitLog, t0: Instant, secs: u64, transient: bool) -> usize {
        (0..secs)
            .filter(|s| log.fail(t0 + Duration::from_secs(*s), transient))
            .count()
    }

    /// Catches: one line per retry, quiet window missing, episode stuck
    #[test]
    fn wait_log_quiet_window() {
        let t0 = Instant::now();
        let mut log = WaitLog::default();
        // absent 40 s -> present -> absent 10 s, one line total
        assert_eq!(episode(&mut log, t0, 40, true), 1);
        log.ok();
        assert_eq!(episode(&mut log, t0 + Duration::from_secs(50), 10, true), 0);
        // New long episode logs at 30 s, not 5 min after old line
        log.ok();
        assert_eq!(
            episode(&mut log, t0 + Duration::from_secs(100), 31, true),
            1
        );
        // 30 s, then every 5 min
        let mut log = WaitLog::default();
        assert_eq!(episode(&mut log, t0, 631, true), 3);
        // Permission/EBUSY-style errors log on first attempt
        let mut log = WaitLog::default();
        assert!(log.fail(t0, false));
        assert!(!log.fail(t0 + Duration::from_secs(1), false));
        // Custom quiet window (stick centering 5 s) persists across ok()
        let mut log = WaitLog::quiet(Duration::from_secs(5));
        log.ok();
        assert_eq!(episode(&mut log, t0, 306, true), 2);
    }
}

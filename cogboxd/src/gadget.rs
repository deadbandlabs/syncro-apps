//! hid/buttons + hid/vendor, wait, activate, follow rebinds
//!
//! usb-mode 0<->2 rebind recreates both nodes, with deferred functions dark again
//! reopen + re-activate to prevent fallback to OS-only

use std::fs::File;
use std::io;
use std::path::Path;
use std::time::Instant;

use syncro_common::hidg;
use syncro_common::ready::{self, WaitLog};
use syncro_common::signal;

type NodeId = (u64, u64);
type Pair = ([File; 2], [NodeId; 2]);

pub(crate) fn open_active(p: &Path) -> io::Result<File> {
    let f = hidg::open(p)?;
    hidg::activate(&f)?;
    Ok(f)
}

/// Id captured before open, rebind in between detected at next check
fn open_pair(
    paths: [&'static str; 2],
    open: &mut impl FnMut(&Path) -> io::Result<File>,
) -> Result<Pair, (&'static str, io::Error)> {
    let mut one = |p: &'static str| {
        let path = Path::new(p);
        let id = hidg::node_id(path).map_err(|e| (p, e))?;
        Ok((open(path).map_err(|e| (p, e))?, id))
    };
    let (b, bid) = one(paths[0])?;
    let (v, vid) = one(paths[1])?;
    Ok(([b, v], [bid, vid]))
}

pub(crate) struct Gadget {
    pub(crate) buttons: File,
    pub(crate) vendor: File,
    /// [buttons, vendor]
    paths: [&'static str; 2],
    ids: [NodeId; 2],
    next_check: Instant,
    log: WaitLog,
}

impl Gadget {
    fn new(paths: [&'static str; 2], ([buttons, vendor], ids): Pair, now: Instant) -> Self {
        Gadget {
            buttons,
            vendor,
            paths,
            ids,
            next_check: now + ready::WAIT_RETRY,
            log: WaitLog::default(),
        }
    }

    /// Block until both nodes open and activate, retry every second
    /// Missing nodes (OS-only gadget) retried, None = stopped
    pub(crate) fn wait(
        paths: [&'static str; 2],
        open: &mut impl FnMut(&Path) -> io::Result<File>,
    ) -> Option<Self> {
        let mut log = WaitLog::default();
        while signal::running() {
            match open_pair(paths, open) {
                Ok(pair) => {
                    eprintln!("cogboxd: {} + {} active", paths[0], paths[1]);
                    return Some(Self::new(paths, pair, Instant::now()));
                }
                Err((p, e)) => {
                    if log.fail(Instant::now(), ready::is_transient(&e)) {
                        eprintln!("cogboxd: waiting for {p} ({e})");
                    }
                    std::thread::sleep(ready::WAIT_RETRY);
                }
            }
        }
        None
    }

    /// Check once per WAIT_RETRY, reopen + re-activate both on a recreated node
    /// True = reopened, host re-enumerated with no IN state
    /// Missing or unopenable nodes keep old fds and retry
    pub(crate) fn follow(
        &mut self,
        now: Instant,
        open: &mut impl FnMut(&Path) -> io::Result<File>,
    ) -> bool {
        if now < self.next_check {
            return false;
        }
        self.next_check = now + ready::WAIT_RETRY;
        let cur = self.paths.map(|p| hidg::node_id(Path::new(p)).ok());
        if cur == self.ids.map(Some) {
            self.log.ok();
            return false;
        }
        match open_pair(self.paths, open) {
            Ok(pair) => {
                *self = Self::new(self.paths, pair, now);
                eprintln!(
                    "cogboxd: gadget rebound, {} + {} active",
                    self.paths[0], self.paths[1]
                );
                true
            }
            Err((p, e)) => {
                if self.log.fail(now, ready::is_transient(&e)) {
                    eprintln!("cogboxd: waiting for {p} after rebind ({e})");
                }
                false
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::time::Duration;

    fn plain(p: &Path) -> io::Result<File> {
        File::options().append(true).open(p)
    }

    /// Recreate node with new inode by rename over, old inode alive while new allocated
    fn recreate(p: &Path) {
        let tmp = p.with_extension("new");
        std::fs::write(&tmp, b"").unwrap();
        std::fs::rename(&tmp, p).unwrap();
    }

    /// Catches: unfollowed rebind (cogbox dark after usb-mode 2), reopen with no change
    /// (host state reset every second), giving up while absent
    #[test]
    fn follows_rebind() {
        let td = crate::test_support::TempDir::new("gadget-follow");
        let [b, v] = ["buttons", "vendor"].map(|n| td.0.join(n));
        for p in [&b, &v] {
            std::fs::write(p, b"").unwrap();
        }
        let leak = |p: &Path| -> &'static str { p.to_str().unwrap().to_string().leak() };
        let paths = [leak(&b), leak(&v)];
        let mut opens = 0;
        let mut open = |p: &Path| {
            opens += 1;
            plain(p)
        };
        let t0 = Instant::now();
        let at = |s: u64| t0 + Duration::from_secs(s);
        let mut g = Gadget::new(paths, open_pair(paths, &mut open).unwrap(), t0);

        assert!(!g.follow(at(1), &mut open), "unchanged nodes");
        recreate(&b);
        assert!(
            !g.follow(at(1), &mut open),
            "checked at most once per period"
        );
        std::fs::remove_file(&v).unwrap();
        assert!(
            !g.follow(at(2), &mut open),
            "vendor absent: wait, keep old fds"
        );
        std::fs::write(&v, b"").unwrap();
        assert!(g.follow(at(3), &mut open), "both back: reopened");
        assert!(!g.follow(at(4), &mut open), "settled");
        assert_eq!(
            opens,
            2 + 1 + 2,
            "initial pair, buttons before the vendor miss, reopen"
        );

        // Reopened fds write to current nodes
        g.buttons.write_all(b"B").unwrap();
        g.vendor.write_all(b"V").unwrap();
        assert_eq!(std::fs::read(&b).unwrap(), b"B");
        assert_eq!(std::fs::read(&v).unwrap(), b"V");
    }
}

//! f_hid node ioctls from `<linux/usb/g_hid.h>` (including patches)
//!
//! POLLIN = interrupt OUT report (SET_REPORT without OUT ep),
//! POLLRDBAND = control SET_REPORT ring (16 deep)
//! POLLPRI = host GET_REPORT pending

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::path::Path;
use std::time::{Duration, Instant};

use crate::fd::set_nonblocking;

/// uapi cap on ep0 GET/SET data
pub const MAX_REPORT_LENGTH: usize = 64;
/// IN write retry interval after any write error (ESHUTDOWN = host disable)
const DISABLED_RETRY: Duration = Duration::from_millis(100);

/// `struct usb_hidg_report` (GET_REPORT answer)
#[repr(C)]
struct HidgReport {
    report_id: u8,
    userspace_req: u8,
    length: u16,
    data: [u8; MAX_REPORT_LENGTH],
    padding: [u8; 4],
}

/// `struct usb_hidg_set_report` (control SET_REPORT, ctrl_set_report=1)
#[repr(C)]
pub struct SetReport {
    /// 1 Input, 2 Output, 3 Feature
    pub report_type: u8,
    pub report_id: u8,
    pub length: u16,
    pub data: [u8; MAX_REPORT_LENGTH],
    padding: [u8; 4],
}

impl SetReport {
    pub fn bytes(&self) -> &[u8] {
        &self.data[..(self.length as usize).min(MAX_REPORT_LENGTH)]
    }
}

/// `_IOC(dir, 'g', nr, size)`, dir 0 none, 1 write, 2 read
const fn ioc(dir: u32, nr: u32, size: usize) -> libc::c_ulong {
    ((dir << 30) | ((size as u32) << 16) | ((b'g' as u32) << 8) | nr) as libc::c_ulong
}
pub const READ_GET_REPORT_ID: libc::c_ulong = ioc(2, 0x41, 1);
pub const WRITE_GET_REPORT: libc::c_ulong = ioc(1, 0x42, std::mem::size_of::<HidgReport>());
pub const READ_SET_REPORT: libc::c_ulong = ioc(2, 0x43, std::mem::size_of::<SetReport>());
pub const ACTIVATE: libc::c_ulong = ioc(0, 0x44, 0);

fn check(r: libc::c_int) -> io::Result<()> {
    if r < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

/// Identity (rdev, inode) of node behind `/run/syncro/hid/<role>` link
/// Every gadget rebind (usb-mode 0<->2, recompose) replaces identity
/// fd opened before rebind is stale, function starts deactivated
pub fn node_id(path: &Path) -> io::Result<(u64, u64)> {
    use std::os::unix::fs::MetadataExt;
    let m = std::fs::metadata(path)?;
    Ok((m.rdev(), m.ino()))
}

/// Open a gadget node read-write, nonblocking
pub fn open(path: &Path) -> io::Result<File> {
    let f = OpenOptions::new().read(true).write(true).open(path)?;
    set_nonblocking(&f)?;
    Ok(f)
}

/// Raise D+ for function created with deferred=1 until unbind
/// 0 if already active or not deferred. ESHUTDOWN = unbound
pub fn activate(f: &File) -> io::Result<()> {
    // SAFETY: valid fd, no argument
    check(unsafe { libc::ioctl(f.as_raw_fd(), ACTIVATE) })
}

/// Gadget node with the control-transfer ioctls (ctrl_set_report=1 functions)
pub struct Hidg {
    f: File,
}

impl Hidg {
    pub fn open(path: &Path) -> io::Result<Self> {
        Ok(Hidg { f: open(path)? })
    }

    /// Register GET_REPORT answer for `data[0]` (report ID)
    /// `userspace_req` answers pending GET now, delays later GETs up to 2.5s
    pub fn set_get_report(&self, data: &[u8], userspace_req: bool) -> io::Result<()> {
        let n = data.len().min(MAX_REPORT_LENGTH);
        let mut r = HidgReport {
            report_id: data[0],
            userspace_req: userspace_req as u8,
            length: n as u16,
            data: [0; MAX_REPORT_LENGTH],
            padding: [0; 4],
        };
        r.data[..n].copy_from_slice(&data[..n]);
        // SAFETY: valid fd, full struct usb_hidg_report
        check(unsafe { libc::ioctl(self.f.as_raw_fd(), WRITE_GET_REPORT, &r) })
    }

    /// Report ID of latest host GET_REPORT
    pub fn get_report_id(&self) -> io::Result<u8> {
        let mut id = 0u8;
        // SAFETY: valid fd, u8 out
        check(unsafe { libc::ioctl(self.f.as_raw_fd(), READ_GET_REPORT_ID, &mut id) })?;
        Ok(id)
    }

    /// Next queued control SET_REPORT (None on EAGAIN)
    /// ESHUTDOWN while host has function disabled
    pub fn read_set_report(&self) -> io::Result<Option<SetReport>> {
        let mut r = SetReport {
            report_type: 0,
            report_id: 0,
            length: 0,
            data: [0; MAX_REPORT_LENGTH],
            padding: [0; 4],
        };
        // SAFETY: valid fd, full struct usb_hidg_set_report
        match check(unsafe { libc::ioctl(self.f.as_raw_fd(), READ_SET_REPORT, &mut r) }) {
            Ok(()) => Ok(Some(r)),
            Err(e) if e.raw_os_error() == Some(libc::EAGAIN) => Ok(None),
            Err(e) => Err(e),
        }
    }

    pub fn activate(&self) -> io::Result<()> {
        activate(&self.f)
    }

    /// One interrupt OUT report, None when none queued
    pub fn read_out(&mut self, buf: &mut [u8]) -> io::Result<Option<usize>> {
        match self.f.read(buf) {
            Ok(n) => Ok(Some(n)),
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => Ok(None),
            Err(e) => Err(e),
        }
    }

    pub fn raw_fd(&self) -> i32 {
        self.f.as_raw_fd()
    }
}

/// Raw IN write, `InReport` adds change/resend logic on top
impl Write for Hidg {
    fn write(&mut self, b: &[u8]) -> io::Result<usize> {
        self.f.write(b)
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// Latest-state IN report sent on change and resent until gadget accepts it
/// ESHUTDOWN (not configured or host disabled) stops writes and probes every
/// 100 ms with current report, resends on re-enable (host state reset)
pub struct InReport<const N: usize> {
    sent: Option<[u8; N]>,
    retry_at: Option<Instant>,
}

impl<const N: usize> Default for InReport<N> {
    fn default() -> Self {
        Self {
            sent: None,
            retry_at: None,
        }
    }
}

impl<const N: usize> InReport<N> {
    /// Offer current report. Ok(true) = written, now or earlier
    /// Ok(false) = pending, offer again.
    /// Err = unexpected write error, backed off, caller decides if fatal
    pub fn send(&mut self, w: &mut impl Write, report: [u8; N], now: Instant) -> io::Result<bool> {
        if self.sent == Some(report) {
            return Ok(true);
        }
        if self.retry_at.is_some_and(|t| now < t) {
            return Ok(false);
        }
        match w.write(&report) {
            Ok(_) => {
                self.sent = Some(report);
                self.retry_at = None;
                Ok(true)
            }
            // EAGAIN means previous report queued, retry next offer
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => Ok(false),
            Err(e) => {
                self.sent = None;
                self.retry_at = Some(now + DISABLED_RETRY);
                if e.raw_os_error() == Some(libc::ESHUTDOWN) {
                    Ok(false)
                } else {
                    Err(e)
                }
            }
        }
    }

    /// Next offer resends after host reset from disable elsewhere
    pub fn invalidate(&mut self) {
        self.sent = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Ioctls from gcc-built uapi g_hid.h, structs 72 B
    #[test]
    fn ioctls_match_kernel() {
        assert_eq!(READ_GET_REPORT_ID, 0x8001_6741);
        assert_eq!(WRITE_GET_REPORT, 0x4048_6742);
        assert_eq!(READ_SET_REPORT, 0x8048_6743);
        assert_eq!(ACTIVATE, 0x0000_6744);
    }

    /// Scripted gadget pops one result per write, records accepted reports
    struct Gadget {
        script: Vec<i32>,
        got: Vec<u8>,
    }
    impl Write for Gadget {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            match self.script.remove(0) {
                0 => {
                    self.got.push(b[0]);
                    Ok(b.len())
                }
                e => Err(io::Error::from_raw_os_error(e)),
            }
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    /// Catches: dropped report never resent, writes every disabled tick, no resend after
    /// re-enable, false Ok(true), hard write errors swallowed or retried every tick
    #[test]
    fn in_report_resends_after_disable() {
        let t0 = Instant::now();
        let ms = |n| t0 + Duration::from_millis(n);
        let mut g = Gadget {
            script: vec![
                libc::EAGAIN,
                0,
                libc::ESHUTDOWN,
                libc::ESHUTDOWN,
                0,
                0,
                libc::EIO,
                0,
            ],
            got: vec![],
        };
        let mut r = InReport::<1>::default();
        let mut send =
            |r: &mut InReport<1>, v, t| r.send(&mut g, [v], ms(t)).map_err(|e| e.raw_os_error());
        assert_eq!(send(&mut r, 1, 0), Ok(false)); // EAGAIN
        assert_eq!(send(&mut r, 1, 1), Ok(true)); // retried, accepted
        assert_eq!(send(&mut r, 1, 2), Ok(true)); // unchanged: no write
        assert_eq!(send(&mut r, 2, 3), Ok(false)); // ESHUTDOWN: backoff
        assert_eq!(send(&mut r, 2, 50), Ok(false)); // inside backoff: no write
        assert_eq!(send(&mut r, 2, 103), Ok(false)); // probe, still disabled
        assert_eq!(send(&mut r, 1, 203), Ok(true)); // re-enabled resends earlier report
        r.invalidate();
        assert_eq!(send(&mut r, 1, 204), Ok(true)); // invalidated: unchanged state resent
        assert_eq!(send(&mut r, 2, 205), Err(Some(libc::EIO))); // hard error surfaces
        assert_eq!(send(&mut r, 2, 206), Ok(false)); // backs off too
        assert_eq!(send(&mut r, 2, 305), Ok(true));
        assert!(g.script.is_empty(), "write count: {} left", g.script.len());
        assert_eq!(g.got, [1, 1, 1, 2]);
    }
}

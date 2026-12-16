//! Accessory evdev fds for `CMD_DEV_BUTTONS`.
//!
//! Event-node opens can stall the 1 kHz loop via usbhid. Open during binding.
//! Main loop owns role 0; it has no function inputs.

use std::ffi::CString;
use std::io;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd, RawFd};
use std::time::{Duration, Instant};

use crate::evdev_util::{IOC_READ, event_path, ioc, is_device_gone};
use syncro_protocol::params::{FN_NONE, WIRE_MAX_ROLES};

use crate::binding::{ROLES, RoleConfig};

/// Role 0 FFB stick node is owned by main loop.
pub(crate) const FFB_ROLE: u8 = 0;

/// `EVIOCGKEY` bitmap size for Linux `KEY_MAX` (`0x2ff`).
pub(crate) const KEY_BITMAP_BYTES: usize = (0x2ff_usize + 1).div_ceil(8);

/// Input ID returned by EVIOCGID.
#[repr(C)]
#[derive(Default)]
struct InputId {
    bustype: u16,
    vendor: u16,
    product: u16,
    version: u16,
}

/// EVIOCGID read ioctl: type E, nr 0x02, struct input_id.
pub(crate) const EVIOCGID: libc::c_ulong = ioc(IOC_READ, 0x02, std::mem::size_of::<InputId>());

/// `EVIOCGKEY`: read ioctl, type `E`, nr `0x18`, key-bitmap size.
pub(crate) const EVIOCGKEY: libc::c_ulong = ioc(IOC_READ, 0x18, KEY_BITMAP_BYTES);

/// Held fd and event node for one role. Drop closes the fd.
struct HeldFd {
    event_num: u8,
    fd: OwnedFd,
}

/// Reopen interval after device loss.
const REOPEN_INTERVAL: Duration = Duration::from_secs(1);

/// Maximum reopen interval for absent devices.
const REOPEN_BACKOFF_MAX: Duration = Duration::from_secs(8);

/// Capped exponential reopen backoff.
fn backoff(failures: u32) -> Duration {
    let shift = failures.saturating_sub(1).min(8);
    REOPEN_INTERVAL
        .saturating_mul(1u32 << shift)
        .min(REOPEN_BACKOFF_MAX)
}

/// Per-role fd plus its reopen schedule.
#[derive(Default)]
struct Slot {
    held: Option<HeldFd>,
    /// Next open attempt; `None` retries on next sync.
    retry_at: Option<Instant>,
    /// Consecutive open failures.
    failures: u32,
    /// Disconnect logged once per episode.
    logged: bool,
}

impl Slot {
    /// Release fd, keep retry schedule.
    fn release(&mut self) {
        self.held = None;
    }

    /// Release fd and retry state.
    fn clear(&mut self) {
        self.release();
        self.retry_at = None;
        self.failures = 0;
        self.logged = false;
    }

    fn event_num(&self) -> Option<u8> {
        self.held.as_ref().map(|h| h.event_num)
    }
}

/// Read VID/PID; validate recycled event minors against pinned identity.
fn device_ids(fd: RawFd) -> io::Result<(u16, u16)> {
    let mut id = InputId::default();
    // SAFETY: event fd valid; ioctl writes size_of::<InputId>() bytes.
    let r = unsafe { libc::ioctl(fd, EVIOCGID, &raw mut id) };
    if r < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok((id.vendor, id.product))
}

/// Accessory fds by role; role 0 excluded.
#[derive(Default)]
pub(crate) struct AccessoryFds {
    slots: [Slot; ROLES],
}

impl AccessoryFds {
    /// Reconcile fds with bound roles and function assignments.
    ///
    /// Close stale fds. Open at most one node per call: usbhid can stall 1 kHz
    /// loop. Back off repeated failures.
    pub(crate) fn sync(
        &mut self,
        bound: &[Option<u8>; ROLES],
        roles: &[RoleConfig; ROLES],
        now: Instant,
    ) {
        // Release stale fds.
        for (role, &want) in bound.iter().enumerate() {
            if role == FFB_ROLE as usize {
                continue;
            }
            if !wants_fd(role, want, roles[role].function) {
                self.slots[role].clear();
            } else if self.slots[role]
                .event_num()
                .is_some_and(|cur| want != Some(cur))
            {
                // Event node moved; old fd points at another device.
                self.slots[role].clear();
            }
        }

        // Open one due node.
        for (role, &want) in bound.iter().enumerate() {
            if role == FFB_ROLE as usize || !wants_fd(role, want, roles[role].function) {
                continue;
            }
            let slot = &mut self.slots[role];
            if slot.held.is_some() || slot.retry_at.is_some_and(|at| now < at) {
                continue;
            }
            let Some(event_num) = want else { continue };
            let expect = (roles[role].vendor, roles[role].product);
            let opened = open_event_fd(event_num).and_then(|fd| {
                // Replug may reuse minor; verify pinned identity.
                match device_ids(fd.as_raw_fd()) {
                    Ok(ids) if ids == expect => Ok(fd),
                    Ok((vendor, product)) => Err(io::Error::other(format!(
                        "identity {vendor:04x}:{product:04x} does not match pin"
                    ))),
                    Err(e) => Err(e),
                }
            });
            match opened {
                Ok(fd) => {
                    slot.held = Some(HeldFd { event_num, fd });
                    slot.retry_at = None;
                    slot.failures = 0;
                    slot.logged = false;
                }
                Err(e) => {
                    if !slot.logged {
                        eprintln!(
                            "accessory_fd: open {} failed ({e}), role {role} unbound, retrying",
                            event_path(event_num)
                        );
                        slot.logged = true;
                    }
                    slot.failures = slot.failures.saturating_add(1);
                    slot.retry_at = Some(now + backoff(slot.failures));
                }
            }
            break;
        }
    }

    /// Event node held per role, for active-binding reporting.
    pub(crate) fn held(&self) -> [Option<u8>; ROLES] {
        std::array::from_fn(|role| self.slots[role].event_num())
    }

    /// Read role key bitmap. Device-loss errors release fd and return `None`.
    pub(crate) fn key_state(&mut self, role: u8) -> Option<[u8; KEY_BITMAP_BYTES]> {
        if role == FFB_ROLE || role >= WIRE_MAX_ROLES {
            return None;
        }
        // End immutable borrow before mutable error path.
        let fd = self.slots[role as usize].held.as_ref()?.fd.as_raw_fd();
        let mut buf = [0u8; KEY_BITMAP_BYTES];
        // SAFETY: valid event fd; ioctl writes KEY_BITMAP_BYTES to buf.
        let r = unsafe { libc::ioctl(fd, EVIOCGKEY, buf.as_mut_ptr()) };
        if r < 0 {
            let err = io::Error::last_os_error();
            // Keep fd on transient errors; reopening can stall the 1 kHz loop.
            if is_device_gone(&err) {
                let slot = &mut self.slots[role as usize];
                slot.release();
                // Retry after device-loss errors.
                slot.retry_at = Some(Instant::now() + REOPEN_INTERVAL);
            }
            return None;
        }
        Some(buf)
    }
}

/// Open event node for nonblocking, close-on-exec ioctl samples.
fn open_event_fd(event_num: u8) -> io::Result<OwnedFd> {
    let path = event_path(event_num);
    let c = CString::new(path).map_err(|_| io::Error::other("nul in device path"))?;
    let fd = unsafe {
        libc::open(
            c.as_ptr(),
            libc::O_RDONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
        )
    };
    if fd < 0 {
        Err(io::Error::last_os_error())
    } else {
        // SAFETY: fresh fd from open, uniquely owned.
        Ok(unsafe { OwnedFd::from_raw_fd(fd) })
    }
}

/// Held fd requires a bound non-FFB role with an assigned function.
pub(crate) fn wants_fd(role: usize, bound: Option<u8>, function: u8) -> bool {
    role != FFB_ROLE as usize && bound.is_some() && function != FN_NONE
}

/// Check evdev code in key bitmap; out-of-range codes are false.
pub(crate) fn code_pressed(bitmap: &[u8], code: u16) -> bool {
    let byte = (code as usize) / 8;
    let bit = (code as usize) % 8;
    match bitmap.get(byte) {
        Some(&b) => (b >> bit) & 1 == 1,
        None => false,
    }
}

#[cfg(test)]
mod tests;

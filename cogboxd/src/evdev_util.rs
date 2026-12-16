//! Event-node paths and ioctl number encoding

use std::path::Path;

pub(crate) use syncro_common::fd::is_device_gone;

/// Path of input event node `n`.
pub(crate) fn event_path(n: u8) -> String {
    format!("/dev/input/event{n}")
}

/// Event minor from an event-node path, stable across udev reorders
pub(crate) fn event_num(path: &Path) -> Option<u8> {
    let name = path.file_name()?.to_str()?;
    let n = name.strip_prefix("event")?;
    n.parse::<u8>().ok()
}

/// `_IOC(dir, 'E', nr, size)`: input-subsystem ioctl number encoding
pub(crate) const fn ioc(dir: u32, nr: u32, size: usize) -> libc::c_ulong {
    ((dir << 30) | ((size as u32) << 16) | ((b'E' as u32) << 8) | nr) as libc::c_ulong
}

/// `_IOC_READ` direction bit
pub(crate) const IOC_READ: u32 = 2;

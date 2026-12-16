//! File-descriptor and errno helpers shared by daemons

use std::io;
use std::os::fd::AsRawFd;

pub fn set_nonblocking(f: &impl AsRawFd) -> io::Result<()> {
    let fd = f.as_raw_fd();
    // SAFETY: caller owns open fd
    unsafe {
        let flags = libc::fcntl(fd, libc::F_GETFL);
        if flags < 0 || libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK) < 0 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(())
}

/// ENODEV, ENXIO, EIO mean device loss, caller drops and rescans (others transient)
pub fn is_device_gone(e: &io::Error) -> bool {
    matches!(
        e.raw_os_error(),
        Some(libc::ENODEV) | Some(libc::ENXIO) | Some(libc::EIO)
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Device-loss errnos true, transient and logic errors false
    #[test]
    fn device_gone_errno() {
        for errno in [libc::ENODEV, libc::ENXIO, libc::EIO] {
            assert!(is_device_gone(&io::Error::from_raw_os_error(errno)));
        }
        assert!(!is_device_gone(&io::Error::from_raw_os_error(libc::EAGAIN)));
        assert!(!is_device_gone(&io::Error::from_raw_os_error(libc::EINTR)));
        assert!(!is_device_gone(&io::Error::other("logic")));
    }
}

//! SIGINT/SIGTERM -> clean stop flag

use std::sync::atomic::{AtomicBool, Ordering};

static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn on_signal(_: libc::c_int) {
    STOP.store(true, Ordering::Relaxed);
}

/// Install SIGINT and SIGTERM handlers
pub fn install() {
    let handler = on_signal as extern "C" fn(libc::c_int) as libc::sighandler_t;
    // SAFETY: handler only stores an atomic
    unsafe {
        libc::signal(libc::SIGINT, handler);
        libc::signal(libc::SIGTERM, handler);
    }
}

/// False after SIGINT or SIGTERM
pub fn running() -> bool {
    !STOP.load(Ordering::Relaxed)
}

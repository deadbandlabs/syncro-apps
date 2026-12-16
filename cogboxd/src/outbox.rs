//! Bounded vendor-reply queue for nonblocking writes.
//!
//! Replies are correlated by sequence. Preserve complete admitted streams;
//! refuse overflow rather than evict queued reports.

use std::collections::VecDeque;
use std::io::Write;

use syncro_protocol::TELEMETRY_LEN;

/// Maximum queued reports; overflow refuses the incoming reply.
pub(crate) const MAX_QUEUED: usize = 256;

#[derive(Default)]
pub(crate) struct Outbox {
    queue: VecDeque<[u8; TELEMETRY_LEN]>,
    overflowed: bool, // first refusal logged per overflow episode
}

impl Outbox {
    /// Queue one FIFO report, refusing overflow.
    pub(crate) fn try_push(&mut self, report: [u8; TELEMETRY_LEN]) -> bool {
        self.try_admit(&[report])
    }

    /// Free slots for reply-builder truncation.
    ///
    /// Not an admission check; use `try_admit`.
    pub(crate) fn budget(&self) -> usize {
        MAX_QUEUED - self.queue.len()
    }

    /// Admit whole reply or reject it.
    ///
    /// Partial streams lack an end marker. Log first refusal per overflow
    /// episode; successful admission rearms logging.
    pub(crate) fn try_admit(&mut self, reply: &[[u8; TELEMETRY_LEN]]) -> bool {
        if reply.len() > MAX_QUEUED - self.queue.len() {
            if !self.overflowed {
                eprintln!("vendor: outbound queue full (host not draining?), refusing reply");
                self.overflowed = true;
            }
            return false;
        }
        self.queue.extend(reply.iter().copied());
        self.overflowed = false;
        true
    }

    /// Drain FIFO reports until the first write failure.
    pub(crate) fn drain(&mut self, w: &mut impl Write) {
        while let Some(&report) = self.queue.front() {
            match w.write(&report) {
                // Gadget writes are all-or-nothing; any success retires the report.
                Ok(n) => {
                    debug_assert_eq!(n, report.len());
                    self.queue.pop_front();
                }
                Err(_) => break,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::ErrorKind;

    struct Blocked;
    impl Write for Blocked {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            let _ = buf;
            Err(ErrorKind::WouldBlock.into())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    fn full() -> Outbox {
        let mut ob = Outbox::default();
        for i in 0..MAX_QUEUED {
            assert!(ob.try_push([i as u8; TELEMETRY_LEN]));
        }
        ob
    }

    #[test]
    fn drain_fifo() {
        let mut ob = Outbox::default();
        assert!(ob.try_push([1u8; TELEMETRY_LEN]));
        assert!(ob.try_push([2u8; TELEMETRY_LEN]));
        assert!(ob.try_push([3u8; TELEMETRY_LEN]));

        let mut out = Vec::new();
        ob.drain(&mut out);
        assert!(ob.queue.is_empty());
        assert_eq!(out.len(), 3 * TELEMETRY_LEN);
        assert_eq!(out[0], 1);
        assert_eq!(out[TELEMETRY_LEN], 2);
        assert_eq!(out[2 * TELEMETRY_LEN], 3);
    }

    #[test]
    fn drain_blocked_keeps_queue() {
        let mut ob = Outbox::default();
        assert!(ob.try_push([7u8; TELEMETRY_LEN]));
        assert!(ob.try_push([9u8; TELEMETRY_LEN]));
        ob.drain(&mut Blocked);
        assert_eq!(ob.queue.len(), 2);
    }

    #[test]
    fn refusal_atomic() {
        let mut ob = full();
        let front_before = *ob.queue.front().unwrap();

        assert!(!ob.try_push([0xEEu8; TELEMETRY_LEN]));
        assert!(!ob.try_admit(&[[1u8; TELEMETRY_LEN]]));
        assert_eq!(ob.queue.len(), MAX_QUEUED, "queue grew");
        assert_eq!(ob.queue.front(), Some(&front_before));
        assert!(ob.overflowed, "overflow set");

        let mut ob = Outbox::default();
        let reply: Vec<[u8; TELEMETRY_LEN]> =
            (0..MAX_QUEUED).map(|i| [i as u8; TELEMETRY_LEN]).collect();
        assert!(ob.try_admit(&reply));
        assert!(!ob.try_push([0xFFu8; TELEMETRY_LEN]));
        for (i, pkt) in reply.iter().enumerate() {
            assert_eq!(ob.queue[i], *pkt, "admitted packet {i}");
        }
    }

    #[test]
    fn admit_exact_fit_rearms() {
        let mut ob = Outbox::default();
        for _ in 0..(MAX_QUEUED - 2) {
            assert!(ob.try_push([1u8; TELEMETRY_LEN]));
        }
        // Exact fit clears overflow flag
        assert!(!ob.try_admit(&[[2u8; TELEMETRY_LEN]; 3]));
        assert!(ob.overflowed);
        assert!(ob.try_admit(&[[5u8; TELEMETRY_LEN], [6u8; TELEMETRY_LEN]]));
        assert!(!ob.overflowed, "overflow cleared");
        assert_eq!(ob.queue[MAX_QUEUED - 2], [5u8; TELEMETRY_LEN]);
        assert_eq!(ob.queue[MAX_QUEUED - 1], [6u8; TELEMETRY_LEN]);

        ob.drain(&mut Vec::new());
        for _ in 0..MAX_QUEUED {
            assert!(ob.try_push([4u8; TELEMETRY_LEN]));
        }
        assert!(!ob.overflowed);
        assert!(!ob.try_push([5u8; TELEMETRY_LEN]));
        assert!(ob.overflowed, "second overflow");
    }
}

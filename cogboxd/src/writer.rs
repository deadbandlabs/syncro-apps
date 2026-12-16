//! Persistence worker keeps fsync off the tick loop.

use std::collections::VecDeque;
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use crate::binding::BindingConfig;
use crate::store::PresetStore;

/// What to persist.
pub enum PersistJob {
    /// Save a blob, then select its slot only on success.
    Commit {
        slot: u8,
        blob: Vec<u8>,
        seq: u8,
        revision: u64,
    },
    /// Update boot selection after recall; no status reply.
    LastSlot { slot: u8 },
    /// Clear boot selection.
    ClearLast { seq: u8 },
    /// Delete a slot and clear its boot selection.
    DeleteSlot { slot: u8, seq: u8 },
    /// Persist roles and button maps atomically.
    Binding(BindingConfig),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PersistKind {
    Commit,
    RecallLastSlot,
    ClearLast,
    DeleteSlot,
    /// Binding persistence outcome.
    Binding,
}

/// Outcome of one job, reported back to the tick loop.
pub struct PersistDone {
    pub kind: PersistKind,
    pub slot: u8,
    /// Whether this completion needs a host reply.
    pub should_ack: bool,
    pub ok: bool,
    /// Originating request sequence; zero for LastSlot.
    pub seq: u8,
    /// Commit revision; zero for other jobs.
    pub revision: u64,
}

/// Non-binding queue capacity; overflow drops oldest.
const MAX_PENDING: usize = 64;

/// Minimum interval between binding flash writes.
const BINDING_MIN_INTERVAL: Duration = Duration::from_millis(250);

/// Binding save attempts before failure.
const BINDING_ATTEMPTS: u32 = 3;

/// Delay between binding save attempts.
const BINDING_RETRY_BACKOFF: Duration = Duration::from_millis(20);

/// Queue job; coalesce binding to newest snapshot and bound other jobs.
///
/// Returns evicted job.
#[must_use = "an evicted job may still owe the host an ack"]
fn absorb(
    job: PersistJob,
    queue: &mut VecDeque<PersistJob>,
    binding: &mut Option<BindingConfig>,
    overflowed: &mut bool,
) -> Option<PersistJob> {
    if let PersistJob::Binding(cfg) = job {
        *binding = Some(cfg);
        return None;
    }
    let evicted = if queue.len() >= MAX_PENDING {
        let dropped = queue.pop_front();
        if !*overflowed {
            eprintln!("persist: queue full (flash slower than the host?), dropping oldest job");
            *overflowed = true;
        }
        dropped
    } else {
        *overflowed = false;
        None
    };
    queue.push_back(job);
    evicted
}

impl PersistJob {
    /// Completion for this job with the given outcome
    ///
    /// Bindings have no wire ack and are never evicted
    fn completion(&self, ok: bool) -> PersistDone {
        match self {
            PersistJob::Commit {
                slot,
                seq,
                revision,
                ..
            } => PersistDone {
                kind: PersistKind::Commit,
                slot: *slot,
                should_ack: true,
                ok,
                seq: *seq,
                revision: *revision,
            },
            PersistJob::LastSlot { slot } => PersistDone {
                kind: PersistKind::RecallLastSlot,
                slot: *slot,
                should_ack: false,
                ok,
                seq: 0,
                revision: 0,
            },
            PersistJob::ClearLast { seq } => PersistDone {
                kind: PersistKind::ClearLast,
                slot: 0,
                should_ack: true,
                ok,
                seq: *seq,
                revision: 0,
            },
            PersistJob::DeleteSlot { slot, seq } => PersistDone {
                kind: PersistKind::DeleteSlot,
                slot: *slot,
                should_ack: true,
                ok,
                seq: *seq,
                revision: 0,
            },
            PersistJob::Binding(_) => binding_done(ok),
        }
    }
}

/// Completion for a coalesced binding snapshot; no wire ack
const fn binding_done(ok: bool) -> PersistDone {
    PersistDone {
        kind: PersistKind::Binding,
        slot: 0,
        should_ack: false,
        ok,
        seq: 0,
        revision: 0,
    }
}

/// Run job, log a failure once, build the completion
fn run_job(store: &PresetStore, job: &PersistJob) -> PersistDone {
    let (ok, what) = match job {
        // Save blob before selecting the slot
        PersistJob::Commit { slot, blob, .. } => (
            store.save(*slot, blob).is_ok() && store.save_last_slot(*slot).is_ok(),
            format!("slot {slot} commit"),
        ),
        PersistJob::LastSlot { slot } => (
            store.save_last_slot(*slot).is_ok(),
            format!("last_slot {slot} save"),
        ),
        PersistJob::ClearLast { .. } => (
            store.clear_last_slot().is_ok(),
            "clear last_slot".to_string(),
        ),
        PersistJob::DeleteSlot { slot, .. } => (
            store.delete_slot(*slot).is_ok(),
            format!("delete slot {slot}"),
        ),
        // save_binding logs own failure after retries
        PersistJob::Binding(cfg) => return job.completion(save_binding(store, cfg)),
    };
    if !ok {
        eprintln!("persist: {what} failed");
    }
    job.completion(ok)
}

/// Save newest binding snapshot with worker-thread retries
fn save_binding(store: &PresetStore, snap: &BindingConfig) -> bool {
    for attempt in 1..=BINDING_ATTEMPTS {
        if store.save_binding(snap).is_ok() {
            return true;
        }
        if attempt < BINDING_ATTEMPTS {
            thread::sleep(BINDING_RETRY_BACKOFF);
        }
    }
    eprintln!("persist: binding save failed after {BINDING_ATTEMPTS} attempts");
    false
}

/// Queue job and report evicted failure.
///
/// False if done channel closes.
fn absorb_and_answer(
    job: PersistJob,
    tx_done: &mpsc::Sender<PersistDone>,
    queue: &mut VecDeque<PersistJob>,
    binding: &mut Option<BindingConfig>,
    overflowed: &mut bool,
) -> bool {
    match absorb(job, queue, binding, overflowed) {
        Some(evicted) => {
            eprintln!("persist: dropped queued job before it ran, reporting failure");
            tx_done.send(evicted.completion(false)).is_ok()
        }
        None => true,
    }
}

/// Drain pending jobs.
///
/// False if tick-loop sender closes.
fn drain(
    rx: &mpsc::Receiver<PersistJob>,
    tx_done: &mpsc::Sender<PersistDone>,
    queue: &mut VecDeque<PersistJob>,
    binding: &mut Option<BindingConfig>,
    overflowed: &mut bool,
) -> bool {
    loop {
        match rx.try_recv() {
            Ok(job) => {
                if !absorb_and_answer(job, tx_done, queue, binding, overflowed) {
                    return false;
                }
            }
            Err(mpsc::TryRecvError::Empty) => return true,
            Err(mpsc::TryRecvError::Disconnected) => return false,
        }
    }
}
pub struct PersistWriter {
    tx: Option<mpsc::Sender<PersistJob>>,
    rx_done: mpsc::Receiver<PersistDone>,
    handle: Option<thread::JoinHandle<()>>,
}

impl PersistWriter {
    /// Spawn the worker; it owns the PresetStore.
    pub fn spawn(store: PresetStore) -> Self {
        let (tx, rx) = mpsc::channel();
        let (tx_done, rx_done) = mpsc::channel();

        let handle = thread::spawn(move || {
            // Ordered jobs queue; bindings coalesce.
            let mut queue: VecDeque<PersistJob> = VecDeque::new();
            let mut binding: Option<BindingConfig> = None;
            let mut overflowed = false;
            let mut last_binding: Option<Instant> = None;
            // On channel close, flush queue and newest binding.
            let mut open = true;

            while open || !queue.is_empty() || binding.is_some() {
                // Drain pending jobs before flash work.
                if open {
                    open = drain(&rx, &tx_done, &mut queue, &mut binding, &mut overflowed);
                }

                // Run one queued job.
                if let Some(job) = queue.pop_front() {
                    if tx_done.send(run_job(&store, &job)).is_err() {
                        return; // Completion receiver closed.
                    }
                    continue;
                }

                if let Some(snap) = binding.take() {
                    let wait = last_binding.map_or(Duration::ZERO, |t| {
                        BINDING_MIN_INTERVAL.saturating_sub(t.elapsed())
                    });
                    // Shutdown bypasses write interval.
                    if wait.is_zero() || !open {
                        let ok = save_binding(&store, &snap);
                        last_binding = Some(Instant::now());
                        if tx_done.send(binding_done(ok)).is_err() {
                            return;
                        }
                        continue;
                    }
                    // Keep snapshot; coalesce burst.
                    binding = Some(snap);
                    match rx.recv_timeout(wait) {
                        Ok(job) => {
                            if !absorb_and_answer(
                                job,
                                &tx_done,
                                &mut queue,
                                &mut binding,
                                &mut overflowed,
                            ) {
                                return;
                            }
                        }
                        Err(mpsc::RecvTimeoutError::Timeout) => {}
                        Err(mpsc::RecvTimeoutError::Disconnected) => open = false,
                    }
                    continue;
                }

                // Wait for job.
                if open {
                    match rx.recv() {
                        Ok(job) => {
                            if !absorb_and_answer(
                                job,
                                &tx_done,
                                &mut queue,
                                &mut binding,
                                &mut overflowed,
                            ) {
                                return;
                            }
                        }
                        Err(_) => open = false,
                    }
                }
            }
        });

        Self {
            tx: Some(tx),
            rx_done,
            handle: Some(handle),
        }
    }

    /// Queue a job without blocking; false if the worker exited.
    pub fn queue(&self, job: PersistJob) -> bool {
        self.tx.as_ref().is_some_and(|tx| tx.send(job).is_ok())
    }

    /// Return the next completion without blocking.
    pub fn poll_done(&self) -> Option<PersistDone> {
        self.rx_done.try_recv().ok()
    }
}

impl Drop for PersistWriter {
    fn drop(&mut self) {
        // Close the job channel, then join the worker.
        self.tx.take();
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

#[cfg(test)]
mod tests;

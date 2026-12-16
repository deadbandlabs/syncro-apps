//! In-memory active and startup preset state.

use syncro_protocol::Mode;
use syncro_protocol::preset::{
    PRESET_STATE_ACTIVE_VALID, PRESET_STATE_DIRTY, PRESET_STATE_PERSIST_PENDING,
    PRESET_STATE_STARTUP_VALID, PresetState,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PresetSelection {
    active_slot: Option<u8>,
    startup_slot: Option<u8>,
    dirty: bool,
    persist_pending: u32,
    live_revision: u64,
}

impl PresetSelection {
    pub fn new(active_slot: Option<u8>, startup_slot: Option<u8>, dirty: bool) -> Self {
        Self {
            active_slot,
            startup_slot,
            dirty,
            persist_pending: 0,
            live_revision: 0,
        }
    }

    /// Select the factory baseline.
    pub fn factory_selected(&mut self) {
        self.live_revision = self.live_revision.wrapping_add(1);
        self.active_slot = None;
        self.dirty = false;
    }

    /// Select a recalled slot.
    pub fn slot_recalled(&mut self, slot: u8) {
        self.live_revision = self.live_revision.wrapping_add(1);
        self.active_slot = Some(slot);
        self.dirty = false;
    }

    /// Select a slot pending persistence; SAVE leaves live config unchanged.
    pub fn slot_applied(&mut self, slot: u8, live_changed: bool) -> u64 {
        if live_changed {
            self.live_revision = self.live_revision.wrapping_add(1);
        }
        self.active_slot = Some(slot);
        self.dirty = true;
        self.live_revision
    }

    /// Mark a live parameter change.
    pub fn live_changed(&mut self) {
        self.live_revision = self.live_revision.wrapping_add(1);
        self.dirty = true;
    }

    /// Mark an accepted persistence job.
    pub fn persist_queued(&mut self) {
        self.persist_pending = self.persist_pending.saturating_add(1);
    }

    fn persist_finished(&mut self) {
        self.persist_pending = self.persist_pending.saturating_sub(1);
    }

    pub fn commit_done(&mut self, slot: u8, revision: u64, ok: bool) {
        self.persist_finished();
        if !ok {
            return;
        }
        self.startup_slot = Some(slot);
        // Clear dirty only if this job saved the current revision.
        if self.active_slot == Some(slot) && self.live_revision == revision {
            self.dirty = false;
        }
    }

    pub fn recall_last_done(&mut self, slot: u8, ok: bool) {
        self.persist_finished();
        if ok {
            self.startup_slot = Some(slot);
        }
    }

    pub fn clear_last_done(&mut self, ok: bool) {
        self.persist_finished();
        if ok {
            self.startup_slot = None;
        }
    }

    pub fn delete_done(&mut self, slot: u8, ok: bool) {
        self.persist_finished();
        if !ok {
            return;
        }
        if self.startup_slot == Some(slot) {
            self.startup_slot = None;
        }
        if self.active_slot == Some(slot) {
            self.active_slot = None;
            // Live config no longer has a stored source.
            self.dirty = true;
        }
    }

    pub fn report(&self, mode: Mode, seq: u8) -> PresetState {
        let mut flags = 0;
        let active_slot = match self.active_slot {
            Some(slot) => {
                flags |= PRESET_STATE_ACTIVE_VALID;
                slot
            }
            None => 0,
        };
        let startup_slot = match self.startup_slot {
            Some(slot) => {
                flags |= PRESET_STATE_STARTUP_VALID;
                slot
            }
            None => 0,
        };
        if self.dirty {
            flags |= PRESET_STATE_DIRTY;
        }
        if self.persist_pending > 0 {
            flags |= PRESET_STATE_PERSIST_PENDING;
        }
        PresetState {
            active_slot,
            startup_slot,
            mode,
            flags,
            seq,
        }
    }
}

#[cfg(test)]
mod tests;

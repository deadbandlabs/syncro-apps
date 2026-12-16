//! Preset plane: staging, slot storage, selection state and their replies
//!
//! `run` calls these in per-tick order documented on [`crate::vendor::Vendor`]

use cogbox_sim::ChannelConfig;
use syncro_protocol::Mode;
use syncro_protocol::preset::{
    PRESET_NAME_MAX, PresetBlob, PresetCommit, PresetEvent, PresetResetSlot, PresetSave,
    PresetStatus, PresetStatusCode, encode_preset_blob, preset_blob_len,
};

use crate::outbox::Outbox;
use crate::selection::PresetSelection;
use crate::staging::{PresetSession, config_from_blob};
use crate::store::{MAX_SLOTS, PresetStore, SlotLoad};
use crate::writer::{PersistJob, PersistKind, PersistWriter};
use crate::{EncodePolicy, Shifter};

pub(crate) struct PresetPlane {
    staging: Option<PresetSession>,
    selection: PresetSelection,
    store: PresetStore,
    writer: PersistWriter,
}

impl PresetPlane {
    pub(crate) fn new(
        selection: PresetSelection,
        store: PresetStore,
        writer: PersistWriter,
    ) -> Self {
        Self {
            staging: None,
            selection,
            store,
            writer,
        }
    }

    pub(crate) fn store(&self) -> &PresetStore {
        &self.store
    }

    pub(crate) fn writer(&self) -> &PersistWriter {
        &self.writer
    }

    /// Staged session, if any, absorbs live param plane when present
    pub(crate) fn staging_mut(&mut self) -> &mut Option<PresetSession> {
        &mut self.staging
    }

    pub(crate) fn selection_mut(&mut self) -> &mut PresetSelection {
        &mut self.selection
    }

    /// Drop an idle staging session, no wire reply
    pub(crate) fn idle_timeout(&mut self, timeout: std::time::Duration) {
        if self
            .staging
            .as_ref()
            .is_some_and(|s| s.idle_for() >= timeout)
        {
            self.staging = None;
            eprintln!("preset: staging idle-timeout, dropped");
        }
    }

    pub(crate) fn begin(&mut self, out: &mut Outbox, m: Mode, seq: u8) {
        self.staging = Some(PresetSession::begin(m));
        eprintln!("preset: staging begin ({m:?})");
        Reply {
            slot: 0,
            seq,
            event: PresetEvent::Begun,
        }
        .with_meta(out, PresetStatusCode::Ok, m as u8, 0, 0, &[]);
    }

    pub(crate) fn abort(&mut self, out: &mut Outbox, seq: u8) {
        if self.staging.take().is_some() {
            eprintln!("preset: staging aborted by host");
        }
        Reply {
            slot: 0,
            seq,
            event: PresetEvent::Aborted,
        }
        .fail(out, PresetStatusCode::Ok);
    }

    pub(crate) fn commit(
        &mut self,
        out: &mut Outbox,
        cmd: &PresetCommit,
        shifter: &mut Shifter,
        mode_cfg: &mut ChannelConfig,
        preset_changed: &mut bool,
        encode_policy: EncodePolicy,
    ) {
        let sess = match self.staging.take() {
            None => {
                Reply {
                    slot: cmd.slot,
                    seq: cmd.seq,
                    event: PresetEvent::Applied,
                }
                .fail(out, PresetStatusCode::NoStaging);
                return;
            }
            Some(_) if cmd.slot >= MAX_SLOTS => {
                Reply {
                    slot: cmd.slot,
                    seq: cmd.seq,
                    event: PresetEvent::Applied,
                }
                .fail(out, PresetStatusCode::BadSlot);
                return;
            }
            Some(sess) => sess,
        };
        let m = sess.mode();
        let (cfg, blob) = match sess.commit(cmd) {
            Err(code) => {
                Reply {
                    slot: cmd.slot,
                    seq: cmd.seq,
                    event: PresetEvent::Applied,
                }
                .with_meta(out, code, m as u8, cmd.count, cmd.crc32, cmd.name());
                return;
            }
            Ok(pair) => pair,
        };
        let reply = Reply {
            slot: cmd.slot,
            seq: cmd.seq,
            event: PresetEvent::Applied,
        };
        if !swap_shifter(shifter, mode_cfg, preset_changed, encode_policy, m, cfg) {
            reply.with_meta(
                out,
                PresetStatusCode::ModeUnavailable,
                m as u8,
                cmd.count,
                cmd.crc32,
                cmd.name(),
            );
            return;
        }
        let revision = self.selection.slot_applied(cmd.slot, true);
        reply.with_meta(
            out,
            PresetStatusCode::Ok,
            m as u8,
            cmd.count,
            cmd.crc32,
            cmd.name(),
        );
        self.persist_slot(cmd.slot, blob, cmd.seq, revision, out);
        eprintln!("preset: commit slot {} ({m:?})", cmd.slot);
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn recall(
        &mut self,
        out: &mut Outbox,
        slot: u8,
        seq: u8,
        shifter: &mut Shifter,
        mode_cfg: &mut ChannelConfig,
        preset_changed: &mut bool,
        encode_policy: EncodePolicy,
    ) {
        if slot >= MAX_SLOTS {
            Reply {
                slot,
                seq,
                event: PresetEvent::Applied,
            }
            .fail(out, PresetStatusCode::BadSlot);
            return;
        }
        match self.store.load(slot) {
            SlotLoad::Ok(bytes) => {
                let b = PresetBlob::parse(&bytes).expect("verified blob");
                let reply = Reply {
                    slot,
                    seq,
                    event: PresetEvent::Applied,
                };
                match config_from_blob(&bytes) {
                    Ok((m, cfg)) => {
                        if swap_shifter(shifter, mode_cfg, preset_changed, encode_policy, m, cfg) {
                            self.selection.slot_recalled(slot);
                            // Recall invalidates active staging
                            if self.staging.take().is_some() {
                                eprintln!("preset: staging aborted by recall");
                            }
                            reply.with_blob(out, PresetStatusCode::Ok, &b);
                            // Recall boot selection has no Persisted reply
                            if !self.writer.queue(PersistJob::LastSlot { slot }) {
                                eprintln!(
                                    "preset: recall slot {slot} last_slot queue failed (writer gone)"
                                );
                            } else {
                                self.selection.persist_queued();
                            }
                            eprintln!("preset: recall slot {slot} ({m:?})");
                        } else {
                            reply.with_blob(out, PresetStatusCode::ModeUnavailable, &b);
                        }
                    }
                    Err(e) => reply.with_blob(out, PresetStatusCode::from(&e), &b),
                }
            }
            SlotLoad::Empty => Reply {
                slot,
                seq,
                event: PresetEvent::Applied,
            }
            .fail(out, PresetStatusCode::Empty),
            SlotLoad::Corrupt => Reply {
                slot,
                seq,
                event: PresetEvent::Applied,
            }
            .fail(out, PresetStatusCode::Corrupt),
        }
    }

    pub(crate) fn info(&self, out: &mut Outbox, infos: &[(u8, u8)]) {
        for &(slot, seq) in infos {
            if slot >= MAX_SLOTS {
                Reply {
                    slot,
                    seq,
                    event: PresetEvent::Info,
                }
                .fail(out, PresetStatusCode::BadSlot);
                continue;
            }
            let reply = Reply {
                slot,
                seq,
                event: PresetEvent::Info,
            };
            match self.store.load(slot) {
                SlotLoad::Ok(bytes) => {
                    let b = PresetBlob::parse(&bytes).expect("verified blob");
                    reply.with_blob(out, PresetStatusCode::Ok, &b);
                }
                SlotLoad::Empty => reply.fail(out, PresetStatusCode::Empty),
                SlotLoad::Corrupt => reply.fail(out, PresetStatusCode::Corrupt),
            }
        }
    }

    pub(crate) fn save(
        &mut self,
        out: &mut Outbox,
        cmd: &PresetSave,
        shifter: &Shifter,
        mode_cfg: &ChannelConfig,
    ) {
        if cmd.slot >= MAX_SLOTS {
            Reply {
                slot: cmd.slot,
                seq: cmd.seq,
                event: PresetEvent::Applied,
            }
            .fail(out, PresetStatusCode::BadSlot);
            return;
        }
        let entries = cogbox_sim::presets::param_stream(mode_cfg);
        let m = shifter.mode();
        let mut blob = vec![0u8; preset_blob_len(entries.len() as u16)];
        let n =
            encode_preset_blob(m as u8, cmd.name(), &entries, &mut blob).expect("snapshot blob");
        blob.truncate(n);
        let b = PresetBlob::parse(&blob).expect("fresh blob");
        let revision = self.selection.slot_applied(cmd.slot, false);
        Reply {
            slot: cmd.slot,
            seq: cmd.seq,
            event: PresetEvent::Applied,
        }
        .with_blob(out, PresetStatusCode::Ok, &b);
        self.persist_slot(cmd.slot, blob, cmd.seq, revision, out);
        eprintln!("preset: save slot {} ({m:?})", cmd.slot);
    }

    pub(crate) fn reset_slot(
        &mut self,
        out: &mut Outbox,
        cmd: &PresetResetSlot,
        shifter: &mut Shifter,
        mode_cfg: &mut ChannelConfig,
        preset_changed: &mut bool,
        encode_policy: EncodePolicy,
    ) {
        if cmd.slot >= MAX_SLOTS {
            Reply {
                slot: cmd.slot,
                seq: cmd.seq,
                event: PresetEvent::Applied,
            }
            .with_meta(out, PresetStatusCode::BadSlot, cmd.mode as u8, 0, 0, &[]);
            return;
        }
        let (cfg, blob) = factory_preset(cmd.mode);
        // Preset boundary applies pending role-0 binding.
        if !swap_shifter(
            shifter,
            mode_cfg,
            preset_changed,
            encode_policy,
            cmd.mode,
            cfg,
        ) {
            Reply {
                slot: cmd.slot,
                seq: cmd.seq,
                event: PresetEvent::Applied,
            }
            .with_meta(
                out,
                PresetStatusCode::ModeUnavailable,
                cmd.mode as u8,
                0,
                0,
                &[],
            );
            return;
        }
        let revision = self.selection.slot_applied(cmd.slot, true);
        if self.staging.take().is_some() {
            eprintln!("preset: staging aborted by factory reset");
        }
        let b = PresetBlob::parse(&blob).expect("fresh factory blob");
        Reply {
            slot: cmd.slot,
            seq: cmd.seq,
            event: PresetEvent::Applied,
        }
        .with_blob(out, PresetStatusCode::Ok, &b);
        self.persist_slot(cmd.slot, blob, cmd.seq, revision, out);
        eprintln!("preset: reset slot {} to factory {:?}", cmd.slot, cmd.mode);
    }

    pub(crate) fn clear_last(&mut self, out: &mut Outbox, seq: u8) {
        if !self.writer.queue(PersistJob::ClearLast { seq }) {
            send_persisted(out, 0, PresetStatusCode::IoError, seq);
        } else {
            self.selection.persist_queued();
        }
    }

    pub(crate) fn delete_slot(&mut self, out: &mut Outbox, slot: u8, seq: u8) {
        if slot >= MAX_SLOTS {
            send_persisted(out, slot, PresetStatusCode::BadSlot, seq);
        } else if !self.writer.queue(PersistJob::DeleteSlot { slot, seq }) {
            send_persisted(out, slot, PresetStatusCode::IoError, seq);
        } else {
            self.selection.persist_queued();
        }
    }

    /// Reply when persistence completes.
    pub(crate) fn poll_done(&mut self, out: &mut Outbox) {
        while let Some(done) = self.writer.poll_done() {
            match done.kind {
                PersistKind::Commit => {
                    self.selection
                        .commit_done(done.slot, done.revision, done.ok)
                }
                PersistKind::RecallLastSlot => self.selection.recall_last_done(done.slot, done.ok),
                PersistKind::ClearLast => self.selection.clear_last_done(done.ok),
                PersistKind::DeleteSlot => self.selection.delete_done(done.slot, done.ok),
                // Binding persistence has no host ack; log failures.
                PersistKind::Binding => {
                    if !done.ok {
                        eprintln!("binding: persist failed (flash write)");
                    }
                }
            }
            if !done.should_ack {
                continue;
            }
            send_persisted(
                out,
                done.slot,
                if done.ok {
                    PresetStatusCode::Ok
                } else {
                    PresetStatusCode::IoError
                },
                done.seq,
            );
        }
    }

    pub(crate) fn state_get(&self, out: &mut Outbox, mode: Mode, seqs: &[u8]) {
        for &seq in seqs {
            let _ = out.try_push(self.selection.report(mode, seq).encode());
        }
    }

    /// Queue a slot commit: reply `Persisted/IoError` if writer is gone,
    /// else mark selection as persisting
    /// Writer saves blob before selecting slot
    fn persist_slot(&mut self, slot: u8, blob: Vec<u8>, seq: u8, revision: u64, out: &mut Outbox) {
        if !self.writer.queue(PersistJob::Commit {
            slot,
            blob,
            seq,
            revision,
        }) {
            Reply {
                slot,
                seq,
                event: PresetEvent::Persisted,
            }
            .fail(out, PresetStatusCode::IoError);
        } else {
            self.selection.persist_queued();
        }
    }
}

/// Factory config and blob for `PRESET_RESET_SLOT`
pub(crate) fn factory_preset(mode: Mode) -> (ChannelConfig, Vec<u8>) {
    let cfg = crate::preset_config(mode);
    let name: &[u8] = match mode {
        Mode::HPattern => b"Factory H-pattern",
        Mode::Sequential => b"Factory Sequential",
        // Persist only modes supported by the running shifter
        _ => b"Factory",
    };
    let mut blob = vec![0u8; preset_blob_len(0)];
    let n = encode_preset_blob(mode as u8, name, &[], &mut blob).expect("factory preset blob");
    blob.truncate(n);
    (cfg, blob)
}

/// Build a shifter for `mode`/`cfg`, install it, and mark the preset boundary
///
/// False (nothing changed) when the pairing isn't buildable
pub(crate) fn swap_shifter(
    shifter: &mut Shifter,
    mode_cfg: &mut ChannelConfig,
    preset_changed: &mut bool,
    encode_policy: EncodePolicy,
    mode: Mode,
    cfg: ChannelConfig,
) -> bool {
    let Some(mut s) = Shifter::from_mode(mode, cfg) else {
        return false;
    };
    s.set_encode(encode_policy); // rebuild resets to default; keep the CLI choice
    *shifter = s;
    *mode_cfg = cfg;
    *preset_changed = true;
    true
}

/// One preset status reply: who it is for, then its metadata.
struct Reply {
    slot: u8,
    seq: u8,
    event: PresetEvent,
}

impl Reply {
    /// Status with no blob metadata
    fn fail(self, out: &mut Outbox, code: PresetStatusCode) {
        self.with_meta(out, code, 0, 0, 0, &[]);
    }

    /// Status carrying the blob's mode/count/crc/name
    fn with_blob(self, out: &mut Outbox, code: PresetStatusCode, b: &PresetBlob) {
        self.with_meta(out, code, b.mode, b.count, b.crc32, b.name);
    }

    /// Status carrying explicit metadata (commit path, before a blob exists)
    fn with_meta(
        self,
        out: &mut Outbox,
        code: PresetStatusCode,
        mode: u8,
        count: u16,
        crc32: u32,
        name: &[u8],
    ) {
        let clamped = name.len().min(PRESET_NAME_MAX);
        let mut name_buf = [0u8; PRESET_NAME_MAX];
        name_buf[..clamped].copy_from_slice(&name[..clamped]);
        let status = PresetStatus {
            slot: self.slot,
            event: self.event,
            status: code,
            mode,
            count,
            crc32,
            name_len: clamped as u8,
            name: name_buf,
            seq: self.seq,
        };
        let _ = out.try_push(status.encode());
    }
}

fn send_persisted(out: &mut Outbox, slot: u8, code: PresetStatusCode, seq: u8) {
    Reply {
        slot,
        seq,
        event: PresetEvent::Persisted,
    }
    .fail(out, code);
}

#[cfg(test)]
mod tests;

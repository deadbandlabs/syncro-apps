use std::fs::File;
use std::io::Read;

use syncro_protocol::preset::{
    PresetAbort, PresetBegin, PresetClearLast, PresetCommit, PresetDeleteSlot, PresetInfo,
    PresetRecall, PresetResetSlot, PresetSave, PresetStateGet,
};
use syncro_protocol::{
    Cmd, Mode, ModeSelect, PKT_CMD, PKT_MODE, PKT_PARAM_GET, PKT_PARAM_SET, PKT_PRESET_ABORT,
    PKT_PRESET_BEGIN, PKT_PRESET_CLEAR_LAST, PKT_PRESET_COMMIT, PKT_PRESET_DELETE_SLOT,
    PKT_PRESET_INFO, PKT_PRESET_RECALL, PKT_PRESET_RESET_SLOT, PKT_PRESET_SAVE,
    PKT_PRESET_STATE_GET, PKT_TELEMETRY, PROTO_VERSION, ParamGet, ParamSet, TELEMETRY_LEN,
    Telemetry,
};

/// One tick of host-to-device traffic
///
/// Command packets are last-wins and execute in fixed order. Clients send one
/// command, wait for its ack, then send the next. ParamSet/Get, INFO, and
/// STATE_GET preserve arrival order.
///
/// At most one CMD per tick. Later CMDs replace earlier ones, whose clients
/// time out. Host serializes exchanges with one I/O lock.
#[derive(Default)]
pub(crate) struct Vendor {
    pub(crate) tele: Option<Telemetry>,          // state: newest wins
    pub(crate) mode: Option<Mode>,               // event: last wins
    pub(crate) sets: Vec<(u16, f32, u8)>, // every ParamSet this tick: (id, value, seq), arrival order
    pub(crate) gets: Vec<(u16, u8)>,      // every ParamGet this tick: (id, seq), arrival order
    pub(crate) preset_begin: Option<(Mode, u8)>, // event: last wins (mode, seq)
    pub(crate) preset_commit: Option<PresetCommit>, // event: last wins (seq carried on the struct)
    pub(crate) preset_recall: Option<(u8, u8)>, // event: last wins (slot, seq)
    pub(crate) preset_info: Vec<(u8, u8)>, // every INFO slot query this tick: (slot, seq), arrival order
    pub(crate) preset_save: Option<PresetSave>, // event: last wins (seq carried on the struct)
    pub(crate) preset_abort: Option<u8>,   // event: last wins (seq)
    pub(crate) preset_reset_slot: Option<PresetResetSlot>, // event: last wins
    pub(crate) preset_clear_last: Option<u8>, // event: last wins (seq)
    pub(crate) preset_delete_slot: Option<(u8, u8)>, // event: last wins (slot, seq)
    pub(crate) preset_state_gets: Vec<u8>, // every read-only state query, arrival order
    pub(crate) cmd: Option<Cmd>,           // event: last wins
    pub(crate) bad_version: bool,          // saw a known packet type with a mismatched version
}

impl Vendor {
    fn absorb(&mut self, buf: &[u8]) {
        // A known type that fails to parse with a wrong version byte = stale host
        let mut known = true;
        match buf[0] {
            PKT_TELEMETRY => self.tele = Telemetry::parse(buf).or(self.tele),
            PKT_MODE => self.mode = ModeSelect::parse(buf).map(|m| m.mode).or(self.mode),
            PKT_PARAM_SET => {
                if let Some(p) = ParamSet::parse(buf) {
                    self.sets.push((p.id, p.value, p.seq));
                }
            }
            PKT_PARAM_GET => {
                if let Some(p) = ParamGet::parse(buf) {
                    self.gets.push((p.id, p.seq));
                }
            }
            PKT_PRESET_BEGIN => {
                self.preset_begin = PresetBegin::parse(buf)
                    .map(|p| (p.mode, p.seq))
                    .or(self.preset_begin);
            }
            PKT_PRESET_COMMIT => {
                self.preset_commit = PresetCommit::parse(buf).or(self.preset_commit);
            }
            PKT_PRESET_RECALL => {
                self.preset_recall = PresetRecall::parse(buf)
                    .map(|p| (p.slot, p.seq))
                    .or(self.preset_recall);
            }
            PKT_PRESET_INFO => {
                if let Some(p) = PresetInfo::parse(buf) {
                    self.preset_info.push((p.slot, p.seq));
                }
            }
            PKT_PRESET_SAVE => {
                self.preset_save = PresetSave::parse(buf).or(self.preset_save);
            }
            PKT_PRESET_ABORT => {
                self.preset_abort = PresetAbort::parse(buf).map(|p| p.seq).or(self.preset_abort);
            }
            PKT_PRESET_RESET_SLOT => {
                self.preset_reset_slot = PresetResetSlot::parse(buf).or(self.preset_reset_slot);
            }
            PKT_PRESET_CLEAR_LAST => {
                self.preset_clear_last = PresetClearLast::parse(buf)
                    .map(|p| p.seq)
                    .or(self.preset_clear_last);
            }
            PKT_PRESET_DELETE_SLOT => {
                self.preset_delete_slot = PresetDeleteSlot::parse(buf)
                    .map(|p| (p.slot, p.seq))
                    .or(self.preset_delete_slot);
            }
            PKT_PRESET_STATE_GET => {
                if let Some(p) = PresetStateGet::parse(buf) {
                    self.preset_state_gets.push(p.seq);
                }
            }
            // `run` dispatches subcommand; last command wins.
            PKT_CMD => self.cmd = Cmd::parse(buf).or(self.cmd),
            _ => known = false,
        }
        if known && buf[1] != PROTO_VERSION {
            self.bad_version = true;
        }
    }
}

/// Drain all pending vendor reports this tick (read until the fd would block),
/// decoupling host send rate from the loop rate
pub(crate) fn drain_vendor(f: &mut File, debug: bool) -> Vendor {
    let mut v = Vendor::default();
    let mut buf = [0u8; TELEMETRY_LEN];
    loop {
        let n = match f.read(&mut buf) {
            Ok(0) => break,       // EOF: gadget unbound
            Ok(n) if n >= 3 => n, // shortest packet (mode) is a 3-byte header
            Ok(_) => continue,    // runt: skip, keep draining
            Err(_) => break,      // EAGAIN / closed: queue drained
        };
        v.absorb(&buf[..n]);
        if debug {
            println!("recv ({n}B) type=0x{:02x} ver=0x{:02x}", buf[0], buf[1]);
        }
    }
    v
}

#[cfg(test)]
mod tests;

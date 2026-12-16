//! IO-free BEGIN, ParamSet, and COMMIT preset state machine.

use std::time::{Duration, Instant};

use cogbox_sim::config::ParamError;
use cogbox_sim::presets::preset_config;
use syncro_protocol::preset::{Crc32, PresetBlob, PresetCommit, PresetStatusCode};
use syncro_protocol::{Mode, ParamStatus, ParamValue};

pub struct PresetSession {
    mode: Mode,
    cfg: cogbox_sim::ChannelConfig,
    entries: Vec<(u16, f32)>,
    crc: Crc32,
    failed: u32,
    last_activity: Instant,
}

impl PresetSession {
    /// Maximum staged entries; overflow makes COMMIT return InvalidParams.
    pub const MAX_ENTRIES: usize = 4096;

    /// Start from the mode factory default.
    pub fn begin(mode: Mode) -> Self {
        Self {
            mode,
            cfg: preset_config(mode),
            entries: Vec::new(),
            crc: Crc32::new(),
            failed: 0,
            last_activity: Instant::now(),
        }
    }

    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// Time since the last staged request.
    pub fn idle_for(&self) -> Duration {
        self.last_activity.elapsed()
    }

    /// Apply and record a staged ParamSet; rejected sets make COMMIT fail.
    pub fn absorb_set(&mut self, id: u16, value: f32, seq: u8) -> ParamValue {
        self.last_activity = Instant::now();
        if self.entries.len() >= Self::MAX_ENTRIES {
            // Overflowed sessions reject COMMIT.
            self.failed += 1;
            // Entry overflow uses OutOfRange
            return param_reply(id, seq, Err(ParamError::OutOfRange), value);
        }
        let id_le = id.to_le_bytes();
        let val_le = value.to_le_bytes();
        self.crc.update(&id_le);
        self.crc.update(&val_le);
        self.entries.push((id, value));

        let result = self.cfg.param_set(id, value);
        if result.is_err() {
            self.failed += 1;
        }
        let reply_value = self.cfg.param_get(id).unwrap_or(value);
        param_reply(id, seq, result.map(|()| reply_value), reply_value)
    }

    /// Read a staged parameter
    ///
    /// Returns raw explicit config values, not runtime gear-map values
    /// Unset cells read `0`; blocked cells read `-128`
    pub fn absorb_get(&mut self, id: u16, seq: u8) -> ParamValue {
        self.last_activity = Instant::now();
        param_reply(id, seq, self.cfg.param_get(id), 0.0)
    }

    /// Verify count and CRC, then return config and encoded blob.
    pub fn commit(
        self,
        cmd: &PresetCommit,
    ) -> Result<(cogbox_sim::ChannelConfig, Vec<u8>), PresetStatusCode> {
        if cmd.count as usize != self.entries.len() {
            return Err(PresetStatusCode::StreamMismatch);
        }
        if cmd.crc32 != self.crc.finalize() {
            return Err(PresetStatusCode::StreamMismatch);
        }
        if self.failed > 0 {
            return Err(PresetStatusCode::InvalidParams);
        }

        let len = self.entries.len() as u16;
        let mut buf = vec![0u8; syncro_protocol::preset::preset_blob_len(len)];
        // Count and name were validated before encoding.
        let written = syncro_protocol::preset::encode_preset_blob(
            self.mode as u8,
            cmd.name(),
            &self.entries,
            &mut buf,
        )
        .ok_or(PresetStatusCode::StreamMismatch)?;
        buf.truncate(written);

        Ok((self.cfg, buf))
    }
}

/// Parameter reply: value on success, `fallback` with error status on failure
pub(crate) fn param_reply(
    id: u16,
    seq: u8,
    r: Result<f32, ParamError>,
    fallback: f32,
) -> ParamValue {
    let (value, status) = match r {
        Ok(v) => (v, ParamStatus::Ok),
        Err(e) => (fallback, e.status()),
    };
    ParamValue {
        id,
        value,
        status: status as u8,
        seq,
    }
}

/// Why a stored blob didn't yield a usable config
#[derive(Debug, PartialEq)]
pub enum BlobError {
    /// `PresetBlob::parse` failed (bad header/CRC/length).
    Malformed,
    /// Mode byte isn't one this build implements.
    UnknownMode,
    /// One or more entries failed parameter validation.
    InvalidParams { rejected: u32 },
}

impl From<&BlobError> for PresetStatusCode {
    fn from(e: &BlobError) -> PresetStatusCode {
        match e {
            BlobError::Malformed => PresetStatusCode::Corrupt,
            BlobError::UnknownMode => PresetStatusCode::ModeUnavailable,
            BlobError::InvalidParams { .. } => PresetStatusCode::InvalidParams,
        }
    }
}

/// Rebuild a mode factory config from a blob; reject any invalid entry.
pub fn config_from_blob(bytes: &[u8]) -> Result<(Mode, cogbox_sim::ChannelConfig), BlobError> {
    let blob = PresetBlob::parse(bytes).ok_or(BlobError::Malformed)?;
    let mode = Mode::from_u8(blob.mode).ok_or(BlobError::UnknownMode)?;
    let mut cfg = preset_config(mode);
    let mut rejected = 0u32;
    for (id, value) in blob.entries() {
        if cfg.param_set(id, value).is_err() {
            eprintln!("preset: blob entry 0x{id:04X} rejected");
            rejected += 1;
        }
    }
    if rejected > 0 {
        return Err(BlobError::InvalidParams { rejected });
    }
    Ok((mode, cfg))
}

#[cfg(test)]
mod tests;

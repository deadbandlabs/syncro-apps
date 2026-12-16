//! Power-cut-safe preset slot storage.

use std::fs::File;
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use syncro_protocol::preset::PresetBlob;

use crate::binding::{BindingConfig, decode_binding, encode_binding};

mod preset_compress;

/// Device slot limit.
pub const MAX_SLOTS: u8 = 32;

/// Backup path and primary validator.
type BackupRotation<'a> = (&'a Path, &'a dyn Fn(&[u8]) -> bool);

pub struct PresetStore {
    dir: PathBuf,
}

/// Result of loading a slot.
#[derive(Debug, PartialEq)]
pub enum SlotLoad {
    /// Verified main or backup blob.
    Ok(Vec<u8>),
    /// No primary or backup blob.
    Empty,
    /// No valid primary or backup blob.
    Corrupt,
}

impl PresetStore {
    /// Open (creating the directory if needed).
    pub fn new(dir: PathBuf) -> io::Result<Self> {
        std::fs::create_dir_all(&dir)?;
        Ok(Self { dir })
    }

    fn slot_path(&self, slot: u8) -> PathBuf {
        self.dir.join(format!("{slot}.preset"))
    }

    fn bak_path(&self, slot: u8) -> PathBuf {
        self.dir.join(format!("{slot}.preset.bak"))
    }

    fn tmp_path(&self, slot: u8) -> PathBuf {
        self.dir.join(format!("{slot}.preset.tmp"))
    }

    /// Boot-selection file and tmp sibling (no extension to replace)
    fn last_slot_path(&self) -> PathBuf {
        self.dir.join("last_slot")
    }

    fn last_slot_tmp(&self) -> PathBuf {
        self.last_slot_path().with_extension("tmp")
    }

    /// Binding file and tmp/backup sibling
    fn binding_path(&self) -> PathBuf {
        self.dir.join("binding")
    }

    fn binding_tmp(&self) -> PathBuf {
        self.binding_path().with_extension("tmp")
    }

    fn binding_bak(&self) -> PathBuf {
        self.binding_path().with_extension("bak")
    }

    /// Slot range check shared by the writers
    fn check_slot(slot: u8) -> io::Result<()> {
        if slot >= MAX_SLOTS {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "slot out of range",
            ));
        }
        Ok(())
    }

    /// Write tmp, fsync, rotate valid primary, rename, fsync dir
    fn atomic_write(
        &self,
        tmp: &Path,
        main: &Path,
        bak: Option<BackupRotation<'_>>,
        data: &[u8],
    ) -> io::Result<()> {
        let mut f = File::create(tmp)?;
        f.write_all(data)?;
        f.sync_all()?;

        if let Some((bak_path, valid)) = bak
            && main.exists()
            && std::fs::read(main).is_ok_and(|cur| valid(&cur))
        {
            std::fs::rename(main, bak_path)?;
        }

        std::fs::rename(tmp, main)?;
        File::open(&self.dir)?.sync_all()?;
        Ok(())
    }

    /// Persist a verified blob to a valid slot
    pub fn save(&self, slot: u8, blob: &[u8]) -> io::Result<()> {
        Self::check_slot(slot)?;
        if PresetBlob::parse(blob).is_none() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "blob failed verification",
            ));
        }
        let tmp = self.tmp_path(slot);
        let main = self.slot_path(slot);
        let bak = self.bak_path(slot);
        let on_disk = preset_compress::compress(blob).unwrap_or_else(|| blob.to_vec());
        // Preserve valid backup if primary is corrupt.
        let valid = |cur: &[u8]| Self::decode_slot(cur.to_vec()).is_some();
        self.atomic_write(&tmp, &main, Some((&bak, &valid)), &on_disk)
    }

    /// Load a verified primary blob, then its backup.
    pub fn load(&self, slot: u8) -> SlotLoad {
        if slot >= MAX_SLOTS {
            return SlotLoad::Empty;
        }
        let main = self.slot_path(slot);
        let bak = self.bak_path(slot);

        if main.exists() {
            return match std::fs::read(&main).ok().and_then(Self::decode_slot) {
                Some(blob) => SlotLoad::Ok(blob),
                None => self.try_bak(&bak, true),
            };
        }

        self.try_bak(&bak, false)
    }

    /// Decode slot bytes into verified PRST blob
    fn decode_slot(data: Vec<u8>) -> Option<Vec<u8>> {
        if preset_compress::is_compressed(&data) {
            preset_compress::decompress(&data)
        } else {
            PresetBlob::parse(&data)?;
            Some(data)
        }
    }

    fn try_bak(&self, bak: &Path, main_was_corrupt: bool) -> SlotLoad {
        if !bak.exists() {
            return if main_was_corrupt {
                SlotLoad::Corrupt
            } else {
                SlotLoad::Empty
            };
        }
        match std::fs::read(bak).ok().and_then(Self::decode_slot) {
            Some(blob) => SlotLoad::Ok(blob),
            None => SlotLoad::Corrupt,
        }
    }

    /// Persist the one-byte boot slot without a backup
    pub fn save_last_slot(&self, slot: u8) -> io::Result<()> {
        Self::check_slot(slot)?;
        let tmp = self.last_slot_tmp();
        let main = self.last_slot_path();
        self.atomic_write(&tmp, &main, None, &[slot])
    }

    /// Load a valid one-byte boot slot.
    pub fn load_last_slot(&self) -> Option<u8> {
        let path = self.last_slot_path();
        let data = std::fs::read(&path).ok()?;
        if data.len() != 1 {
            return None;
        }
        let slot = data[0];
        if slot >= MAX_SLOTS {
            return None;
        }
        Some(slot)
    }

    /// Persist roles and button maps with rotating backup.
    pub fn save_binding(&self, cfg: &BindingConfig) -> io::Result<()> {
        let bytes = encode_binding(cfg);
        let tmp = self.binding_tmp();
        let main = self.binding_path();
        let bak = self.binding_bak();
        // Preserve valid backup if primary is corrupt.
        let valid = |cur: &[u8]| decode_binding(cur).is_some();
        self.atomic_write(&tmp, &main, Some((&bak, &valid)), &bytes)
    }

    /// Load roles and maps from primary, then backup.
    pub fn load_binding(&self) -> Option<BindingConfig> {
        let read = |p: &Path| std::fs::read(p).ok().as_deref().and_then(decode_binding);
        read(&self.binding_path()).or_else(|| read(&self.binding_bak()))
    }

    fn remove_if_present(path: &Path) -> io::Result<()> {
        match std::fs::remove_file(path) {
            Ok(()) => Ok(()),
            Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
            Err(e) => Err(e),
        }
    }

    /// Clear the persistent boot selection. Missing state is already clear
    pub fn clear_last_slot(&self) -> io::Result<()> {
        Self::remove_if_present(&self.last_slot_path())?;
        Self::remove_if_present(&self.last_slot_tmp())?;
        File::open(&self.dir)?.sync_all()
    }

    /// Delete slot files and its boot selection
    pub fn delete_slot(&self, slot: u8) -> io::Result<()> {
        Self::check_slot(slot)?;
        Self::remove_if_present(&self.slot_path(slot))?;
        Self::remove_if_present(&self.bak_path(slot))?;
        Self::remove_if_present(&self.tmp_path(slot))?;
        if self.load_last_slot() == Some(slot) {
            return self.clear_last_slot();
        }
        File::open(&self.dir)?.sync_all()
    }
}

#[cfg(test)]
mod tests;

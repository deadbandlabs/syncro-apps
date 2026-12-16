//! Shared bin-crate test fixtures

use std::path::PathBuf;

use syncro_protocol::preset::{encode_preset_blob, preset_blob_len};

use crate::binding::{BindingConfig, FN_INPUTS, FnInputMap, MatchMode, ROLES, RoleConfig};
use crate::store::PresetStore;
use syncro_protocol::params::{FN_FFB_STICK, FUNCTION_INPUT_UNMAPPED};

/// Temp directory removed on drop
pub(crate) struct TempDir(pub(crate) PathBuf);

impl TempDir {
    /// Call-site-unique path prevents parallel-test collisions
    #[track_caller]
    pub(crate) fn new(tag: &str) -> Self {
        let loc = std::panic::Location::caller();
        let path = std::env::temp_dir().join(format!(
            "cogboxd-test-{}-{}-{tag}-{}",
            loc.file().replace('/', "_"),
            loc.line(),
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).unwrap();
        Self(path)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// One role config
pub(crate) fn role_cfg(mode: MatchMode, vendor: u16, product: u16, function: u8) -> RoleConfig {
    RoleConfig {
        match_mode: mode,
        vendor,
        product,
        function,
    }
}

/// Binding config with non-default roles and button maps, tagged by `vendor`
pub(crate) fn binding_cfg(vendor: u16) -> BindingConfig {
    BindingConfig {
        roles: [
            role_cfg(MatchMode::Pinned, vendor, 0x2222, FN_FFB_STICK),
            role_cfg(MatchMode::Auto, 0, 0, FN_FFB_STICK),
            role_cfg(MatchMode::Disabled, 0x3333, 0x4444, FN_FFB_STICK),
            role_cfg(MatchMode::Pinned, 0xFFFF, 0x0001, FN_FFB_STICK),
        ],
        fn_inputs: fn_input_map(),
    }
}

fn fn_input_map() -> FnInputMap {
    let mut m = [[FUNCTION_INPUT_UNMAPPED; FN_INPUTS]; ROLES];
    m[0][0] = 0x019;
    m[1][4] = 0x130;
    m[3][15] = 0x2c0;
    m
}

/// Encode valid preset blob
pub(crate) fn make_blob(mode: u8, name: &[u8], entries: &[(u16, f32)]) -> Vec<u8> {
    let len = preset_blob_len(entries.len() as u16);
    let mut buf = vec![0u8; len];
    let written = encode_preset_blob(mode, name, entries, &mut buf).unwrap();
    buf.truncate(written);
    buf
}

pub(crate) fn open_store(td: &TempDir) -> PresetStore {
    PresetStore::new(td.0.clone()).unwrap()
}

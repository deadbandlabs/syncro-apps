use crate::scan::{ScannedDev, classify};

use syncro_common::select::{Pick, single};

use syncro_protocol::params::{
    BF_FUNCTION, BF_MATCH, BF_PRODUCT, BF_STATUS, BF_VENDOR, FN_FFB_STICK, FN_NONE,
    FUNCTION_INPUT_UNMAPPED, WIRE_MAX_FUNCTION_INPUTS, WIRE_MAX_ROLES,
};
use syncro_protocol::preset::crc32;
use syncro_protocol::{DEV_FLAG_CLAIMED, DEV_FLAG_PINNED, DEV_ROLE_NONE, DevClass, DevInfo};

/// Roles on the wire.
pub(crate) const ROLES: usize = WIRE_MAX_ROLES as usize;
/// Function-input slots per role.
pub(crate) const FN_INPUTS: usize = WIRE_MAX_FUNCTION_INPUTS as usize;
/// Button maps: `[role][slot] -> code`.
pub(crate) type FnInputMap = [[u16; FN_INPUTS]; ROLES];

/// On-disk binding blob size.
const BINDING_FILE_LEN: usize = 6 + (ROLES * 6) + (ROLES * FN_INPUTS * 2) + 4;
/// Binding-blob magic.
const BINDING_MAGIC: &[u8; 4] = b"BIND";
/// Binding-blob version; v2 stores roles and button maps together.
const BINDING_VERSION: u8 = 2;
/// Role-config section offset.
const ROLES_OFFSET: usize = 6;
/// Function-input section offset.
const FN_INPUT_OFFSET: usize = ROLES_OFFSET + ROLES * 6;
/// CRC32 offset.
const CRC_OFFSET: usize = FN_INPUT_OFFSET + ROLES * FN_INPUTS * 2;

/// Persisted role configs and function-input maps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BindingConfig {
    pub(crate) roles: [RoleConfig; ROLES],
    pub(crate) fn_inputs: FnInputMap,
}

impl Default for BindingConfig {
    fn default() -> Self {
        Self {
            roles: [RoleConfig::default(); ROLES],
            fn_inputs: [[FUNCTION_INPUT_UNMAPPED; FN_INPUTS]; ROLES],
        }
    }
}

/// Encode persisted roles and button maps; `resolve` rebuilds runtime state.
pub(crate) fn encode_binding(cfg: &BindingConfig) -> [u8; BINDING_FILE_LEN] {
    let mut buf = [0u8; BINDING_FILE_LEN];
    buf[0..4].copy_from_slice(BINDING_MAGIC);
    buf[4] = BINDING_VERSION;
    buf[5] = WIRE_MAX_ROLES;
    for (i, r) in cfg.roles.iter().enumerate() {
        let off = ROLES_OFFSET + i * 6;
        buf[off] = r.match_mode as u8;
        buf[off + 1] = r.function;
        buf[off + 2..off + 4].copy_from_slice(&r.vendor.to_le_bytes());
        buf[off + 4..off + 6].copy_from_slice(&r.product.to_le_bytes());
    }
    let mut off = FN_INPUT_OFFSET;
    for role in &cfg.fn_inputs {
        for code in role {
            buf[off..off + 2].copy_from_slice(&code.to_le_bytes());
            off += 2;
        }
    }
    let crc = crc32(&buf[0..CRC_OFFSET]);
    buf[CRC_OFFSET..CRC_OFFSET + 4].copy_from_slice(&crc.to_le_bytes());
    buf
}

/// Decode roles and button maps; reject malformed blobs.
pub(crate) fn decode_binding(buf: &[u8]) -> Option<BindingConfig> {
    if buf.len() != BINDING_FILE_LEN {
        return None;
    }
    if &buf[0..4] != BINDING_MAGIC {
        return None;
    }
    if buf[4] != BINDING_VERSION {
        return None;
    }
    if buf[5] != WIRE_MAX_ROLES {
        return None;
    }
    let stored = u32::from_le_bytes(buf[CRC_OFFSET..CRC_OFFSET + 4].try_into().unwrap());
    if crc32(&buf[0..CRC_OFFSET]) != stored {
        return None;
    }
    let mut roles = [RoleConfig::default(); ROLES];
    for (i, slot) in roles.iter_mut().enumerate() {
        let off = ROLES_OFFSET + i * 6;
        // Invalid match mode rejects blob.
        let match_mode = MatchMode::from_u8(buf[off])?;
        // Invalid function rejects CRC-valid blob.
        let function = buf[off + 1];
        if function > BF_FUNCTION_MAX {
            return None;
        }
        let vendor = u16::from_le_bytes(buf[off + 2..off + 4].try_into().unwrap());
        let product = u16::from_le_bytes(buf[off + 4..off + 6].try_into().unwrap());
        *slot = RoleConfig {
            match_mode,
            function,
            vendor,
            product,
        };
    }
    let mut fn_inputs = [[FUNCTION_INPUT_UNMAPPED; FN_INPUTS]; ROLES];
    let mut off = FN_INPUT_OFFSET;
    for role in &mut fn_inputs {
        for code in role {
            *code = u16::from_le_bytes(buf[off..off + 2].try_into().unwrap());
            off += 2;
        }
    }
    Some(BindingConfig { roles, fn_inputs })
}

/// BF_FUNCTION nibble range.
const BF_FUNCTION_MAX: u8 = 15;

/// Decode integer-valued `0x06xx`/`0x07xx` field.
///
/// Wire values are floats. Reject non-finite, out-of-range, and fractional
/// input; tolerance covers round-trip error.
fn int_field(value: f32, max: u32) -> Option<u32> {
    if !value.is_finite() || value < 0.0 || value > max as f32 {
        return None;
    }
    let rounded = value.round();
    if (value - rounded).abs() > 1e-3 {
        return None;
    }
    Some(rounded as u32)
}

/// Device match mode: automatic, pinned VID/PID, or disabled.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub(crate) enum MatchMode {
    #[default]
    Auto = 0,
    Pinned = 1,
    Disabled = 2,
}

impl MatchMode {
    /// Wire discriminants.
    const ALL: [MatchMode; 3] = [MatchMode::Auto, MatchMode::Pinned, MatchMode::Disabled];

    /// Decode wire discriminant.
    pub(crate) fn from_u8(v: u8) -> Option<MatchMode> {
        Self::ALL.into_iter().find(|m| *m as u8 == v)
    }
}

/// Reported binding state. `BF_STATUS` is read-only on the wire.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub(crate) enum BindStatus {
    #[default]
    Unbound = 0,
    Bound = 1,
    WaitingPinned = 2,
    Ambiguous = 3,
}

/// Per-role binding config. Host params: `0x06xx`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct RoleConfig {
    pub(crate) match_mode: MatchMode,
    pub(crate) vendor: u16,
    pub(crate) product: u16,
    pub(crate) function: u8,
}

impl Default for RoleConfig {
    // `FN_NONE` differs from an explicit `FN_FFB_STICK` selection.
    fn default() -> Self {
        Self {
            match_mode: MatchMode::default(),
            vendor: 0,
            product: 0,
            function: FN_NONE,
        }
    }
}

/// Persisted configs (roles + button maps) and resolved runtime bindings
///
/// `bound` and `status` come from scans. Callers supply held state from
/// `BoundStick.event` and `AccessoryFds.held()`
#[derive(Clone, Debug, Default)]
pub(crate) struct Bindings {
    /// Roles and function-input maps, persisted as one blob
    pub(crate) cfg: BindingConfig,
    /// Resolved device event number by role
    pub(crate) bound: [Option<u8>; ROLES],
    /// Resolution outcome by role
    pub(crate) status: [BindStatus; ROLES],
    /// `--device VID:PID` runtime role-0 pin, overrides saved role 0 temporarily
    cli_role0: Option<(u16, u16)>,
}

impl Bindings {
    /// Resolve scanned devices
    ///
    /// `held_role0` reserves current FFB node from accessory claims. Returns
    /// automatic role-0 `FN_FFB_STICK` assignment.
    pub(crate) fn resolve(&mut self, devs: &[ScannedDev], held_role0: Option<u8>) -> bool {
        self.bound = [None; ROLES];
        self.status = [BindStatus::Unbound; ROLES];

        // Event minor indexes role claims.
        let mut claimed = [false; 256];
        // Track automatic function assignment.
        let mut fn_assigned = false;

        for role in 0..ROLES {
            // Reserve active role-0 node from accessory claims until preset
            // boundary.
            if role == 1
                && let Some(ev) = held_role0
            {
                claimed[ev as usize] = true;
            }
            let cfg = match (role, self.cli_role0) {
                (0, Some((vendor, product))) => RoleConfig {
                    match_mode: MatchMode::Pinned,
                    vendor,
                    product,
                    ..self.cfg.roles[0]
                },
                _ => self.cfg.roles[role],
            };
            // Selected device and ambiguity.
            let (chosen, ambiguous): (Option<&ScannedDev>, bool) = match (cfg.match_mode, role) {
                (MatchMode::Disabled, _) => (None, false),
                (MatchMode::Pinned, _) => {
                    // Role 0 pins require `MainCandidate`; accessory pins ignore class.
                    let cand = devs
                        .iter()
                        .filter(|d| {
                            !claimed[d.event_num as usize]
                                && (role != 0 || classify(d.caps) == DevClass::MainCandidate)
                                && d.vendor == cfg.vendor
                                && d.product == cfg.product
                        })
                        .min_by_key(|d| d.event_num);
                    (cand, false)
                }
                // Pin via UI or `--device` when ambiguous
                (MatchMode::Auto, 0) => match single(devs.iter().filter(|d| {
                    !claimed[d.event_num as usize] && classify(d.caps) == DevClass::MainCandidate
                })) {
                    Pick::One(d) => (Some(d), false),
                    Pick::Many(_) => (None, true),
                    Pick::None => (None, false),
                },
                (MatchMode::Auto, _) => {
                    // Accessory roles require a pinned VID/PID.
                    (None, false)
                }
            };

            if role == 0 && chosen.is_some() && self.cfg.roles[0].function == FN_NONE {
                self.cfg.roles[0].function = FN_FFB_STICK;
                fn_assigned = true;
            }

            match chosen {
                Some(d) => {
                    claimed[d.event_num as usize] = true;
                    self.bound[role] = Some(d.event_num);
                    self.status[role] = BindStatus::Bound;
                }
                None => {
                    self.bound[role] = None;
                    self.status[role] = if ambiguous {
                        BindStatus::Ambiguous
                    } else if cfg.match_mode == MatchMode::Pinned {
                        BindStatus::WaitingPinned
                    } else {
                        BindStatus::Unbound
                    };
                }
            }
        }
        fn_assigned
    }

    /// `--device VID:PID` pin for role 0, rerun `resolve` after change
    pub(crate) fn set_cli_role0(&mut self, id: Option<(u16, u16)>) {
        self.cli_role0 = id;
    }

    /// Report binding status.
    ///
    /// `Bound` requires held node to match resolved node. `WaitingPinned` and
    /// `Ambiguous` reflect scan resolution.
    pub(crate) fn reported_status(&self, role: u8, held: Option<u8>) -> BindStatus {
        let r = role as usize;
        if r >= ROLES {
            return BindStatus::Unbound;
        }
        match self.status[r] {
            BindStatus::Bound if !(held.is_some() && held == self.bound[r]) => BindStatus::Unbound,
            s => s,
        }
    }

    /// Annotate device with role ownership and flags.
    ///
    /// `DEV_FLAG_CLAIMED` requires its role to hold this node.
    pub(crate) fn annotate(
        &self,
        dev: &ScannedDev,
        held: &[Option<u8>; ROLES],
        info: &mut DevInfo,
    ) {
        // Which role selected this node.
        match (0..ROLES)
            .find(|&r| self.bound[r] == Some(dev.event_num))
            .map(|r| r as u8)
        {
            Some(role) => {
                info.bound_role = role;
                // CLAIMED requires held node; selected role 0 may await preset
                // boundary.
                if held[role as usize] == Some(dev.event_num) {
                    info.flags |= DEV_FLAG_CLAIMED;
                }
                let cfg = self.cfg.roles[role as usize];
                if cfg.match_mode == MatchMode::Pinned
                    && dev.vendor == cfg.vendor
                    && dev.product == cfg.product
                {
                    info.flags |= DEV_FLAG_PINNED;
                }
            }
            None => {
                info.bound_role = DEV_ROLE_NONE;
            }
        }
    }

    /// Apply `0x06xx` write; reject invalid role, field, or value.
    pub(crate) fn set_field(&mut self, role: u8, field: u8, value: f32) -> bool {
        if role >= WIRE_MAX_ROLES {
            return false;
        }
        let r = role as usize;
        match field {
            BF_MATCH => match int_field(value, MatchMode::Disabled as u32)
                .and_then(|v| MatchMode::from_u8(v as u8))
            {
                Some(mode) => {
                    self.cfg.roles[r].match_mode = mode;
                    true
                }
                None => false,
            },
            BF_VENDOR => int_field(value, u16::MAX as u32)
                .map(|v| self.cfg.roles[r].vendor = v as _)
                .is_some(),
            BF_PRODUCT => int_field(value, u16::MAX as u32)
                .map(|v| self.cfg.roles[r].product = v as _)
                .is_some(),
            BF_FUNCTION => int_field(value, BF_FUNCTION_MAX as u32)
                .map(|v| self.cfg.roles[r].function = v as _)
                .is_some(),
            BF_STATUS => false, // Device-reported; host read-only
            _ => false,
        }
    }

    /// Read `0x06xx` field; only `BF_STATUS` uses held node.
    pub(crate) fn get_field(&self, role: u8, field: u8, held: Option<u8>) -> Option<f32> {
        if role >= WIRE_MAX_ROLES {
            return None;
        }
        let r = role as usize;
        match field {
            BF_MATCH => Some(self.cfg.roles[r].match_mode as u8 as f32),
            BF_VENDOR => Some(self.cfg.roles[r].vendor as f32),
            BF_PRODUCT => Some(self.cfg.roles[r].product as f32),
            BF_FUNCTION => Some(self.cfg.roles[r].function as f32),
            BF_STATUS => Some(self.reported_status(role, held) as u8 as f32),
            _ => None,
        }
    }

    /// Whether configured accessory role needs device
    ///
    /// Roles 1-3 need `Pinned` and assigned function. Uses config, not
    /// `bound`, because unplugged scans clear resolved node.
    pub(crate) fn accessory_wants_device(&self, role: u8) -> bool {
        let r = role as usize;
        r != 0
            && r < ROLES
            && self.cfg.roles[r].match_mode == MatchMode::Pinned
            && self.cfg.roles[r].function != FN_NONE
    }

    /// Apply `0x07xx` write; reject invalid role, slot, or value.
    pub(crate) fn set_fn_input(&mut self, role: u8, slot: u8, value: f32) -> bool {
        if role >= WIRE_MAX_ROLES || slot >= WIRE_MAX_FUNCTION_INPUTS {
            return false;
        }
        match int_field(value, u16::MAX as u32) {
            Some(code) => {
                self.cfg.fn_inputs[role as usize][slot as usize] = code as u16;
                true
            }
            None => false,
        }
    }

    /// Read `0x07xx` field.
    pub(crate) fn get_fn_input(&self, role: u8, slot: u8) -> Option<f32> {
        if role >= WIRE_MAX_ROLES || slot >= WIRE_MAX_FUNCTION_INPUTS {
            return None;
        }
        Some(self.cfg.fn_inputs[role as usize][slot as usize] as f32)
    }
}

#[cfg(test)]
mod tests;

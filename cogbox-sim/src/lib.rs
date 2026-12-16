//! H-pattern gate simulation
//!
//! No IO, to allow unit tests on math models only

pub mod budget;
pub mod config;
pub mod dither;
pub mod effect;
pub mod energy;
pub mod estimator;
pub mod field;
pub mod geom;
pub mod guard;
pub mod limits;
pub mod math;
pub mod presets;
pub mod shifter;
pub(crate) mod tele;
pub mod torque;
pub mod vib;

pub use budget::Budget;
pub use config::{ChannelConfig, HwEffects, OscConfig};
pub use dither::Dither;
pub(crate) use dither::gated_dither_factor;
pub(crate) use effect::encode_axis;
pub use effect::{
    Axis, DIR_X, DIR_Y, Effect, EncodePolicy, Force, UP_SAFE, UP_SINGULARITY, encode,
};
pub use energy::EnergyObserver;
pub use estimator::{Estimator, StickState};
pub use field::{
    Detent, DetentKind, Ends, Lane, LaneFrame, MAX_MASK_LANES, Mask, ModEnv, PRELOAD_RAMP, Region,
    SpringMode, ThrowDamper, detent_force, end_force,
};
pub use geom::smin_weights;
pub(crate) use guard::Supervisor;
pub use limits::{
    COMBOS, EXTENDED_GEARS, MAX_DETENTS, MAX_GEAR_BUTTONS, MAX_GEAR_TAG, MAX_GEARS,
    MAX_REGION_LANES, MAX_REVERSE_GEARS, POCKETS,
};
pub use math::{SAT_HALF, Vec2, s16, segment_dir, u16n};
pub(crate) use math::{ema_alpha, hash01};
pub(crate) use shifter::CLUTCH_ENGAGED_MAX;
pub use shifter::{
    Channel, Combo, ComboApply, EffectRequest, ExplicitTables, GateLatch, GearLearner, GearMap,
    GearRatios, MismatchFade, Outcome, PreemptDeny, ShiftAssist, Shifter, decode_cell_id,
    pocket_base, slot,
};
pub use syncro_protocol::Mode;
pub use torque::{ENTRY_SLIP_SAT, entry_gain, entry_norm, hold_gain, signal, vib_gain};
pub use vib::{EngineVib, EngineVibCommand, EngineVibInput, Tone, WRAP_HZ, mix, period_ms};

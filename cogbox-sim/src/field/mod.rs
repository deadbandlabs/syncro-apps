mod assist;
pub mod damper;
pub mod detent;
pub mod ends;
mod force;
pub mod lane;
pub mod region;

pub use damper::*;
pub use detent::*;
pub use ends::*;
pub use lane::*;
pub use region::*;

use crate::Dither;

/// OscGuard modulation environment: written by OscGuard supervisor once per tick
///
/// Default (guard absent / disabled): fields operate unmodified
///
/// Softening is stored as `k_relax` (0 = full stiffness, 1 = `k_floor` limit)
#[derive(Clone, Copy, Debug)]
pub struct ModEnv {
    pub k_relax: f32,     // Stage 1: near-edge stiffness relax
    pub k_floor: f32,     // Minimum k value
    pub damp2_scale: f32, // Stage 1b: V**2 damping scale, at <1 damping is off
    pub force_cap: f32,   // Stage 2: cap on |output| force encoded/uploaded
    pub dither: Dither,   // Smoothed edge-dither factors (used to upset periodic cycling)
    pub edge_frac: f32,   // Fraction of a boundary where dither applies
}

impl Default for ModEnv {
    fn default() -> Self {
        ModEnv {
            k_relax: 0.0,
            k_floor: 0.0,
            damp2_scale: 1.0,
            force_cap: 1.0,
            dither: Dither::default(),
            edge_frac: 0.0,
        }
    }
}

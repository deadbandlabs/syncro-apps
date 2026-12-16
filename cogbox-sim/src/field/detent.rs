use crate::{LaneFrame, ModEnv, Vec2, gated_dither_factor};

pub use crate::limits::MAX_DETENTS;

/// Throw-axis detents: click (snap over), notch (settle inside),
/// using raised-consine shape with sign determining kind
/// or simple (fixed shove) constant force toward center in window
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DetentKind {
    Click,
    Notch,
    Simple,
}

/// Raised-cosine detent force + damping on the throw axis
/// Spring is `sin(π*d/half_width)`
/// Damping uses lane wall method `-damp*vthrow - damp2*vthrow*|vthrow|` inside the detent
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Detent {
    pub at: Vec2,        // location of the detent (perpendicular to Lane)
    pub strength: f32,   // normalized peak |force| 0 = disabled
    pub half_width: f32, // throw distance the detent spans each side of at
    pub kind: DetentKind,
    pub damp: f32,              // damping used inside detent window `-damp * vthrow`
    pub damp2: f32,             // v**2 damping `-damp2 * vthrow * |vthrow|`
    pub hold_k: f32,            // FF_SPRING stiffness, normalized -1.0..1.0
    pub hold_friction: f32,     // FF_FRICTION, normalized -1.0..1.0
    pub hold_damper: f32,       // FF_DAMPER, normalized -1.0..1.0
    pub hold_half_width: f32,   // Radius where hardware hold engages. 0 = use half_width
    pub k_asym_ratio: f32,      // Asymmetric spring constant ratio, 1.0 = symmetric
    pub gear: i8,               // Gear reported while stick sits in detent zone (0 = no report)
    pub for_gear: i8, // Entry-feel detent linked to gear g; does not set or report gear. 0 = unlinked
    pub keep_on_recenter: bool, // Ignore a recenter command. See [`crate::Region::force_2d_skipping_detents`]
}

impl Detent {
    pub const DISABLED: Detent = Detent {
        at: Vec2::ZERO,
        strength: 0.0,
        half_width: 0.0,
        kind: DetentKind::Click,
        damp: 0.0,
        damp2: 0.0,
        hold_k: 0.0,
        hold_friction: 0.0,
        hold_damper: 0.0,
        hold_half_width: 0.0,
        k_asym_ratio: 1.0,
        gear: 0,
        for_gear: 0,
        keep_on_recenter: false,
    };
    pub fn click(at: Vec2) -> Self {
        Detent {
            at,
            kind: DetentKind::Click,
            ..Self::DISABLED
        }
    }

    pub fn notch(at: Vec2) -> Self {
        Detent {
            at,
            kind: DetentKind::Notch,
            ..Self::DISABLED
        }
    }

    pub fn simple(at: Vec2) -> Self {
        Detent {
            at,
            kind: DetentKind::Simple,
            ..Self::DISABLED
        }
    }

    /// Effective hardware-hold engage radius: `hold_half_width`,
    /// falling back to the full `half_width` window when unset
    pub fn hold_radius(&self) -> f32 {
        if self.hold_half_width > 0.0 {
            self.hold_half_width
        } else {
            self.half_width
        }
    }

    /// Gear this detent belongs to for deny/boost scoping: its own reported
    /// `gear` if set, else its linked `for_gear` (entry click). 0 = unlinked
    pub fn assoc_gear(&self) -> i8 {
        if self.gear != 0 {
            self.gear
        } else {
            self.for_gear
        }
    }
}

/// Raised-cosine detent force + damping on the throw axis
/// Returns Vec2::ZERO when disabled or outside the bump window.
pub fn detent_force(
    frame: &LaneFrame, // lane segment geometry
    det: Detent,       // detent config
    p: Vec2,           // position
    v: Vec2,           // velocity
    m: &ModEnv,        // modulation, stiffness relax + dither
) -> Vec2 {
    if det.strength == 0.0 {
        return Vec2::ZERO;
    }
    let throw = frame.throw(p);
    let center = frame.throw(det.at);
    let d = throw - center;
    if d.abs() >= det.half_width {
        return Vec2::ZERO;
    }
    let near_edge =
        det.half_width > 0.0 && (det.half_width - d.abs()) <= m.edge_frac * det.half_width;
    let dither = gated_dither_factor(near_edge, d, &m.dither);
    // Simple: constant-magnitude 2D pull toward `at`, direction recomputed from pos
    // Damping acts on the velocity component along the pull direction
    if det.kind == DetentKind::Simple {
        let to = det.at - p;
        let len = to.len();
        if len < 1e-6 {
            return Vec2::ZERO; // sitting on the target: direction undefined
        }
        let u = to.scale(1.0 / len);
        let vu = v.dot(u);
        return u.scale(det.strength * dither - det.damp * vu - det.damp2 * vu * vu.abs());
    }
    let shape = (std::f32::consts::PI * d / det.half_width).sin();
    // k_asym_ratio: stiffness magnitude ratio
    // Hard side always faces toward center of throw, determined by detent position
    let effective = det.k_asym_ratio.max(1.0 / det.k_asym_ratio);
    let hard_pos_d = center < frame.len * 0.5; // closer to `a` -> harder toward +d (center)
    let shape = if (d < 0.0) == hard_pos_d {
        shape / effective // soft side
    } else {
        shape // hard side, 1x
    };
    let spring = match det.kind {
        DetentKind::Click => shape,
        DetentKind::Notch => -shape,
        DetentKind::Simple => unreachable!("returned above"),
    } * det.strength
        * dither;
    let vthrow = v.dot(frame.sd);
    let f = spring - det.damp * vthrow - det.damp2 * vthrow * vthrow.abs();
    frame.sd.scale(f)
}

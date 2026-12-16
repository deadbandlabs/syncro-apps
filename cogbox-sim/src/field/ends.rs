use crate::{LaneFrame, ModEnv, Vec2, gated_dither_factor};

/// End-stop (top/bottom) wall spring + damper blocking the throw axis
/// `frame.len` = |b - a| (physical segment length)
/// `throw01` = normalized throw in `[0,1]` => `frame.throw(p) / frame.len`
/// Returns Vec2::ZERO when inside bounds
pub fn end_force(
    frame: &LaneFrame, // lane segment geometry
    ends: Ends,        // wall_k / wall_k2 / damp config
    p: Vec2,           // position
    v: Vec2,           // velocity
    m: &ModEnv,        // modulation: stiffness relax, dither, etc
) -> Vec2 {
    let seg_len = frame.len;
    // Empty lane: no throw axis or end-stops; avoids NaN after lane-count growth.
    if seg_len <= 0.0 {
        return Vec2::ZERO;
    }
    let throw01 = frame.throw(p) / seg_len;
    let dthrow = v.dot(frame.sd);
    if throw01 <= 0.0 || throw01 >= 1.0 {
        let o = if throw01 < 0.0 {
            (-throw01) * seg_len
        } else {
            (throw01 - 1.0) * seg_len
        };
        let side_d = if throw01 < 0.0 { -1.0 } else { 1.0 };
        let over01 = o / seg_len;
        let near_end = over01 <= m.edge_frac;
        let spring = (ends.wall_k * o + ends.wall_k2 * o * o)
            * gated_dither_factor(near_end, side_d, &m.dither);
        let dir = if throw01 < 0.0 { 1.0 } else { -1.0 };
        let ef = dir * (spring - ends.damp * dthrow);
        return frame.sd.scale(ef);
    }
    Vec2::ZERO
}

/// End-stop wall config, `ends.wall_k = 0` = no end-stops
/// Mirrors the wall model (wall_k linear, wall_k2 cubic) throw axis limits
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ends {
    pub wall_k: f32,  // linear spring per unit overshoot past [0, 1]
    pub wall_k2: f32, // cubic spring
    pub damp: f32,    // throw-axis damping
}

impl Ends {
    pub const DEFAULT: Ends = Ends {
        wall_k: 0.0,
        wall_k2: 0.0,
        damp: 0.0,
    };
}

impl Default for Ends {
    fn default() -> Self {
        Self::DEFAULT
    }
}

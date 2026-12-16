use crate::Vec2;

/// Below this force magnitude (normalized, 1.0 = full `ff_level`) = no force
const FF_DEADBAND: f32 = 1.0 / 32767.0;
/// !! Straight up is 0x8000 = INT16_MIN
/// kernel downstream u16->s16 cast makes its abs() overflow and the angle flips to "down"
/// Only that value is poisoned, so [`encode`] nudges it one step to 0x8001 (~180.005 deg)
/// Observed on iforce/lgff
pub const UP_SINGULARITY: u16 = 0x8000;
pub const UP_SAFE: u16 = 0x8001;

/// `encode` output for axis unit vectors
pub const DIR_Y: u16 = 0x0000;
pub const DIR_X: u16 = 0xC000;

/// A constant-force FFB command. `None` outcome means "no force / let go"
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Force {
    pub direction: u16, // kernel FF direction code
    pub level: f32,     // normalized magnitude, 0.0..=1.0
}

// Condition effect types

/// Axis a static hardware effect targets
/// By driver convention `condition[0]=X`, `[1]=Y`
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    X,
    Y,
}

/// An effect a shifter mode requests this tick, in the sim's device-agnostic,
/// toward-center convention (the shell resolves sign/axis to evdev when it sends)
///
/// Request data only, the sim stays IO-free. Whether an effect is uploaded once
/// or updated each frame is the shell's determination
///
/// `id` disambiguates multiple effects of the same kind on the same axis (e.g.
/// two decomposed spring components for an angled slot). Default 0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Effect {
    /// FF_CONSTANT: a fixed force ([`Force`]: kernel `direction` + signed `level`)
    /// Absent from a tick's request = release it.
    Constant(Force),
    /// FF_SPRING: centering toward `center` (normalized [-1, 1]), stiffness `k`, force cap `sat`
    /// `k`: -1.0..1.0; `sat`: 0.0..1.0
    Spring {
        axis: Axis,
        id: u8,
        center: f32,
        k: f32,
        sat: f32,
    },
    /// FF_FRICTION: opposes velocity, coefficient `k`, force cap `sat`
    /// `k`: -1.0..1.0; `sat`: 0.0..1.0
    Friction {
        axis: Axis,
        id: u8,
        k: f32,
        sat: f32,
    },
    /// FF_DAMPER: viscous damping proportional to velocity, coefficient `k`, force cap `sat`
    /// `k`: -1.0..1.0; `sat`: 0.0..1.0
    Damper {
        axis: Axis,
        id: u8,
        k: f32,
        sat: f32,
    },
}

/// How the budgeted force vector becomes FF_CONSTANT effect(s)
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EncodePolicy {
    /// Two independent cardinal constants (X + Y, fixed directions, signed levels);
    /// Summed by hardware.
    /// The motor servo never sees a per-tick direction step, only magnitude updates
    #[default]
    AxisCardinals,
    /// One constant whose direction rotates with the force
    /// Simpler and holds a single effect slot (maybe useful if limited slots)
    Vector,
}

/// Encode a force vector into a kernel FF_CONSTANT (direction + level)
/// Magnitude scales to `level` (1.0 = full `ff_level`, clamped) + `None` below a deadband
/// See [`UP_SAFE`] description above avoiding force direction discontinuity
pub fn encode(f: Vec2, ff_level: f32) -> Option<Force> {
    let mag = f.len();
    if mag < FF_DEADBAND {
        return None;
    }
    let mut deg = (-f.x).atan2(f.y).to_degrees(); // 0 deg = +y (DOWN), counter-clockwise
    if deg < 0.0 {
        deg += 360.0;
    }
    let mut direction = (deg / 360.0 * 65536.0).round() as u32 as u16;
    if direction == UP_SINGULARITY {
        direction = UP_SAFE;
    }
    let level = mag.min(1.0) * ff_level;
    Some(Force { direction, level })
}

/// Encode one axis component as a FF_CONSTANT with a fixed cardinal direction
/// and signed level. Direction never moves; level sign flips the force
///
/// `dir` = fixed axis cardinal ([`DIR_X`] / [`DIR_Y`])
pub(crate) fn encode_axis(comp: f32, dir: u16, ff_level: f32) -> Option<Effect> {
    if comp.abs() < FF_DEADBAND {
        return None;
    }
    let level = comp.clamp(-1.0, 1.0) * ff_level;
    Some(Effect::Constant(Force {
        direction: dir,
        level,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cardinal_directions() {
        assert_eq!(
            encode(Vec2 { x: 1.0, y: 0.0 }, 1.0).unwrap().direction,
            DIR_X
        );
        assert_eq!(
            encode(Vec2 { x: 0.0, y: 1.0 }, 1.0).unwrap().direction,
            DIR_Y
        );
    }
}

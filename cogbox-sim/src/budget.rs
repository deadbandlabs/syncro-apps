use crate::Vec2;

/// Force budget at the mode->hardware boundary:
/// A hard clamp to the UNIT BOX (per-axis +/- 1.0) that preserves direction.
/// An out-of-box vector is scaled by its largest axis, never axis-clipped
/// Clamping each axis independently can result in diagonal distortion
///
/// Box used instead of unit disk: the X/Y motors are independent, so a
/// diagonal direction can deliver up to sqrt(2) resultant. Since motor
/// torque is non-linear, this resulted in significant force loss.
///
/// Basically, use everything the hardware has before clipping!
///
/// Tracks how often and how hard the clamp engages; drain via
/// [`crate::Shifter::budget_stats`] for debug logging
#[derive(Clone, Copy, Debug, Default)]
pub struct Budget {
    clips: u32, // ticks where an axis of the pre-clamp force exceeded 1.0
    peak: f32,  // peak pre-clamp 2-norm magnitude since last drain
}

impl Budget {
    /// Clamp `f` (normalized force, 1.0 = full ff_level per axis) to the
    /// unit box, preserving direction
    /// Records clip count + peak pre-clamp 2-norm magnitude
    pub fn clamp(&mut self, f: Vec2) -> Vec2 {
        self.peak = self.peak.max(f.len());
        let m = f.x.abs().max(f.y.abs());
        if m <= 1.0 {
            return f;
        }
        self.clips += 1;
        f.scale(1.0 / m)
    }

    /// (clips, peak pre-clamp magnitude) since the last drain; resets both
    pub fn drain(&mut self) -> (u32, f32) {
        let out = (self.clips, self.peak);
        *self = Self::default();
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cardinal_clamp_one() {
        let mut b = Budget::default();
        let f = b.clamp(Vec2 { x: 2.5, y: 0.0 });
        assert!((f.x - 1.0).abs() < 1e-6 && f.y == 0.0);
        assert_eq!(b.drain(), (1, 2.5));
    }

    #[test]
    fn inside_box_noop() {
        let mut b = Budget::default();
        let f = b.clamp(Vec2 { x: 0.9, y: 0.9 });
        assert!((f.x - 0.9).abs() < 1e-6 && (f.y - 0.9).abs() < 1e-6);
        assert_eq!(b.drain().0, 0);
    }

    #[test]
    fn clamp_keeps_direction() {
        let mut b = Budget::default();
        let f = b.clamp(Vec2 { x: 3.0, y: -1.5 });
        assert!((f.x - 1.0).abs() < 1e-6, "largest axis on box");
        assert!((f.y + 0.5).abs() < 1e-6, "direction kept");
        assert_eq!(b.drain().0, 1);
    }
}

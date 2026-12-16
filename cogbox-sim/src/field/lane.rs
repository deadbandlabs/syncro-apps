//! [`Lane`]: a straight corridor segment with contact-law walls
//! Single-lane geometry (distances, gradients) + the 1D perpendicular force

use crate::{Detent, Ends, HwEffects, MAX_DETENTS, ModEnv, Vec2, gated_dither_factor, segment_dir};

/// Throw distance over which `throw_preload` ramps from 0 to full
/// Linear ramp; zero at rest, full at this distance
pub const PRELOAD_RAMP: f32 = 0.05;

/// Straight segment with free corridor + contact-law walls on either side
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lane {
    pub a: Vec2,
    pub b: Vec2,
    pub half_width: f32, // corridor half-width
    pub wall_k: f32,     // linear force per unit overshoot (near-edge)
    pub wall_k2: f32,    // deep-ramp force per overshoot^exp
    pub exp: i32,        // 2 = quad wall, 3 = cubic Slot
    pub damp: f32,       // perp viscous damping `-damp * dcx`
    pub damp2: f32,      // perp v**2 damping `-damp2 * dcx * |dcx|`
    pub hw: HwEffects,   // per-channel hardware friction/spring
    pub center_k: f32,   // axis-aligned centering toward midpoint, 0 = off
    pub priority: u8,    // inside-corridor: lowest wins centering. 0=crossbar, 1=legs
    pub open_ends: bool, // false=rounded caps, true=square ends (req where endpoint lands on crossing lane)
    pub ends: Ends,      // end-stop spring + damper on throw axis
    /// Live detents in [`Self::detents`]; later slots are zero-force.
    pub detent_count: u8,
    /// Report throw (0 at `a`, 1 at `b`) on the HID slider while this lane reports as axis
    pub axis_report: bool,
    /// Constant SW force along the throw toward [`Self::spring_rest`], 0 = off
    pub throw_preload: f32,
    /// Constant SW force along `slot_dir().perp()`
    pub perp_bias: f32,
    pub detents: [Detent; MAX_DETENTS], // throw-axis clicks / notches
}

/// Segment frame for a lane's throw-axis terms (end-stops, detents)
pub struct LaneFrame {
    pub a: Vec2,
    pub sd: Vec2,
    pub len: f32,
}

impl LaneFrame {
    /// Throw-axis distance of `p` from `a`
    pub fn throw(&self, p: Vec2) -> f32 {
        (p - self.a).dot(self.sd)
    }
}

impl Lane {
    pub const DEFAULT: Lane = Lane {
        a: Vec2::ZERO,
        b: Vec2::ZERO,
        half_width: 0.15,
        wall_k: 2.0,
        wall_k2: 10.0,
        exp: 2,
        damp: 0.01,
        damp2: 0.015, // bench-tuned: kills arrest ring to a single tap
        hw: HwEffects::DEFAULT,
        center_k: 0.0,
        priority: 0,
        open_ends: false,
        ends: Ends::DEFAULT,
        detent_count: 0,
        axis_report: false,
        throw_preload: 0.0,
        perp_bias: 0.0,
        detents: [Detent::DISABLED; MAX_DETENTS],
    };

    // Slot 1D variant, cubic centerline, no corridor, rounded end caps
    pub const SLOT_DEFAULT: Lane = Lane {
        a: Vec2 { x: 0.0, y: -1.0 },
        b: Vec2 { x: 0.0, y: 1.0 },
        half_width: 0.0,
        wall_k: 3.3,
        wall_k2: 30.0,
        exp: 3,
        damp2: 0.0, // perp v**2 damping breaks without free slot, use HW damping
        ..Self::DEFAULT
    };
}

impl Default for Lane {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl Lane {
    /// Gated wall force magnitude at overshoot `o` with the guard-relaxed
    /// near-edge stiffness
    pub fn wall_mag(&self, pos: Vec2, o: f32, m: &ModEnv) -> f32 {
        let wk = self.relaxed_k(m);
        // Signed perp offset = dither site (limit-cycle side key)
        let site = (pos - self.a).dot(self.slot_dir().perp());
        self.spring_mag(o, wk) * gated_dither_factor(self.near_edge(o, wk, m), site, &m.dither)
    }

    /// Near-edge wall stiffness after OscGuard relaxation
    pub fn relaxed_k(&self, m: &ModEnv) -> f32 {
        self.wall_k + (m.k_floor - self.wall_k) * m.k_relax
    }

    /// Segment frame for throw-axis terms
    pub fn frame(&self) -> LaneFrame {
        LaneFrame {
            a: self.a,
            sd: self.slot_dir(),
            len: self.a.distance(self.b),
        }
    }

    pub const fn new(a: Vec2, b: Vec2) -> Self {
        Lane {
            a,
            b,
            ..Self::DEFAULT
        }
    }

    /// Slot, zero-width cubic centerline
    pub const fn slot(a: Vec2, b: Vec2) -> Self {
        Lane {
            a,
            b,
            ..Self::SLOT_DEFAULT
        }
    }

    pub fn with_ends(mut self, ends: Ends) -> Self {
        self.ends = ends;
        self
    }

    /// Fill up to `MAX_DETENTS` and update [`Self::detent_count`].
    pub fn with_detents(mut self, ds: &[Detent]) -> Self {
        for (slot, d) in self.detents.iter_mut().zip(ds) {
            *slot = *d;
        }
        self.detent_count = ds.len().min(MAX_DETENTS) as u8;
        self
    }

    /// Slot direction unit vector: `(b - a).normalize()`
    pub fn slot_dir(&self) -> Vec2 {
        segment_dir(self.a, self.b)
    }

    /// Nearest segment point (t clamped = rounded cap) + raw t (square-ends test)
    fn nearest_on_segment(&self, p: Vec2) -> (Vec2, f32) {
        let (abx, aby) = (self.b.x - self.a.x, self.b.y - self.a.y);
        let (apx, apy) = (p.x - self.a.x, p.y - self.a.y);
        let len2 = abx * abx + aby * aby;
        let t_raw = if len2 > 0.0 {
            (apx * abx + apy * aby) / len2
        } else {
            0.0
        };
        let t = t_raw.clamp(0.0, 1.0);
        (
            Vec2 {
                x: self.a.x + abx * t,
                y: self.a.y + aby * t,
            },
            t_raw,
        )
    }

    /// Distance from `p` to nearest point on segment a->b
    /// Square ends (`open_ends`): +inf past endpoint
    pub fn segment_distance(&self, p: Vec2) -> f32 {
        let (np, t_raw) = self.nearest_on_segment(p);
        if self.open_ends && !(0.0..=1.0).contains(&t_raw) {
            return f32::INFINITY;
        }
        p.distance(np)
    }

    /// Signed distance from corridor edge: negative = inside
    /// +inf past open ends.
    pub fn edge_distance(&self, p: Vec2) -> f32 {
        self.segment_distance(p) - self.half_width
    }

    /// Cap distance ignoring `open_ends`
    /// Always finite, ranks end-stop/detent ownership even past open-ended lanes
    pub fn clamped_distance(&self, p: Vec2) -> f32 {
        p.distance(self.nearest_on_segment(p).0)
    }

    /// Outward distance gradient `/delta_d` at `p`. `Vec2::ZERO` on centerline
    pub fn edge_gradient(&self, p: Vec2) -> Vec2 {
        let (np, _) = self.nearest_on_segment(p);
        let d = p.distance(np);
        if d <= 0.0 {
            return Vec2::ZERO;
        }
        Vec2 {
            x: (p.x - np.x) / d,
            y: (p.y - np.y) / d,
        }
    }

    /// Force magnitude at overshoot `o` with near-edge stiffness `wk`,
    /// `wk*o + wall_k2*o^exp`, `wall_k2=0` = pure linear
    pub fn spring_mag(&self, o: f32, wk: f32) -> f32 {
        wk * o + self.wall_k2 * o.powi(self.exp)
    }

    /// Is overshoot `o` in the OscGuard dither band?
    /// Corridor: within `edge_frac*hw` of edge
    /// Centerline: past knee `sqrt(wk/k2)*(1 - edge_frac)`
    pub fn near_edge(&self, o: f32, wk: f32, m: &ModEnv) -> bool {
        if self.half_width > 0.0 {
            o.abs() <= m.edge_frac * self.half_width
        } else if self.wall_k2 > 0.0 {
            o >= (wk / self.wall_k2).sqrt() * (1.0 - m.edge_frac)
        } else {
            false
        }
    }

    /// Throw-spring rest point: midpoint offset by `hw.throw_spring_center`
    /// half-lengths toward `b` (-1 = `a`, +1 = `b`)
    pub fn spring_rest(&self) -> Vec2 {
        let mid = self.a.mid(self.b);
        mid + (self.b - mid).scale(self.hw.throw_spring_center)
    }

    /// Throw fraction of `p`, 0 at `a`, 1 at `b`, clamped
    pub fn throw_frac(&self, p: Vec2) -> f32 {
        let f = self.frame();
        if f.len <= 0.0 {
            return 0.0;
        }
        (f.throw(p) / f.len).clamp(0.0, 1.0)
    }

    /// Constant lean: `throw_preload` toward [`Self::spring_rest`], ramped
    /// over [`PRELOAD_RAMP`] so it crosses zero at the rest point,
    /// plus `perp_bias` along `slot_dir().perp()`
    pub fn bias_force(&self, p: Vec2) -> Vec2 {
        if self.throw_preload == 0.0 && self.perp_bias == 0.0 {
            return Vec2::ZERO;
        }
        let sd = self.slot_dir();
        let off = (p - self.spring_rest()).dot(sd);
        let pre = -self.throw_preload * (off / PRELOAD_RAMP).clamp(-1.0, 1.0);
        sd.scale(pre) + sd.perp().scale(self.perp_bias)
    }

    /// Axis-aligned centering spring toward segment midpoint. `Vec2::ZERO` when off
    pub fn center_force(&self, p: Vec2) -> Vec2 {
        if self.center_k == 0.0 {
            return Vec2::ZERO;
        }
        let sd = self.slot_dir();
        let mid = self.a.mid(self.b);
        let along = (p - mid).dot(sd);
        sd.scale(-self.center_k * along)
    }
}

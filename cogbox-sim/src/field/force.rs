//! [`Region`] force evaluation: the union-SDF 2D force field
//! ([`Region::force_2d`]) and hardware effect requests ([`Region::requests`])

use crate::{
    Axis, Detent, DetentKind, Effect, Lane, MAX_REGION_LANES, ModEnv, Region, SAT_HALF, SpringMode,
    StickState, Vec2, detent_force, end_force, smin_weights,
};

impl Region {
    /// Union SDF force: Inside any corridor -> free (top-priority center_k)
    /// Outside -> softmax-blended walls (`corner_radius=0` = hard argmin)
    /// Ends of nearest lane apply everywhere (max-not-sum with wall)
    /// Detents of nearest lane sum on top
    pub fn force_2d(&self, s: &StickState, m: &ModEnv) -> Vec2 {
        self.force_2d_impl(s, m, |_| true)
    }

    /// [`Self::force_2d`] with throw-axis detents removed (used during recenter)
    /// Detents with `keep_on_recenter = true` are excluded
    pub fn force_2d_skipping_detents(&self, s: &StickState, m: &ModEnv) -> Vec2 {
        self.force_2d_impl(s, m, |d| d.keep_on_recenter)
    }

    /// Grind state: [`Self::force_2d`] with ALL detents removed
    /// The gate rejection push must not fight even `keep_on_recenter` structural clicks
    pub fn force_2d_grinding(&self, s: &StickState, m: &ModEnv) -> Vec2 {
        self.force_2d_impl(s, m, |_| false)
    }

    /// Shared body for the `force_2d*` variants; `keep` filters detents
    fn force_2d_impl(&self, s: &StickState, m: &ModEnv, keep: impl Fn(&Detent) -> bool) -> Vec2 {
        let (pos, vel) = (s.pos, s.vel);
        if self.count == 0 {
            return Vec2::ZERO;
        }

        // Clip-mask wall force: mask lane's law + guard-relaxed stiffness + dither + damping
        let mask_force = |mk: &Lane, o: f32| {
            let mag = mk.wall_mag(pos, o, m);
            let n = mk.edge_gradient(pos);
            let vn = vel.dot(n);
            n.scale(-(mag + mk.damp * vn + mk.damp2 * m.damp2_scale * vn * vn.abs()))
        };
        let mask = self.mask_contact(pos);

        // Per-lane edge distances + inside/centering scan + ends/detents owner (nearest by cap distance)
        let mut ds = [f32::INFINITY; MAX_REGION_LANES];
        let mut inside = false;
        let mut center = Vec2::ZERO;
        let mut center_prio = u8::MAX;
        for (i, lane) in self.lanes.iter().enumerate().take(self.count) {
            ds[i] = lane.edge_distance(pos);
            if ds[i] < 0.0 {
                inside = true;
                if lane.priority < center_prio {
                    center_prio = lane.priority;
                    center = lane.center_force(pos);
                }
            }
        }
        let near = self.nearest_lane(pos);
        let frame = near.frame();
        let end = end_force(&frame, near.ends, pos, vel, m);

        let mut f = if inside {
            // Free: no wall force, only centering
            // Ends still act (with rounded-cap lane "inside" past end)
            center + end
        } else {
            let mut w = [0.0f32; MAX_REGION_LANES];
            let wall = match smin_weights(&ds[..self.count], self.corner_radius, &mut w) {
                // Out of every open-ended lane's extent: end-stops only
                None => Vec2::ZERO,
                Some(ni) => {
                    let dmin = ds[ni];
                    let mut mag = 0.0f32;
                    let (mut gx, mut gy) = (0.0f32, 0.0f32);
                    let (mut damp, mut damp2) = (0.0f32, 0.0f32);
                    for (i, l) in self.lanes.iter().enumerate().take(self.count) {
                        if w[i] == 0.0 {
                            continue;
                        }
                        let lane_mag = l.wall_mag(pos, dmin, m);
                        mag += w[i] * lane_mag;
                        let g = l.edge_gradient(pos);
                        gx += w[i] * g.x;
                        gy += w[i] * g.y;
                        damp += w[i] * l.damp;
                        damp2 += w[i] * l.damp2;
                    }
                    let glen = (gx * gx + gy * gy).sqrt();
                    let n = if glen > 1e-6 {
                        Vec2 {
                            x: gx / glen,
                            y: gy / glen,
                        }
                    } else {
                        // Opposed walls cancel: nearest lane wins
                        self.lanes[ni].edge_gradient(pos)
                    };
                    let vn = vel.dot(n);
                    // Predictive release: zero wall if extrapolated edge crosses into free corridor
                    if self.release_lead > 0.0 && dmin + vn * self.release_lead <= 0.0 {
                        Vec2::ZERO
                    } else {
                        n.scale(-(mag + damp * vn + damp2 * m.damp2_scale * vn * vn.abs()))
                    }
                }
            };
            // Overlapping walls -> max, not sum
            max_mag(wall, end)
        };

        // Clip mask: active outside every mask corridor (nearest mask wall pushes)
        // Silent inside any mask corridor (on-path), max (not-summed) with region walls
        if let Some((mk, o)) = mask {
            f = max_mag(f, mask_force(mk, o));
        }

        // Preload + perp bias of ends-owner lane, independent of walls
        f = f + near.bias_force(pos);

        // Detents of ends-owner lane, filtered by `keep` (e.g. drops from recenter/grind effects)
        for det in near.detents.iter() {
            if !keep(det) {
                continue;
            }
            let df = detent_force(&frame, *det, pos, vel, m);
            f.x += df.x;
            f.y += df.y;
        }
        f
    }

    /// Any lane has a notch with HW hold spring. Gate must emit
    /// (and k=0-cancel) hold spring on both axes (HW conditions persist until updated)
    fn has_hold_notch(&self) -> bool {
        self.active()
            .iter()
            .flat_map(|l| l.detents.iter())
            .any(|d| d.kind == DetentKind::Notch && d.hold_k > 0.0)
    }

    /// Hardware effects for `pos`. Empty region -> no effects.
    /// Branches on [`SpringMode`] set at construction
    pub fn requests(&self, pos: Vec2, active_notch: Option<&Detent>) -> Vec<Effect> {
        if self.count == 0 {
            return Vec::new();
        }
        let near = self
            .mask_contact(pos)
            .map(|(mk, _)| mk)
            .unwrap_or_else(|| self.nearest_lane(pos));
        match self.spring_mode {
            SpringMode::Throw => {
                near.hw
                    .requests(near.slot_dir(), near.spring_rest(), active_notch)
            }
            SpringMode::Center => {
                let mut r = near
                    .hw
                    .friction_damper_requests(near.slot_dir(), active_notch);
                let hold = active_notch.filter(|d| d.hold_k > 0.0);
                let has_hold = self.has_hold_notch();
                if self.center_spring_k != 0.0 || has_hold {
                    let (center, k) =
                        hold.map_or((0.0, self.center_spring_k), |d| (d.at.x, d.hold_k));
                    r.push(Effect::Spring {
                        axis: Axis::X,
                        id: 0,
                        center,
                        k,
                        sat: SAT_HALF,
                    });
                }
                if has_hold {
                    let (center, k) = hold.map_or((0.0, 0.0), |d| (d.at.y, d.hold_k));
                    r.push(Effect::Spring {
                        axis: Axis::Y,
                        id: 0,
                        center,
                        k,
                        sat: SAT_HALF,
                    });
                }
                r
            }
        }
    }

    /// Nearest mask segment pushing at `pos`, plus its overshoot
    /// `None` = mask silent (no mask, or stick inside any mask corridor = on-path)
    /// Shared by force path and `requests` so mask hw follows the engaged segment
    /// A zero-width centerline mask has no corridor interior
    fn mask_contact(&self, pos: Vec2) -> Option<(&Lane, f32)> {
        let mut best: Option<(&Lane, f32)> = None;
        for mk in &self.mask.lanes[..self.mask.count] {
            let o = mk.edge_distance(pos);
            if o < 0.0 {
                return None; // inside a mask corridor: on the allowed path
            }
            if best.is_none_or(|(_, bo)| o < bo) {
                best = Some((mk, o));
            }
        }
        best
    }
}

/// Stronger of two overlapping wall forces (max mag, not sum)
/// Union of corridors: single deepest constraint, sum doubles overlap
fn max_mag(a: Vec2, b: Vec2) -> Vec2 {
    if a.len() >= b.len() { a } else { b }
}

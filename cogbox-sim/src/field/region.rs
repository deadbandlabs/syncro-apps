//! [`Region`]: a set of [`Lane`]s whose corridors merge into one gate
//! Structs ([`Region`], [`Mask`], [`SpringMode`]), builders, and state
//! queries (gears, lane lock, connector, notches)

use crate::{Detent, DetentKind, Ends, Lane, MAX_GEAR_TAG, MAX_REGION_LANES, Vec2};

/// How hardware spring effects behave, set at Region construction
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpringMode {
    /// Lane 0's full `HwEffects` (friction + damper + throw spring), notch-overridable
    Throw,
    /// Friction + damper from nearest lane, plus global X centering spring
    /// Omits throw spring (gate holds gears with detents + recenter)
    Center,
}

/// Set of [`Lane`]s whose corridors merge into one region
/// Union SDF: FREE inside any lane's corridor; outside = softmax-blended walls
/// `Copy` (fixed-size lane array + count)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Region {
    pub lanes: [Lane; MAX_REGION_LANES],
    pub count: usize,
    pub corner_radius: f32, // softmax blend at corners (C^1), 0 = hard nearest
    pub center_spring_k: f32, // global X FF_SPRING at 0, normalized -1.0..1.0
    pub release_lead: f32,  // zero wall when dmin+vn*lead<=0, prevents resistive feel
    pub spring_mode: SpringMode, // hw spring shape, set at construction
    pub mask: Mask,         // clip: walls outside mask corridors, force-only
}

/// Max mask segments = max region lanes.
pub const MAX_MASK_LANES: usize = MAX_REGION_LANES;

/// Clip mask: lanes whose corridors are the ONLY allowed free space
/// Outside all of them nearest mask lane's wall pushes back
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mask {
    pub lanes: [Lane; MAX_MASK_LANES],
    pub count: usize,
}

impl Mask {
    pub const NONE: Mask = Mask {
        lanes: [Lane::DEFAULT; MAX_MASK_LANES],
        count: 0,
    };
}

impl Default for Mask {
    fn default() -> Self {
        Self::NONE
    }
}

impl Region {
    /// Region of a single pre-built lane
    pub const fn from_lane(l: Lane) -> Self {
        let mut lanes = [Lane::DEFAULT; MAX_REGION_LANES];
        lanes[0] = l;
        Region {
            lanes,
            count: 1,
            corner_radius: 0.0,
            center_spring_k: 0.0,
            release_lead: 0.0,
            spring_mode: SpringMode::Throw,
            mask: Mask::NONE,
        }
    }

    /// Single corridor lane
    pub const fn lane(a: Vec2, b: Vec2) -> Self {
        Self::from_lane(Lane::new(a, b))
    }

    /// Single zero-width cubic centerline (old Slot)
    pub const fn slot(a: Vec2, b: Vec2) -> Self {
        Self::from_lane(Lane::slot(a, b))
    }

    /// Multi-lane gate from slice. The connector is the lanes with the lowest
    /// `priority` value; while unlatched, those lanes share one force field and
    /// their detent tags are reported.
    /// Lanes with higher priority values latch the stick.
    ///
    /// See [`crate::GateLatch`].
    pub fn gate(ls: &[Lane]) -> Self {
        let mut r = Region {
            lanes: [Lane::DEFAULT; MAX_REGION_LANES],
            count: ls.len().min(MAX_REGION_LANES),
            corner_radius: 0.0,
            center_spring_k: 0.0,
            release_lead: 0.0,
            spring_mode: SpringMode::Center,
            mask: Mask::NONE,
        };
        for (slot, l) in r.lanes.iter_mut().zip(ls) {
            *slot = *l;
        }
        r
    }

    pub fn with_corner_radius(mut self, r: f32) -> Self {
        self.corner_radius = r;
        self
    }

    pub fn with_center_spring(mut self, k: f32) -> Self {
        self.center_spring_k = k;
        self
    }

    pub fn with_release_lead(mut self, lead: f32) -> Self {
        self.release_lead = lead;
        self
    }

    /// Fill lane 0 detents from slice
    pub fn with_detents(mut self, ds: &[Detent]) -> Self {
        self.lanes[0] = self.lanes[0].with_detents(ds);
        self
    }

    /// Set lane 0 end-stops
    pub fn with_ends(mut self, ends: Ends) -> Self {
        self.lanes[0].ends = ends;
        self
    }

    /// Lane 0 endpoints (throw axis)
    pub fn endpoints(&self) -> (Vec2, Vec2) {
        (self.lanes[0].a, self.lanes[0].b)
    }

    /// Lane 0 slot direction (throw axis). Defaults to +Y
    pub fn slot_dir(&self) -> Vec2 {
        if self.count > 0 {
            self.lanes[0].slot_dir()
        } else {
            Vec2 { x: 0.0, y: 1.0 }
        }
    }

    /// Unit throw direction of the lane owning `pos` (via [`Self::gear_lane_at`])
    /// `None` in the neutral crossbar
    pub fn lane_dir_at(&self, pos: Vec2) -> Option<Vec2> {
        self.gear_lane_at(pos).map(|i| self.lanes[i].slot_dir())
    }

    /// Hold-notch the stick sits in: [`DetentKind::Notch`] with HW params
    /// Scans nearest lane only. Overlapping windows resolve by throw distance
    pub fn active_notch(&self, pos: Vec2) -> Option<&Detent> {
        if self.count == 0 {
            return None;
        }
        let lane = self.nearest_lane(pos);
        let sd = lane.slot_dir();
        let dist = |d: &Detent| ((pos.x - d.at.x) * sd.x + (pos.y - d.at.y) * sd.y).abs();
        lane.detents
            .iter()
            .filter(|d| {
                d.kind == DetentKind::Notch
                    && (d.hold_k > 0.0 || d.hold_friction > 0.0 || d.hold_damper > 0.0)
            })
            .filter(|d| dist(d) < d.hold_radius())
            .min_by(|a, b| dist(a).partial_cmp(&dist(b)).unwrap())
    }

    /// Any lane has a gear-tagged detent? Sequential reports absolute gears
    pub fn any_gear_detents(&self) -> bool {
        self.active()
            .iter()
            .flat_map(|l| l.detents.iter())
            .any(|d| d.gear != 0)
    }

    /// Min priority tier = connector (crossbar / neutral transit)
    fn connector_priority(&self) -> u8 {
        self.active().iter().map(|l| l.priority).min().unwrap_or(0)
    }

    /// Stick inside connector (min-priority tier = crossbar)?
    /// [`crate::GateLatch`] unlocks here so active lane only changes via gate.
    pub fn in_connector(&self, pos: Vec2) -> bool {
        let conn = self.connector_priority();
        self.active()
            .iter()
            .any(|l| l.priority == conn && l.edge_distance(pos) < 0.0)
    }

    /// Lockable lane index that owns `pos` (above connector priority)
    /// `None` inside connector. Capture and force always resolve the same lane:
    /// indended to eliminate force kick at junction walls, and ensure detents
    /// are not missed if the stick is under a slot's influence
    pub fn gear_lane_at(&self, pos: Vec2) -> Option<usize> {
        if self.in_connector(pos) {
            return None;
        }
        let conn = self.connector_priority();
        let edge = |i: usize| self.lanes[i].clamped_distance(pos) - self.lanes[i].half_width;
        let best = (0..self.count).min_by(|&a, &b| edge(a).partial_cmp(&edge(b)).unwrap())?;
        // Nearest connector wall owns pos. Upon tie (mid-gap) result is ambiguous (no owner)
        if self.lanes[best].priority == conn
            || (0..self.count).any(|i| i != best && edge(i) <= edge(best))
        {
            return None;
        }
        Some(best)
    }

    /// Sub-region under gate lock: only lane `a`, walls hold stick in that lane
    /// until connector overlap fires `in_connector` and unlocks
    /// `None` = whole region (free to enter any lane)
    pub fn locked_to(&self, active: Option<usize>) -> Region {
        let Some(a) = active else {
            return *self;
        };
        let mut lanes = [Lane::DEFAULT; MAX_REGION_LANES];
        lanes[0] = self.lanes[a];
        self.with_lanes(lanes, 1, self.mask)
    }

    /// Copy of `self` with different lanes, count and mask; scalars unchanged.
    pub fn with_lanes(&self, lanes: [Lane; MAX_REGION_LANES], count: usize, mask: Mask) -> Region {
        Region {
            lanes,
            count,
            corner_radius: self.corner_radius,
            center_spring_k: self.center_spring_k,
            release_lead: self.release_lead,
            spring_mode: self.spring_mode,
            mask,
        }
    }

    /// The `count` lanes in use.
    pub fn active(&self) -> &[Lane] {
        &self.lanes[..self.count]
    }

    /// Sub-region with reverse detents disabled for protection during forward motion
    /// (no-op without reverse detents)
    pub fn without_reverse(&self) -> Region {
        let mut r = *self;
        for l in r.lanes[..r.count].iter_mut() {
            for d in l.detents.iter_mut() {
                if d.gear < 0 {
                    *d = Detent::DISABLED;
                }
            }
        }
        r
    }

    /// Entry-resistance half_width multiplier cap: widened window must
    /// remain well short of the neutral notch / connector
    pub const RESIST_WIDTH_MULT_MAX: f32 = 2.0;

    /// Increase gear exit resistance using FF_CONSTANT
    ///
    /// `cap` ceilings strength; under trimmed multiplier:
    ///   * gear wells: strength + half_width scaled
    ///   * entry clicks (`for_gear`-linked): k_asym_ratio moved toward
    ///     symmetric to prevent softening exit force
    ///
    /// Applies only to gear-tagged pockets and `for_gear`-linked entry
    /// clicks (`assoc_gear` != 0); unlinked untagged clicks are untouched
    pub fn boost_gear_exits(&self, mult: f32, cap: f32) -> Region {
        let mut r = *self;
        let mult = mult.max(1.0);
        for l in r.lanes[..r.count].iter_mut() {
            for d in l.detents.iter_mut() {
                if d.assoc_gear() == 0 {
                    continue;
                }
                let is_click = d.kind == DetentKind::Click;
                if d.gear == 0 && !is_click {
                    continue;
                }
                // cap.max(strength), only increase force
                let boosted = (d.strength * mult).min(cap.max(d.strength));
                let eff = if d.strength > 0.0 {
                    boosted / d.strength
                } else {
                    mult
                };
                d.strength = boosted;
                if d.gear != 0 {
                    d.half_width *= eff;
                } else {
                    d.k_asym_ratio = (d.k_asym_ratio / eff).max(1.0);
                }
            }
        }
        r
    }

    /// Sub-region with per-gear entry resistance applied:
    /// `for_gear`-linked entry clicks (gear == 0) get strength scaled by
    /// `mults[g-1]` (increase-only, capped at full force budget) and
    /// half_width widened by same trimmed factor, capped at
    /// [`Self::RESIST_WIDTH_MULT_MAX`]; window can't swallow
    /// neutral notch. Gear pockets untouched (these are modulated by gear grind)
    pub fn resist_gear_entries(&self, mults: &[f32; MAX_GEAR_TAG]) -> Region {
        let mut r = *self;
        for l in r.lanes[..r.count].iter_mut() {
            for d in l.detents.iter_mut() {
                if d.gear != 0 || !(1..=MAX_GEAR_TAG as i8).contains(&d.for_gear) {
                    continue;
                }
                let mult = mults[(d.for_gear - 1) as usize].max(1.0);
                if mult <= 1.0 || d.strength <= 0.0 {
                    continue;
                }
                let boosted = (d.strength * mult).min(1.0_f32.max(d.strength));
                let eff = boosted / d.strength;
                d.strength = boosted;
                d.half_width *= eff.min(Self::RESIST_WIDTH_MULT_MAX);
            }
        }
        r
    }

    /// Linked entry click whose window contains `pos` on the owning lane:
    /// `(linked gear, depth)` with depth 0 at the window edge to 1 at the click line
    /// Disabled entries @ strength 0 do not register
    pub fn entry_zone(&self, pos: Vec2) -> Option<(i8, f32)> {
        if self.count == 0 {
            return None;
        }
        let l = self.nearest_lane(pos);
        let sd = l.slot_dir();
        let mut best: Option<(f32, i8, f32)> = None;
        for d in l.detents.iter() {
            if d.gear != 0 || d.for_gear == 0 || d.strength <= 0.0 || d.kind != DetentKind::Click {
                continue;
            }
            let dt = (pos.x - d.at.x) * sd.x + (pos.y - d.at.y) * sd.y;
            if dt.abs() >= d.half_width {
                continue;
            }
            if best.is_none_or(|(bd, _, _)| dt.abs() < bd) {
                let depth = 1.0 - dt.abs() / d.half_width.max(1e-6);
                best = Some((dt.abs(), d.for_gear, depth));
            }
        }
        best.map(|(_, g, depth)| (g, depth))
    }

    /// Absolute gear at `pos`:
    /// The nearest gear-tagged detent (by throw offset) on the lane that OWNS
    /// `pos` (`nearest_lane`), if the stick sits inside that detent's pocket
    /// (0 = neutral or none active)
    ///
    /// The engagement point is per detent type:
    ///     * CLICK engages at its snap-over midpoint
    ///     * NOTCH engages at the window edge, where its pull/hold now control the stick
    pub fn gear_at(&self, pos: Vec2) -> i8 {
        self.gear_pocket(pos).map_or(0, |(g, _)| g)
    }

    /// [`Self::gear_at`] plus normalized engagement depth
    pub fn gear_pocket(&self, pos: Vec2) -> Option<(i8, f32)> {
        if self.count == 0 {
            return None;
        }
        lane_pocket(self.nearest_lane(pos), pos)
    }

    /// [`Self::gear_pocket`] over the connector tier only, for unlatched ticks
    pub fn connector_pocket(&self, pos: Vec2) -> Option<(i8, f32)> {
        let conn = self.connector_priority();
        let edge = |l: &Lane| l.clamped_distance(pos) - l.half_width;
        let l = self
            .active()
            .iter()
            .filter(|l| l.priority == conn)
            .min_by(|a, b| edge(a).total_cmp(&edge(b)))?;
        lane_pocket(l, pos)
    }

    /// Throw fraction of the owning lane when it has `axis_report`, else `None`
    pub fn axis_at(&self, pos: Vec2) -> Option<f32> {
        let l = self.nearest_lane(pos);
        l.axis_report.then(|| l.throw_frac(pos))
    }

    /// Lane containing `pos`, else nearest by cap distance (same choice as
    /// the ends/detents owner in `force_2d`)
    pub(super) fn nearest_lane(&self, pos: Vec2) -> &Lane {
        let mut sel = 0usize;
        let mut sel_d = f32::INFINITY;
        for i in 0..self.count {
            let dc = self.lanes[i].clamped_distance(pos) - self.lanes[i].half_width;
            if dc < sel_d {
                sel_d = dc;
                sel = i;
            }
        }
        &self.lanes[sel]
    }
}

/// Seated gear-tagged detent of lane `l` at `pos` plus engagement depth
fn lane_pocket(l: &Lane, pos: Vec2) -> Option<(i8, f32)> {
    let sd = l.slot_dir();
    // Midpoint-relative throw: pocket side = lane end detent sits toward
    let mid = l.a.mid(l.b);
    let mut best: Option<(f32, i8, f32)> = None;
    for d in l.detents.iter().filter(|d| d.gear != 0) {
        let rp = pos - mid;
        let rd = d.at - mid;
        let t_det = rd.dot(sd); // detent throw from midpoint
        let dt = rp.dot(sd) - t_det; // stick offset
        let pocket = if t_det >= 0.0 { dt } else { -dt };
        let engage = match d.kind {
            DetentKind::Click => 0.0,
            // Notch/simple engage at the window edge,
            // where pull/hold takes control of the stick
            DetentKind::Notch | DetentKind::Simple => -d.half_width,
        };
        if pocket >= engage && best.is_none_or(|(bd, _, _)| dt.abs() < bd) {
            let depth = ((pocket - engage) / d.half_width.max(1e-6)).clamp(0.0, 1.0);
            best = Some((dt.abs(), d.gear, depth));
        }
    }
    best.map(|(_, g, depth)| (g, depth))
}

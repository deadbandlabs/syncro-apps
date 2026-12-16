//! Shift assist: [`Region::assist_region`] builds a path-restricted
//! sub-region between two gear pockets
//! w/ BFS over centerline intersections, sealed clip mask along the path

use crate::{Detent, Lane, MAX_DETENTS, MAX_MASK_LANES, MAX_REGION_LANES, Mask, Region, Vec2};

impl Region {
    /// Build a sub-region that ONLY contains the lanes along a shift path
    /// (e.g. 1st->2nd), so nothing off-route can affect shifter path
    /// The path is found via BFS over centerline intersections
    /// A clip mask seals the route ends; detents off the path are disabled
    /// Pocket endpoints are extended by `half_width` so the cap doesn't clip
    ///
    /// Returns `None` if either gear has no tagged detent, pockets coincide,
    /// or no junction chain connects the lanes
    pub fn assist_region(&self, from: i8, to: i8) -> Option<Region> {
        let find = |g: i8| {
            self.active().iter().enumerate().find_map(|(i, l)| {
                l.detents
                    .iter()
                    .find(|d| d.gear == g && g != 0)
                    .map(|d| (i, *d))
            })
        };
        let (fi, fd) = find(from)?;
        let (ti, td) = find(to)?;

        // BFS over centerline intersections: fi->...->ti
        let mut path = [0usize; MAX_MASK_LANES];
        let mut path_len = 1;
        path[0] = fi;
        if fi != ti {
            let mut prev = [usize::MAX; MAX_REGION_LANES];
            let mut queue = [0usize; MAX_REGION_LANES];
            let (mut head, mut tail) = (0usize, 1usize);
            queue[0] = fi;
            prev[fi] = fi;
            'bfs: while head < tail {
                let cur = queue[head];
                head += 1;
                for (j, lane) in self.lanes.iter().enumerate().take(self.count) {
                    if prev[j] != usize::MAX
                        || centerline_intersection(&self.lanes[cur], lane).is_none()
                    {
                        continue;
                    }
                    prev[j] = cur;
                    if j == ti {
                        break 'bfs;
                    }
                    queue[tail] = j;
                    tail += 1;
                }
            }
            if prev[ti] == usize::MAX {
                return None; // no junction chain connects the pockets
            }
            // Walk back ti->fi, then reverse
            let mut cur = ti;
            path_len = 0;
            while cur != fi {
                path[path_len] = cur;
                path_len += 1;
                cur = prev[cur];
            }
            path[path_len] = fi;
            path_len += 1;
            path[..path_len].reverse();
        }

        // Waypoints: extended from/to pockets + junctions between path lanes
        let extend = |at: Vec2, inward: Vec2, hw: f32| {
            let d = at - inward;
            let len = d.len();
            if len < 1e-6 {
                return None; // degenerate pair (coincident pockets)
            }
            Some(Vec2 {
                x: at.x + d.x / len * hw,
                y: at.y + d.y / len * hw,
            })
        };
        let mut w = [Vec2::ZERO; MAX_MASK_LANES + 1];
        for k in 1..path_len {
            w[k] = centerline_intersection(&self.lanes[path[k - 1]], &self.lanes[path[k]])?;
        }
        w[0] = extend(
            fd.at,
            if path_len == 1 { td.at } else { w[1] },
            fd.half_width,
        )?;
        w[path_len] = extend(
            td.at,
            if path_len == 1 {
                fd.at
            } else {
                w[path_len - 1]
            },
            td.half_width,
        )?;

        // One segment per path lane, inheriting lane geometry + sealed ends (force-only)
        let mut m = Mask::NONE;
        for k in 0..path_len {
            let (a, b) = (w[k], w[k + 1]);
            if (a.x - b.x).abs() + (a.y - b.y).abs() < 1e-6 {
                continue; // junction chain passes through a single point
            }
            m.lanes[m.count] = Lane {
                a,
                b,
                open_ends: false, // sealed caps: nothing may leave past the path
                center_k: 0.0,
                detents: [Detent::DISABLED; MAX_DETENTS],
                ..self.lanes[path[k]]
            };
            m.count += 1;
        }
        if m.count == 0 {
            return None;
        }

        // Region: path lanes only (fields anchor sideways shove like lane-lock), off-path detents disabled
        // Ensure along-lane membership only: perp-offset detents stay live,
        // nothing past a trimmed junction leaks in
        // On-path = detent's throw position inside its own lane's retained span [w[k], w[k+1]]
        let on_span = |at: Vec2, a: Vec2, b: Vec2| {
            let (abx, aby) = (b.x - a.x, b.y - a.y);
            let len2 = abx * abx + aby * aby;
            if len2 < 1e-12 {
                return false; // degenerate span (pass-through junction point)
            }
            let t = ((at.x - a.x) * abx + (at.y - a.y) * aby) / len2;
            (0.0..=1.0).contains(&t)
        };
        let mut lanes = [Lane::DEFAULT; MAX_REGION_LANES];
        let mut count = 0;
        for (k, &i) in path[..path_len].iter().enumerate() {
            let mut lane = self.lanes[i];
            for d in lane.detents.iter_mut() {
                if !on_span(d.at, w[k], w[k + 1]) {
                    *d = Detent::DISABLED;
                }
            }
            lanes[count] = lane;
            count += 1;
        }
        Some(self.with_lanes(lanes, count, m))
    }
}

/// Centerline intersection of two lane segments (with endpoint slack)
/// `None` for parallel or out-of-extent
fn centerline_intersection(l1: &Lane, l2: &Lane) -> Option<Vec2> {
    const SLACK: f32 = 0.05;
    let d1 = l1.b - l1.a;
    let d2 = l2.b - l2.a;
    let cross = d1.x * d2.y - d1.y * d2.x;
    if cross.abs() < 1e-6 {
        return None;
    }
    let r = l2.a - l1.a;
    let t = (r.x * d2.y - r.y * d2.x) / cross;
    let s = (r.x * d1.y - r.y * d1.x) / cross;
    if !(-SLACK..=1.0 + SLACK).contains(&t) || !(-SLACK..=1.0 + SLACK).contains(&s) {
        return None;
    }
    Some(l1.a + d1.scale(t))
}

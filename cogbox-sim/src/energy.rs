//! Energy observer

use crate::Vec2;

/// Energy observer, log-only, no control effects
/// Tracks work integral per contact episode, detecting energy injection
/// from stale force release, ZOH, or transport lag
#[derive(Clone, Debug, Default)]
pub struct EnergyObserver {
    prev_f: Vec2,
    prev_pos: Option<Vec2>,
    w: f32,
    w_peak: f32,
    active: bool,
    quiet_ticks: u32,
    episodes: u32,
    leak_total: f32,
}

const F_EPS: f32 = 0.02;
const QUIET: u32 = 16;

impl EnergyObserver {
    /// Called once per tick with THIS tick's commanded force (normalized to 1)
    /// and this tick's normalized stick position
    pub fn update(&mut self, f_now: Vec2, pos_now: Vec2) {
        // Accumulate work from the force held over the last interval
        if let Some(prev) = self.prev_pos {
            let dw = self.prev_f.x * (pos_now.x - prev.x) + self.prev_f.y * (pos_now.y - prev.y);
            if self.active {
                self.w += dw;
            }
        }

        // Episode logic keyed on prev_f magnitude
        if self.prev_f.len() > F_EPS {
            if !self.active {
                self.active = true;
                self.w = 0.0;
                self.w_peak = 0.0;
            }
            self.quiet_ticks = 0;
        } else if self.active {
            self.quiet_ticks += 1;
            if self.quiet_ticks >= QUIET {
                self.episodes += 1;
                self.leak_total += self.w_peak.max(0.0);
                self.active = false;
                self.w = 0.0;
                self.w_peak = 0.0;
            }
        }

        // Track peak work while active
        if self.active {
            self.w_peak = self.w_peak.max(self.w);
        }

        self.prev_f = f_now;
        self.prev_pos = Some(pos_now);
    }

    /// Debug dump: (w, w_peak, episodes, leak)
    /// "Leak" includes the active episode's positive peak
    /// This ensures a long loaded oscillation shows a value update live
    pub fn debug(&self) -> (f32, f32, u32, f32) {
        let live = if self.active {
            self.w_peak.max(0.0)
        } else {
            0.0
        };
        (self.w, self.w_peak, self.episodes, self.leak_total + live)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Spring wall f.x = -x at x = step * 0.001
    fn spring(obs: &mut EnergyObserver, steps: impl Iterator<Item = u32>) {
        for step in steps {
            let x = step as f32 * 0.001;
            obs.update(Vec2 { x: -x, y: 0.0 }, Vec2 { x, y: 0.0 });
        }
    }

    /// Zero-force ticks close the episode
    fn close(obs: &mut EnergyObserver) {
        for _ in 0..20 {
            obs.update(Vec2::ZERO, Vec2::ZERO);
        }
    }

    #[test]
    fn passive_spring_zero_leak() {
        let mut obs = EnergyObserver::default();
        spring(&mut obs, 1..=50);
        spring(&mut obs, (1..=50).rev());
        close(&mut obs);
        assert_eq!(obs.episodes, 1, "one episode");
        assert!(obs.leak_total < 1e-3, "leak_total {}", obs.leak_total);
    }

    #[test]
    fn stale_release_leaks() {
        let mut obs = EnergyObserver::default();
        spring(&mut obs, 1..=50);
        // Stale -1.0 along return motion does positive work
        for step in (1..=5).rev() {
            let x = step as f32 * 0.001;
            obs.update(Vec2 { x: -1.0, y: 0.0 }, Vec2 { x, y: 0.0 });
        }
        spring(&mut obs, (6..=50).rev());
        close(&mut obs);
        assert_eq!(obs.episodes, 1, "one episode");
        assert!(obs.leak_total > 0.0, "leak_total {}", obs.leak_total);
    }

    #[test]
    fn no_force_no_episode() {
        let mut obs = EnergyObserver::default();
        for _ in 0..100 {
            obs.update(Vec2::ZERO, Vec2 { x: 0.5, y: 0.0 });
        }
        assert_eq!(obs.episodes, 0, "no episode");
        assert_eq!(obs.leak_total, 0.0, "no leak");
    }
}

use std::time::Duration;

use crate::ema_alpha;

/// Raw finite-diff velocity + EMA smoothing (local tau, not cascaded)
/// Feeds damping force (`-throw_damp*vel`) + field-eval composite velocity
/// Stateful: holds prev_throw + vel so caller stays stateless
/// tau=0 = no smoothing.
/// This resolves the grainy hand feel from a 1 tick position sampled damper
#[derive(Clone, Copy, Debug, Default)]
pub struct ThrowDamper {
    /// throw[t-1] for finite-diff
    prev_throw: f32,
    /// EMA-smoothed velocity (running)
    vel: f32,
}

impl ThrowDamper {
    /// Update with raw throw + measured dt, returns smoothed velocity
    /// Consumed by damping force + field-eval composite velocity
    pub fn update(&mut self, throw: f32, dt: f32, tau: Duration) -> f32 {
        let raw = if dt > 0.0 {
            (throw - self.prev_throw) / dt
        } else {
            0.0
        };
        self.vel += ema_alpha(dt, tau) * (raw - self.vel);
        self.prev_throw = throw;
        self.vel
    }
}

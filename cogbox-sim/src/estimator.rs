use std::time::Duration;

use crate::{Vec2, ema_alpha};

/// Kinematic stick state for one tick
/// Positions/velocities are stick-normalized ([-1, 1] per axis)
#[derive(Clone, Copy, Debug, Default)]
pub struct StickState {
    pub pos: Vec2,
    pub vel: Vec2,
}

impl StickState {
    /// State with only kinematics known (tests / plant harnesses)
    pub fn at(pos: Vec2, vel: Vec2) -> Self {
        StickState { pos, vel }
    }
}

/// World-space kinematic estimator
/// Per-axis EMA of position finite diff; acceleration as EMA of velocity diff at same tau
///
/// `dt` supplied by caller's clock
/// Call [`Estimator::update`] once per tick, read predicted state via [`Estimator::state_at`].
#[derive(Clone, Copy, Debug, Default)]
pub struct Estimator {
    /// Latest raw position (this tick's input, unfiltered).
    pub pos: Vec2,
    /// EMA-smoothed velocity (finite diff of raw position).
    pub vel: Vec2,
    /// EMA-smoothed acceleration (finite diff of smoothed velocity).
    pub acc: Vec2,
    /// Measured dt for this tick (0.0 on the first tick).
    pub dt: f32,
    prev_pos: Vec2,
    prev_vel: Vec2, // last tick's smoothed vel, for the acceleration finite diff
}

impl Estimator {
    pub fn new() -> Self {
        Self::default()
    }

    /// Ingest this tick's raw position.
    /// Velocity from `dt` EMA-smoothed at `tau`, acceleration from smoothed
    /// velocity finite diff at same tau
    pub fn update(&mut self, pos: Vec2, dt: f32, tau: Duration) {
        let raw = if dt > 0.0 {
            Vec2 {
                x: (pos.x - self.prev_pos.x) / dt,
                y: (pos.y - self.prev_pos.y) / dt,
            }
        } else {
            Vec2::ZERO
        };
        let a = ema_alpha(dt, tau);
        self.vel.lerp_to(raw, a);
        let acc_raw = if dt > 0.0 {
            Vec2 {
                x: (self.vel.x - self.prev_vel.x) / dt,
                y: (self.vel.y - self.prev_vel.y) / dt,
            }
        } else {
            Vec2::ZERO
        };
        self.acc.lerp_to(acc_raw, a);
        self.prev_pos = pos;
        self.prev_vel = self.vel;
        self.pos = pos;
        self.dt = dt;
    }

    /// Predicted state `lead` seconds ahead: pos + vel*T, vel + acc*T
    /// (dead-time compensation, see `ChannelConfig::torque_lead`)
    /// lead = 0 returns current filtered state unchanged
    pub fn state_at(&self, lead: f32) -> StickState {
        StickState {
            pos: Vec2 {
                x: self.pos.x + self.vel.x * lead,
                y: self.pos.y + self.vel.y * lead,
            },
            vel: Vec2 {
                x: self.vel.x + self.acc.x * lead,
                y: self.vel.y + self.acc.y * lead,
            },
        }
    }
}

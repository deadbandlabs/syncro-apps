//! Splits 1 kHz sim tick rate from FFB upload rate. Decides only, no I/O
//! Force stays at last upload between sends
//! Default 250 Hz per axis (`--upload-every 4`)

use cogbox_sim::EffectRequest;

pub enum TxPolicy {
    /// Each axis sent once per `every`-tick period, min 2 with `alternate_xy`
    /// `alternate_xy` sends X at start, Y mid-period (bases that desync X+Y)
    Fixed { every: u32, alternate_xy: bool },
    /// Uploads on request change, min `every` ticks apart. No fixed send grid
    /// Re-uploads unchanged request after `idle_every` ticks
    Event { every: u32, idle_every: u32 },
}

/// Decides per tick when to call `Ffb::apply` and which axes to refresh
pub struct TxScheduler {
    policy: TxPolicy,
    tick: u32,
    since_send: u32,
    last_sent: EffectRequest,
}

impl TxScheduler {
    pub fn fixed(every: u32, alternate_xy: bool) -> Self {
        Self::new(TxPolicy::Fixed {
            every: every.max(1),
            alternate_xy,
        })
    }

    pub fn event(every: u32, idle_every: u32) -> Self {
        let every = every.max(1);
        Self::new(TxPolicy::Event {
            every,
            idle_every: idle_every.max(every),
        })
    }

    fn new(policy: TxPolicy) -> Self {
        TxScheduler {
            policy,
            tick: 0,
            since_send: 0,
            last_sent: EffectRequest::default(),
        }
    }

    pub fn policy_name(&self) -> &'static str {
        match self.policy {
            TxPolicy::Fixed { .. } => "fixed",
            TxPolicy::Event { .. } => "event",
        }
    }

    /// Call once per 1 kHz tick. `Some(y_turn)` = upload now
    /// y_turn: None = both axes, Some(true) = Y only, Some(false) = X only
    pub fn decide(&mut self, request: &EffectRequest) -> Option<Option<bool>> {
        self.tick = self.tick.wrapping_add(1);
        self.since_send = self.since_send.saturating_add(1);
        match self.policy {
            TxPolicy::Fixed {
                every,
                alternate_xy,
            } => {
                if !alternate_xy {
                    if self.tick.wrapping_rem(every) != 0 {
                        return None;
                    }
                    self.since_send = 0;
                    return Some(None);
                }
                let every = every.max(2);
                let phase = self.tick.wrapping_rem(every);
                let y_turn = if phase == 0 {
                    false
                } else if phase == every / 2 {
                    true
                } else {
                    return None;
                };
                self.since_send = 0;
                Some(Some(y_turn))
            }
            TxPolicy::Event { every, idle_every } => {
                if self.since_send < every {
                    return None;
                }
                if *request == self.last_sent && self.since_send < idle_every {
                    return None;
                }
                self.last_sent = request.clone();
                self.since_send = 0;
                Some(None)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cogbox_sim::{Effect, Force};

    fn req(level: f32) -> EffectRequest {
        EffectRequest {
            effects: vec![Effect::Constant(Force {
                direction: 0x0000,
                level,
            })],
        }
    }

    #[test]
    fn divisor_send_count() {
        let mut tx = TxScheduler::fixed(4, false);
        let sends = (1..=12)
            .filter(|_| tx.decide(&req(100.0)).is_some())
            .count();
        assert_eq!(sends, 3);
    }

    #[test]
    fn alternate_xy_schedule() {
        let schedule = |every: u32| -> String {
            let mut tx = TxScheduler::fixed(every, true);
            (0..2 * every.max(2))
                .map(|_| match tx.decide(&req(1.0)) {
                    None => '.',
                    Some(Some(false)) => 'X',
                    Some(Some(true)) => 'Y',
                    Some(None) => 'B',
                })
                .collect()
        };
        // First call is tick 1. X at period start, Y mid-period
        assert_eq!(schedule(1), "YXYX", "period 1 runs as 2");
        assert_eq!(schedule(2), "YXYX", "period 2");
        assert_eq!(schedule(3), "Y.XY.X", "period 3");
        assert_eq!(schedule(4), ".Y.X.Y.X", "period 4");
        assert_eq!(schedule(5), ".Y..X.Y..X", "period 5");
    }

    #[test]
    fn event_change_budget() {
        let mut tx = TxScheduler::event(4, 100);
        // Budget floor delays first send to tick 4
        assert!(tx.decide(&req(5.0)).is_none());
        assert!(tx.decide(&req(5.0)).is_none());
        assert!(tx.decide(&req(5.0)).is_none());
        assert_eq!(tx.decide(&req(5.0)), Some(None));
        for _ in 0..50 {
            assert!(tx.decide(&req(5.0)).is_none());
        }
        assert_eq!(tx.decide(&req(6.0)), Some(None));
        // Change right after send waits out budget interval
        assert!(tx.decide(&req(7.0)).is_none());
        assert!(tx.decide(&req(7.0)).is_none());
        assert!(tx.decide(&req(7.0)).is_none());
        assert_eq!(tx.decide(&req(7.0)), Some(None));
    }

    #[test]
    fn event_idle_refresh() {
        let mut tx = TxScheduler::event(4, 16);
        assert!((1..=3).all(|_| tx.decide(&req(9.0)).is_none()));
        assert_eq!(tx.decide(&req(9.0)), Some(None));

        let gap = (1..=100).find(|_| tx.decide(&req(9.0)).is_some()).unwrap();
        assert_eq!(gap, 16);
    }

    #[test]
    fn event_release_fires() {
        let mut tx = TxScheduler::event(4, 100);
        for _ in 0..4 {
            tx.decide(&req(5.0));
        }
        // Wall exit empties request. Sends at budget floor
        let empty = EffectRequest::default();
        assert!(tx.decide(&empty).is_none());
        assert!(tx.decide(&empty).is_none());
        assert!(tx.decide(&empty).is_none());
        assert_eq!(tx.decide(&empty), Some(None));
    }
}

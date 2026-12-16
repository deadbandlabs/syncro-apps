//! Gear-selection state machines
//! [`GateLatch`] (gate lane-lock)
//! [`MismatchFade`] (host-gear disagreement age -> recenter)
//! [`PreemptDeny`] (learned-ratio float-shift entry deny -> preemptive grind)

use std::time::{Duration, Instant};

use syncro_protocol::Telemetry;

use crate::limits::{MAX_GEARS, fwd_index};
use crate::{CLUTCH_ENGAGED_MAX, GearRatios, Region, Vec2};

/// H-pattern gate lane-lock
/// Tracks the *active* gear lane and stays locked to that lane until the
/// stick returns to a connector lane (the crossbar / neutral)
///
/// The Channel engine confines force + gear to Region::locked_to each tick,
/// so forcing the stick across a wall into a gap or another lane does not activate
/// The active lane may only change by transiting a connector lane
#[derive(Clone, Copy, Debug, Default)]
pub struct GateLatch {
    active: Option<usize>, // locked gear-lane index; None = neutral (in a connector)
}

impl GateLatch {
    pub fn new() -> Self {
        Self::default()
    }

    /// The gear lane the force field + gear are locked to, or `None` in neutral
    pub fn active(&self) -> Option<usize> {
        self.active
    }

    /// Advance the lock for this tick:
    /// * Inside a connector lane -> unlocked (`None`): free to enter any lane next
    /// * Unlocked + outside the connector -> lock onto the NEAREST gear lane
    /// * Locked -> held: crossing into a gap or another lane doesn't switch
    pub fn update(&mut self, region: &Region, pos: Vec2) {
        if region.in_connector(pos) {
            self.active = None;
        } else if self.active.is_none() {
            self.active = region.gear_lane_at(pos);
        }
    }
}

/// Host-gear reconciliation: remembers when the game's reported gear starts
/// disagreeing with the sim's latched gear; cleared upon agreement
#[derive(Clone, Copy, Debug, Default)]
pub struct MismatchFade {
    since: Option<Instant>, // start of the current disagreement, None = agree
    phase: f32,             // grind buzz phase (radians), per tick
    hold: bool,             // grind detent-drop state, see [`Self::hold_detents_off`]
}

impl MismatchFade {
    /// Observe one telemetry sample (only with live telemetry)
    pub fn observe(&mut self, sim_gear: i8, host_gear: i8, now: Instant) {
        if sim_gear != host_gear {
            self.since.get_or_insert(now);
        } else {
            self.since = None;
            self.hold = false;
        }
    }

    /// Drop any tracked disagreement e.g. stale telemetry
    pub fn reset(&mut self) {
        self.since = None;
        self.hold = false;
    }

    /// True once the observed disagreement has lasted at least `timeout`
    /// to drop the detent hold and spring the stick back to center
    pub fn recentering(&self, timeout: Duration, now: Instant) -> bool {
        self.since
            .is_some_and(|since| now.saturating_duration_since(since) >= timeout)
    }

    /// How long the disagreement has persisted past `timeout`
    pub fn grinding_for(&self, timeout: Duration, now: Instant) -> Option<Duration> {
        self.since
            .and_then(|since| now.saturating_duration_since(since).checked_sub(timeout))
    }

    /// Advance and return the grind buzz phase (radians) per internal tick
    pub fn buzz(&mut self, hz: f32, dt: f32) -> f32 {
        self.phase = (self.phase + hz * dt * std::f32::consts::TAU) % std::f32::consts::TAU;
        self.phase
    }

    /// Advance + return the grind detent-drop state
    /// Grind at the dog teeth once synchro is overwhelmed
    /// Releases when stick reaches connector lane, (host accepts via
    /// [`Self::observe`]), or when no active grind / tracked mismatch
    /// justifies it. Connectorless channels must not keep the latch
    pub fn hold_detents_off(&mut self, grinding: bool, in_connector: bool) -> bool {
        self.hold = (self.hold || grinding) && !in_connector && (grinding || self.since.is_some());
        self.hold
    }
}

/// On-throttle dwell time (s) that a measured ratio needs before deny may use it
const PREEMPT_DWELL_MIN: f32 = 0.2;

/// Hysteresis: a denied gear re-allows below `margin * PREEMPT_RELEASE_FRAC`
/// to stop boundary flutter while rev-matching
const PREEMPT_RELEASE_FRAC: f32 = 0.8;

/// Float-shift entry deny: with clutch up, gear only meshes when engine
/// speed matches input-shaft speed (`ratio * road speed`).
/// Gears with slip outside `margin` flagged before stick reaches them
/// [`MismatchFade`] covers unlearned gears + host refusals
#[derive(Clone, Copy, Debug, Default)]
pub struct PreemptDeny {
    mask: u32,                   // bit g-1 set = gear g denied (hysteresis)
    seated: Option<Instant>,     // seated in a denied pocket since
    hold: bool,                  // detent-drop latch from a denied seat, see [`Self::seat`]
    slip_frac: [f32; MAX_GEARS], // per-gear |rpm-target|/target; 0 = current gear / no ratio
    slip_rpm: [f32; MAX_GEARS],  // per-gear |rpm-target|, sets the entry-chatter rate
}

impl PreemptDeny {
    /// Recompute the denied set for this tick
    ///
    /// `margin` = allowed slip fraction (0 = off): gear g denied when
    /// `|rpm - predict_rpm(g, speed)| / predict_rpm > margin`, re-allowed
    /// below `margin * PREEMPT_RELEASE_FRAC`. Slip exports (entry resist /
    /// chatter) ride extrapolated ratio guesses; deny only trusts measured
    /// ratios with dwell >= PREEMPT_DWELL_MIN. Clutch above
    /// CLUTCH_ENGAGED_MAX lifts all denies, host engagement clears gear's deny
    pub fn update(
        &mut self,
        ratios: &GearRatios,
        tele: Option<&Telemetry>,
        margin: f32,
        speed_min: f32,
    ) {
        self.slip_frac = [0.0; MAX_GEARS];
        self.slip_rpm = [0.0; MAX_GEARS];
        let live = crate::tele::live(tele);
        let Some(t) = live else {
            // Stale telemetry: predictions meaningless, deny nothing
            self.mask = 0;
            self.seated = None;
            return;
        };
        // below `speed_min` target shaft rpm is too noisy
        if margin <= 0.0 || t.rpm == 0 || t.clutch > CLUTCH_ENGAGED_MAX || t.speed_kmh < speed_min {
            self.mask = 0;
            return;
        }
        for g in 1..=MAX_GEARS as i8 {
            let bit = 1u32 << (g - 1);
            if t.gear == g {
                self.mask &= !bit;
                continue;
            }
            // Slip export (entry resist + chatter) rides guessed ratios:
            // approximate feel warning still useful. Deny below stays
            // measured-only: false grind reads as a bug
            let Some(target) = ratios
                .predict_rpm(g, t.speed_kmh)
                .filter(|target| *target > 0.0)
            else {
                self.mask &= !bit;
                continue;
            };
            let slip_frac = (t.rpm as f32 - target).abs() / target;
            self.slip_frac[(g - 1) as usize] = slip_frac;
            self.slip_rpm[(g - 1) as usize] = (t.rpm as f32 - target).abs();
            let confident = ratios
                .measured(g)
                .is_some_and(|(_, dwell)| dwell >= PREEMPT_DWELL_MIN);
            if !confident {
                self.mask &= !bit;
                continue;
            }
            if slip_frac > margin {
                self.mask |= bit;
            } else if slip_frac < margin * PREEMPT_RELEASE_FRAC {
                self.mask &= !bit;
            }
        }
    }

    /// Is entry to `gear` currently denied?
    pub fn denied(&self, gear: i8) -> bool {
        fwd_index(gear).is_some_and(|k| self.mask & (1 << k) != 0)
    }

    /// This tick's slip fraction for `gear` (0 = matched/current/unmeasured),
    /// for [`Region::resist_gear_entries`] entry-resistance scaling
    pub fn slip_frac(&self, gear: i8) -> f32 {
        fwd_index(gear).map_or(0.0, |k| self.slip_frac[k])
    }

    /// This tick's absolute rpm slip for `gear`, for the entry-chatter rate
    pub fn slip_rpm(&self, gear: i8) -> f32 {
        fwd_index(gear).map_or(0.0, |k| self.slip_rpm[k])
    }

    /// Track continuous seating in a denied pocket;
    /// returns stick hold duration (for the grind held-timer / button turbo)
    ///
    /// Seating latches detent-drop hold ([`Self::holding`]): pushed-through
    /// denied gear feel stays stripped while grind shoves stick back out
    /// through entry click. Released at connector lane, on seating a valid
    /// (re-allowed/accepted) gear, or once nothing is denied
    pub fn seat(&mut self, gear: i8, in_connector: bool, now: Instant) -> Option<Duration> {
        if self.denied(gear) {
            self.hold = true;
            let since = *self.seated.get_or_insert(now);
            Some(now.saturating_duration_since(since))
        } else {
            self.seated = None;
            if in_connector || gear != 0 || self.mask == 0 {
                self.hold = false;
            }
            None
        }
    }

    /// Like [`Self::seat`] but read-only: keeps the current denied seat alive
    /// while the expected gear is unknown (pending range/split request)
    pub fn seated_for(&self, now: Instant) -> Option<Duration> {
        self.seated
            .map(|since| now.saturating_duration_since(since))
    }

    /// Detent-drop latch: a denied pocket was seated and not yet released
    pub fn holding(&self) -> bool {
        self.hold
    }
}

/// Brake pedal (u8) at/above which the early-upshift rescue is vetoed
/// A shift even near redline with real braking is likely a downshift
const ASSIST_BRAKE_ON: u8 = 40;
/// Speed-trend EMA time constant, accelerating vs decelerating over ~1s
const ASSIST_TREND_TAU: f32 = 1.0;
/// Milliseconds the stick must sit CAPTURED in a pocket (seat) before release armed
/// Meant to debounce a brief/accidental pulse that would re-compute new shift direction
const ASSIST_SEAT_MS: f32 = 60.0;
/// Max per-tick gear-in-position (seat) influence (ms)
/// Prevents a scheduler hitch (large dt) from instantly passing the confirm threshold
const ASSIST_SEAT_DT_MAX_MS: f32 = 20.0;
/// The current speed must sit above its EMA to count as ACCELERATING
/// Upshift acceleration threshold in km/h
const ASSIST_TREND_KMH: f32 = -1.0; // km/h
/// Release rpm as a fraction of redline (telemetry `rpm_percent`)
/// above which a shift is likely UP
const RPM_FRAC_UP: f32 = 0.835;
/// Short shifting in lower gears (common on heavily boosted cars)
/// between this and [`RPM_FRAC_UP`] it is still an upshift IF off-brake and accelerating
/// Kept above the low-rpm kickdown zone so a real full-throttle down-shift
/// e.g. wrong gear on corner exit is properly identified
const RPM_FRAC_LO: f32 = 0.78;
/// Clutch pedal at/above which the direction inputs freeze
/// to handle speed drop due to drag with clutch in (excludes brake inputs)
const ASSIST_CLUTCH_ON: u8 = 128;
/// A freeze older than this falls back to live inputs (riding the clutch)
const ASSIST_FREEZE_MAX_MS: f32 = 1500.0;

/// Decides driver committed a shift + target gear without clutch input
///
/// Arms a ballistic window when a confirmed-seated pocket breaks
/// (`captured` nonzero to 0). Pair computed ONCE at arm, immutable mid-throw,
/// and ends on timeout or confirmed landing in target pocket
#[derive(Clone, Copy, Debug, Default)]
pub struct ShiftAssist {
    speed_ema: f32,
    seeded: bool,
    settled: i8,                     // the pocket currently/last captured = the from-gear
    seat_ms: f32,                    // ms `settled` has been continuously captured (confirm)
    latch: Option<(i8, i8)>,         // (from, to) held while the ballistic window is open
    since: Option<Instant>,          // when the window armed
    clutch_down: bool,               // pedal at/above ASSIST_CLUTCH_ON last frame
    clutch_live: bool,               // pedal seen RELEASED: telemetry reports a working clutch
    frozen: Option<(f32, f32, f32)>, // (rpm_frac, trend, age_ms) latched at clutch-press
}

impl ShiftAssist {
    /// Per tick:
    ///     `captured` = the gate's decoded gear button this tick
    ///     `tele` = the latest telemetry (speed + pedals + rpm; `None`
    ///
    /// Returns the active `(from, to)` pair while the ballistic window is open,
    /// else `None`. Direction is computed once per window and never revised.
    pub fn update(
        &mut self,
        captured: i8,
        tele: Option<&Telemetry>,
        dt: f32,
        now: Instant,
        timeout: Duration,
    ) -> Option<(i8, i8)> {
        if let Some(t) = tele {
            if !t.running || t.paused {
                // Stale telemetry: reset state. Paused preserves the observed
                // clutch channel (same game), stopped drops it
                if t.paused {
                    let clutch_live = self.clutch_live;
                    *self = Self::default();
                    self.clutch_live = clutch_live;
                } else {
                    *self = Self::default();
                }
                return None;
            }
            let v = t.speed_kmh;
            if !self.seeded {
                self.speed_ema = v;
                self.seeded = true;
            }
            self.speed_ema += (dt / ASSIST_TREND_TAU).clamp(0.0, 1.0) * (v - self.speed_ema);

            // Freeze the direction inputs at the clutch-press instant
            // `clutch_live` guards a game reporting no clutch +
            // requires an observed press and release event
            let down = t.clutch >= ASSIST_CLUTCH_ON;
            if !down {
                self.clutch_live = true;
                self.frozen = None;
            } else if !self.clutch_down && self.clutch_live {
                self.frozen = Some((
                    crate::tele::rpm_frac(t.rpm_percent),
                    v - self.speed_ema,
                    0.0,
                ));
            }
            self.clutch_down = down;
            if let Some((_, _, age_ms)) = &mut self.frozen {
                *age_ms += dt * 1000.0;
                if *age_ms > ASSIST_FREEZE_MAX_MS {
                    self.frozen = None; // riding the clutch -> expired
                }
            }
        }
        // Track the captured pocket + how long it's been continuously held.
        if captured != 0 {
            if captured == self.settled {
                self.seat_ms += (dt * 1000.0).min(ASSIST_SEAT_DT_MAX_MS);
            } else {
                self.settled = captured;
                self.seat_ms = 0.0;
            }
        }
        let confirmed = self.seat_ms >= ASSIST_SEAT_MS;
        match self.since {
            // Armed: the latch is immutable
            // End on timeout, or once the stick is confirmed landed in a pocket
            Some(t0) => {
                let landed = captured != 0 && confirmed;
                if landed || now.saturating_duration_since(t0) >= timeout {
                    self.since = None;
                    self.latch = None;
                    if captured == 0 {
                        self.settled = 0;
                        self.seat_ms = 0.0;
                    }
                }
            }
            // Idle: arm the instant a CONFIRM-seated pocket breaks its detent
            None => {
                if captured == 0 {
                    if self.settled != 0
                        && confirmed
                        && let Some(t) = tele
                    {
                        let to = self.settled + self.direction(t);
                        if to >= 1 {
                            self.latch = Some((self.settled, to));
                            self.since = Some(now);
                        }
                    }
                    // Detent broken without arming: forget the seat so a re-arm
                    // needs a fresh confirmed capture
                    self.settled = 0;
                    self.seat_ms = 0.0;
                }
            }
        }
        self.latch
    }

    /// Shift direction at gear-exit: `+1` up, `-1` down
    /// Upshift when accelerating AND rpm fraction above threshold
    /// (`RPM_FRAC_UP`). Early-upshift rescue at lower threshold
    /// (`RPM_FRAC_LO`) when also off-brake
    /// Finally, downshift otherwise
    ///
    /// Clutch held: rpm fraction + trend come from the freeze at the press
    /// instant (see [`ASSIST_CLUTCH_ON`])
    fn direction(&self, t: &Telemetry) -> i8 {
        let (frac, trend) = match self.frozen {
            Some((frac, trend, _)) => (frac, trend),
            None => (
                crate::tele::rpm_frac(t.rpm_percent),
                t.speed_kmh - self.speed_ema,
            ),
        };
        let accel = trend > ASSIST_TREND_KMH;
        if accel && frac > RPM_FRAC_UP {
            return 1;
        }
        if accel && frac > RPM_FRAC_LO && t.brake < ASSIST_BRAKE_ON {
            return 1;
        }
        -1
    }
}

#[cfg(test)]
mod tests;

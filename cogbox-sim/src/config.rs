//! Shifter configuration, all tunable params

use std::time::Duration;

use syncro_protocol::{ParamStatus, params};

use crate::math::{SAT_HALF, s16};
use crate::shifter::gearmap::ExplicitTables;
use crate::{Axis, Detent, Effect, Vec2};

/// Oscillation guard. Two-stage cascade on buzz detection:
/// (1) ramp near-edge `wall_k` down to `k_floor` (deep `wall_k2` untouched),
/// (2) if still buzzing, ramp force cap down to `stable_level`.
///
/// Detector: 15–40Hz bandpass (two 1-pole LPs) + envelope. Rejects slow hand
/// motion (<15Hz) and fast edges (>40Hz).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OscConfig {
    /// fast 1-pole LP, upper passband edge (~40Hz at 4ms): rejects faster than this
    pub band_hi_tau: Duration,
    /// slow 1-pole LP, lower passband edge (~15Hz at 11ms): rejects hand motion.
    /// `band = lp(band_hi_tau) − lp(band_lo_tau)` = the 15–40Hz buzz band
    pub band_lo_tau: Duration,
    /// band envelope smoothing (longer = must sustain to trip)
    pub env_tau: Duration,
    /// band envelope above this = oscillation
    pub amp: f32,
    /// stage 1: near-edge `wall_k` is ramped down to this while tripped (the deep
    /// `wall_k2` quadratic is untouched, so the hard stop survives)
    pub k_floor: f32,
    /// stage 2: force cap held if STILL buzzing once `wall_k` is at `k_floor`
    pub stable_level: f32,
    /// stage 1 (wall_k) engage speed, fast
    pub attack: Duration,
    /// stage 2 (force cap, can ruin shifter feel, engage slower)
    pub force_attack: Duration,
    /// how slow it restores afterward
    pub release: Duration,
    /// `false` = guard disabled, returns full force / full `wall_k` always
    /// Default `true` (guard layered on top of the channel, Lane or Slot)
    pub enabled: bool,
    /// EMA time constant smoothing the oscillation dither. Independent random
    /// values each tick create sharp force jumps; this low-passes the dither
    /// modulation so the wall still breaks the limit cycle but transitions are
    /// smooth. 0 = instant (old sharp behavior).
    pub dither_tau: Duration,
    /// Fraction of a force-site boundary where oscillation dither is applied.
    /// Deep inside a zone gets full force; only the outer fraction is dithered.
    pub dither_edge_frac: f32,
}

impl Default for OscConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl OscConfig {
    const DEFAULT: Self = OscConfig {
        band_hi_tau: Duration::from_millis(4),
        band_lo_tau: Duration::from_millis(15),
        // ~60ms: safe to shorten (bandpass rejects sub-10Hz, floor<->buzz gap is 50-180×)
        env_tau: Duration::from_millis(60),
        // 0.01: sits between quiet (~0.001) and buzz (~0.049)
        amp: 0.01,
        // 1.0: low enough to kill buzz; wall_k2 cubic still holds the deep stop
        k_floor: 1.0,
        stable_level: 20000.0 / 32767.0, // stable on the board
        attack: Duration::from_millis(8),
        force_attack: Duration::from_millis(400),
        release: Duration::from_millis(200),
        enabled: true,
        dither_tau: Duration::from_millis(8),
        dither_edge_frac: 0.3,
    };
}

/// Per-lane hardware condition-effect tuning. Each lane carries its own
/// `HwEffects` (not global). Sim owns values; shell reads when building
/// effect requests.
///
/// Uniform friction on both axes. Spring on throw axis only.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HwEffects {
    /// FF_FRICTION coefficient for both axes, -1.0..1.0
    pub friction: f32,
    /// FF_FRICTION force cap, 0.0..1.0
    pub friction_sat: f32,
    /// Throw-axis FF_SPRING stiffness, -1.0..1.0
    pub throw_spring_k: f32,
    /// Throw-axis FF_SPRING force cap, 0.0..1.0
    pub throw_spring_sat: f32,
    /// Throw-spring rest along the lane, half-lengths from the midpoint toward
    /// `b`; -1 = `a`, 0 = midpoint, +1 = `b`. See [`crate::Lane::spring_rest`]
    pub throw_spring_center: f32,
    /// FF_DAMPER coefficient for both axes, -1.0..1.0; 0 = off
    pub damper: f32,
    /// FF_DAMPER force cap, 0.0..1.0
    pub damper_sat: f32,
    /// Lane-perpendicular FF_DAMPER coefficient, -1.0..1.0; 0 = off
    pub perp_damper: f32,
}

impl Default for HwEffects {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl HwEffects {
    pub const DEFAULT: Self = HwEffects {
        friction: s16(0x6000),
        friction_sat: SAT_HALF,
        throw_spring_k: s16(0x1FFF),
        throw_spring_sat: SAT_HALF,
        throw_spring_center: 0.0,
        damper: 0.0,
        damper_sat: SAT_HALF,
        perp_damper: 0.0,
    };

    /// Condition effects for this channel config.
    /// Emitted each tick by `crate::Channel::update`.
    /// `rest` = throw-spring rest point ([`crate::Lane::spring_rest`])
    pub fn requests(
        &self,
        slot_dir: Vec2,
        rest: Vec2,
        active_notch: Option<&Detent>,
    ) -> Vec<Effect> {
        let mut r = self.friction_damper_requests(slot_dir, active_notch);

        // id-0 springs. No notch: throw spring with per-axis stiffness
        // proportional to slot_dir², so the two axis springs sum to a
        // return-to-rest along the slot angle. Active notch: full-strength
        // hold_k on BOTH axes centered on the notch, a true 2D hardware pull
        // to the notch center. Both axes always emit (k=0 where idle) so a
        // notch exit cancels its off-slot spring, conditions persist in HW
        // until updated.
        let (kx, ky, center) = match active_notch {
            Some(d) => (d.hold_k, d.hold_k, d.at),
            None => (
                self.throw_spring_k * slot_dir.x * slot_dir.x,
                self.throw_spring_k * slot_dir.y * slot_dir.y,
                rest,
            ),
        };
        r.push(Effect::Spring {
            axis: Axis::X,
            id: 0,
            center: center.x,
            k: kx,
            sat: self.throw_spring_sat,
        });
        r.push(Effect::Spring {
            axis: Axis::Y,
            id: 0,
            center: center.y,
            k: ky,
            sat: self.throw_spring_sat,
        });

        r
    }

    /// Friction + viscous damper on both axes, notch-overridable.
    /// Split from [`Self::requests`] so multi-lane gates can apply
    /// friction/damper without throw spring.
    pub fn friction_damper_requests(
        &self,
        slot_dir: Vec2,
        active_notch: Option<&Detent>,
    ) -> Vec<Effect> {
        let mut r = Vec::with_capacity(4);

        // Uniform friction on both axes (hardware opposes velocity per-axis).
        // A hardware notch overrides the coefficient while the stick is inside.
        let friction_k = active_notch.map_or(self.friction, |d| d.hold_friction);
        r.push(Effect::Friction {
            axis: Axis::X,
            id: 0,
            k: friction_k,
            sat: self.friction_sat,
        });
        r.push(Effect::Friction {
            axis: Axis::Y,
            id: 0,
            k: friction_k,
            sat: self.friction_sat,
        });

        // Uniform viscous damper on both axes. Disabled by default (k=0);
        // a hardware notch overrides the coefficient while the stick is inside.
        let damper_k = active_notch.map_or(self.damper, |d| d.hold_damper);
        // Add a per-axis perpendicular term so an axis-aligned slot can route
        // damping to the lane-perpendicular device axis while leaving the throw
        // axis free. The split mirrors the throw-spring projection in `requests`.
        let perp = slot_dir.perp();
        let perp_k_x = self.perp_damper * perp.x * perp.x;
        let perp_k_y = self.perp_damper * perp.y * perp.y;
        r.push(Effect::Damper {
            axis: Axis::X,
            id: 0,
            k: damper_k + perp_k_x,
            sat: self.damper_sat,
        });
        r.push(Effect::Damper {
            axis: Axis::Y,
            id: 0,
            k: damper_k + perp_k_y,
            sat: self.damper_sat,
        });

        r
    }
}

/// Force-field channel config for sequential shifting + H-pattern gate.
/// Both use the same [`crate::Channel`] engine with different geometry.
/// Holds [`crate::Region`] (lanes, spring+damper), throw damper, osc guard,
/// and hardware FF effect values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChannelConfig {
    /// |pos| below this = at rest / centered. Gear reporting itself is
    /// detent-only and doesn't read this; the I/O shell gates startup on it.
    pub center_deadzone: f32,
    /// Constant-force magnitude, 0.0..1.0
    pub ff_level: f32,

    /// Lane geometry: [`crate::Region`] of one or more lanes.
    /// Slot direction from first lane's endpoints.
    pub channel: crate::Region,
    /// Throw-axis "honey" viscous damping on shift-throw velocity (`-throw_damp·dthrow`).
    /// 0 = hardware spring/friction only.
    pub throw_damp: f32,
    /// EMA time constant smoothing the throw velocity before the honey damper.
    pub throw_damp_tau: Duration,
    /// EMA tau for perpendicular velocity smoothing before channel damper.
    /// Short: 1kHz reads are clean; predictor needs low-lag velocity.
    pub perp_damp_tau: Duration,
    /// Predictive dead-time compensation. Evaluates channel force at extrapolated
    /// future state (pos+vel·T, vel+accel·T) so it lands in phase with the
    /// ~250Hz torque update. 0 = evaluate at current state. CALIBRATE on iron.
    pub torque_lead: Duration,
    /// oscillation guard (sustained-buzz -> force-cap reduction)
    pub osc: OscConfig,
    /// true = manual gearbox with rev-match, grind, recenter
    /// false = sequential (never grinds), PRNDL, handbrake
    /// Derived from mode in [`crate::Shifter::from_mode`];
    /// not a runtime param. Ignored on gearless channels.
    pub absolute_gears: bool,
    /// Range/split controls change host gear independently of pocket.
    /// Derived by [`crate::Shifter::from_mode`], not configurable at runtime.
    pub range_split: bool,
    /// Recenter spring after sustained host/field gear mismatch; 0.0..1.0.
    /// Drops detent hold and pulls the stick to neutral; 0 = off.
    pub recenter_k: f32,
    /// How long host gear may disagree before the recenter spring engages.
    pub recenter_timeout: Duration,
    /// Grind peak force while the stick is help inside a gear pocket past
    /// `recenter_timeout`, as a fraction of `ff_level`
    pub grind_frac: f32,
    /// Grind buzz floor frequency
    pub grind_hz: f32,
    /// Grind button turbo rate: reported gear button releases/re-presses at interval,
    /// for games that require a full pull to neutral before retrying the shift
    pub grind_press: Duration,
    /// Float-shift grind: allowed slip fraction between engine rpm and
    /// gear input-shaft speed (learned ratio * road speed). 0 = off.
    /// Outside margin: entry feel drops, grind from first contact.
    /// Rev-match back inside re-allows. Clutch pressed lifts deny.
    /// Needs measured ratio. param 0x020E
    pub grind_preempt: f32,
    /// Deny floor speed (km/h): below this value the gear input-shaft rpm estimate
    /// is too noisy to compare against engine. param 0x0218
    pub preempt_speed_min: f32,
    /// Shift-assist enable. Default OFF (--assist-auto / --assist F,T).
    /// Gates both [`crate::ShiftAssist`] ballistic trigger and pinned pair.
    pub assist_enabled: bool,
    /// Forced shift-assist FROM gear. Both nonzero = assist path pinned on
    /// permanently, bypassing [`crate::ShiftAssist`] telemetry trigger.
    /// 0 = telemetry decides.
    pub assist_from: i8,
    /// Forced shift-assist TO gear (see [`Self::assist_from`])
    pub assist_to: i8,
    /// Ballistic-window timeout (param 0x0207, default 300ms).
    /// How long [`crate::ShiftAssist`] corridor holds after arm
    pub assist_timeout: Duration,

    /// FF_PERIODIC engine-vibration magnitude, 0.0..1.0; 0 = off
    pub engine_vib_magnitude: f32,

    /// Torque-lock blend: scales exit strength by hold_gain each tick.
    /// 0 = off, 1 = live (throttle*curve). Increase-only. param 0x020C
    pub torque_lock_gain: f32,

    /// Torque-lock strength ceiling (1.0 = full budget). Lower for
    /// headroom. param 0x020D
    pub torque_lock_cap: f32,

    /// Entry resistance: `for_gear`-linked entry clicks stiffen + widen
    /// with ratio slip past the deny margin (dog/synchro rejection
    /// guarding shifts the sim would deny). Rides grind-preempt gate
    /// (0x020E): no margin, no resist. 0 = off, 1 = full slope. param 0x020F
    pub entry_resist_gain: f32,

    /// Entry-zone chatter magnitude (fraction of the force budget):
    /// dog-teeth buzz blended into the resist zone, rate tracks slip rpm
    /// 0 = smooth synchro feel. param 0x0210
    pub entry_chatter: f32,

    /// Motor-mount shift: torque reaction nudges transmission perpendicular
    /// peak offset, normalized coords; 0 = off. param 0x0211
    pub mount_shift: f32,

    /// Report effective input-map/learned gear as HID button. Param 0x0214
    /// (Truck only)
    pub direct_gear_report: bool,
    /// Gears 19..22 use range/split button slots with neutral Position.
    /// Suppresses range/split modifiers. Without it, gears above 18 emit no button.
    /// Param 0x0215 (Truck only)
    pub extended_gear_report: bool,
    /// Range/split modifier reports when `extended_gear_report` is off.
    /// 0 = held side per axis; infer `range_l`/`split_dir`.
    /// 1 = 100 ms high-side pulse per axis transition.
    /// 2 = 100 ms pulse on changing side. Param 0x0216 (Truck only)
    pub range_split_report_mode: u8,
    /// Gear-map mode: 0=identity, 1=learn. Param 0x0217
    /// Factory: Truck=1; other modes=0. [`crate::Shifter::from_mode`] preserves supplied values.
    pub gear_map_mode: u8,
    /// Explicit gear-map tables (Truck 0x08/0x09)
    /// `[slot(base)][combo.index()]`; `None` unset, `Some(-128)` blocked
    pub explicit: ExplicitTables,
    /// PRNDL gear-select gate report, see [`crate::GearSelectReport`]. Param 0x0219
    pub gear_select_report: u8,
    /// Highest gear under `gear_select_report` = 2, 1..=18. Param 0x021A
    pub gear_select_max: u8,
    /// Button bit (BTN_* numbering) for `gear_select_report` 3 and 4. Param 0x021D
    pub gear_select_button: u8,
    /// Handbrake axis fraction setting `BTN_HANDBRAKE`, 0 = off. Param 0x021B
    pub handbrake_on: f32,
    /// Fraction below `handbrake_on` where `BTN_HANDBRAKE` clears. Param 0x021C
    pub handbrake_hyst: f32,
}

impl Default for ChannelConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl ChannelConfig {
    /// Explicit gear tables for the map, empty outside range/split modes
    pub fn explicit_tables(&self) -> &ExplicitTables {
        if self.range_split {
            &self.explicit
        } else {
            &ExplicitTables::EMPTY
        }
    }

    /// Slot direction unit vector, derived from the channel's endpoints.
    pub fn slot_dir(&self) -> Vec2 {
        self.channel.slot_dir()
    }

    /// Unit throw direction of the lane owning `pos`; `None` in the neutral crossbar
    pub fn lane_dir_at(&self, pos: Vec2) -> Option<Vec2> {
        self.channel.lane_dir_at(pos)
    }

    const DEFAULT: Self = ChannelConfig {
        // Boot center-wait gate threshold
        // the AB9's Y axis may rests off-center depending on shift handle weight
        center_deadzone: 0.468,
        ff_level: 32000.0 / 32767.0,
        channel: crate::Region::slot(
            crate::Vec2 { x: 0.0, y: -1.0 },
            crate::Vec2 { x: 0.0, y: 1.0 },
        ),
        throw_damp: 0.015,
        throw_damp_tau: Duration::from_millis(3),
        perp_damp_tau: Duration::from_millis(2), // 1kHz reads clean; predictor needs low lag
        torque_lead: Duration::from_millis(0),   // off by default; --lead to calibrate
        // Sparse presets retain the enabled oscillation guard.
        osc: OscConfig::DEFAULT,
        absolute_gears: false,
        range_split: false,
        recenter_k: 0.0, // off unless gear-detent gate opts in
        recenter_timeout: Duration::from_millis(50),
        grind_frac: 1.0,
        grind_hz: 25.0,
        grind_press: Duration::from_millis(100),
        grind_preempt: 0.0,      // off; --grind-preempt / param 0x020E enable
        preempt_speed_min: 10.0, // km/h; param 0x0218
        assist_enabled: false,   // --assist-auto / param 0x0204 enable
        assist_from: 0,
        assist_to: 0,
        assist_timeout: Duration::from_millis(300),
        engine_vib_magnitude: 0.0, // bench-tuned level 2048
        torque_lock_gain: 1.0,     // default ON; --torque-lock 0.0 to disable
        torque_lock_cap: 1.0,
        entry_resist_gain: 1.0, // default on; master gate is grind_preempt (0x020E)
        entry_chatter: 0.08,    // default on, subtle; 0x0210 = 0 for smooth synchro
        mount_shift: 0.0,       // off; --mount-shift / param 0x0211
        direct_gear_report: false,
        extended_gear_report: false,
        range_split_report_mode: 0,
        gear_map_mode: 0,
        explicit: ExplicitTables::EMPTY,
        gear_select_report: 0,
        gear_select_max: 6,
        gear_select_button: syncro_protocol::BTN_RANGE_H, // unused in PRNDL, button 26
        handbrake_on: 0.0,
        handbrake_hyst: 0.05,
    };
}

/// Error from the live-tuning param registry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParamError {
    /// id doesn't map to any known param
    UnknownId,
    /// value outside the field's valid range (overflow, NaN, negative duration)
    OutOfRange,
}

impl ParamError {
    /// Wire status for this error
    pub fn status(self) -> ParamStatus {
        match self {
            Self::UnknownId => ParamStatus::UnknownId,
            Self::OutOfRange => ParamStatus::OutOfRange,
        }
    }
}

/// Wire-addressable config field
/// `Field::set`/`Field::get` are the only value<->wire conversions
/// Registry gate in `param_set` has already rejected violations before `set` runs
enum Field<'a> {
    F32(&'a mut f32),
    /// DurationMs on the wire
    Ms(&'a mut Duration),
    Bool(&'a mut bool),
    U8(&'a mut u8),
    /// Gear-valued i8 fields (assist pair, detent gear tags)
    I8(&'a mut i8),
    I32(&'a mut i32),
}

impl Field<'_> {
    fn set(self, val: f32) -> Result<(), ParamError> {
        use ParamError::OutOfRange;
        match self {
            Self::F32(x) => *x = val,
            // Milliseconds quantize to microseconds for exact round-trips
            Self::Ms(d) => *d = Duration::from_micros((val * 1000.0).round() as u64),
            Self::Bool(b) => *b = val != 0.0,
            Self::U8(x) => {
                *x = (val.round() as u32).try_into().map_err(|_| OutOfRange)?;
            }
            Self::I8(x) => {
                let r = val.round() as i32;
                if !(-128..=127).contains(&r) {
                    return Err(OutOfRange);
                }
                *x = r as i8;
            }
            Self::I32(x) => {
                *x = (val.round() as i64).try_into().map_err(|_| OutOfRange)?;
            }
        }
        Ok(())
    }

    fn get(self) -> f32 {
        match self {
            Self::F32(x) => *x,
            Self::Ms(d) => d.as_micros() as f32 / 1000.0,
            Self::Bool(b) => {
                if *b {
                    1.0
                } else {
                    0.0
                }
            }
            Self::U8(x) => *x as f32,
            Self::I8(x) => *x as f32,
            Self::I32(x) => *x as f32,
        }
    }
}

/// Field behind a regular (plain-assignment) id
/// `None` for irregular, unknown, or inactive-index ids
fn field<'a>(c: &'a mut ChannelConfig, addr: params::ParamAddr) -> Option<Field<'a>> {
    use params::ParamAddr as A;
    match addr {
        A::Global(id) => match id {
            params::FF_LEVEL => Some(Field::F32(&mut c.ff_level)),
            params::CENTER_DEADZONE => Some(Field::F32(&mut c.center_deadzone)),
            params::THROW_DAMP => Some(Field::F32(&mut c.throw_damp)),
            params::THROW_DAMP_TAU => Some(Field::Ms(&mut c.throw_damp_tau)),
            params::PERP_DAMP_TAU => Some(Field::Ms(&mut c.perp_damp_tau)),
            params::TORQUE_LEAD => Some(Field::Ms(&mut c.torque_lead)),
            params::ASSIST_ENABLED => Some(Field::Bool(&mut c.assist_enabled)),
            params::ASSIST_FROM => Some(Field::I8(&mut c.assist_from)),
            params::ASSIST_TO => Some(Field::I8(&mut c.assist_to)),
            params::ASSIST_TIMEOUT => Some(Field::Ms(&mut c.assist_timeout)),
            params::GRIND_FRAC => Some(Field::F32(&mut c.grind_frac)),
            params::GRIND_HZ => Some(Field::F32(&mut c.grind_hz)),
            params::GRIND_PRESS => Some(Field::Ms(&mut c.grind_press)),
            params::ENGINE_VIB_MAGNITUDE => Some(Field::F32(&mut c.engine_vib_magnitude)),
            params::TORQUE_LOCK_GAIN => Some(Field::F32(&mut c.torque_lock_gain)),
            params::TORQUE_LOCK_CAP => Some(Field::F32(&mut c.torque_lock_cap)),
            params::GRIND_PREEMPT => Some(Field::F32(&mut c.grind_preempt)),
            params::PREEMPT_SPEED_MIN => Some(Field::F32(&mut c.preempt_speed_min)),
            params::ENTRY_RESIST_GAIN => Some(Field::F32(&mut c.entry_resist_gain)),
            params::ENTRY_CHATTER => Some(Field::F32(&mut c.entry_chatter)),
            params::MOUNT_SHIFT => Some(Field::F32(&mut c.mount_shift)),
            params::RECENTER_K => Some(Field::F32(&mut c.recenter_k)),
            params::RECENTER_TIMEOUT => Some(Field::Ms(&mut c.recenter_timeout)),
            params::DIRECT_GEAR_REPORT => Some(Field::Bool(&mut c.direct_gear_report)),
            params::EXTENDED_GEAR_REPORT => Some(Field::Bool(&mut c.extended_gear_report)),
            params::RANGE_SPLIT_REPORT_MODE => Some(Field::U8(&mut c.range_split_report_mode)),
            params::GEAR_MAP_MODE => Some(Field::U8(&mut c.gear_map_mode)),
            params::GEAR_SELECT_REPORT => Some(Field::U8(&mut c.gear_select_report)),
            params::GEAR_SELECT_MAX => Some(Field::U8(&mut c.gear_select_max)),
            params::GEAR_SELECT_BUTTON => Some(Field::U8(&mut c.gear_select_button)),
            params::HANDBRAKE_ON => Some(Field::F32(&mut c.handbrake_on)),
            params::HANDBRAKE_HYST => Some(Field::F32(&mut c.handbrake_hyst)),
            params::REGION_CORNER_RADIUS => Some(Field::F32(&mut c.channel.corner_radius)),
            params::REGION_CENTER_SPRING_K => Some(Field::F32(&mut c.channel.center_spring_k)),
            _ => None,
        },
        A::Osc(f) => Some(match f {
            0x00 => Field::Bool(&mut c.osc.enabled),
            0x01 => Field::Ms(&mut c.osc.band_hi_tau),
            0x02 => Field::Ms(&mut c.osc.band_lo_tau),
            0x03 => Field::Ms(&mut c.osc.env_tau),
            0x04 => Field::F32(&mut c.osc.amp),
            0x05 => Field::F32(&mut c.osc.k_floor),
            0x06 => Field::F32(&mut c.osc.stable_level),
            0x07 => Field::Ms(&mut c.osc.attack),
            0x08 => Field::Ms(&mut c.osc.force_attack),
            0x09 => Field::Ms(&mut c.osc.release),
            0x0A => Field::Ms(&mut c.osc.dither_tau),
            0x0B => Field::F32(&mut c.osc.dither_edge_frac),
            _ => return None,
        }),
        A::Lane { lane, field } => {
            let l = active_lane(c, lane)?;
            Some(match field {
                params::LF_A_X => Field::F32(&mut l.a.x),
                params::LF_A_Y => Field::F32(&mut l.a.y),
                params::LF_B_X => Field::F32(&mut l.b.x),
                params::LF_B_Y => Field::F32(&mut l.b.y),
                params::LF_HALF_WIDTH => Field::F32(&mut l.half_width),
                params::LF_WALL_K => Field::F32(&mut l.wall_k),
                params::LF_WALL_K2 => Field::F32(&mut l.wall_k2),
                params::LF_EXP => Field::I32(&mut l.exp),
                params::LF_DAMP => Field::F32(&mut l.damp),
                params::LF_DAMP2 => Field::F32(&mut l.damp2),
                params::LF_CENTER_K => Field::F32(&mut l.center_k),
                params::LF_PRIORITY => Field::U8(&mut l.priority),
                params::LF_OPEN_ENDS => Field::Bool(&mut l.open_ends),
                params::LF_AXIS_REPORT => Field::Bool(&mut l.axis_report),
                params::LF_THROW_PRELOAD => Field::F32(&mut l.throw_preload),
                params::LF_PERP_BIAS => Field::F32(&mut l.perp_bias),
                params::LF_ENDS_WALL_K => Field::F32(&mut l.ends.wall_k),
                params::LF_ENDS_WALL_K2 => Field::F32(&mut l.ends.wall_k2),
                params::LF_ENDS_DAMP => Field::F32(&mut l.ends.damp),
                params::LF_HW_FRICTION => Field::F32(&mut l.hw.friction),
                params::LF_HW_FRICTION_SAT => Field::F32(&mut l.hw.friction_sat),
                params::LF_HW_THROW_SPRING_K => Field::F32(&mut l.hw.throw_spring_k),
                params::LF_HW_THROW_SPRING_SAT => Field::F32(&mut l.hw.throw_spring_sat),
                params::LF_HW_DAMPER => Field::F32(&mut l.hw.damper),
                params::LF_HW_DAMPER_SAT => Field::F32(&mut l.hw.damper_sat),
                params::LF_HW_PERP_DAMPER => Field::F32(&mut l.hw.perp_damper),
                params::LF_HW_THROW_SPRING_CENTER => Field::F32(&mut l.hw.throw_spring_center),
                _ => return None,
            })
        }
        A::Detent {
            lane,
            detent,
            field,
        } => {
            let d = active_detent(c, lane, detent)?;
            Some(match field {
                params::DF_AT_X => Field::F32(&mut d.at.x),
                params::DF_AT_Y => Field::F32(&mut d.at.y),
                params::DF_STRENGTH => Field::F32(&mut d.strength),
                params::DF_HALF_WIDTH => Field::F32(&mut d.half_width),
                params::DF_DAMP => Field::F32(&mut d.damp),
                params::DF_DAMP2 => Field::F32(&mut d.damp2),
                params::DF_HOLD_K => Field::F32(&mut d.hold_k),
                params::DF_HOLD_FRICTION => Field::F32(&mut d.hold_friction),
                params::DF_HOLD_DAMPER => Field::F32(&mut d.hold_damper),
                params::DF_K_ASYM_RATIO => Field::F32(&mut d.k_asym_ratio),
                params::DF_HOLD_HALF_WIDTH => Field::F32(&mut d.hold_half_width),
                params::DF_GEAR => Field::I8(&mut d.gear),
                params::DF_FOR_GEAR => Field::I8(&mut d.for_gear),
                params::DF_KEEP_ON_RECENTER => Field::Bool(&mut d.keep_on_recenter),
                _ => return None,
            })
        }
        A::Binding { .. }
        | A::FunctionInput { .. }
        | A::GearMapInput { .. }
        | A::GearMapOutput { .. } => None,
    }
}

/// lane index that addresses an active lane
fn active_lane(c: &mut ChannelConfig, lane: u8) -> Option<&mut crate::Lane> {
    if lane as usize >= c.channel.count {
        return None;
    }
    Some(&mut c.channel.lanes[lane as usize])
}

/// detent index that addresses a stored detent slot
fn active_detent(c: &mut ChannelConfig, lane: u8, detent: u8) -> Option<&mut crate::Detent> {
    active_lane(c, lane)?.detents.get_mut(detent as usize)
}

/// Config target behind a wire id:
/// regular [`Field`], or an irregular id
/// (e.g. unit shift, enum, side effect, or check beyond the registry)
enum Target<'a> {
    Field(Field<'a>),
    RegionReleaseLead(&'a mut f32),
    RegionLaneCount(&'a mut crate::Region),
    RegionSpringMode(&'a mut crate::Region),
    LaneDetentCount(&'a mut crate::Lane),
    DetentKind(&'a mut crate::Detent),
}

impl Target<'_> {
    fn set(self, val: f32) -> Result<(), ParamError> {
        match self {
            Self::Field(f) => f.set(val)?,
            // release_lead: ms on the wire, f32 seconds internally
            Self::RegionReleaseLead(x) => *x = val / 1000.0,
            // Reset lanes removed by a count reduction
            Self::RegionLaneCount(r) => {
                let n = val.round() as usize;
                r.count = n;
                for l in r.lanes[n..].iter_mut() {
                    *l = crate::Lane::DEFAULT;
                }
            }
            Self::RegionSpringMode(r) => {
                r.spring_mode = match val.round() as i32 {
                    0 => crate::SpringMode::Throw,
                    1 => crate::SpringMode::Center,
                    _ => return Err(ParamError::OutOfRange),
                }
            }
            // Truncate inactive detents to zero-force defaults
            Self::LaneDetentCount(l) => {
                let n = val.round() as usize;
                l.detent_count = n as u8;
                for d in l.detents[n..].iter_mut() {
                    *d = crate::Detent::DISABLED;
                }
            }
            Self::DetentKind(d) => {
                d.kind = match val.round() as i32 {
                    0 => crate::DetentKind::Click,
                    1 => crate::DetentKind::Notch,
                    2 => crate::DetentKind::Simple,
                    _ => return Err(ParamError::OutOfRange),
                }
            }
        }
        Ok(())
    }

    fn get(self) -> Result<f32, ParamError> {
        Ok(match self {
            Self::Field(f) => f.get(),
            Self::RegionReleaseLead(x) => *x * 1000.0,
            Self::RegionLaneCount(r) => r.count as f32,
            Self::RegionSpringMode(r) => match r.spring_mode {
                crate::SpringMode::Throw => 0.0,
                crate::SpringMode::Center => 1.0,
            },
            Self::LaneDetentCount(l) => l.detent_count as f32,
            Self::DetentKind(d) => match d.kind {
                crate::DetentKind::Click => 0.0,
                crate::DetentKind::Notch => 1.0,
                crate::DetentKind::Simple => 2.0,
            },
        })
    }
}

/// Resolve wire id to config target; `None` for ids plane does not expose
fn target<'a>(c: &'a mut ChannelConfig, addr: params::ParamAddr) -> Option<Target<'a>> {
    use params::ParamAddr as A;
    match addr {
        A::Global(params::REGION_RELEASE_LEAD) => {
            Some(Target::RegionReleaseLead(&mut c.channel.release_lead))
        }
        A::Global(params::REGION_LANE_COUNT) => Some(Target::RegionLaneCount(&mut c.channel)),
        A::Global(params::REGION_SPRING_MODE) => Some(Target::RegionSpringMode(&mut c.channel)),
        A::Lane { lane, field } if field == params::LF_DETENT_COUNT => {
            Some(Target::LaneDetentCount(active_lane(c, lane)?))
        }
        A::Detent {
            lane,
            detent,
            field,
        } if field == params::DF_KIND => Some(Target::DetentKind(active_detent(c, lane, detent)?)),
        _ => Some(Target::Field(field(c, addr)?)),
    }
}

/// Validate gear-map cell values (0x08/0x09)
///
/// `0` unset; `GEAR_BLOCKED` (-128); forward 1..=22; reverse -1..=-4
/// Rejects non-finite and fractional values
fn validate_gear_map_value(val: f32) -> Result<i8, ParamError> {
    if !val.is_finite() || val.fract() != 0.0 {
        return Err(ParamError::OutOfRange);
    }
    let r = val as i32;
    let allowed = r == 0
        || r == params::GEAR_BLOCKED as i32
        || (1..=crate::MAX_GEARS as i32).contains(&r)
        || (-(crate::MAX_REVERSE_GEARS as i32)..=-1).contains(&r);
    if !allowed {
        return Err(ParamError::OutOfRange);
    }
    Ok(r as i8)
}

/// Decode gear-map cell ID (0x08/0x09) into `(slot, combo_index)`
/// Shares pocket mapping with runtime readback
fn gear_map_cell_index(id: u16) -> Result<(usize, usize), ParamError> {
    crate::shifter::gearmap::decode_cell_id(id)
        .and_then(|(base, combo)| Some((crate::shifter::gearmap::slot(base)?, combo.index())))
        .ok_or(ParamError::UnknownId)
}

/// Resolve a wire id to `(kind, min, max, flags)`.
///
/// Lane and detent ids resolve by field only; match arms reject inactive indices.
fn resolve_registered(id: u16) -> Option<(params::ParamKind, f32, f32, params::ParamFlags)> {
    if let Some(d) = params::GLOBAL_PARAMS.iter().find(|d| d.id == id) {
        return Some((d.kind, d.min, d.max, d.flags));
    }
    let fd: &params::FieldDesc = match params::decode(id) {
        params::ParamAddr::Global(_) | params::ParamAddr::Osc(_) => None,
        params::ParamAddr::Binding { .. } => None,
        params::ParamAddr::FunctionInput { .. } => None,
        params::ParamAddr::GearMapInput { .. } | params::ParamAddr::GearMapOutput { .. } => {
            // Addressed by pocket and combo nibbles; no `FieldDesc`
            // Exact gear validation in `validate_gear_map_value`
            return Some((params::ParamKind::I16, -128.0, 127.0, 0));
        }
        params::ParamAddr::Lane { field, .. } => {
            params::LANE_FIELDS.iter().find(|f| f.field == field)
        }
        params::ParamAddr::Detent { field, .. } => {
            params::DETENT_FIELDS.iter().find(|f| f.field == field)
        }
    }?;
    Some((fd.kind, fd.min, fd.max, fd.flags))
}

impl ChannelConfig {
    /// Set a tunable parameter by stable u16 id.
    pub fn param_set(&mut self, id: u16, val: f32) -> Result<(), ParamError> {
        // Validate registered values before mutation. Soft-range geometry fields
        // accept any finite value; their bounds are UI hints. This precedes mode checks.
        if let Some((_, min, max, flags)) = resolve_registered(id) {
            if !val.is_finite() {
                return Err(ParamError::OutOfRange);
            }
            if flags & params::FLAG_SOFT_RANGE == 0 && (val < min || val > max) {
                return Err(ParamError::OutOfRange);
            }
        }
        let c = self;
        match params::decode(id) {
            // Gear-map input (0x08), expected telemetry gear
            params::ParamAddr::GearMapInput { .. } => {
                let (s, ci) = gear_map_cell_index(id)?;
                let gear = validate_gear_map_value(val)?;
                c.explicit.input[s][ci] = if gear == 0 { None } else { Some(gear) };
                Ok(())
            }
            // Gear-map output (0x09), reported HID button gear
            params::ParamAddr::GearMapOutput { .. } => {
                let (s, ci) = gear_map_cell_index(id)?;
                let gear = validate_gear_map_value(val)?;
                c.explicit.output[s][ci] = if gear == 0 { None } else { Some(gear) };
                Ok(())
            }
            // Binding and function-input ids are handled by daemon
            params::ParamAddr::Binding { .. } | params::ParamAddr::FunctionInput { .. } => {
                Err(ParamError::UnknownId)
            }
            addr => target(c, addr).ok_or(ParamError::UnknownId)?.set(val),
        }
    }

    /// Get a tunable parameter by stable u16 id.
    pub fn param_get(&self, id: u16) -> Result<f32, ParamError> {
        // `target` returns &mut, read runs on a copy (config is Copy)
        let mut c = *self;
        match params::decode(id) {
            // Gear-map input (0x08): raw explicit value; 0 if unset
            params::ParamAddr::GearMapInput { .. } => {
                let (s, ci) = gear_map_cell_index(id)?;
                Ok(c.explicit.input[s][ci].map_or(0.0, |v| v as f32))
            }
            // Gear-map output (0x09): raw explicit value; 0 if unset
            params::ParamAddr::GearMapOutput { .. } => {
                let (s, ci) = gear_map_cell_index(id)?;
                Ok(c.explicit.output[s][ci].map_or(0.0, |v| v as f32))
            }
            // Binding and function-input ids are handled by the daemon
            params::ParamAddr::Binding { .. } | params::ParamAddr::FunctionInput { .. } => {
                Err(ParamError::UnknownId)
            }
            addr => target(&mut c, addr).ok_or(ParamError::UnknownId)?.get(),
        }
    }
}

#[cfg(test)]
mod tests;

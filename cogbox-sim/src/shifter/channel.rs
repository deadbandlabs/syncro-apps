use std::time::{Duration, Instant};

use syncro_protocol::Telemetry;

use crate::{
    Axis, ChannelConfig, Combo, ComboApply, Effect, EffectRequest, Estimator, GateLatch,
    GearLearner, GearMap, GearRatios, MAX_GEAR_TAG, MismatchFade, ModEnv, Outcome, PreemptDeny,
    Region, SAT_HALF, ShiftAssist, StickState, ThrowDamper, Vec2, tele, torque,
};

/// Forward speed (km/h) above which reverse pockets are vetoed
/// ([`Region::without_reverse`]); exempt while the game reports reverse
const RVETO_KMH: f32 = 10.0; // km/h

/// Gear slip rpm (|engine - attempted gear's synchro rpm|) at which the grind
/// effect increases from grind_hz floor
/// Perceptible difference in grind_hz is limited
const GRIND_RPM_REF: f32 = 1000.0;
/// Max grind freq stays under force update rate Nyquist (125Hz @ 250Hz updates)
const GRIND_HZ_MAX: f32 = 75.0;

/// Range/split confirmation kick peak force as fraction of `ff_level`
/// Simulates pneumatic actuator jolt through linkage when truck acts on a
/// pending request
/// Force acts perpendicular to channel throw to ensure it never pushes
/// shifter out of pocket
/// TODO: fixed for now; fold into a broader range/split feel param
const SPLIT_KICK: f32 = 0.18;
/// Kick length, one half-sine
const SPLIT_KICK_DUR: Duration = Duration::from_millis(35);

/// Gear-logic resolved at construction from gear detents
/// and gate/free regions.
#[allow(clippy::large_enum_variant)]
enum GearCore {
    Free,
    /// Added usage/behaviour effects from position and telemetry
    Gate {
        gate: GateLatch,
        fade: MismatchFade,
        assist: ShiftAssist,
        deny: PreemptDeny,
    },
}

impl GearCore {
    /// Resolve the shifter construction from the channel geometry
    fn for_cfg(cfg: &ChannelConfig) -> Self {
        if cfg.channel.any_gear_detents() {
            GearCore::Gate {
                gate: GateLatch::new(),
                fade: MismatchFade::default(),
                assist: ShiftAssist::default(),
                deny: PreemptDeny::default(),
            }
        } else {
            GearCore::Free
        }
    }
}

/// Order-sensitive tags that define pocket numbering
fn gear_tags(c: &ChannelConfig) -> impl Iterator<Item = (i8, i8)> + '_ {
    c.channel
        .active()
        .iter()
        .flat_map(|l| l.detents.iter().map(|d| (d.gear, d.for_gear)))
}

/// Gear-map identity flag for config, explicit tables live in config
fn load_gear_map(map: &mut GearMap, c: &ChannelConfig) {
    map.set_identity(!c.range_split || c.gear_map_mode == 0);
}

/// Force-field channel shifter
/// H-pattern and sequential gates differ only in [`Region`] geometry
/// Gear-tagged detents and lateral walls restrict deflection
///
/// Position/velocity projected onto `ChannelConfig::slot_dir` frame
/// Channel + damper operate in any orientation
///
/// Forces decomposed back to pure X/Y for FF_CONSTANT uploads
pub struct Channel {
    pub(crate) cfg: ChannelConfig,
    gears: GearCore,    // Gate or gearless resolver
    est: Estimator,     // World-space filters and tick timing
    honey: ThrowDamper, // Throw damping
    ratios: GearRatios, // Learned per-gear RPM/speed
    mount_ema: f32,     // Smoothed motor-mount offset
    combo: Combo,       // Accessory request
    gear_map: GearMap,
    learner: GearLearner,
    combo_apply: ComboApply,  // Applied vs requested; (waits for lift)
    kick_at: Option<Instant>, // Range/split confirm kick start, see [`SPLIT_KICK`]
}

impl Channel {
    pub fn new(cfg: ChannelConfig) -> Self {
        let gears = GearCore::for_cfg(&cfg);
        // Mode fixes identity fallback and ratio speed floor for this instance
        let (mut gear_map, ratios) = if cfg.range_split {
            (GearMap::range_split(), GearRatios::range_split())
        } else {
            (GearMap::new(), GearRatios::new())
        };
        load_gear_map(&mut gear_map, &cfg);
        Channel {
            cfg,
            gears,
            est: Estimator::new(),
            honey: ThrowDamper::default(),
            ratios,
            mount_ema: 0.0,
            combo: Combo::default(),
            gear_map,
            learner: GearLearner::new(),
            combo_apply: ComboApply::new(),
            kick_at: None,
        }
    }

    /// Latest accessory range/split request
    pub(crate) fn set_combo(&mut self, combo: Combo) {
        self.combo = combo;
    }

    /// Learned `(pocket, combo) -> host gear` map
    pub fn gear_map(&self) -> &GearMap {
        &self.gear_map
    }

    pub fn ratios(&self) -> &GearRatios {
        &self.ratios
    }

    /// Clear learned gear-map cells, learner state, and gear ratios
    /// Preserve explicit tables, gear-map mode, and ratio speed floor
    ///
    /// Retain `combo_apply`, requested combo applies on pocket transitions
    pub(crate) fn reset_learned(&mut self) {
        self.gear_map.reset();
        self.learner.reset();
        self.ratios.reset();
    }

    /// No stick reading this tick, drop pending learn edge and lone
    /// candidates, `update` cannot observe telemetry death during the gap
    pub(crate) fn input_lost(&mut self) {
        self.learner.reset();
        self.gear_map.drop_candidates();
    }

    /// Hot-swap channel config
    /// Rebuilds gear core on kind flip (gate<->free)
    /// Same-kind swaps preserve latch/fade state
    /// Gear-tag changes reset learned pocket mappings
    pub(crate) fn set_cfg(&mut self, mut c: ChannelConfig) {
        // mode-derived, stamped at construction, preserve against live reconfig
        c.absolute_gears = self.cfg.absolute_gears;
        c.range_split = self.cfg.range_split;
        let was_gate = matches!(self.gears, GearCore::Gate { .. });
        let tags_changed = !gear_tags(&self.cfg).eq(gear_tags(&c));
        // Clear pending learner state after mode changes
        // Preserve learned cells
        let mode_changed = self.cfg.gear_map_mode != c.gear_map_mode;
        self.cfg = c;
        load_gear_map(&mut self.gear_map, &self.cfg);
        if was_gate != self.cfg.channel.any_gear_detents() {
            self.gears = GearCore::for_cfg(&self.cfg);
        }
        if tags_changed {
            self.gear_map.reset();
            self.learner.reset();
        } else if mode_changed {
            self.learner.reset();
        }
    }

    /// Update per single sim tick
    pub(crate) fn update(
        &mut self,
        cx: f32,
        cy: f32,
        tele: Option<&Telemetry>,
        now: Instant,
        dt: f32,
        menv: &ModEnv,
    ) -> Outcome {
        let (cx, cy) = self.mount_shift(cx, cy, tele);

        // dt EMA-smoothed at perp_damp_tau, acceleration from smoothed velocity
        self.est
            .update(Vec2 { x: cx, y: cy }, dt, self.cfg.perp_damp_tau);
        let dt = self.est.dt;

        if let Some(t) = tele {
            self.ratios.observe(t, dt);
        }

        // Project stick position onto the throw (slot) axis
        let slot_dir = self.cfg.slot_dir();
        // Midpoint of the region's first-lane segment = rest (throw zero)
        // Mid-relative so the throw damper tracks the slot center
        let (a, b) = self.cfg.channel.endpoints();
        let mid = a.mid(b);
        let throw = (cx - mid.x) * slot_dir.x + (cy - mid.y) * slot_dir.y;
        let pos = Vec2 { x: cx, y: cy };

        // No gear-tagged detents -> nothing to report
        let tick = self.gate_tick(pos, tele, now).unwrap_or(GateTick {
            gear: 0,
            region: self.cfg.channel,
            recenter_armed: false,
            recenter: false,
            grind: None,
            chatter: None,
            detents_off: false,
            seated: false,
        });

        self.force_stage(&tick, pos, throw, dt, now, menv)
    }

    /// Motor mount shift, torque reaction offsets linkage perpendicular to throw
    /// Longitudinal engine rolls transmission laterally
    /// EMA-smoothed for mount compliance, off when `mount_shift` = 0
    fn mount_shift(&mut self, cx: f32, cy: f32, tele: Option<&Telemetry>) -> (f32, f32) {
        if self.cfg.mount_shift <= 0.0 {
            return (cx, cy);
        }
        let live = tele::live(tele);
        let perp = self.cfg.slot_dir().perp();
        let target = match live {
            Some(t) => {
                let load = torque::signal(
                    tele::throttle_frac(t.throttle),
                    tele::rpm_frac(t.rpm_percent),
                );
                self.cfg.mount_shift * load * (1.0 - tele::clutch_frac(t.clutch))
            }
            None => 0.0,
        };
        let a = crate::math::ema_alpha(self.est.dt, Duration::from_millis(60));
        self.mount_ema += a * (target - self.mount_ema);
        (cx + self.mount_ema * perp.x, cy + self.mount_ema * perp.y)
    }

    /// Gear-logic tick on a gate channel, latch, assist, deny, learn, recenter,
    /// grind and chatter, in that state-update order. `None` on a free channel
    fn gate_tick(&mut self, pos: Vec2, tele: Option<&Telemetry>, now: Instant) -> Option<GateTick> {
        let live = tele::live(tele);
        let t = Tick {
            cfg: &self.cfg,
            ratios: &self.ratios,
            combo: self.combo,
            tele,
            now,
            dt: self.est.dt,
        };
        let cfg = t.cfg;
        let GearCore::Gate {
            gate,
            fade,
            assist,
            deny,
        } = &mut self.gears
        else {
            return None;
        };
        let mut learn = Learn {
            learner: &mut self.learner,
            gear_map: &mut self.gear_map,
            combo_apply: &mut self.combo_apply,
            kick_at: &mut self.kick_at,
        };

        let (mut region, latched) = lock_region(&t, pos, gate, assist);
        let absolute = cfg.absolute_gears;
        // Float-shift deny, learned ratios flag gears whose input-shaft speed is
        // too far off engine to mesh. Entry resistance warns before the sim
        // rejects a shift. Pushing past entry click into a denied well starts
        // grind + detent drop (`deny.seat` in `grind_state`)
        //
        // recenter gated by absolute-gear, sequential never grinds
        let recenter_armed = absolute && cfg.recenter_k > 0.0;
        let preempt_margin = if recenter_armed {
            cfg.grind_preempt
        } else {
            0.0
        };
        deny.update(t.ratios, tele, preempt_margin, cfg.preempt_speed_min);
        // Grind depth: 0 at detent engage edge, 1 past center.
        // Unlatched: report the connector lane's tags (PRNDL).
        // Connectors without tags (H-pattern crossbar) report neutral.
        let (gear, depth) = if latched {
            region.gear_pocket(pos)
        } else {
            region.connector_pocket(pos)
        }
        .unwrap_or((0, 0.0));

        let (applied, eff) = learn_and_apply_combo(&t, &mut learn, gear);
        // Unknown seated mapping suppresses deny, resistance, and chatter
        let margin = if eff.is_none() && gear != 0 {
            0.0
        } else {
            preempt_margin
        };
        let mut seat = Seat {
            gear,
            eff,
            margin,
            depth,
            zone: None,
        };
        region = entry_resist(&t, learn.gear_map, deny, region, seat);
        seat.zone = region.entry_zone(pos);
        // Absolute-gear gates, sustained host/sim gear disagreement drops detent
        // hold, then springs stick to center (recenter_k > 0) for a re-shift
        let recenter = recenter_armed && recenter_state(&t, learn.learner, fade, seat, applied);
        let in_conn = cfg.channel.count > 1 && cfg.channel.in_connector(pos);
        let grind = grind_state(&t, fade, deny, seat, applied, recenter, in_conn);
        // Detents stay disabled until accepted gear or return to connector lane
        let detents_off = fade.hold_detents_off(grind.is_some(), in_conn) || deny.holding();
        let chatter = chatter_state(
            &t,
            learn.gear_map,
            fade,
            deny,
            seat,
            grind.is_none() && !detents_off,
        );
        // torque-lock boosts exit clicks by throttle*curve(rpm), see [`crate::torque`]
        let torque_gain = match live {
            Some(t) => torque::hold_gain(cfg.torque_lock_gain, t.throttle, t.clutch, t.rpm_percent),
            None => 1.0,
        };
        if absolute && torque_gain > 1.0 {
            region = region.boost_gear_exits(torque_gain, cfg.torque_lock_cap);
        }
        // Seated on live gear detent, vibe-gain gate
        // Recenter/grind drop detent forces (nothing to lean on)
        let seated = gear != 0 && !recenter && !detents_off;
        Some(GateTick {
            gear,
            region,
            recenter_armed,
            recenter,
            grind,
            chatter,
            detents_off,
            seated,
        })
    }

    /// Force stage, throw damping, field evaluation, hardware effects, kick and
    /// grind/chatter shoves on top. Returns tick's outcome
    fn force_stage(
        &mut self,
        tick: &GateTick,
        pos: Vec2,
        throw: f32,
        dt: f32,
        now: Instant,
        menv: &ModEnv,
    ) -> Outcome {
        let slot_dir = self.cfg.slot_dir();
        let perp_dir = slot_dir.perp();

        let (f_perp_vec, f_throw) = self.field_force(tick, throw, dt, menv);
        let effects = self.hw_effects(tick, pos);

        // Full X/Y force = perp channel + throw damping, returned RAW
        // Shifter responsible for clamping and encoding final force
        let mut force = Vec2 {
            x: f_perp_vec.x + f_throw * slot_dir.x,
            y: f_perp_vec.y + f_throw * slot_dir.y,
        };

        // Range/split confirm kick using half-sine across the channel (perp to throw),
        // Models actuator firing once driveline torque is relieved
        if let Some(t0) = self.kick_at {
            let age = now.saturating_duration_since(t0);
            if age < SPLIT_KICK_DUR {
                let frac = age.as_secs_f32() / SPLIT_KICK_DUR.as_secs_f32();
                let a = SPLIT_KICK * (frac * std::f32::consts::PI).sin();
                force.x += a * perp_dir.x;
                force.y += a * perp_dir.y;
            } else {
                self.kick_at = None;
            }
        }

        let gear = self.shoves(&mut force, tick, throw);
        let axis = tick.region.axis_at(pos);

        // vib_gain from output force opposes pulling out of gear
        // implies more direct contact with driveline forces
        let vib_gain = if tick.seated && self.cfg.torque_lock_gain > 0.0 {
            torque::vib_gain(force.len())
        } else {
            1.0
        };

        Outcome {
            gear,
            request: EffectRequest { effects },
            force,
            vib_gain,
            axis,
            ..Default::default()
        }
    }

    /// Throw damper, predicted stick state and perp field force at it,
    /// returns `(perp force, throw damping force)`
    fn field_force(&mut self, tick: &GateTick, throw: f32, dt: f32, menv: &ModEnv) -> (Vec2, f32) {
        let region = tick.region;
        let (recenter, detents_off) = (tick.recenter, tick.detents_off);
        let slot_dir = self.cfg.slot_dir();
        let perp_dir = slot_dir.perp();

        // Throw viscous damping opposing shift-throw velocity
        let dthrow = self.honey.update(throw, dt, self.cfg.throw_damp_tau);
        let f_throw = -self.cfg.throw_damp * dthrow;

        // Predictive dead-time compensation when lead>0,
        // extrapolate state `torque_lead` ahead, force phases with torque update
        let lead = self.cfg.torque_lead.as_secs_f32();
        let pred = self.est.state_at(lead);
        let dperp_pred = pred.vel.dot(perp_dir);

        // Field-eval velocity, perp from predicted smoothed velocity,
        // throw from honey damper's filtered dthrow
        let total_vel = perp_dir.scale(dperp_pred) + slot_dir.scale(dthrow);
        // The predicted stick state the field is evaluated at
        let state = StickState {
            pos: pred.pos,
            vel: total_vel,
        };
        // Skip detent click while recentering (would fight centering spring)
        // Lane walls stay for a realistic return path
        // Structural clicks off during grind rejection shove
        let f = if detents_off {
            region.force_2d_grinding(&state, menv)
        } else if recenter {
            region.force_2d_skipping_detents(&state, menv)
        } else {
            region.force_2d(&state, menv)
        };
        (f, f_throw)
    }

    /// Hardware effects for engaged region, plus recenter spring
    fn hw_effects(&self, tick: &GateTick, pos: Vec2) -> Vec<Effect> {
        let region = tick.region;
        let (recenter, detents_off) = (tick.recenter, tick.detents_off);
        // Hardware notch reinforcement,
        // active hold notch ([`Region::active_notch`]) overrides global
        // friction/damper and springs to stick to notch center on top of force well
        let active_notch = if recenter || detents_off {
            None
        } else {
            region.active_notch(pos)
        };
        let mut effects: Vec<Effect> = region.requests(pos, active_notch);
        // HW spring pulling stick to origin during gear-mismatch recenter
        // Projected onto device axes via slot_dir**2, centered at 0
        // k=recenter_k while active, 0 to cancel prior command
        // Uses id=1 condition slot, separate from id=0 global center/throw springs
        if tick.recenter_armed {
            let slot_dir = self.cfg.slot_dir();
            let k = if recenter { self.cfg.recenter_k } else { 0.0 };
            let sat = SAT_HALF;
            if slot_dir.x.abs() > 0.01 {
                effects.push(Effect::Spring {
                    axis: Axis::X,
                    id: 1,
                    center: 0.0,
                    k: k * slot_dir.x * slot_dir.x,
                    sat,
                });
            }
            if slot_dir.y.abs() > 0.01 {
                effects.push(Effect::Spring {
                    axis: Axis::Y,
                    id: 1,
                    center: 0.0,
                    k: k * slot_dir.y * slot_dir.y,
                    sat,
                });
            }
        }
        effects
    }

    /// Grind rejection shove and entry chatter on top of field force
    /// Returns reported gear (0 on a grind turbo release tick)
    fn shoves(&self, force: &mut Vec2, tick: &GateTick, throw: f32) -> i8 {
        let slot_dir = self.cfg.slot_dir();
        let mut gear = tick.gear;
        // Grind while the stick is held in the pocket:
        //  * Rejection shove along the channel toward lane center
        //  * Slip-tracking dog-teeth buzz swinging between 50% and 100% of grind_frac
        //  * Force ramped by pocket depth to prevent boundary limit cycle
        //  * Button turbo for games requiring a full neutral pull to retry the shift while held
        if let Some((held, phase, depth)) = tick.grind {
            if self.cfg.grind_frac > 0.0 {
                let level = 0.75 + 0.25 * phase.sin();
                // Quadratic depth, gentler effect near zone edge
                let kick = -throw.signum() * self.cfg.grind_frac * level * depth * depth;
                force.x += kick * slot_dir.x;
                force.y += kick * slot_dir.y;
            }
            let press = self.cfg.grind_press;
            if press > Duration::ZERO && (held.as_micros() / press.as_micros()).is_multiple_of(2) {
                gear = 0;
            }
        }

        // Entry-zone chatter, zero-mean buzz texture along
        // throw axis on top of the resisting click spring
        if let Some((amp, phase)) = tick.chatter {
            let buzz = amp * phase.sin();
            force.x += buzz * slot_dir.x;
            force.y += buzz * slot_dir.y;
        }
        gear
    }
}

/// What the gear core resolved this tick, consumed by [`Channel::force_stage`]
struct GateTick {
    gear: i8,
    region: Region,
    recenter_armed: bool,
    recenter: bool,
    /// `(held, buzz phase, pocket depth)`
    grind: Option<(Duration, f32, f32)>,
    /// `(amplitude, buzz phase)`
    chatter: Option<(f32, f32)>,
    detents_off: bool,
    seated: bool,
}

/// Immutable per-tick inputs for the gate steps
struct Tick<'a> {
    cfg: &'a ChannelConfig,
    ratios: &'a GearRatios,
    combo: Combo,
    tele: Option<&'a Telemetry>,
    now: Instant,
    dt: f32,
}

/// Learner state gate steps advance
struct Learn<'a> {
    learner: &'a mut GearLearner,
    gear_map: &'a mut GearMap,
    combo_apply: &'a mut ComboApply,
    kick_at: &'a mut Option<Instant>,
}

/// Seated-pocket resolution for this tick
#[derive(Clone, Copy)]
struct Seat {
    gear: i8,
    eff: Option<i8>,
    /// Effective preempt margin, 0 suppresses deny, resistance and chatter
    margin: f32,
    /// Pocket engagement depth, 0..=1
    depth: f32,
    /// Entry zone at stick position, when region has one
    zone: Option<(i8, f32)>,
}

/// Latch gear lane and apply assist region. Returns tick's region
/// and whether latch is confined to a gear lane
fn lock_region(
    t: &Tick,
    pos: Vec2,
    gate: &mut GateLatch,
    assist: &mut ShiftAssist,
) -> (Region, bool) {
    let cfg = t.cfg;
    let live = tele::live(t.tele);
    // [`GateLatch`] locks onto current gear lane
    // [`Region::locked_to`] confines force + gear to that lane
    // until stick transits a connector, blocks changing gear through wall
    gate.update(&cfg.channel, pos);
    // Latch-gated, unlocked (in connector/between columns) -> neutral
    // count <= 1, always latched, decode direct
    let latched = gate.active().is_some() || cfg.channel.count <= 1;
    let mut region = cfg.channel.locked_to(gate.active());
    // absolute-gear gates rev-match, deny, recenter, sequential reports buttons only
    let absolute = cfg.absolute_gears;
    // above RVETO_KMH, reverse pockets disabled
    // exempt if game telemetry already in reverse (t.gear < 0)
    // speed unsigned, reverse produces positive values
    if absolute
        && cfg.assist_enabled
        && live.is_some_and(|t| t.gear >= 0 && t.speed_kmh > RVETO_KMH)
    {
        region = region.without_reverse();
    }
    // ShiftAssist: swap region to [`Region::assist_region`] path
    // with detent pairs from config (`assist_from`/`assist_to`) or
    // [`ShiftAssist`] ballistic window
    let auto = if absolute {
        let captured = if latched { region.gear_at(pos) } else { 0 };
        assist.update(captured, t.tele, t.dt, t.now, cfg.assist_timeout)
    } else {
        None
    };
    if absolute && cfg.assist_enabled {
        let forced = (cfg.assist_from != 0 && cfg.assist_to != 0)
            .then_some((cfg.assist_from, cfg.assist_to));
        if let Some(r) = forced
            .or(auto)
            .and_then(|(from, to)| cfg.channel.assist_region(from, to))
        {
            region = r;
        }
    }
    (region, latched)
}

/// Grind frequency for dog-teeth slip, floored at `base`, capped at
/// [`GRIND_HZ_MAX`]
fn grind_rate(base: f32, slip_rpm: f32) -> f32 {
    (base * slip_rpm / GRIND_RPM_REF)
        .max(base)
        .min(GRIND_HZ_MAX)
}

/// Learn range/split mappings after host-gear edges settle, then apply
/// host's combo. Returns applied combo and seated gear it resolves to
fn learn_and_apply_combo(t: &Tick, l: &mut Learn, gear: i8) -> (Option<Combo>, Option<i8>) {
    let live = tele::live(t.tele);
    // Runs first, rest of tick uses one map
    match live {
        Some(tel) => {
            if t.cfg.range_split && t.cfg.gear_map_mode != 0 {
                l.learner
                    .observe(l.gear_map, gear, t.combo, tel.gear, t.now);
            }
        }
        None if t.tele.is_some() => {
            l.learner.reset();
            l.combo_apply.reset(t.combo);
        }
        // No frame this tick (before first, or stale)
        None => {
            l.learner.reset();
            l.gear_map.drop_candidates();
        }
    }

    // Host-applied combo, `None` = request still pending,
    // seated pocket's expected gear unknown
    let applied = match live {
        Some(tel) => l.combo_apply.update(
            l.gear_map,
            t.cfg.explicit_tables(),
            gear,
            t.combo,
            tel.gear,
            t.now,
        ),
        None => Some(t.combo),
    };
    let eff = applied.and_then(|a| l.gear_map.effective(gear, a, t.cfg.explicit_tables()));
    // Stick never moved, actuator kick is only confirmation
    if l.combo_apply.just_confirmed() {
        *l.kick_at = Some(t.now);
    }
    (applied, eff)
}

/// Entry resistance, linked clicks stiffen + widen as slip passes deny margin
/// (dog-teeth rejection), nominal resistance below it where the shift should
/// mesh. Candidate pockets key off requested combo (lift applies it on
/// arrival), seated pocket off applied combo, range/split flip must not change
/// force under a stationary stick
fn entry_resist(
    t: &Tick,
    gear_map: &GearMap,
    deny: &PreemptDeny,
    region: Region,
    seat: Seat,
) -> Region {
    if seat.margin <= 0.0 || t.cfg.entry_resist_gain <= 0.0 {
        return region;
    }
    // Keyed by pocket tag, not host gear, map resolves each candidate
    // pocket to gear whose slip it uses
    let mut mults = [1.0f32; MAX_GEAR_TAG];
    for (i, m) in mults.iter_mut().enumerate() {
        let g = i as i8 + 1;
        let cell = if g == seat.gear {
            seat.eff
        } else {
            gear_map.effective(g, t.combo, t.cfg.explicit_tables())
        };
        *m = match cell {
            Some(e) => torque::entry_gain(t.cfg.entry_resist_gain, deny.slip_frac(e), seat.margin),
            None => 1.0, // Unknown mapping disables resistance
        };
    }
    if mults.iter().any(|m| *m > 1.0) {
        region.resist_gear_entries(&mults)
    } else {
        region
    }
}

/// Host/sim gear mismatch fade and recenter it triggers
fn recenter_state(
    t: &Tick,
    learner: &GearLearner,
    fade: &mut MismatchFade,
    seat: Seat,
    applied: Option<Combo>,
) -> bool {
    match tele::live(t.tele) {
        Some(tel) => {
            // Unknown mappings reset mismatch fade, neutral compares directly
            match seat.eff {
                // Pending host edge suppresses grind until sample settles
                // Real refusals create no edge and still reach mismatch timeout
                _ if learner.pending_at(seat.gear, t.combo) => fade.reset(),
                Some(e) => fade.observe(e, tel.gear, t.now),
                None if seat.gear == 0 => fade.observe(seat.gear, tel.gear, t.now),
                // Combo-only change never moves stick, cannot grind
                // freeze mismatch (start none, preserve one a real shift started)
                None if applied.is_none() => {}
                None => fade.reset(),
            }
        }
        // Game stopped/paused, host gear stale not a real mismatch,
        // drop it, stick must not recenter. No frame at all is the same
        None => fade.reset(),
    }
    fade.recentering(t.cfg.recenter_timeout, t.now)
}

/// Grind while stick held in refusing pocket, recenter active (host
/// refused gear) or first contact with denied pocket (no host round-trip wait)
///
/// Button "turbo" re-presses while held, some games need return to neutral
/// before accepting after initial grind
///
/// Stops on accepted gear or return to neutral, denied pocket releases when
/// falling revs re-allow (hysteresis)
fn grind_state(
    t: &Tick,
    fade: &mut MismatchFade,
    deny: &mut PreemptDeny,
    seat: Seat,
    applied: Option<Combo>,
    recenter: bool,
    in_conn: bool,
) -> Option<(Duration, f32, f32)> {
    // Pending combo, expected gear unknown, hold denied seat
    // instead of reading it as release (same freeze as the fade)
    let preempt = if applied.is_none() && seat.gear != 0 {
        deny.seated_for(t.now)
    } else {
        deny.seat(seat.eff.unwrap_or(0), in_conn, t.now)
    };
    if !(recenter || preempt.is_some()) || seat.gear == 0 {
        return None;
    }
    // Buzz freq from gearbox dog-teeth clash rate
    // using |engine rpm - gear's target rpm at this speed|
    let hz = match t.tele {
        Some(tel) if tel.rpm > 0 => {
            let target = t
                .ratios
                .predict_rpm(seat.eff.unwrap_or(seat.gear), tel.speed_kmh)
                .unwrap_or(if tel.speed_kmh == 0.0 {
                    0.0
                } else {
                    tel.rpm as f32
                });
            grind_rate(t.cfg.grind_hz, (tel.rpm as f32 - target).abs())
        }
        _ => t.cfg.grind_hz,
    };
    let phase = fade.buzz(hz, t.dt);
    // Max of both triggers, turbo cadence stays continuous when they overlap
    fade.grinding_for(t.cfg.recenter_timeout, t.now)
        .into_iter()
        .chain(preempt)
        .max()
        .map(|held| (held, phase, seat.depth))
}

/// Gear dogs chatter in entry-resist zone, subtle zero-mean buzz tracking
/// gear's slip rpm grind (shared phase hands chatter off to grind)
/// 0x0210 = 0 for a smooth synchro feel in road cars
fn chatter_state(
    t: &Tick,
    gear_map: &GearMap,
    fade: &mut MismatchFade,
    deny: &PreemptDeny,
    seat: Seat,
    active: bool,
) -> Option<(f32, f32)> {
    if !active || seat.margin <= 0.0 || t.cfg.entry_chatter <= 0.0 {
        return None;
    }
    let (g, edepth) = seat.zone?;
    let e = if g == seat.gear {
        seat.eff?
    } else {
        gear_map.effective(g, t.combo, t.cfg.explicit_tables())?
    };
    let norm = torque::entry_norm(deny.slip_frac(e), seat.margin);
    if norm <= 0.0 {
        return None;
    }
    let hz = grind_rate(t.cfg.grind_hz, deny.slip_rpm(e));
    let phase = fade.buzz(hz, t.dt);
    Some((t.cfg.entry_chatter * norm * edepth, phase))
}

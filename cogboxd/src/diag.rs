//! `--debug` and `--tele-log` output, kept out of tick loop

use cogbox_sim::{Combo, DIR_Y, Effect, EffectRequest, GearRatios, MAX_GEARS, Shifter};
use syncro_protocol::Telemetry;

use crate::stick::StickReading;

/// Per-phase timing maxima plus sleep margin, for debug line
#[derive(Default)]
pub(crate) struct Perf {
    pub(crate) read_max_ns: u64,
    pub(crate) update_max_ns: u64,
    pub(crate) apply_max_ns: u64,
    pub(crate) margin_ns_acc: u64,
    pub(crate) perf_count: u32,
}

impl Perf {
    pub(crate) fn record(&mut self, read: u64, update: u64, apply: u64) {
        self.perf_count += 1;
        self.update_max_ns = self.update_max_ns.max(update);
        self.apply_max_ns = self.apply_max_ns.max(apply);
        self.read_max_ns = self.read_max_ns.max(read);
    }

    pub(crate) fn sleep(&mut self, ns: u64) {
        self.margin_ns_acc += ns;
    }

    pub(crate) fn reset(&mut self) {
        *self = Perf::default();
    }
}

/// Learned-ratio table (`--tele-log`, every TELE_RATIO_EVERY frames).
pub(crate) fn ratio_line(r: &GearRatios) -> String {
    let mut line = String::from("ratios (rpm/kmh):");
    for g in 1..=MAX_GEARS as i8 {
        match r.measured(g) {
            Some((ratio, dwell)) => {
                line.push_str(&format!(" g{g}={ratio:.1}[{dwell:.0}s]"));
            }
            None => match r.ratio(g) {
                Some(ratio) => line.push_str(&format!(" g{g}~{ratio:.1}")),
                None => line.push_str(&format!(" g{g}=?")),
            },
        }
    }
    line
}

/// Gear-map cell table; candidate cells carry `?` to show learning progress
pub(crate) fn gearmap_line(s: &Shifter) -> String {
    let map = s.gear_map();
    let n = map.measured_cells();
    let mode = s.mode();
    let tier = if map.identity_fallback() {
        "identity"
    } else {
        "learn-only"
    };
    let mut line = format!("gearmap [{mode:?}/{tier}]");
    let mut cand = 0usize;
    let mut cells = String::new();
    for base in (1i8..=8).chain((-4i8..=-1).rev()) {
        let mut pocket = String::new();
        for &(range_high, split_od, label) in &[
            (false, false, "-"),
            (false, true, "S"),
            (true, false, "R"),
            (true, true, "RS"),
        ] {
            let combo = Combo {
                range_high,
                split_od,
            };
            if let Some((v, _)) = map.observed(base, combo) {
                let mark = if map.measured(base, combo).is_some() {
                    ""
                } else {
                    cand += 1;
                    "?"
                };
                if pocket.is_empty() {
                    pocket.push_str(&format!(" p{base}[{label}={v}{mark}"));
                } else {
                    pocket.push_str(&format!(" {label}={v}{mark}"));
                }
            }
        }
        if !pocket.is_empty() {
            pocket.push(']');
            cells.push_str(&pocket);
        }
    }
    line.push_str(&format!(" ({n} cells, {cand} cand):"));
    if cells.is_empty() {
        line.push_str(" none");
    } else {
        line.push_str(&cells);
    }
    line
}

/// Everything printed by `--debug` lines, sampled this tick
pub(crate) struct DebugLine<'a> {
    pub(crate) tick: u32,
    pub(crate) us: u128,
    pub(crate) gear: i8,
    pub(crate) request: &'a EffectRequest,
    pub(crate) reading: StickReading,
    pub(crate) perf: &'a Perf,
    /// `(band envelope, wall_k relax, force relax)`
    pub(crate) osc: (f32, f32, f32),
    /// `(clips since last line, peak pre-clamp |force|)`
    pub(crate) budget: (u32, f32),
    /// `(episode work, episode peak, episodes, leak total)`
    pub(crate) energy: (f32, f32, u32, f32),
}

/// Per-tick status line on stdout
pub(crate) fn debug_line(d: &DebugLine) -> String {
    // Per-axis emits up to two constants
    // Bucket by direction X = DIR_X, Y = DIR_Y. Missing = 0
    let (mut dir, mut lvl, mut ydir, mut ylvl) = (0u16, 0f32, 0u16, 0f32);
    for e in &d.request.effects {
        if let Effect::Constant(f) = e {
            if f.direction == DIR_Y {
                ydir = f.direction;
                ylvl = f.level;
            } else {
                dir = f.direction;
                lvl = f.level;
            }
        }
    }
    let (env, kx, fx) = d.osc;
    let (clips, peak) = d.budget;
    let (w, wpk, eps, leak) = d.energy;
    let r_pct = d.perf.read_max_ns / 10_000;
    let u_pct = d.perf.update_max_ns / 10_000;
    let a_pct = d.perf.apply_max_ns / 10_000;
    let m_pct = if d.perf.perf_count > 0 {
        d.perf.margin_ns_acc / d.perf.perf_count as u64 / 10_000
    } else {
        0
    };
    format!(
        "t={tick:7} us={us:12} gear={gear:2} xdir=0x{dir:04X} xlvl={lvl:+.3} ydir=0x{ydir:04X} ylvl={ylvl:+.3} rx={raw_x:6} ry={raw_y:6} R+:{r_pct:3}% U+:{u_pct:3}% A+:{a_pct:3}% M:{m_pct:3}% env={env:.3} kx={kx:.2} fx={fx:.2} clip={clips:3} pk={peak:.2} W={w:8.4} Wpk={wpk:8.4} ep={eps:3} leak={leak:8.4}",
        tick = d.tick,
        us = d.us,
        gear = d.gear,
        dir = dir,
        lvl = lvl,
        ydir = ydir,
        ylvl = ylvl,
        raw_x = d.reading.raw_x,
        raw_y = d.reading.raw_y,
    )
}

/// `--tele-log` CSV header
/// `gear` = held game telemetry; `rep_gear` = reported logical HID gear
pub(crate) const TELE_CSV_HEADER: &str = "# t_us,gear,rep_gear,clutch,throttle,brake,speed_kmh,rpm,wheel_rpm,rpm_pct,running,paused,cx,cy";

/// `--tele-log` CSV row
pub(crate) fn tele_csv_row(
    us: u128,
    t: &Telemetry,
    rep_gear: i8,
    reading: &StickReading,
) -> String {
    format!(
        "{},{},{},{},{},{},{},{},{},{},{},{},{:.4},{:.4}",
        us,
        t.gear,
        rep_gear,
        t.clutch,
        t.throttle,
        t.brake,
        t.speed_kmh,
        t.rpm,
        t.wheel_rpm,
        t.rpm_percent,
        t.running as u8,
        t.paused as u8,
        reading.x,
        reading.y,
    )
}

//! The 1 kHz tick loop: drain vendor -> read stick -> sim update ->
//! FF upload -> buttons -> fixed-deadline pacing.

use std::io;
use std::time::{Duration, Instant};

use cogbox_sim::{ChannelConfig, EncodePolicy, EngineVibInput, HwEffects, Outcome, Shifter, Vec2};
use syncro_protocol::params::ParamAddr;
use syncro_protocol::params::WIRE_MAX_ROLES;
use syncro_protocol::{
    ButtonsReport, CMD_DEV_BUTTONS, CMD_DEV_SCAN, CMD_RESET_LEARNED, CmdStatus, CmdStatusCode,
    DEV_BUTTONS_MAX_PER_PKT, DevButtons, DevInfo, Mode, PROTO_VERSION, ParamValue, Telemetry,
};

use crate::accessory_fd::{AccessoryFds, FFB_ROLE, code_pressed};
use crate::binding::{BindStatus, Bindings, ROLES};
use crate::diag;
use crate::evdev_util::{event_path, is_device_gone};
use crate::ffb::{DeviceScale, Ffb};
use crate::gadget::{Gadget, open_active};
use crate::outbox::Outbox;
use crate::preset_plane::PresetPlane;
use crate::recenter::{NOT_CENTERED_AFTER, Pull, magnitude, pull_k};
use crate::report::{RangeSplitInput, RangeSplitReport, build_report_state, gear_report};
use crate::scan::ScannedDev;
use crate::selection::PresetSelection;
use crate::staging::param_reply;
use crate::stick::{Stick, StickReading};
use crate::tx::TxScheduler;
use crate::vendor::drain_vendor;
use cogbox_sim::presets::preset_config;
use syncro_common::hidg::InReport;
use syncro_common::ready::WaitLog;
use syncro_common::signal;

/// `run` state and settings; stick supports runtime removal.
pub struct RunOpts {
    pub shifter: Shifter,
    pub mode_cfg: ChannelConfig,
    pub selection: PresetSelection,
    pub tx: TxScheduler,
    pub encode_policy: EncodePolicy,
    pub debug_every: u32,
    /// `--tele-log N`: telemetry CSV + gear ratio table (stderr) every Nth tick.
    /// 0=off. Decimated; captures stick pos and gear through the shift.
    pub tele_log_every: u32,
    /// Preset slot storage
    pub preset_store: crate::store::PresetStore,
    /// Preset persistence worker thread
    pub preset_writer: crate::writer::PersistWriter,
    /// Runtime role-0 pin from `--device VID:PID` resolved on every rescan
    pub device_pin: Option<(u16, u16)>,
}

/// Bound role-0 device and device-scoped state.
struct BoundStick {
    stick: Option<Stick>,
    /// Bound event node.
    event: Option<u8>,
    /// Some = attached but not yet centered:, use hardware recenter if supported
    centering: Option<(WaitLog, Pull)>,
}

pub fn run(gadget: &mut Gadget, ffb: &mut Ffb, opts: RunOpts) -> io::Result<()> {
    let RunOpts {
        mut shifter,
        mut mode_cfg,
        selection,
        mut tx,
        encode_policy,
        debug_every,
        tele_log_every,
        preset_store,
        preset_writer,
        device_pin,
    } = opts;

    // Device-scoped handles follow rebinding.
    let mut bound = BoundStick {
        stick: None,
        event: None,
        centering: None,
    };

    // Restore persisted binding config.
    let mut binding = Bindings::default();
    // Held accessory fds avoid per-request opens.
    let mut accessory_fds = AccessoryFds::default();
    let mut plane = PresetPlane::new(selection, preset_store, preset_writer);

    // Roles and button maps share one persisted blob.
    match plane.store().load_binding() {
        Some(cfg) => {
            binding.cfg = cfg;
            eprintln!("binding: restored saved config + fn-input map");
        }
        None => eprintln!("binding: no usable saved binding, starting defaults"),
    }

    let mut tele: Option<Telemetry> = None;
    let mut version_warned = false; // log mismatch once

    // `--tele-log` writes CSV trace at tick rate, decimated. Ratio table to
    // stderr every TELE_RATIO_EVERY frames.
    let mut last_tele_at = Instant::now();
    let mut tele_frames = 0u32;
    const TELE_RATIO_EVERY: u32 = 50; // ~1s at typical host telemetry rates
    if tele_log_every > 0 {
        println!("{}", diag::TELE_CSV_HEADER);
    }
    let mut reading = StickReading::default();
    let mut buttons_in = InReport::default();

    // Preset swaps retry pinned devices absent at boot.
    let mut preset_changed = false;

    // debug_every: 0=off, N=every Nth tick. Sim runs at 1kHz; FF upload
    // throttled by TxScheduler. t0 = monotonic us stamp for the debug log.
    let t0 = Instant::now();
    let mut tick = 0u32;

    // Intro log: gate reports as HPattern, runs seq force-field.
    {
        let e = if mode_cfg.channel.count > 0 {
            &mode_cfg.channel.lanes[0].hw
        } else {
            &HwEffects::DEFAULT
        };
        println!(
            "channel: hw friction (fric={}); throw hw spring (k={})",
            e.friction, e.throw_spring_k
        );
    }

    // `--device VID:PID` overrides saved role-0 pin for this run
    binding.set_cli_role0(device_pin);

    // Scan boot resolves and attaches role 0; persist auto-assignment.
    if rebind(&mut bound, &mut binding, ffb, &mode_cfg) {
        queue_binding(plane.writer(), &binding);
    }

    // Sync accessory fds after restored binding resolution.
    reconcile_accessories(&mut binding, &mut accessory_fds, Instant::now());

    /// Accessory rescan interval.
    ///
    /// Replug can change event minor; resolve before opening.
    const ACCESSORY_RESCAN_INTERVAL: Duration = Duration::from_secs(2);
    let mut next_accessory_rescan = Instant::now() + ACCESSORY_RESCAN_INTERVAL;
    // Unbound role 0 also rescans for stick behind hub after host-mode flip
    // and replugged stick without preset swap
    let mut next_stick_rescan = Instant::now() + ACCESSORY_RESCAN_INTERVAL;

    // Tick rate: retry budget = ~1s of failed reads.
    const TICK: std::time::Duration = std::time::Duration::from_millis(1); // ~1000 Hz
    const STICK_RETRY: u32 = (Duration::from_secs(1).as_nanos() / TICK.as_nanos()) as u32;
    let mut stick_misses: u32 = STICK_RETRY;

    // Drop inactive staging sessions.
    const STAGING_TIMEOUT: Duration = Duration::from_secs(5);

    // Retry vendor replies after endpoint backpressure.
    let mut outbox = Outbox::default();

    // Per-phase timing maxima (--debug only)
    let mut perf = diag::Perf::default();

    // Fixed-deadline pacing: sleep UNTIL deadline (advanced by TICK), not a flat
    // post-work sleep. Anchors ~1000Hz as long as work fits in TICK.
    let mut deadline = Instant::now() + TICK;

    let mut rs_input = RangeSplitInput::default();
    // Range/split HID modifier report state
    let mut rs_report = RangeSplitReport::default();

    while signal::running() {
        // Rebind on preset swap or due unbound-stick rescan reuses unchanged device
        let stick_due = bound.stick.is_none() && Instant::now() >= next_stick_rescan;
        if stick_due {
            next_stick_rescan = Instant::now() + ACCESSORY_RESCAN_INTERVAL;
        }
        if std::mem::take(&mut preset_changed) || stick_due {
            // Persist automatic role-0 function assignment.
            if rebind(&mut bound, &mut binding, ffb, &mode_cfg) {
                queue_binding(plane.writer(), &binding);
            }
            // Sync accessory fds after resolved scan.
            reconcile_accessories(&mut binding, &mut accessory_fds, Instant::now());
        }
        // Rescan unheld pinned roles at slow cadence. Resolve changed event
        // minors; `sync` opens one node per call.
        if accessory_gap(&binding, &accessory_fds) && Instant::now() >= next_accessory_rescan {
            next_accessory_rescan = Instant::now() + ACCESSORY_RESCAN_INTERVAL;
            if binding.resolve(&crate::scan::scan(), bound.event) {
                queue_binding(plane.writer(), &binding);
            }
        }
        reconcile_accessories(&mut binding, &mut accessory_fds, Instant::now());
        // Drain every pending vendor report to allow independent host and device telemetry rates
        // TODO: verify mode switches and other configuration is handled appropriately
        // Rebind (usb-mode 0<->2) recreates nodes dark until re-activation
        // Re-enumerated host has no button state
        if gadget.follow(Instant::now(), &mut open_active) {
            buttons_in.invalidate();
        }
        let batch = drain_vendor(&mut gadget.vendor, debug_every > 0);

        if let Some(t) = batch.tele {
            // Under --tele-log, print ratio table to stderr on a cadence.
            // CSV trace emitted per-tick below.
            if tele_log_every > 0 {
                tele_frames = tele_frames.wrapping_add(1);
                if tele_frames.wrapping_rem(TELE_RATIO_EVERY) == 0 {
                    eprintln!("{}", diag::ratio_line(shifter.ratios()));
                    eprintln!("{}", diag::gearmap_line(&shifter));
                }
            }
            tele = Some(t);
            last_tele_at = Instant::now();
        }
        // Mismatched host protocol version streams at full rate -> warn once then wait to re-arm
        if batch.bad_version {
            if !version_warned {
                eprintln!(
                    "vendor: protocol version mismatch (device expects 0x{PROTO_VERSION:02x}) - update the host plugin"
                ); // NOTE: stays on stderr (always-visible warning)
                version_warned = true;
            }
        } else if batch.tele.is_some() || batch.mode.is_some() {
            version_warned = false;
        }
        if let Some(m) = batch.mode {
            // Mode switch rebuilds shifter from preset; params (next block) write
            // into mode_cfg live and reconfigure without full rebuild. The new
            // shifter reports `m` via `shifter.mode()`, so that's the single
            // source of truth for the protocol mode (no separate tracking var).
            let new_cfg = preset_config(m);
            // New shifter starts at t=0; apply pending role-0 binding.
            if crate::preset_plane::swap_shifter(
                &mut shifter,
                &mut mode_cfg,
                &mut preset_changed,
                encode_policy,
                m,
                new_cfg,
            ) {
                plane.selection_mut().factory_selected();
                if plane.staging_mut().take().is_some() {
                    eprintln!("preset: staging aborted by mode switch");
                }
                eprintln!("mode -> {m:?}");
            } else {
                eprintln!("mode {m:?} not implemented, keeping current");
            }
        }
        plane.idle_timeout(STAGING_TIMEOUT);
        if let Some((m, seq)) = batch.preset_begin {
            plane.begin(&mut outbox, m, seq);
        }
        if let Some(seq) = batch.preset_abort {
            plane.abort(&mut outbox, seq);
        }
        // Live param plane: sets mutate mode_cfg, gets read current values.
        // Reconfigure once per tick when any set landed - resets filter/guard state
        // intentionally (one call, not per-param, that's why helper batches).
        if !batch.sets.is_empty() || !batch.gets.is_empty() {
            if let Some(sess) = plane.staging_mut() {
                let mut replies = Vec::with_capacity(batch.sets.len() + batch.gets.len());
                for &(id, val, seq) in &batch.sets {
                    replies.push(sess.absorb_set(id, val, seq));
                }
                for &(id, seq) in &batch.gets {
                    replies.push(sess.absorb_get(id, seq));
                }
                for r in &replies {
                    // Refusals logged once per episode by the outbox.
                    let _ = outbox.try_push(r.encode());
                }
                if debug_every > 0 {
                    for r in &replies {
                        eprintln!(
                            "param id=0x{:04X} val={:.3} status={}",
                            r.id, r.value, r.status
                        );
                    }
                }
            } else {
                let before = mode_cfg;
                // `BF_STATUS` uses current held nodes.
                let held = held_devices(&bound, &accessory_fds);
                let outcome = apply_params(
                    &mut mode_cfg,
                    &mut binding,
                    &held,
                    &batch.sets,
                    &batch.gets,
                    Some(&mut shifter),
                );
                if outcome.any_set && mode_cfg != before {
                    plane.selection_mut().live_changed();
                    // `apply_params` reconfigures between sets and gets
                }
                // Resolve binding writes before fd sync and persistence.
                let mut auto_assigned = false;
                if outcome.binding_changed {
                    auto_assigned = binding.resolve(&crate::scan::scan(), bound.event);
                    reconcile_accessories(&mut binding, &mut accessory_fds, Instant::now());
                }
                // Binding writes do not dirty presets; persist roles and maps.
                if outcome.binding_changed || outcome.fn_input_changed || auto_assigned {
                    queue_binding(plane.writer(), &binding);
                }
                for r in &outcome.replies {
                    let _ = outbox.try_push(r.encode());
                }
                if debug_every > 0 {
                    for r in &outcome.replies {
                        eprintln!(
                            "param id=0x{:04X} val={:.3} status={}",
                            r.id, r.value, r.status
                        );
                    }
                }
            }
        }
        // Dispatch last CMD for this tick. `try_admit` never evicts accepted
        // reply streams.
        if let Some(c) = batch.cmd {
            match c.sub {
                CMD_DEV_SCAN => {
                    let devs = crate::scan::scan();
                    // Resolve scan state before fd sync.
                    // Persist automatic role-0 function assignment.
                    let fn_assigned = binding.resolve(&devs, bound.event);
                    if fn_assigned {
                        queue_binding(plane.writer(), &binding);
                    }
                    // Scan resolution can change accessory-fd eligibility.
                    reconcile_accessories(&mut binding, &mut accessory_fds, Instant::now());
                    // Read held state after fd sync.
                    let held = held_devices(&bound, &accessory_fds);
                    let reply = build_scan_reply(&devs, &binding, &held, c.seq, outbox.budget());
                    if !outbox.try_admit(&reply) {
                        send_busy(&mut outbox, CMD_DEV_SCAN, c.seq);
                    }
                }
                CMD_DEV_BUTTONS => {
                    // Low `arg` byte selects role; upper bytes reserved.
                    let role = (c.arg & 0xFF) as u8;
                    // Sysfs lists desired-node codes without fd. Missing fd
                    // maps all codes to false. Invalid/unbound roles fail.
                    let event = if role < WIRE_MAX_ROLES {
                        binding.bound[role as usize]
                    } else {
                        None
                    };
                    match event {
                        Some(event_num) => {
                            let codes = crate::scan::enumerate_buttons(event_num);
                            // Missing fd or ioctl error maps all buttons false.
                            let pressed: Vec<bool> = match accessory_fds.key_state(role) {
                                Some(bitmap) => {
                                    codes.iter().map(|&c| code_pressed(&bitmap, c)).collect()
                                }
                                None => codes.iter().map(|_| false).collect(),
                            };
                            let reply = build_dev_buttons_reply(
                                role,
                                &codes,
                                &pressed,
                                c.seq,
                                outbox.budget(),
                            );
                            if !outbox.try_admit(&reply) {
                                send_busy(&mut outbox, CMD_DEV_BUTTONS, c.seq);
                            }
                        }
                        None => {
                            let pkt = CmdStatus {
                                sub: CMD_DEV_BUTTONS,
                                seq: c.seq,
                                status: CmdStatusCode::Failed as u8,
                                detail: 0,
                            }
                            .encode();
                            let _ = outbox.try_admit(&[pkt]);
                        }
                    }
                }
                CMD_RESET_LEARNED => {
                    // Reserved scope bitfield in `c.arg` is ignored
                    shifter.reset_learned();
                    let _ = outbox.try_admit(&[CmdStatus {
                        sub: CMD_RESET_LEARNED,
                        seq: c.seq,
                        status: CmdStatusCode::Ok as u8,
                        detail: 0,
                    }
                    .encode()]);
                }
                _ => {
                    let pkt = CmdStatus {
                        sub: c.sub,
                        seq: c.seq,
                        status: CmdStatusCode::Unsupported as u8,
                        detail: 0,
                    }
                    .encode();
                    let _ = outbox.try_admit(&[pkt]);
                }
            }
        }
        if let Some(cmd) = batch.preset_commit {
            plane.commit(
                &mut outbox,
                &cmd,
                &mut shifter,
                &mut mode_cfg,
                &mut preset_changed,
                encode_policy,
            );
        }
        if let Some((slot, seq)) = batch.preset_recall {
            plane.recall(
                &mut outbox,
                slot,
                seq,
                &mut shifter,
                &mut mode_cfg,
                &mut preset_changed,
                encode_policy,
            );
        }
        plane.info(&mut outbox, &batch.preset_info);
        if let Some(cmd) = batch.preset_save {
            plane.save(&mut outbox, &cmd, &shifter, &mode_cfg);
        }
        if let Some(cmd) = batch.preset_reset_slot {
            plane.reset_slot(
                &mut outbox,
                &cmd,
                &mut shifter,
                &mut mode_cfg,
                &mut preset_changed,
                encode_policy,
            );
        }
        if let Some(seq) = batch.preset_clear_last {
            plane.clear_last(&mut outbox, seq);
        }
        if let Some((slot, seq)) = batch.preset_delete_slot {
            plane.delete_slot(&mut outbox, slot, seq);
        }
        plane.poll_done(&mut outbox);
        plane.state_get(&mut outbox, shifter.mode(), &batch.preset_state_gets);
        // Drain queued replies once per tick.
        outbox.drain(&mut gadget.vendor);
        // Per-phase timing maxima, reset every PERF_EVERY ticks.
        const PERF_EVERY: u32 = 1000;
        let t_pos = Instant::now();
        // Failed read skips FFB. Device-loss errors tear down immediately;
        // transient errors use retry window.
        let mut stick_ok = true;
        let mut teardown_now = false;
        if let Some(s) = bound.stick.as_ref() {
            match s.read() {
                Ok(r) => {
                    reading = r;
                    stick_misses = STICK_RETRY;
                }
                Err(e) => {
                    stick_ok = false;
                    if is_device_gone(&e) {
                        // Device loss bypasses retry window.
                        teardown_now = true;
                    } else {
                        // Transient error retains retry window.
                        stick_misses -= 1;
                        if stick_misses == STICK_RETRY - 1 {
                            eprintln!("stick: read failed, waiting for reconnect...");
                        }
                        if stick_misses == 0 {
                            teardown_now = true;
                        }
                    }
                }
            }
        }
        if teardown_now {
            disconnect_ffb_device(&mut bound, ffb);
            stick_misses = STICK_RETRY;
        }
        // Attached but off center: sim held off, hardware pull if supported
        if stick_ok && let Some((log, _)) = bound.centering.as_mut() {
            let mag = magnitude(reading);
            if mag < mode_cfg.center_deadzone {
                // Drops pull effects, sim resumes from center
                bound.centering = None;
                eprintln!("stick: centered, starting");
            } else {
                if log.fail(Instant::now(), true) {
                    // TODO: board status LED on centering failure
                    eprintln!(
                        "stick: NOT CENTERED (|r|={mag:.2} > {:.2}), holding forces off (error state)",
                        mode_cfg.center_deadzone
                    );
                }
                stick_ok = false;
            }
        }
        let read_pos_ns = t_pos.elapsed().as_nanos() as u64;

        // One accessory sample drives learner and HID report
        let (toggles, range_present, split_present) = rs_input.sample(&binding, &mut accessory_fds);

        let t_update = Instant::now();
        let tele_stale =
            tele.is_none() || last_tele_at.elapsed() > Duration::from_millis(TELE_STALE_MS);
        let tele_live = if tele_stale { None } else { tele.as_ref() };
        // Unbound or failed reads use neutral input.
        let Outcome {
            gear,
            request,
            vib_gain,
            report,
            ..
        } = if bound.stick.is_some() && stick_ok {
            shifter.set_combo(toggles);
            shifter.update(reading.x, reading.y, tele_live, Instant::now())
        } else {
            // Learner is not observing: drop the pending edge so replug does
            // not record the pre-unplug host gear
            shifter.input_lost();
            Outcome::default()
        };
        let update_ns = t_update.elapsed().as_nanos() as u64;

        // HID and telemetry gear priority: explicit output, direct map, base pocket.
        // Requested combo drives HID and learner; channel applies combo separately
        // for grind checks.
        let (rep_gear, extended, rep_mods) = {
            let c = shifter.config();
            let truck = shifter.mode() == Mode::Truck;
            let (rep, extended) = gear_report(gear, toggles, shifter.gear_map(), c, truck);
            // Mapped accessory axes report in every shifter mode; extended suppresses modifiers
            let mods = rs_report.report(
                range_present,
                split_present,
                extended,
                c.range_split_report_mode,
                toggles,
                Instant::now(),
            );
            (rep, extended, mods)
        };

        // Loop counter advances every tick (drives both the upload throttle and
        // the debug decimators below).
        tick = tick.wrapping_add(1);

        // The sim emits one uniform effect request (FF_CONSTANT detent + any
        // condition effects); the shell resolves each to its device form and
        // applies per-kind lifecycle. Gear from the sim. The TxScheduler gates
        // the upload; on skipped ticks the last force keeps playing. y_turn:
        // None = refresh both axes; Some(true) = only Y this tick;
        // Some(false) = only X. Off-axis holds its last level (no second ioctl).
        let t_apply = Instant::now();
        // Failed device state skips FFB; teardown leaves daemon unbound.
        let mut apply_err = false;
        if stick_ok && let Some(s) = &mut bound.stick {
            let mut sent_constants = false;
            if let Some(y_turn) = tx.decide(&request) {
                match ffb.apply(&mut s.dev, &request, y_turn, &DeviceScale::AB9) {
                    Ok(()) => sent_constants = true,
                    Err(e) => {
                        eprintln!("ffb: apply failed ({e}); disconnecting role 0");
                        apply_err = true;
                    }
                }
            }

            // AB9 permits `FF_PERIODIC` and `FF_CONSTANT` updates per tick.
            if !apply_err && !sent_constants {
                let vib_dir = mode_cfg
                    .lane_dir_at(Vec2 {
                        x: reading.x,
                        y: reading.y,
                    })
                    .map(crate::ffb::lane_direction);
                let now = Instant::now();
                let now_ms = now.saturating_duration_since(t0).as_millis() as u64;
                let ev = build_engine_vib_input(
                    &mode_cfg, &tele, tele_stale, now_ms, vib_dir, vib_gain, gear,
                );
                if let Err(e) = ffb.apply_engine_vib(&mut s.dev, &ev, &DeviceScale::AB9) {
                    eprintln!("ffb: engine-vib failed ({e}); disconnecting role 0");
                    apply_err = true;
                }
            }
        }
        if apply_err {
            disconnect_ffb_device(&mut bound, ffb);
        }
        let apply_ns = t_apply.elapsed().as_nanos() as u64;

        if debug_every > 0 {
            // --tele-log owns stdout (CSV trace); skip the normal per-tick line.
            if tele_log_every == 0 && tick.wrapping_rem(debug_every) == 0 {
                println!(
                    "{}",
                    diag::debug_line(&diag::DebugLine {
                        tick,
                        us: t0.elapsed().as_micros(),
                        gear,
                        request: &request,
                        reading,
                        perf: &perf,
                        // OscGuard state: env = force-band envelope seen by detector
                        // (vs OscConfig::amp to trip), kx = wall_k relax, fx = force-cap relax
                        osc: shifter.osc_debug(),
                        // Budget stats since the last debug line: clip count + peak pre-clamp |force|
                        budget: shifter.budget_stats(),
                        // Energy observer: (w, w_peak, episodes, leak_total)
                        energy: shifter.energy_debug(),
                    })
                );
            }
            // Per-phase timing: reset every PERF_EVERY ticks
            perf.record(read_pos_ns, update_ns, apply_ns);
            if tick.wrapping_rem(PERF_EVERY) == 0 {
                perf.reset();
            }
        }

        // --tele-log: decimated stick position, reported gear, and held telemetry.
        // `t.gear` is game telemetry; `rep_gear` is reported HID gear.
        if tele_log_every > 0
            && tick.wrapping_rem(tele_log_every) == 0
            && let Some(t) = &tele
        {
            println!(
                "{}",
                diag::tele_csv_row(t0.elapsed().as_micros(), t, rep_gear, &reading)
            );
        }

        // Mode report engines (PRNDL, Handbrake) own the whole state
        let state = report.unwrap_or_else(|| build_report_state(rep_gear, extended, rep_mods));
        // Best effort send, retries write errors after backoff
        let _ = buttons_in.send(
            &mut gadget.buttons,
            ButtonsReport::new(state).build(),
            Instant::now(),
        );

        // Sleep until deadline. If overrun, skip sleep and re-anchor (avoid zero-length burst that spikes velocity).
        let now = Instant::now();
        if now < deadline {
            let sleep_ns = (deadline - now).as_nanos() as u64;
            perf.sleep(sleep_ns);
            std::thread::sleep(deadline - now);
            deadline += TICK;
        } else {
            deadline = now + TICK;
        }
    }
    Ok(())
}

/// Reset role-0 FFB and release handles; retain resolved binding.
fn release_ffb_device(bound: &mut BoundStick, ffb: &mut Ffb) {
    bound.centering = None;
    ffb.reset();
    bound.stick = None;
    bound.event = None;
}

/// Tear down a lost role-0 device. Rebind on preset or scan
fn disconnect_ffb_device(bound: &mut BoundStick, ffb: &mut Ffb) {
    release_ffb_device(bound, ffb);
    eprintln!("stick: disconnected, continuing unbound");
}

/// Queue best-effort Busy reply.
fn send_busy(outbox: &mut Outbox, sub: u8, seq: u8) {
    let _ = outbox.try_admit(&[CmdStatus {
        sub,
        seq,
        status: CmdStatusCode::Busy as u8,
        detail: 0,
    }
    .encode()]);
}

/// Sync accessory fds with resolved bindings
fn reconcile_accessories(binding: &mut Bindings, fds: &mut AccessoryFds, now: Instant) {
    fds.sync(&binding.bound, &binding.cfg.roles, now);
}

/// Persist the newest binding snapshot; log when the writer is gone
fn queue_binding(writer: &crate::writer::PersistWriter, binding: &Bindings) {
    if !writer.queue(crate::writer::PersistJob::Binding(binding.cfg)) {
        eprintln!("binding: persist queue failed (writer gone)");
    }
}

/// Held device nodes: role 0 FFB stick, roles 1-3 accessory fds
fn held_devices(bound: &BoundStick, fds: &AccessoryFds) -> [Option<u8>; ROLES] {
    let mut held = fds.held();
    held[FFB_ROLE as usize] = bound.event;
    held
}

/// Whether configured accessory role lacks held fd
///
/// Use config because unplugged scans clear `binding.bound`
fn accessory_gap(binding: &Bindings, fds: &AccessoryFds) -> bool {
    let held = fds.held();
    (1..WIRE_MAX_ROLES)
        .any(|role| binding.accessory_wants_device(role) && held[role as usize].is_none())
}

/// Rescan and swap role-0 device
/// New stick starts centering using hardware pull if supported
///
/// Returns automatic role-0 function assignment
fn rebind(
    bound: &mut BoundStick,
    binding: &mut Bindings,
    ffb: &mut Ffb,
    mode_cfg: &ChannelConfig,
) -> bool {
    let devs = crate::scan::scan();
    let was_ambiguous = binding.status[0] == BindStatus::Ambiguous;
    // Held stick remains reserved from accessory claims.
    let fn_assigned = binding.resolve(&devs, bound.event);
    if binding.status[0] == BindStatus::Ambiguous && !was_ambiguous {
        eprintln!(
            "rebind: several FFB devices, not guessing; pin role 0 in the UI or pass --device VID:PID"
        );
    }
    let want = binding.bound[0];
    // Preserve unchanged device and effects.
    if want == bound.event {
        return fn_assigned;
    }
    // Reset handles before device swap
    release_ffb_device(bound, ffb);
    let Some(n) = want else {
        return fn_assigned;
    };
    match crate::stick::open(&event_path(n)) {
        Ok(mut s) => {
            let name = s.dev.name().unwrap_or("?").to_string();
            let pull = Pull::start(&mut s.dev, pull_k(mode_cfg.recenter_k));
            eprintln!(
                "rebind: bound {} ({name}), centering ({})",
                event_path(n),
                if pull.active() {
                    "hardware spring"
                } else {
                    "no hardware spring, move it to center"
                }
            );
            bound.centering = Some((WaitLog::quiet(NOT_CENTERED_AFTER), pull));
            bound.stick = Some(s);
            bound.event = Some(n);
        }
        Err(e) => {
            eprintln!(
                "rebind: {} open failed ({e}); leaving unbound",
                event_path(n)
            );
        }
    }
    fn_assigned
}

/// Telemetry staleness threshold (ms) for engine-vibe gate
const TELE_STALE_MS: u64 = 1000;

/// Min interval between engine-vibe hardware `update()` calls (~4Hz cap)
const VIB_UPDATE_MS: u64 = 250;

/// Build [`EngineVibInput`] from live telemetry + config
/// `last_tele_at` = `None` until first telemetry packet
/// `vib_gain` (>= 1, from [`Outcome`]) scales configured magnitude
/// during lean on a torque-increased gear hold.
pub(crate) fn build_engine_vib_input(
    cfg: &ChannelConfig,
    tele: &Option<Telemetry>,
    stale: bool,
    now_ms: u64,
    direction: Option<u16>,
    vib_gain: f32,
    gear: i8,
) -> EngineVibInput {
    let (running, paused, rpm) = match tele {
        Some(t) => (t.running, t.paused, t.rpm),
        None => (false, false, 0),
    };
    let magnitude = (cfg.engine_vib_magnitude * vib_gain.max(1.0)).clamp(0.0, 1.0);
    EngineVibInput {
        running,
        paused,
        tele_stale: stale,
        rpm,
        magnitude,
        direction,
        now_ms,
        min_update_ms: VIB_UPDATE_MS,
        in_transit: gear == 0,
    }
}

/// Param-batch flags and replies
///
/// Binding and function-input changes persist roles and maps together
struct ParamOutcome {
    any_set: bool,
    binding_changed: bool,
    /// Function-input write succeeded; preset unchanged.
    fn_input_changed: bool,
    replies: Vec<ParamValue>,
}

/// Apply param batch: `0x06xx` bindings, `0x07xx` function inputs, remaining
/// fields mode config. Replies preserve set order, then get order.
///
/// Reconfigures `shifter` after sets and before gets
/// Group 0x08 reads running effective values; without `shifter`, raw explicit values
/// Group 0x09 always reads raw explicit values
fn apply_params(
    cfg: &mut ChannelConfig,
    binding: &mut Bindings,
    held: &[Option<u8>; ROLES],
    sets: &[(u16, f32, u8)],
    gets: &[(u16, u8)],
    mut shifter: Option<&mut Shifter>,
) -> ParamOutcome {
    let mut any_set = false;
    let mut binding_changed = false;
    let mut fn_input_changed = false;
    let mut replies = Vec::with_capacity(sets.len() + gets.len());

    for &(id, val, seq) in sets {
        match syncro_protocol::params::decode(id) {
            ParamAddr::Binding { role, field } => {
                let ok = binding.set_field(role, field, val);
                binding_changed |= ok;
                let value = binding
                    .get_field(role, field, held.get(role as usize).copied().flatten())
                    .unwrap_or(val);
                // Failed write reports the unchanged value
                replies.push(param_reply(
                    id,
                    seq,
                    if ok {
                        Ok(value)
                    } else {
                        Err(cogbox_sim::config::ParamError::OutOfRange)
                    },
                    value,
                ));
            }
            ParamAddr::FunctionInput { role, slot } => {
                let ok = binding.set_fn_input(role, slot, val);
                fn_input_changed |= ok;
                let value = binding.get_fn_input(role, slot).unwrap_or(val);
                replies.push(param_reply(
                    id,
                    seq,
                    if ok {
                        Ok(value)
                    } else {
                        Err(cogbox_sim::config::ParamError::OutOfRange)
                    },
                    value,
                ));
            }
            _ => {
                let result = cfg.param_set(id, val);
                any_set |= result.is_ok();
                let value = cfg.param_get(id).unwrap_or(val);
                replies.push(param_reply(id, seq, result.map(|()| value), value));
            }
        }
    }

    // Reconfigure after sets, before group-0x08 effective reads
    if any_set && let Some(sh) = shifter.as_mut() {
        sh.reconfigure(*cfg);
    }

    for &(id, seq) in gets {
        match syncro_protocol::params::decode(id) {
            ParamAddr::Binding { role, field } => {
                let r = binding
                    .get_field(role, field, held.get(role as usize).copied().flatten())
                    .ok_or(cogbox_sim::config::ParamError::UnknownId);
                replies.push(param_reply(id, seq, r, 0.0));
            }
            ParamAddr::FunctionInput { role, slot } => {
                let r = binding
                    .get_fn_input(role, slot)
                    .ok_or(cogbox_sim::config::ParamError::UnknownId);
                replies.push(param_reply(id, seq, r, 0.0));
            }
            ParamAddr::GearMapInput { .. } => {
                // Config validates ID and status
                // Running shifter returns effective value; otherwise raw explicit value
                let r = match (cfg.param_get(id), shifter.as_deref()) {
                    (Ok(_), Some(sh)) => Ok(sh
                        .gear_map()
                        .effective_input_param(id, sh.config().explicit_tables())
                        as f32),
                    (Ok(raw), None) => Ok(raw),
                    (Err(err), _) => Err(err),
                };
                replies.push(param_reply(id, seq, r, 0.0));
            }
            _ => {
                replies.push(param_reply(id, seq, cfg.param_get(id), 0.0));
            }
        }
    }

    ParamOutcome {
        any_set,
        binding_changed,
        fn_input_changed,
        replies,
    }
}

/// Build scan reply with entries, end marker, and status.
///
/// Truncate entries to reserve two trailer slots; partial streams are invalid.
fn build_scan_reply(
    devs: &[ScannedDev],
    binding: &Bindings,
    held: &[Option<u8>; ROLES],
    seq: u8,
    budget: usize,
) -> Vec<[u8; syncro_protocol::TELEMETRY_LEN]> {
    const TRAILER: usize = 2; // end marker, status
    let cap = budget.saturating_sub(TRAILER).min(u8::MAX as usize);
    let n = devs.len().min(cap) as u8;
    if devs.len() > cap {
        eprintln!(
            "scan: {} devices exceed {cap}, truncating wire stream",
            devs.len()
        );
    }
    let mut out = Vec::with_capacity(devs.len().min(cap) + TRAILER);
    for (i, d) in devs.iter().take(cap).enumerate() {
        let mut info = d.to_dev_info(i as u8, n);
        binding.annotate(d, held, &mut info);
        out.push(info.encode());
    }
    // End marker: `idx == total == n`.
    let end = DevInfo {
        idx: n,
        total: n,
        ..Default::default()
    };
    out.push(end.encode());
    // Status detail is entry count.
    out.push(
        CmdStatus {
            sub: CMD_DEV_SCAN,
            seq,
            status: CmdStatusCode::Ok as u8,
            detail: n as u32,
        }
        .encode(),
    );
    out
}

/// Build button reply with packets, end marker, and status.
///
/// Truncate codes to reserve trailer slots.
fn build_dev_buttons_reply(
    role: u8,
    codes: &[u16],
    pressed: &[bool],
    seq: u8,
    budget: usize,
) -> Vec<[u8; syncro_protocol::TELEMETRY_LEN]> {
    const TRAILER: usize = 2; // end marker, status
    let data_packets = budget.saturating_sub(TRAILER).min(u8::MAX as usize);
    let cap = data_packets * DEV_BUTTONS_MAX_PER_PKT;
    let (codes, pressed) = if codes.len() > cap {
        eprintln!(
            "buttons: role {role} has {} codes, streaming first {cap}",
            codes.len()
        );
        (&codes[..cap], &pressed[..cap])
    } else {
        (codes, pressed)
    };
    // Stream builder appends end marker.
    let pkts = build_dev_buttons_stream(role, codes, pressed);
    // Detail excludes end marker.
    let detail = pkts.len().saturating_sub(1) as u32;
    let mut out = Vec::with_capacity(pkts.len() + 1);
    for p in pkts {
        out.push(p.encode());
    }
    out.push(
        CmdStatus {
            sub: CMD_DEV_BUTTONS,
            seq,
            status: CmdStatusCode::Ok as u8,
            detail,
        }
        .encode(),
    );
    out
}

/// Build role `DevButtons` packets and end marker.
///
/// `pressed` parallels `codes`; bits restart per packet. Missing entries and
/// end-marker bits are false.
fn build_dev_buttons_stream(role: u8, codes: &[u16], pressed: &[bool]) -> Vec<DevButtons> {
    let total = codes
        .len()
        .div_ceil(DEV_BUTTONS_MAX_PER_PKT)
        .min(u8::MAX as usize) as u8;
    let mut out = Vec::new();
    for (i, chunk) in codes.chunks(DEV_BUTTONS_MAX_PER_PKT).enumerate() {
        let chunk_start = i * DEV_BUTTONS_MAX_PER_PKT;
        let mut arr = [0u16; DEV_BUTTONS_MAX_PER_PKT];
        arr[..chunk.len()].copy_from_slice(chunk);
        // Packet bit `j` maps `codes[chunk_start + j]`.
        let mut bits: u32 = 0;
        for j in 0..chunk.len() {
            let global = chunk_start + j;
            if global < pressed.len() && pressed[global] {
                bits |= 1u32 << j;
            }
        }
        out.push(DevButtons {
            role,
            idx: i as u8,
            total,
            count: chunk.len() as u8,
            codes: arr,
            pressed: bits,
        });
    }
    // End marker: `idx == total`, zero count and bits.
    out.push(DevButtons {
        role,
        idx: total,
        total,
        count: 0,
        codes: [0u16; DEV_BUTTONS_MAX_PER_PKT],
        pressed: 0,
    });
    out
}

#[cfg(test)]
mod tests;

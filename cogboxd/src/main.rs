//! cogboxd
//!
//! thin I/O shell (modelling in `cogbox-sim`)
//!
//!   hid/vendor  rw    -> Telemetry / param    (host -> device: telemetry, mode, param set/get;
//!                                              device -> host: param values)
//!   /dev/input  read  -> stick (cx, cy)       (the FFB joystick, evdev)
//!        Shifter::update(cx, cy, telemetry, now) -> Outcome
//!   evdev       FF    <- force                (FF_CONSTANT upload/play/stop)
//!   hid/buttons write <- gear buttons         (device -> host, joystick HID)
//!
//! `hid/<role>` = `/run/syncro/hid/<role>`, linked by syncro-os from `hid.<role>` gadget functions
//!
//! Wait for both nodes -> GADGET_HID_ACTIVATE each (`deferred=1`, D+ up) -> tick loop
//! Rebind (usb-mode 0<->2) reopens and re-activates both in tick loop (`gadget.rs`)

use std::io::{self, Write};
use std::path::PathBuf;

use cogbox_sim::presets::preset_config;
use cogbox_sim::{ChannelConfig, EncodePolicy, Shifter};
use syncro_protocol::{ButtonsReport, GearState, Mode};

const HIDG_BUTTONS: &str = "/run/syncro/hid/buttons"; // joystick interface -> host
const HIDG_VENDOR: &str = "/run/syncro/hid/vendor"; // vendor telemetry <- host
const PRESET_DIR: &str = "/var/lib/cogboxd/presets"; // slot storage, UBIFS overlay on device

mod accessory_fd;
mod binding;
mod cli;
mod diag;
mod evdev_util;
mod ffb;
mod gadget;
mod outbox;
mod preset_plane;
mod recenter;
mod report;
mod run;
mod scan;
mod selection;
mod staging;
mod stick;
mod store;
#[cfg(test)]
mod test_support;
mod tx;
mod vendor;
mod writer;

use cli::Cli;
use ffb::Ffb;
use gadget::Gadget;
use run::run;
use selection::PresetSelection;
use store::{PresetStore, SlotLoad};
use syncro_common::ready::{self, HostMode};
use syncro_common::signal;
use tx::TxScheduler;
use writer::PersistWriter;

/// Config stored in `slot`, when it loads and this build implements its mode
fn boot_recall(store: &PresetStore, slot: u8) -> Option<(Mode, ChannelConfig)> {
    match store.load(slot) {
        SlotLoad::Ok(bytes) => match staging::config_from_blob(&bytes) {
            Ok((m, cfg)) if Shifter::from_mode(m, cfg).is_some() => {
                eprintln!("preset: boot recall slot {slot} ({m:?})");
                return Some((m, cfg));
            }
            Ok((m, _)) => eprintln!(
                "preset: boot recall slot {slot} mode {m:?} not implemented, using factory baseline"
            ),
            Err(e) => {
                eprintln!(
                    "preset: boot recall slot {slot} rejected ({e:?}), using factory baseline"
                )
            }
        },
        other => eprintln!("preset: boot recall slot {slot} unavailable: {other:?}"),
    }
    None
}

fn main() -> io::Result<()> {
    let cli = Cli::parse(std::env::args().skip(1))?;

    // Fall back to temporary storage when the preset directory is unavailable.
    let preset_dir = &cli.preset_dir;
    let resolved_dir: PathBuf = match std::fs::create_dir_all(preset_dir) {
        Ok(()) => PathBuf::from(preset_dir),
        Err(e) => {
            eprintln!("preset: {preset_dir} unavailable ({e}), falling back to /tmp");
            std::env::temp_dir().join("cogboxd-presets")
        }
    };
    let store = PresetStore::new(resolved_dir.clone()).expect("preset store");
    // Explicit mode skips recall; invalid blobs retain the factory config.
    let startup_slot = store.load_last_slot();
    let recalled = match (cli.mode, startup_slot) {
        (None, Some(slot)) => boot_recall(&store, slot).map(|r| (slot, r)),
        _ => None,
    };
    let (active_slot, initial_mode, baseline_cfg) = match recalled {
        Some((slot, (m, cfg))) => (Some(slot), m, cfg),
        None => {
            let m = cli.mode.unwrap_or(Mode::HPattern);
            (None, m, preset_config(m))
        }
    };
    // CLI overrides dirty the recalled or factory baseline
    let mut mode_cfg = baseline_cfg;
    cli.apply(&mut mode_cfg);
    let selection = PresetSelection::new(
        active_slot,
        startup_slot,
        cli.mode.is_some() || mode_cfg != baseline_cfg,
    );
    let mut shifter = Shifter::from_mode(initial_mode, mode_cfg)
        .expect("initial_mode/mode_cfg must be a pairing from_mode accepts");
    shifter.set_encode(cli.encode);

    signal::install();
    let Some(mut gadget) = Gadget::wait([HIDG_BUTTONS, HIDG_VENDOR], &mut gadget::open_active)
    else {
        return Ok(()); // stopped while waiting
    };
    HostMode::default().activated("cogboxd", &mut ready::run_cmd);

    let tx = if cli.tx_event {
        TxScheduler::event(cli.upload_every, 16)
    } else {
        TxScheduler::fixed(cli.upload_every, cli.alternate_xy)
    };
    let dev_header = match cli.device {
        Some((v, p)) => format!("role0={v:04x}:{p:04x} (--device)"),
        None => "role0=saved/scan".to_string(),
    };
    eprintln!(
        "cogboxd: {dev_header} mode={} ff_level={} tx={} encode={} upload_every={} alternate_xy={} osc={} lead={}ms",
        initial_mode.slug(),
        mode_cfg.ff_level,
        tx.policy_name(),
        if cli.encode == EncodePolicy::Vector {
            "vector"
        } else {
            "xy"
        },
        cli.upload_every,
        cli.alternate_xy,
        if mode_cfg.osc.enabled { "on" } else { "off" },
        cli.lead_ms.unwrap_or(0),
    );
    cli.log();

    let mut ffb = Ffb::default();
    // Background persistence worker.
    let preset_writer =
        PersistWriter::spawn(PresetStore::new(resolved_dir).expect("preset writer store"));
    let res = run(
        &mut gadget,
        &mut ffb,
        run::RunOpts {
            shifter,
            mode_cfg,
            selection,
            tx,
            encode_policy: cli.encode,
            debug_every: cli.debug_every,
            tele_log_every: cli.tele_log_every,
            preset_store: store,
            preset_writer,
            device_pin: cli.device,
        },
    );

    // Shutdown: release force, un-press buttons.
    ffb.release();
    let _ = gadget
        .buttons
        .write_all(&ButtonsReport::new(GearState::default()).build());
    res
}

//! tierodd: HID PID wheel bridge (thin I/O shell, model in `tierod-sim`)
//!
//!   hid/ffb     rw  <- game FFB (PID OUT + control SET_REPORT), -> wheel axis/buttons (IN 1)
//!   hid/vendor  r   <- SimHub vendor channel, drained (v0 ignores telemetry)
//!   /dev/input  rw  -> real FFB wheel: PID effects mirrored, constant + spring mixed
//!
//! Open hid/ffb, load every GET_REPORT answer, raise GADGET_HID_ACTIVATE (D+ up)
//! hid-pidff probes Pool at enumeration, unanswered GET stalls whole device
//! Death state = no force, wheel effects stop on host reset, unbind, exit
//!
//! `hid/<role>` = `/run/syncro/hid/<role>`, linked by syncro-os from `hid.<role>` gadget functions

mod capture;
mod wheel;

use std::fs::File;
use std::io::{self, Read};
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use capture::Capture;
use syncro_common::fd::is_device_gone;
use syncro_common::hidg::{self, Hidg, InReport, node_id};
use syncro_common::ready::{self, HostMode, WaitLog};
use syncro_common::select::Pick;
use syncro_common::signal;
use tierod_sim::desc::{FEAT_BLOCK_LOAD, FEAT_CREATE_NEW, IN_JOY, IN_STATE, REPORT_LENGTH};
use tierod_sim::{Cmd, MixConfig, Pid, mix};
use wheel::Wheel;

const HIDG_FFB: &str = "/run/syncro/hid/ffb";
const HIDG_VENDOR: &str = "/run/syncro/hid/vendor";
/// IN report coalescing, wheel events up to 1 kHz
const IN_PERIOD: Duration = Duration::from_millis(4);
/// Rescan while no wheel attached (opens every event node)
const RESCAN: Duration = Duration::from_secs(2);
/// Probe period while host has function disabled
const DISABLED_POLL: Duration = Duration::from_millis(100);

struct Opts {
    /// `--device VID:PID` attaches only this wheel across re-enumeration
    wheel: Option<(u16, u16)>,
    mix: MixConfig,
    /// `--debug [MS]` logs position/level every MS, None = off
    debug: Option<Duration>,
    /// `--capture [PATH]` saves host PID reports (`capture.rs`)
    capture: Option<Option<PathBuf>>,
}

const USAGE: &str = "usage: tierodd [--device|-d VID:PID] [--cap 0..1 (default 1, full force)] [--gain G]\n\
     \x20              [--spring 0..1] [--debug [MS (default 20)]]\n\
     \x20              [--capture [PATH (default /mnt/sd or /tmp)/tierodd-capture.log]]";

fn parse() -> io::Result<Option<Opts>> {
    let bad = |m: String| io::Error::new(io::ErrorKind::InvalidInput, m);
    let mut o = Opts {
        wheel: None,
        mix: MixConfig::default(),
        debug: None,
        capture: None,
    };
    let mut args = std::env::args().skip(1).peekable();
    while let Some(a) = args.next() {
        let mut val = || args.next().ok_or_else(|| bad(format!("{a} needs a value")));
        let mut num = |lo: f32, hi: f32| -> io::Result<f32> {
            let v = val()?;
            v.parse::<f32>()
                .ok()
                .filter(|x| (lo..=hi).contains(x))
                .ok_or_else(|| bad(format!("{a} {v}: want {lo}..={hi}")))
        };
        match a.as_str() {
            "--device" | "-d" => {
                let v = val()?;
                o.wheel = Some(
                    syncro_common::usb_id::parse(&v)
                        .ok_or_else(|| bad(format!("{a} {v}: want VID:PID in hex")))?,
                );
            }
            "--cap" => o.mix.cap = num(0.0, 1.0)?,
            "--gain" => o.mix.gain = num(0.0, 4.0)?,
            "--spring" => o.mix.spring_k = num(0.0, 1.0)?,
            "--debug" => {
                let ms = args.next_if(|v| v.parse::<u64>().is_ok());
                let ms: u64 = ms.and_then(|v| v.parse().ok()).unwrap_or(20);
                o.debug = Some(Duration::from_millis(ms.max(1)));
            }
            "--capture" => {
                o.capture = Some(args.next_if(|v| !v.starts_with('-')).map(PathBuf::from))
            }
            "-h" | "--help" => {
                println!("{USAGE}");
                return Ok(None);
            }
            _ => return Err(bad(format!("unknown arg {a}\n{USAGE}"))),
        }
    }
    Ok(Some(o))
}

fn main() {
    let opts = match parse() {
        Ok(Some(o)) => o,
        Ok(None) => return,
        Err(e) => {
            eprintln!("tierodd: {e}");
            std::process::exit(2);
        }
    };
    signal::install();
    if let Err(e) = run(&opts) {
        eprintln!("tierodd: {e}");
        std::process::exit(1);
    }
}

/// Wheel holder attaches lazily, rescans while absent
struct WheelSlot {
    wheel: Option<Wheel>,
    pin: Option<(u16, u16)>,
    last_scan: Option<Instant>,
    /// Last ambiguous candidate names, logged on change only
    ambiguous: Vec<String>,
}

impl WheelSlot {
    /// Attach when due, replay live effects and gain onto new wheel
    fn poll_attach(&mut self, pid: &Pid) {
        if self.wheel.is_some() || self.last_scan.is_some_and(|t| t.elapsed() < RESCAN) {
            return;
        }
        self.last_scan = Some(Instant::now());
        let dev = match wheel::find(self.pin) {
            Pick::One(d) => d,
            Pick::None => return,
            Pick::Many(devs) => {
                let names: Vec<String> = devs
                    .iter()
                    .map(|d| d.name().unwrap_or("?").to_string())
                    .collect();
                if names != self.ambiguous {
                    eprintln!(
                        "tierodd: {} FFB devices ({}); not guessing, pass --device VID:PID",
                        names.len(),
                        names.join(", ")
                    );
                    self.ambiguous = names;
                }
                return;
            }
        };
        self.ambiguous.clear();
        match Wheel::new(dev) {
            Ok(mut w) => {
                eprintln!("tierodd: wheel {}", w.name);
                let _ = w.apply(&pid.gain_cmd());
                for (slot, effect, loops) in pid.playing_wheel_effects(Instant::now()) {
                    let _ = w.apply(&Cmd::Upload { slot, effect });
                    let _ = w.apply(&Cmd::Play { slot, loops });
                }
                self.wheel = Some(w);
            }
            Err(e) => eprintln!("tierodd: wheel open failed ({e})"),
        }
    }

    fn apply(&mut self, cmds: &[Cmd]) {
        let Some(w) = self.wheel.as_mut() else { return };
        for c in cmds {
            if let Err(e) = w.apply(c) {
                self.lost(e);
                return;
            }
        }
    }

    fn lost(&mut self, e: io::Error) {
        if is_device_gone(&e) {
            eprintln!("tierodd: wheel lost ({e})");
        } else {
            eprintln!("tierodd: wheel error ({e}); releasing");
        }
        self.wheel = None;
        self.last_scan = Some(Instant::now());
    }
}

fn run(o: &Opts) -> io::Result<()> {
    let mut slot = WheelSlot {
        wheel: None,
        pin: o.wheel,
        last_scan: None,
        ambiguous: Vec::new(),
    };
    let mut wait_log = WaitLog::default();
    let mut host_mode = HostMode::default();
    let mut cap = Capture::new(o.capture.clone());
    while signal::running() {
        // Missing node (OS-only gadget, rebind) or open/preload error waits, never exits
        let hid = match open_ffb(Path::new(HIDG_FFB)) {
            Ok(h) => h,
            Err(e) => {
                if wait_log.fail(Instant::now(), ready::is_transient(&e)) {
                    eprintln!("tierodd: waiting for {HIDG_FFB} ({e})");
                }
                std::thread::sleep(ready::WAIT_RETRY);
                continue;
            }
        };
        wait_log.ok();
        host_mode.activated("tierodd", &mut ready::run_cmd);
        // Vendor shares ffb bind, rebind recreates both nodes
        let mut vendor = open_vendor(Path::new(HIDG_VENDOR));
        cap.session();
        let r = session(o, hid, &mut slot, &mut vendor, &mut cap);
        cap.flush();
        if let Some(w) = slot.wheel.as_mut() {
            w.reset();
        }
        // Gadget I/O failure reopens node like unbind
        if let Err(e) = r {
            eprintln!("tierodd: {HIDG_FFB} failed ({e}); reopening");
            std::thread::sleep(ready::WAIT_RETRY);
        }
    }
    eprintln!("tierodd: stopping");
    Ok(())
}

fn open_vendor(path: &Path) -> Option<File> {
    hidg::open(path)
        .inspect_err(|e| {
            eprintln!(
                "tierodd: {} unavailable ({e}); vendor channel off",
                path.display()
            )
        })
        .ok()
}

/// Open node, load every GET_REPORT answer, raise D+
/// ESHUTDOWN = fd on unbound function (rebinding)
fn open_ffb(path: &Path) -> io::Result<(Hidg, (u64, u64))> {
    let hid = Hidg::open(path)?;
    let id = node_id(path)?;
    for (data, userspace) in Pid::default().preload() {
        hid.set_get_report(&data, userspace)?;
    }
    hid.activate()?;
    eprintln!("tierodd: {} active", path.display());
    Ok((hid, id))
}

enum Wake {
    Host { out: bool, set: bool, get: bool },
    Idle,
}

/// One bound gadget lifetime. Returns on unbind
fn session(
    o: &Opts,
    (mut hid, id): (Hidg, (u64, u64)),
    slot: &mut WheelSlot,
    vendor: &mut Option<File>,
    cap: &mut Capture,
) -> io::Result<()> {
    let mut pid = Pid::default();
    let mut state_sent = pid.state_report();
    let mut disabled = false;
    // New session = new enumeration with no host axis, IN 1 sent unprompted
    let mut in_dirty = true;
    let mut in_last = Instant::now();
    // Joystick IN 1 caches latest state, resent after host re-enables function
    let mut joy = InReport::default();
    // Input 1 GET_REPORT answer, preloaded zeros
    let mut joy_get = joy_report(0, 0);
    let mut debug_last = Instant::now();
    let mut buf = [0u8; 64];

    while signal::running() {
        slot.poll_attach(&pid);
        if disabled {
            std::thread::sleep(DISABLED_POLL);
            if node_id(Path::new(HIDG_FFB)).ok() != Some(id) {
                eprintln!("tierodd: {HIDG_FFB} gone (unbind)");
                return Ok(());
            }
            match hid.read_set_report() {
                Err(e) if e.raw_os_error() == Some(libc::ESHUTDOWN) => continue,
                Err(e) => return Err(e),
                Ok(r) => {
                    eprintln!("tierodd: host re-enabled function");
                    cap.note("host re-enabled");
                    disabled = false;
                    // Host has no axis after re-enable, send position unprompted
                    joy.invalidate();
                    in_dirty = true;
                    if let Some(r) = r {
                        on_set(&mut pid, slot, &r, cap);
                    }
                }
            }
        }

        // No wheel means no axis report, idle until host report or rescan
        // Live mixed effect may change with time (envelope, end, start delay)
        let timeout = if slot.wheel.is_some() && (in_dirty || pid.mix_live(Instant::now())) {
            IN_PERIOD
        } else {
            RESCAN
        };
        let wake = wait(&hid, slot.wheel.as_ref(), vendor.as_ref(), timeout)?;
        // OS fallback teardown of never-enumerated function sends no ESHUTDOWN
        if matches!(wake, Wake::Idle) && node_id(Path::new(HIDG_FFB)).ok() != Some(id) {
            eprintln!("tierodd: {HIDG_FFB} gone (unbind)");
            return Ok(());
        }

        let host = (|| -> io::Result<()> {
            if let Wake::Host { out, set, get } = wake {
                // SETs before GET, Block Load requires Create New first
                if set || get {
                    while let Some(r) = hid.read_set_report()? {
                        on_set(&mut pid, slot, &r, cap);
                    }
                }
                if out {
                    while let Some(n) = hid.read_out(&mut buf)? {
                        cap.report(capture::OUT, &buf[..n]);
                        let cmds = pid.handle_out(&buf[..n], Instant::now());
                        slot.apply(&cmds);
                    }
                }
                let state = pid.state_report();
                if state != state_sent {
                    hid.set_get_report(&state, false)?;
                    state_sent = state;
                }
                if get {
                    let answer = answer_get(&hid, &mut pid)?;
                    cap.get(&answer);
                }
            }
            Ok(())
        })();
        if let Err(e) = host {
            if e.raw_os_error() != Some(libc::ESHUTDOWN) {
                return Err(e);
            }
            // Host reset or deconfigure clears pidff state
            eprintln!("tierodd: host disabled function; wheel stopped, effects cleared");
            cap.note("host disabled");
            let mut cmds = Vec::new();
            pid.reset(&mut cmds);
            slot.apply(&cmds);
            disabled = true;
        }

        drain_vendor(vendor);

        let Some(w) = slot.wheel.as_mut() else {
            continue;
        };
        match w.read() {
            Ok(changed) => in_dirty |= changed,
            Err(e) => {
                slot.lost(e);
                continue;
            }
        }
        let level = mix::level(&pid, w.pos, &o.mix, Instant::now());
        if let Err(e) = w.set_mix(level) {
            slot.lost(e);
            continue;
        }
        if o.debug.is_some_and(|p| debug_last.elapsed() >= p) {
            debug_last = Instant::now();
            eprintln!("debug: pos={} lvl={level}", w.pos);
        }
        if in_dirty && in_last.elapsed() >= IN_PERIOD && !disabled {
            in_last = Instant::now();
            let report = joy_report(w.pos, w.buttons);
            // GET_REPORT(Input 1) also returns current state
            if report != joy_get {
                hid.set_get_report(&report, false)?;
                joy_get = report;
            }
            // EAGAIN while unconfigured stays dirty, offered again next period
            in_dirty = !joy.send(&mut hid, report, in_last)?;
        }
    }
    Ok(())
}

/// IN 1: [id, X s16 le, 32 button bits le]
fn joy_report(pos: i32, buttons: u32) -> [u8; 7] {
    let [x0, x1] = (pos.clamp(-32767, 32767) as i16).to_le_bytes();
    let [b0, b1, b2, b3] = buttons.to_le_bytes();
    [IN_JOY, x0, x1, b0, b1, b2, b3]
}

fn on_set(pid: &mut Pid, slot: &mut WheelSlot, r: &hidg::SetReport, cap: &mut Capture) {
    cap.report(r.report_type, r.bytes());
    match (r.report_type, r.report_id) {
        (3, FEAT_CREATE_NEW) => pid.create_new(r.bytes()),
        // Control-pipe Output (Windows pid.dll) uses same wire format
        (2, _) => {
            let cmds = pid.handle_out(r.bytes(), Instant::now());
            slot.apply(&cmds);
        }
        (t, id) => eprintln!("tierodd: SET type {t} id {id} ignored"),
    }
}

/// Answer pending GET_REPORT, return written bytes
fn answer_get(hid: &Hidg, pid: &mut Pid) -> io::Result<Vec<u8>> {
    let (data, userspace) = match hid.get_report_id()? {
        FEAT_BLOCK_LOAD => (pid.block_load().to_vec(), true),
        IN_STATE => (pid.state_report().to_vec(), false),
        // Preloaded IDs never reach here, Input 1 caches on change,
        // unknown IDs use cached zeros to skip later 2.5 s waits
        id => {
            let mut z = vec![0u8; REPORT_LENGTH];
            z[0] = id;
            (z, false)
        }
    };
    hid.set_get_report(&data, userspace)?;
    Ok(data)
}

fn drain_vendor(vendor: &mut Option<File>) {
    let Some(f) = vendor.as_mut() else { return };
    let mut buf = [0u8; 64];
    loop {
        match f.read(&mut buf) {
            Ok(0) => return,
            Ok(_) => {}
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => return,
            // No vendor reports until set_alt when unconfigured
            Err(e) if e.raw_os_error() == Some(libc::ESHUTDOWN) => return,
            Err(e) => {
                eprintln!("tierodd: vendor read failed ({e}); vendor channel off");
                *vendor = None;
                return;
            }
        }
    }
}

fn wait(
    hid: &Hidg,
    wheel: Option<&Wheel>,
    vendor: Option<&File>,
    timeout: Duration,
) -> io::Result<Wake> {
    let ev = |fd: i32, events: i16| libc::pollfd {
        fd,
        events,
        revents: 0,
    };
    let mut p = [
        ev(
            hid.raw_fd(),
            libc::POLLIN | libc::POLLPRI | libc::POLLRDBAND,
        ),
        ev(wheel.map_or(-1, |w| w.dev.as_raw_fd()), libc::POLLIN),
        ev(vendor.map_or(-1, |f| f.as_raw_fd()), libc::POLLIN),
    ];
    // SAFETY: three valid pollfds, fd -1 entries ignored by poll(2)
    let n = unsafe { libc::poll(p.as_mut_ptr(), 3, timeout.as_millis() as i32) };
    if n < 0 {
        let e = io::Error::last_os_error();
        return if e.kind() == io::ErrorKind::Interrupted {
            Ok(Wake::Idle)
        } else {
            Err(e)
        };
    }
    let r = p[0].revents;
    if r & libc::POLLNVAL != 0 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "hidg: POLLNVAL",
        ));
    }
    if r & (libc::POLLIN | libc::POLLPRI | libc::POLLRDBAND) == 0 {
        return Ok(Wake::Idle);
    }
    Ok(Wake::Host {
        out: r & libc::POLLIN != 0,
        set: r & libc::POLLRDBAND != 0,
        get: r & libc::POLLPRI != 0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// IN 1 layout = descriptor Input 1 (7 B)
    #[test]
    fn joy_report_bytes() {
        assert_eq!(
            joy_report(-2, 0x8000_0001),
            [0x01, 0xFE, 0xFF, 0x01, 0x00, 0x00, 0x80]
        );
        assert_eq!(joy_report(40000, 0)[1..3], 32767i16.to_le_bytes());
    }
}

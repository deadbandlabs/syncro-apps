//! `--capture [PATH]` logs host PID traffic to a text file for offline analysis
//!
//! Line = `<ms since session start> <src> <hex bytes>`
//! src = OUT (interrupt OUT), `SET<type>` (control SET_REPORT), GET (answer)
//!
//! Parameter reports (Set Effect/Envelope/Condition/Periodic/Constant/Ramp,
//! Device Gain) with byte-identical repeats per (src, report, block, axis) are
//! skipped, marked with `(+N same)`.
//! Effect Operation, Create New, Block Free and Device Control are always written.
//!
//! Opened at first record, default `/mnt/sd/` when SD mounted, else `/tmp/` (RAM).
//! Appends, stops when a line would cross `CAP` bytes.

use std::collections::HashMap;
use std::fs::{File, OpenOptions};
use std::io::{BufWriter, Write};
use std::os::unix::fs::MetadataExt;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use tierod_sim::desc::{
    OUT_CONDITION, OUT_CONSTANT, OUT_DEVICE_GAIN, OUT_ENVELOPE, OUT_PERIODIC, OUT_RAMP,
    OUT_SET_EFFECT,
};

const NAME: &str = "tierodd-capture.log";
/// File size cap (/tmp fallback in RAM)
const CAP: u64 = 8 << 20;
const FLUSH_EVERY: Duration = Duration::from_secs(1);
/// `src` = OUT for interrupt reports, SET_REPORT type 1..3 for control
pub const OUT: u8 = 0;

/// (src, report ID, block, condition axis)
type Key = (u8, u8, u8, u8);

enum Sink {
    Off,
    /// Enabled, not opened yet (None = default location)
    Pending(Option<PathBuf>),
    Open {
        w: BufWriter<File>,
        written: u64,
    },
    Full,
}

pub struct Capture {
    sink: Sink,
    cap: u64,
    t0: Instant,
    header: bool,
    flushed: Instant,
    /// Dedup key -> last bytes written, repeats skipped since
    last: HashMap<Key, (Vec<u8>, u32)>,
}

/// `/mnt/sd` if SD mounted, otherwise `/tmp`
fn default_path() -> PathBuf {
    let dev = |p: &str| std::fs::metadata(p).map(|m| m.dev()).ok();
    let sd = dev("/mnt/sd").is_some_and(|d| Some(d) != dev("/mnt"));
    Path::new(if sd { "/mnt/sd" } else { "/tmp" }).join(NAME)
}

fn hex(b: &[u8]) -> String {
    b.iter()
        .map(|x| format!("{x:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// Key for idempotent parameter reports (None = always written)
fn dedup_key(src: u8, r: &[u8]) -> Option<Key> {
    // Feature SETs (Create New) allocate a block each time
    if src != OUT && src != 2 {
        return None;
    }
    let (&id, block) = (r.first()?, r.get(1).copied().unwrap_or(0));
    match id {
        OUT_CONDITION => Some((src, id, block, r.get(2).copied().unwrap_or(0) & 0x0F)),
        OUT_SET_EFFECT | OUT_ENVELOPE | OUT_PERIODIC | OUT_CONSTANT | OUT_RAMP => {
            Some((src, id, block, 0))
        }
        // Byte 1 is the gain itself, not a block
        OUT_DEVICE_GAIN => Some((src, id, 0, 0)),
        _ => None,
    }
}

impl Capture {
    /// `None` = off, `Some(None)` = default location
    pub fn new(path: Option<Option<PathBuf>>) -> Self {
        let now = Instant::now();
        Capture {
            sink: path.map_or(Sink::Off, Sink::Pending),
            cap: CAP,
            t0: now,
            header: false,
            flushed: now,
            last: HashMap::new(),
        }
    }

    /// New gadget session resets timestamps and dedup map for new host state
    pub fn session(&mut self) {
        self.t0 = Instant::now();
        self.header = true;
        self.last.clear();
    }

    /// Host report with `src` = OUT or SET_REPORT type
    pub fn report(&mut self, src: u8, r: &[u8]) {
        if matches!(self.sink, Sink::Off | Sink::Full) {
            return;
        }
        let mut note = String::new();
        if let Some(key) = dedup_key(src, r) {
            let (last, skipped) = self.last.entry(key).or_default();
            if last == r {
                *skipped += 1;
                return;
            }
            if *skipped > 0 {
                note = format!(" (+{skipped} same)");
            }
            *last = r.to_vec();
            *skipped = 0;
        }
        let tag = if src == OUT {
            "OUT".to_string()
        } else {
            format!("SET{src}")
        };
        self.line(&format!("{tag} {}{note}", hex(r)));
    }

    /// GET_REPORT answer sent to host
    pub fn get(&mut self, answer: &[u8]) {
        self.line(&format!("GET {}", hex(answer)));
    }

    pub fn note(&mut self, msg: &str) {
        self.line(&format!("# {msg}"));
    }

    pub fn flush(&mut self) {
        if let Sink::Open { w, .. } = &mut self.sink {
            let _ = w.flush();
        }
    }

    fn line(&mut self, text: &str) {
        if let Sink::Pending(p) = &mut self.sink {
            let path = p.take().unwrap_or_else(default_path);
            self.sink = match OpenOptions::new().create(true).append(true).open(&path) {
                Ok(f) => {
                    eprintln!("tierodd: capturing host reports to {}", path.display());
                    let written = f.metadata().map_or(0, |m| m.len());
                    Sink::Open {
                        w: BufWriter::new(f),
                        written,
                    }
                }
                Err(e) => {
                    eprintln!("tierodd: capture {} failed ({e}); off", path.display());
                    Sink::Off
                }
            };
        }
        let Sink::Open { w, written } = &mut self.sink else {
            return;
        };
        let mut out = String::new();
        if std::mem::take(&mut self.header) {
            let unix = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_or(0, |d| d.as_secs());
            out = format!("# session unix={unix}\n");
        }
        let ms = self.t0.elapsed().as_millis();
        out += &format!("{ms} {text}\n");
        // Cap-crossing line becomes marker
        let full = *written + out.len() as u64 > self.cap;
        if full {
            out = "# capture cap reached\n".into();
        }
        let ok = w.write_all(out.as_bytes()).is_ok();
        *written += out.len() as u64;
        if full || !ok {
            let _ = w.flush();
            eprintln!("tierodd: capture stopped (cap or write error)");
            self.sink = Sink::Full;
        } else if self.flushed.elapsed() >= FLUSH_EVERY {
            let _ = w.flush();
            self.flushed = Instant::now();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tierod_sim::desc::{FEAT_CREATE_NEW, OUT_EFFECT_OP};

    /// Catches: deduped stateful reports, lost restart or second Create New,
    /// skipped changed-back value, dropped repeat counts, writes past cap
    #[test]
    fn dedup_and_cap() {
        let path = std::env::temp_dir().join(format!("tierodd-cap-{}", std::process::id()));
        let _ = std::fs::remove_file(&path);
        let mut c = Capture::new(Some(Some(path.clone())));
        c.session();
        let constant = |m: u8| [OUT_CONSTANT, 1, m, 0];
        for _ in 0..3 {
            c.report(OUT, &constant(5));
        }
        c.report(OUT, &constant(6));
        c.report(OUT, &constant(5)); // changed-back value written
        for _ in 0..2 {
            c.report(OUT, &[OUT_EFFECT_OP, 1, 1, 1]);
            c.report(3, &[FEAT_CREATE_NEW, 1, 0, 0]);
        }
        c.report(2, &constant(5)); // control pipe uses own key
        for g in [100, 200, 100] {
            c.report(OUT, &[OUT_DEVICE_GAIN, g]);
        }
        c.get(&[0x12, 1, 1, 39, 0]);
        c.flush();
        let text = std::fs::read_to_string(&path).unwrap();
        let body: Vec<&str> = text.lines().map(|l| l.split_once(' ').unwrap().1).collect();
        assert!(text.starts_with("# session unix="), "header: {text}");
        assert_eq!(
            body[1..],
            [
                "OUT 05 01 05 00",
                "OUT 05 01 06 00 (+2 same)",
                "OUT 05 01 05 00",
                "OUT 0a 01 01 01",
                "SET3 11 01 00 00",
                "OUT 0a 01 01 01",
                "SET3 11 01 00 00",
                "SET2 05 01 05 00",
                "OUT 0d 64",
                "OUT 0d c8",
                "OUT 0d 64",
                "GET 12 01 01 27 00",
            ]
        );

        // Cap-crossing line becomes marker, later lines dropped
        c.cap = text.len() as u64 + 10;
        c.note("a");
        c.note("b");
        c.note("c");
        c.flush();
        let tail = std::fs::read_to_string(&path).unwrap();
        assert!(tail.ends_with(" # a\n# capture cap reached\n"), "{tail}");
        let _ = std::fs::remove_file(&path);
    }
}

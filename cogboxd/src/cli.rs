//! Command line. Unknown flags and bad values are errors

use std::io;
use std::iter::Peekable;
use std::str::FromStr;
use std::time::Duration;

use cogbox_sim::{ChannelConfig, EncodePolicy};
use syncro_protocol::Mode;

use crate::PRESET_DIR;

pub(crate) struct Cli {
    /// `--mode`, skips boot recall
    pub mode: Option<Mode>,
    /// `--device VID:PID`, role-0 pin override
    pub device: Option<(u16, u16)>,
    /// `--lvl`, force magnitude, 0.0..=1.0
    pub lvl: Option<f32>,
    pub upload_every: u32,
    pub alternate_xy: bool,
    /// `--tx event`, default fixed divisor
    pub tx_event: bool,
    /// `--encode xy|vector`
    pub encode: EncodePolicy,
    /// `--osc`, enable oscillation guard
    pub osc: bool,
    /// `--assist F,T`, pinned shift-assist pair, bypasses telemetry trigger
    pub assist_pair: Option<(i8, i8)>,
    /// `--assist-auto`, telemetry ballistic shift assist
    pub assist_auto: bool,
    /// `--engine-vib [MAG]`, FF_PERIODIC engine buzz, 0.0..=1.0 (param 0x020B)
    pub engine_vib: Option<f32>,
    /// `--torque-lock [GAIN]`, gear exit boost by throttle*curve(rpm) (param 0x020C)
    pub torque_lock: Option<f32>,
    /// `--grind-preempt [MARGIN]`, float-shift entry deny slip fraction (param 0x020E)
    pub grind_preempt: Option<f32>,
    /// `--mount-shift [OFFSET]`, torque reaction shifts linkage perp to throw (param 0x0211)
    pub mount_shift: Option<f32>,
    pub preset_dir: String,
    /// `--lead MS`, predictive dead-time comp
    pub lead_ms: Option<u64>,
    /// `--no-friction`, zero hardware FF_FRICTION (stick-slip test)
    pub no_friction: bool,
    /// `--debug [N]`, debug line every Nth tick, 0 = off
    pub debug_every: u32,
    /// `--tele-log [N]`, CSV trace (stdout) + gear-ratio table (stderr) every
    /// Nth tick, 0 = off. `cogboxd --tele-log 1 > trace.csv 2> ratios.log`
    pub tele_log_every: u32,
}

fn bad(msg: String) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidInput, msg)
}

/// Required value of `flag`
fn value<T: FromStr>(flag: &str, args: &mut impl Iterator<Item = String>) -> io::Result<T> {
    let s = args
        .next()
        .ok_or_else(|| bad(format!("{flag}: missing value")))?;
    s.parse()
        .map_err(|_| bad(format!("{flag}: invalid value {s:?}")))
}

/// Optional value, taken only when next arg parses as `T`
fn opt_value<T: FromStr>(args: &mut Peekable<impl Iterator<Item = String>>) -> Option<T> {
    args.next_if(|s| s.parse::<T>().is_ok())
        .and_then(|s| s.parse().ok())
}

fn unit_range(flag: &str, v: f32) -> io::Result<f32> {
    if (0.0..=1.0).contains(&v) {
        Ok(v)
    } else {
        Err(bad(format!("{flag} must be normalized 0.0..=1.0, got {v}")))
    }
}

impl Cli {
    pub fn parse(args: impl Iterator<Item = String>) -> io::Result<Cli> {
        let mut cli = Cli {
            mode: None,
            device: None,
            lvl: None,
            upload_every: 4,
            alternate_xy: false,
            tx_event: false,
            encode: EncodePolicy::AxisCardinals,
            osc: false,
            assist_pair: None,
            assist_auto: false,
            engine_vib: None,
            torque_lock: None,
            grind_preempt: None,
            mount_shift: None,
            preset_dir: PRESET_DIR.to_string(),
            lead_ms: None,
            no_friction: false,
            debug_every: 0,
            tele_log_every: 0,
        };
        let mut args = args.peekable();
        while let Some(a) = args.next() {
            let flag = a.as_str();
            match flag {
                "--mode" | "-m" => {
                    let s: String = value(flag, &mut args)?;
                    cli.mode = Some(Mode::from_slug(&s).ok_or_else(|| {
                        let valid: Vec<&str> = Mode::ALL.iter().map(|m| m.slug()).collect();
                        bad(format!(
                            "--mode: unknown mode {s:?}, valid: {}",
                            valid.join(", ")
                        ))
                    })?);
                }
                "--device" | "-d" => {
                    let s: String = value(flag, &mut args)?;
                    cli.device = Some(syncro_common::usb_id::parse(&s).ok_or_else(|| {
                        bad(format!(
                            "{flag}: want VID:PID in hex (e.g. 346e:1000), got {s:?}"
                        ))
                    })?);
                }
                "--lvl" => cli.lvl = Some(unit_range(flag, value(flag, &mut args)?)?),
                "--upload-every" => cli.upload_every = value::<u32>(flag, &mut args)?.max(1),
                "--alternate-xy" => cli.alternate_xy = true,
                "--tx" => {
                    cli.tx_event = match value::<String>(flag, &mut args)?.as_str() {
                        "fixed" => false,
                        "event" => true,
                        s => return Err(bad(format!("--tx: want fixed|event, got {s:?}"))),
                    }
                }
                // FF_CONSTANT shape, xy = two cardinal constants,
                // vector = one rotating direction+level
                "--encode" => {
                    cli.encode = match value::<String>(flag, &mut args)?.as_str() {
                        "xy" => EncodePolicy::AxisCardinals,
                        "vector" => EncodePolicy::Vector,
                        s => return Err(bad(format!("--encode: want xy|vector, got {s:?}"))),
                    }
                }
                "--osc" => cli.osc = true,
                "--assist" => {
                    let s: String = value(flag, &mut args)?;
                    cli.assist_pair = Some(
                        s.split_once(',')
                            .and_then(|(f, t)| {
                                Some((f.trim().parse().ok()?, t.trim().parse().ok()?))
                            })
                            .ok_or_else(|| {
                                bad(format!(
                                    "--assist wants FROM,TO gears (e.g. --assist 2,3), got {s:?}"
                                ))
                            })?,
                    );
                }
                "--assist-auto" => cli.assist_auto = true,
                "--engine-vib" => {
                    let v = opt_value(&mut args).unwrap_or(2048.0 / 32767.0);
                    cli.engine_vib = Some(unit_range(flag, v)?);
                }
                "--torque-lock" => cli.torque_lock = Some(opt_value(&mut args).unwrap_or(1.0)),
                "--grind-preempt" => cli.grind_preempt = Some(opt_value(&mut args).unwrap_or(0.02)),
                "--mount-shift" => cli.mount_shift = Some(opt_value(&mut args).unwrap_or(0.2)),
                "--preset-dir" => cli.preset_dir = value(flag, &mut args)?,
                "--lead" => cli.lead_ms = Some(value(flag, &mut args)?),
                "--no-friction" => cli.no_friction = true,
                "--debug" => cli.debug_every = opt_value::<u32>(&mut args).unwrap_or(100).max(1),
                "--tele-log" => {
                    cli.tele_log_every = opt_value::<u32>(&mut args).unwrap_or(100).max(1)
                }
                _ => return Err(bad(format!("unknown arg: {a}"))),
            }
        }
        Ok(cli)
    }

    /// Apply overrides onto the recalled or factory config
    pub fn apply(&self, c: &mut ChannelConfig) {
        if self.osc {
            c.osc.enabled = true;
        }
        if self.no_friction {
            let count = c.channel.count;
            for lane in &mut c.channel.lanes[..count] {
                lane.hw.friction = 0.0;
            }
        }
        if let Some(ms) = self.lead_ms {
            c.torque_lead = Duration::from_millis(ms);
        }
        if let Some((from, to)) = self.assist_pair {
            c.assist_from = from;
            c.assist_to = to;
        }
        // Assist flags only enable, never disable a recalled setting
        if self.assist_auto || self.assist_pair.is_some() {
            c.assist_enabled = true;
        }
        if let Some(mag) = self.engine_vib {
            c.engine_vib_magnitude = mag;
        }
        if let Some(gain) = self.torque_lock {
            c.torque_lock_gain = gain;
        }
        if let Some(margin) = self.grind_preempt {
            c.grind_preempt = margin;
        }
        if let Some(offset) = self.mount_shift {
            c.mount_shift = offset;
        }
        if let Some(level) = self.lvl {
            c.ff_level = level;
        }
    }

    /// Startup lines for the overrides in effect
    pub fn log(&self) {
        if self.no_friction {
            eprintln!("cogboxd: --no-friction on (hardware FF_FRICTION zeroed - stick-slip test)");
        }
        if let Some((f, t)) = self.assist_pair {
            eprintln!("cogboxd: shift-assist ON (forced pair {f}->{t}, bypasses telemetry)");
        } else if self.assist_auto {
            eprintln!("cogboxd: shift-assist ON (auto: telemetry ballistic window)");
        }
        if let Some(mag) = self.engine_vib {
            eprintln!("cogboxd: engine-vib ON (magnitude {mag}, param 0x020B live-tunable)");
        }
        let torque_lock = self.torque_lock.unwrap_or(1.0);
        if torque_lock > 0.0 {
            eprintln!("cogboxd: torque-lock ON (gain {torque_lock}, param 0x020C live-tunable)");
        } else {
            eprintln!("cogboxd: torque-lock OFF");
        }
        if let Some(margin) = self.grind_preempt {
            eprintln!("cogboxd: grind-preempt ON (margin {margin}, param 0x020E live-tunable)");
        }
        if let Some(offset) = self.mount_shift {
            eprintln!("cogboxd: mount-shift ON (offset {offset}, param 0x0211 live-tunable)");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(s: &str) -> io::Result<Cli> {
        Cli::parse(s.split_whitespace().map(String::from))
    }

    #[test]
    fn rejects() {
        for s in [
            "--bogus",
            "--damper 5",
            "--lvl",
            "--lvl 1.5",
            "--lvl x",
            "--mode nope",
            "--tx sometimes",
            "--encode polar",
            "--assist 2",
            "--engine-vib 2.0",
            "--debug x",
            "--device /dev/input/event2",
        ] {
            assert!(parse(s).is_err(), "{s}");
        }
    }

    #[test]
    fn optional_values() {
        let c = parse("--engine-vib --osc --debug --torque-lock 0.5 --tele-log 1").unwrap();
        assert_eq!(c.engine_vib, Some(2048.0 / 32767.0));
        assert!(c.osc);
        assert_eq!(c.debug_every, 100);
        assert_eq!(c.torque_lock, Some(0.5));
        assert_eq!(c.tele_log_every, 1);
    }

    #[test]
    fn apply_overrides() {
        let c = parse("-m Truck --lvl 0.2 --assist 2,3 --lead 4 --upload-every 0 -d 346e:1000")
            .unwrap();
        assert_eq!(c.mode, Some(Mode::Truck));
        assert_eq!(c.device, Some((0x346e, 0x1000)));
        assert_eq!(c.upload_every, 1);
        let mut cfg = ChannelConfig::default();
        c.apply(&mut cfg);
        assert_eq!(cfg.ff_level, 0.2);
        assert_eq!((cfg.assist_from, cfg.assist_to), (2, 3));
        assert!(cfg.assist_enabled);
        assert_eq!(cfg.torque_lead, Duration::from_millis(4));
    }
}

//! XFER session logic over spool dir; no HID IO
//!
//! `main` feeds OUT reports to [`Daemon::on_report`], calls [`Daemon::tick`]
//! every loop, writes [`Daemon::outbox`] to hid/xfer in order.
//!
//! Policy:
//! * One session at a time. Single USB host: new sid = old one abandoned,
//!   preempt it. Preempted or stalled push keeps its partial for resume.
//! * Repeat OPEN (same sid and fields) re-sends stored reply; once finished,
//!   stored reply + DONE. Reused sid with different fields opens new session.
//! * Push gets its final name only after length + CRC verify, before DONE(Ok).
//! * sid 0 reserved for LIST/INFO/CMD
//! * Uploaded firmware `*.raucb` installed by `xferd-install.service`,
//!   `Busy` reported during install rejects further pushes
//! * One CMD at a time, one allowlisted program per op ([`OPS`])
//! * CMD retransmit within TTL gets stored reply, no rerun

use std::collections::VecDeque;
use std::fs::{self, File, OpenOptions};
use std::io;
use std::os::unix::fs::FileExt;
use std::path::PathBuf;

use syncro_protocol::xfer::{
    Receiver, ReceiverEvent, Sender, SenderAction, SenderEvent, XFER_ACK, XFER_CMD,
    XFER_CMD_DEV_OFF, XFER_CMD_DEV_ON, XFER_CMD_LOADER_NAME, XFER_CMD_PROV_ATTEST,
    XFER_CMD_PROV_CLOSE, XFER_CMD_PROV_DEVICEID_PUBKEY, XFER_CMD_PROV_DEVICEID_WRITE,
    XFER_CMD_PROV_FUSE_PKHTH, XFER_CMD_PROV_LOADER, XFER_CMD_PROV_PKHTH, XFER_CMD_PROV_RECOVERY,
    XFER_CMD_PROV_SIGN, XFER_CMD_PROV_SIGN_FSBL, XFER_CMD_PROV_VERIFY, XFER_CMD_RECOVERY_NAME,
    XFER_CMD_SIGN_FSBL_NAME, XFER_CMD_STATUS, XFER_DATA, XFER_DATA_MAX, XFER_DONE, XFER_INFO,
    XFER_LIST, XFER_OPEN, XFER_REPORT_LEN, XferCmdReq, XferConfig, XferDataRef, XferDir, XferDone,
    XferInfoReq, XferKind, XferListReq, XferOpen, XferStatus, cmd_reply, info_reply, list_error,
    list_reply, valid_xfer_name,
};

use crate::{info, install, spool};

/// Push OPEN `flags` bit, install a bundle older than the booted slot
/// (`DBL_ALLOW_DOWNGRADE=1`)
// TODO: syncro-protocol to provide this name in the future
pub const XFER_FLAG_ALLOW_DOWNGRADE: u8 = 1 << 1;

pub type Report = [u8; XFER_REPORT_LEN];

/// Overflow evicts oldest; ACKs are cumulative, host retries requests
const OUTBOX_MAX: usize = 64;
/// Pull data generated only below this depth; slow IN pipe back-pressures
const OUTBOX_DATA_DEPTH: usize = 2;
/// Programs [`OPS`] may run
const PROG_DEVFLAG: &str = "syncro-devflag";
const PROG_PROVISION: &str = "dbl-provision";
const PROG_TEE: &str = "dbl-tee";
/// Finished session answers probes for `stall_ms * FINISHED_TTL_STALLS`.
/// Probing host gives up after `stall_ms`; older match is a sid collision
/// (app restart) and must open, not get stale DONE
const FINISHED_TTL_STALLS: u32 = 2;

/// Repeat-OPEN identity; reply-only fields cleared
fn req_key(r: &XferOpen) -> XferOpen {
    XferOpen {
        status: XferStatus::Ok,
        credit: 0,
        ..*r
    }
}

pub struct Config {
    pub spool: PathBuf,
    pub boot_state: PathBuf,
    pub os_release: PathBuf,
    /// App identity installed at the fixed path by rootfs overlay or sysext
    pub app_release: PathBuf,
    pub xfer: XferConfig,
    /// Free bytes a push must leave on spool fs
    pub reserve: u64,
    /// Log dup/gap DATA counts per push
    pub link_stats: bool,
    /// Install state shared with `xferd-install`
    pub run_dir: PathBuf,
}

impl Config {
    pub fn device(spool: PathBuf) -> Config {
        Config {
            spool,
            boot_state: "/run/boot-state".into(),
            os_release: "/etc/os-release".into(),
            app_release: "/usr/lib/syncro/app-release".into(),
            xfer: XferConfig::default(),
            reserve: 8 << 20,
            link_stats: false,
            run_dir: install::RUN_DIR.into(),
        }
    }
}

/// What the host argument becomes in argv
#[derive(Clone, Copy)]
enum Arg {
    /// Ignored
    None,
    /// Ignored, argv gets the Log spool path of this name
    Log(&'static str),
    Hex,
    /// Name of a pushed Raw file, argv gets its spool path
    Raw,
    /// Name of a pushed Raw file, argv gets its spool path, then the Log
    /// spool path of this name
    RawToLog(&'static str),
}

/// op, program, subcommand, host argument, reply cached
type Op = (u8, &'static str, &'static str, Arg, bool);

/// CMD allowlist: host sends op, programs validate their own input
#[rustfmt::skip]
const OPS: &[Op] = &[
    (XFER_CMD_STATUS,               PROG_DEVFLAG,   "status",          Arg::None,                             false),
    (XFER_CMD_DEV_ON,               PROG_DEVFLAG,   "on",              Arg::None,                             true),
    (XFER_CMD_DEV_OFF,              PROG_DEVFLAG,   "off",             Arg::None,                             true),
    (XFER_CMD_PROV_LOADER,          PROG_PROVISION, "loader",          Arg::Log(XFER_CMD_LOADER_NAME),        true),
    (XFER_CMD_PROV_SIGN,            PROG_PROVISION, "sign",            Arg::None,                             true),
    (XFER_CMD_PROV_DEVICEID_PUBKEY, PROG_PROVISION, "deviceid-pubkey", Arg::None,                             false),
    (XFER_CMD_PROV_RECOVERY,        PROG_PROVISION, "recovery-pack",   Arg::Log(XFER_CMD_RECOVERY_NAME),      true),
    (XFER_CMD_PROV_PKHTH,           PROG_PROVISION, "pkhth",           Arg::None,                             false),
    (XFER_CMD_PROV_FUSE_PKHTH,      PROG_PROVISION, "fuse-pkhth",      Arg::Hex,                              true),
    (XFER_CMD_PROV_VERIFY,          PROG_PROVISION, "verify",          Arg::None,                             true),
    (XFER_CMD_PROV_CLOSE,           PROG_PROVISION, "close",           Arg::Hex,                              true),
    (XFER_CMD_PROV_ATTEST,          PROG_TEE,       "attest",          Arg::Hex,                              false),
    (XFER_CMD_PROV_DEVICEID_WRITE,  PROG_PROVISION, "deviceid-write",  Arg::Raw,                              true),
    (XFER_CMD_PROV_SIGN_FSBL,       PROG_PROVISION, "sign-fsbl",       Arg::RawToLog(XFER_CMD_SIGN_FSBL_NAME), false),
];

fn op_spec(op: u8) -> Option<&'static Op> {
    OPS.iter().find(|o| o.0 == op)
}

/// CMD argv for `main` worker thread
pub struct CmdJob {
    pub prog: &'static str,
    pub args: Vec<String>,
}

/// CMD queued or running, until [`Daemon::cmd_done`]
struct Cmd {
    op: u8,
    arg: Vec<u8>,
    /// Set until [`Daemon::take_cmd`]
    job: Option<CmdJob>,
}

struct Active {
    /// Request key
    req: XferOpen,
    reply: Report,
    /// Last host report; stall timer
    last_rx: u32,
    io: Io,
}

enum Io {
    Push(Box<Push>),
    Pull(Box<Pull>),
}

struct Push {
    name: String,
    rx: Receiver,
    file: File,
    /// (dup, gap): DATA behind receiver (lost ACK) / ahead (lost report)
    link: Option<(u32, u32)>,
}

struct Pull {
    tx: Sender,
    file: File,
}

/// Interrupted push kept for `XFER_FLAG_RESUME`
#[derive(Clone, PartialEq, Eq)]
struct Partial {
    kind: XferKind,
    name: String,
    total_len: u32,
    crc32: u32,
}

impl Partial {
    /// Identity of an interrupted transfer as described by its OPEN
    fn of(req: &XferOpen, name: &str) -> Partial {
        Partial {
            kind: req.kind,
            name: name.to_string(),
            total_len: req.total_len,
            crc32: req.crc32,
        }
    }
}

/// Last finished session; one host, only latest can be probed
struct Finished {
    req: XferOpen,
    /// Re-sent before DONE; Handshake host ignores bare DONE
    reply: Report,
    status: XferStatus,
    at: u32,
}

pub struct Daemon {
    cfg: Config,
    session: Option<Active>,
    partial: Option<Partial>,
    last: Option<Finished>,
    outbox: VecDeque<Report>,
    /// Latest on_report / tick clock
    now: u32,
    cmd: Option<Cmd>,
    /// Last finished CMD (op, arg, reply, at)
    cmd_last: Option<(u8, Vec<u8>, Report, u32)>,
}

impl Daemon {
    pub fn new(cfg: Config) -> io::Result<Daemon> {
        spool::prepare(&cfg.spool)?;
        Ok(Daemon {
            cfg,
            session: None,
            partial: None,
            last: None,
            outbox: VecDeque::new(),
            now: 0,
            cmd: None,
            cmd_last: None,
        })
    }

    /// hid/xfer IN reports, oldest first; pop after successful write
    pub fn outbox(&mut self) -> &mut VecDeque<Report> {
        &mut self.outbox
    }

    /// Session or CMD active: poll at ~1 ms
    pub fn busy(&self) -> bool {
        self.session.is_some() || self.cmd.is_some()
    }

    fn send(&mut self, r: Report) {
        if self.outbox.len() >= OUTBOX_MAX {
            self.outbox.pop_front();
            eprintln!("xferd: outbox full, dropped oldest report");
        }
        self.outbox.push_back(r);
    }

    fn send_done(&mut self, sid: u8, status: XferStatus) {
        self.send(XferDone { sid, status }.encode());
    }

    fn remember(&mut self, req: XferOpen, reply: Report, status: XferStatus) {
        self.last = Some(Finished {
            req,
            reply,
            status,
            at: self.now,
        });
    }

    /// `last` within probe TTL
    fn live_finished(&self) -> Option<&Finished> {
        let f = self.last.as_ref()?;
        let ttl = self.cfg.xfer.stall_ms.saturating_mul(FINISHED_TTL_STALLS);
        (self.now.wrapping_sub(f.at) < ttl).then_some(f)
    }

    /// Reply + status of finished session matching `key`
    fn finished_for(&self, key: &XferOpen) -> Option<(Report, XferStatus)> {
        let f = self.live_finished()?;
        (f.req == *key).then_some((f.reply, f.status))
    }

    /// Status of finished session on `sid`; late DATA carries no fields
    fn finished_sid(&self, sid: u8) -> Option<XferStatus> {
        let f = self.live_finished()?;
        (f.req.sid == sid).then_some(f.status)
    }

    pub fn on_report(&mut self, buf: &[u8], now: u32) {
        self.now = now;
        match buf.first() {
            Some(&XFER_OPEN) => self.on_open(buf, now),
            Some(&XFER_INFO) => self.on_info(buf),
            Some(&XFER_LIST) => self.on_list(buf),
            Some(&XFER_CMD) => self.on_cmd(buf),
            Some(&XFER_DATA | &XFER_ACK | &XFER_DONE) if buf.len() > 2 => self.on_session(buf, now),
            _ => {}
        }
    }

    /// Engine timers: ACK coalescing, sender pacing, stall
    pub fn tick(&mut self, now: u32) {
        self.now = now;
        let Some(mut a) = self.session.take() else {
            return;
        };
        // Host gone. Also covers pull: outbox back-pressure starves
        // Sender::poll and its own stall timer
        if now.wrapping_sub(a.last_rx) >= self.cfg.xfer.stall_ms {
            match a.io {
                Io::Push(p) => {
                    eprintln!("xferd: push {} sid={} stalled", p.name, a.req.sid);
                    self.end_push(&a.req, a.reply, *p, XferStatus::Aborted, true);
                }
                Io::Pull(_) => {
                    eprintln!("xferd: pull sid={} stalled", a.req.sid);
                    self.send_done(a.req.sid, XferStatus::Aborted);
                    self.remember(a.req, a.reply, XferStatus::Aborted);
                }
            }
            return;
        }
        match a.io {
            Io::Push(mut p) => {
                if let Some(r) = p.rx.poll(now) {
                    self.send(r);
                }
                a.io = Io::Push(p);
                self.session = Some(a);
            }
            Io::Pull(mut p) => {
                while self.outbox.len() < OUTBOX_DATA_DEPTH {
                    match p.tx.poll(now) {
                        SenderAction::Send(r) => self.send(r),
                        SenderAction::SendData { seq, offset, len } => {
                            let mut b = [0u8; XFER_DATA_MAX];
                            let b = &mut b[..len as usize];
                            if let Err(e) = p.file.read_exact_at(b, offset as u64) {
                                eprintln!("xferd: pull read: {e}");
                                p.tx.abort();
                                continue;
                            }
                            let r = p.tx.encode_data(seq, b);
                            self.send(r);
                        }
                        SenderAction::Done(st) => {
                            self.remember(a.req, a.reply, st);
                            return;
                        }
                        SenderAction::Idle => break,
                    }
                }
                a.io = Io::Pull(p);
                self.session = Some(a);
            }
        }
    }

    fn on_session(&mut self, buf: &[u8], now: u32) {
        let sid = buf[2];
        let mut a = match self.session.take() {
            Some(a) if a.req.sid == sid => a,
            other => {
                self.session = other;
                // Late DATA for finished push: re-send DONE
                if buf[0] == XFER_DATA
                    && let Some(st) = self.finished_sid(sid)
                {
                    self.send_done(sid, st);
                }
                return;
            }
        };
        a.last_rx = now;
        match a.io {
            Io::Push(mut p) => {
                if let Some((dup, gap)) = &mut p.link
                    && let Some(d) = XferDataRef::parse(buf)
                {
                    let next = p.rx.next();
                    *dup += u32::from(d.seq < next);
                    *gap += u32::from(d.seq > next);
                }
                match p.rx.on_report(buf, now) {
                    ReceiverEvent::Data { offset, bytes } => {
                        if let Err(e) = p.file.write_all_at(bytes, offset as u64) {
                            eprintln!("xferd: push write: {e}");
                            self.end_push(&a.req, a.reply, *p, XferStatus::Io, true);
                            return;
                        }
                    }
                    ReceiverEvent::Reply(r) => self.send(r),
                    ReceiverEvent::Done { status, reply } => {
                        // Peer DONE (reply None) is a cancel; file
                        // unverified, never finalize
                        let st = if reply.is_some() {
                            status
                        } else {
                            XferStatus::Aborted
                        };
                        self.end_push(&a.req, a.reply, *p, st, reply.is_some());
                        return;
                    }
                    ReceiverEvent::Ignored => {}
                }
                // Last byte verified: finalize before DONE goes out
                if let Some(st) = p.rx.status() {
                    self.end_push(&a.req, a.reply, *p, st, true);
                    return;
                }
                a.io = Io::Push(p);
                self.session = Some(a);
            }
            Io::Pull(mut p) => {
                if let SenderEvent::Done(st) = p.tx.on_report(buf, now) {
                    self.remember(a.req, a.reply, st);
                    return;
                }
                a.io = Io::Pull(p);
                self.session = Some(a);
            }
        }
    }

    /// Close a push: expose on Ok, keep partial on Aborted, else delete
    fn end_push(
        &mut self,
        req: &XferOpen,
        reply: Report,
        p: Push,
        status: XferStatus,
        send_done: bool,
    ) {
        let part = spool::part_path(&self.cfg.spool, req.kind, &p.name);
        let fin = spool::final_path(&self.cfg.spool, req.kind, &p.name);
        let held = p.file.metadata().map_or(0, |m| m.len());
        drop(p.file);
        let stats = p
            .link
            .map_or(String::new(), |(dup, gap)| format!(" dup={dup} gap={gap}"));
        let status = match status {
            // Flag before rename, rename triggers xferd-install
            XferStatus::Ok => match self
                .downgrade_flag(req, &p.name)
                .and_then(|()| fs::rename(&part, &fin))
            {
                Ok(()) => {
                    eprintln!("xferd: received {} sid={}{stats}", fin.display(), req.sid);
                    XferStatus::Ok
                }
                Err(e) => {
                    eprintln!("xferd: finalize {}: {e}", fin.display());
                    let _ = fs::remove_file(&part);
                    XferStatus::Io
                }
            },
            XferStatus::Aborted => {
                eprintln!(
                    "xferd: push {} sid={} aborted, partial kept at {held} B{stats}",
                    p.name, req.sid
                );
                self.partial = Some(Partial::of(req, &p.name));
                XferStatus::Aborted
            }
            other => {
                eprintln!(
                    "xferd: push {} sid={} failed: {}{stats}",
                    p.name,
                    req.sid,
                    other.name()
                );
                let _ = fs::remove_file(&part);
                other
            }
        };
        if send_done {
            self.send_done(req.sid, status);
        }
        self.remember(*req, reply, status);
    }

    /// Drop active session without notifying host
    fn preempt(&mut self) {
        match self.session.take() {
            Some(Active {
                req,
                reply,
                io: Io::Push(p),
                ..
            }) => self.end_push(&req, reply, *p, XferStatus::Aborted, false),
            Some(a) => self.remember(a.req, a.reply, XferStatus::Aborted), // Io::Pull
            None => {}
        }
    }

    fn on_open(&mut self, buf: &[u8], now: u32) {
        let Some(req) = XferOpen::parse(buf) else {
            return;
        };
        let key = req_key(&req);
        if let Some(a) = &self.session
            && a.req == key
        {
            let r = a.reply;
            self.send(r);
            return;
        }
        // Aborted: no host awaits its DONE; same request is a resume, opens below
        if let Some((reply, st)) = self.finished_for(&key)
            && st != XferStatus::Aborted
        {
            eprintln!("xferd: repeat OPEN sid={} -> DONE({})", req.sid, st.name());
            self.send(reply);
            self.send_done(req.sid, st);
            return;
        }
        // Validate before preempt; bad OPEN must not kill live session.
        // Push resource checks come after: preempted push becomes the
        // partial this OPEN may resume
        let push = req.dir == XferDir::Push;
        let res = match Self::check_name(&req) {
            Err(st) => Err(st),
            Ok(_) if push && install::locked(&self.cfg.run_dir) => Err(XferStatus::Busy),
            Ok(name) if push => {
                self.preempt();
                self.open_push(&req, name, now)
            }
            Ok(name) => match self.prepare_pull(&req, &name) {
                Err(st) => Err(st),
                Ok((file, total_len, crc)) => {
                    self.preempt();
                    self.open_pull(&req, file, total_len, crc, now);
                    Ok(())
                }
            },
        };
        if let Err(st) = res {
            let reply = XferOpen {
                status: st,
                credit: 0,
                ..req
            };
            self.send(reply.encode());
        }
    }

    fn check_name(req: &XferOpen) -> Result<String, XferStatus> {
        if req.sid == 0 {
            return Err(XferStatus::BadRequest);
        }
        let name = req.name_bytes();
        if !valid_xfer_name(name) {
            return Err(XferStatus::BadName);
        }
        // valid_xfer_name admits ASCII only
        Ok(String::from_utf8_lossy(name).into_owned())
    }

    fn open_push(&mut self, req: &XferOpen, name: String, now: u32) -> Result<(), XferStatus> {
        let ident = Partial::of(req, &name);
        let part = spool::part_path(&self.cfg.spool, req.kind, &name);
        // At most one partial; not resumed now = dropped
        let resume_from = match self.partial.take() {
            Some(old)
                if old == ident && req.flags & syncro_protocol::xfer::XFER_FLAG_RESUME != 0 =>
            {
                match File::open(&part).and_then(|f| spool::crc_file(&f)) {
                    Ok((len, crc)) if len <= req.total_len as u64 => Some((len as u32, crc)),
                    _ => None,
                }
            }
            Some(old) => {
                let _ = fs::remove_file(spool::part_path(&self.cfg.spool, old.kind, &old.name));
                None
            }
            None => None,
        };
        let offset = resume_from.map_or(0, |(o, _)| o);
        let need = (req.total_len - offset) as u64 + self.cfg.reserve;
        let free = spool::free_bytes(&spool::kind_dir(&self.cfg.spool, req.kind)).map_err(|e| {
            eprintln!("xferd: statvfs: {e}");
            XferStatus::Io
        })?;
        if need > free {
            let _ = fs::remove_file(&part);
            return Err(XferStatus::NoSpace);
        }
        let file = OpenOptions::new()
            .write(true)
            .create(true)
            .truncate(resume_from.is_none())
            .open(&part)
            .map_err(|e| {
                eprintln!("xferd: open {}: {e}", part.display());
                XferStatus::Io
            })?;
        let cfg = self.cfg.xfer;
        let rx = match resume_from {
            Some((o, crc)) => Receiver::resume(req.sid, req.total_len, req.crc32, o, crc, now, cfg),
            None => Receiver::new(req.sid, req.total_len, req.crc32, 0, now, cfg),
        };
        let reply = XferOpen {
            status: XferStatus::Ok,
            offset,
            credit: cfg.credit.max(1),
            ..*req
        }
        .encode();
        eprintln!(
            "xferd: push {name} sid={} ({} B) from {offset}",
            req.sid, req.total_len
        );
        self.send(reply);
        let key = req_key(req);
        let p = Box::new(Push {
            name,
            rx,
            file,
            link: self.cfg.link_stats.then_some((0, 0)),
        });
        // Zero-length or already-complete resume verifies at construction
        match p.rx.status() {
            Some(st) => self.end_push(&key, reply, *p, st, true),
            None => {
                self.session = Some(Active {
                    req: key,
                    reply,
                    last_rx: now,
                    io: Io::Push(p),
                });
            }
        }
        Ok(())
    }

    /// Open once, CRC same handle; replaced file can't mismatch served data
    fn prepare_pull(&self, req: &XferOpen, name: &str) -> Result<(File, u32, u32), XferStatus> {
        let path = spool::final_path(&self.cfg.spool, req.kind, name);
        let file = File::open(&path).map_err(|_| XferStatus::NotFound)?;
        let (len, crc) = spool::crc_file(&file).map_err(|_| XferStatus::Io)?;
        let total_len = u32::try_from(len).map_err(|_| XferStatus::BadRequest)?;
        if req.offset > total_len {
            return Err(XferStatus::BadRequest);
        }
        Ok((file, total_len, crc))
    }

    fn open_pull(&mut self, req: &XferOpen, file: File, total_len: u32, crc: u32, now: u32) {
        let credit = self.cfg.xfer.credit.max(1);
        let reply = XferOpen {
            status: XferStatus::Ok,
            total_len,
            crc32: crc,
            credit,
            ..*req
        }
        .encode();
        self.send(reply);
        let tx = Sender::accepted(
            req.sid,
            total_len,
            crc,
            req.offset,
            credit,
            now,
            self.cfg.xfer,
        );
        self.session = Some(Active {
            req: req_key(req),
            reply,
            last_rx: now,
            io: Io::Pull(Box::new(Pull { tx, file })),
        });
    }

    fn on_info(&mut self, buf: &[u8]) {
        let Some(req) = XferInfoReq::parse(buf) else {
            return;
        };
        let free = spool::free_bytes(&self.cfg.spool).ok();
        let blob = info::build(
            &self.cfg.boot_state,
            &self.cfg.os_release,
            &self.cfg.app_release,
            free,
            &install::info(&self.cfg.run_dir, &self.firmware_dir()),
        );
        self.send(info_reply(&req, &blob));
    }

    fn firmware_dir(&self) -> PathBuf {
        spool::kind_dir(&self.cfg.spool, XferKind::Firmware)
    }

    /// Bundle push, set/clear downgrade flag `xferd-install` consumes
    fn downgrade_flag(&self, req: &XferOpen, name: &str) -> io::Result<()> {
        if !install::is_bundle(req.kind, name) {
            return Ok(());
        }
        let allow = req.flags & XFER_FLAG_ALLOW_DOWNGRADE != 0;
        install::set_downgrade(&self.cfg.run_dir, allow)
    }

    /// Hand the queued CMD to `main`; `Busy` until [`Daemon::cmd_done`]
    pub fn take_cmd(&mut self) -> Option<CmdJob> {
        self.cmd.as_mut()?.job.take()
    }

    /// Send CMD reply; store it if op is cached. TTL starts at `now`
    pub fn cmd_done(&mut self, status: XferStatus, text: &str, now: u32) {
        let Some(Cmd { op, arg, .. }) = self.cmd.take() else {
            return;
        };
        self.now = now;
        let reply = cmd_reply(op, status, text.as_bytes());
        if op_spec(op).is_some_and(|&(.., cached)| cached) {
            self.cmd_last = Some((op, arg, reply, now));
        }
        self.send(reply);
    }

    /// Stored reply for (`op`, `arg`) within TTL
    fn cached_cmd(&self, op: u8, arg: &[u8]) -> Option<Report> {
        let (last, last_arg, reply, at) = self.cmd_last.as_ref()?;
        let ttl = self.cfg.xfer.stall_ms.saturating_mul(FINISHED_TTL_STALLS);
        (*last == op && last_arg.as_slice() == arg && self.now.wrapping_sub(*at) < ttl)
            .then_some(*reply)
    }

    fn plan_cmd(&self, op: u8, arg: &[u8]) -> Result<CmdJob, &'static str> {
        let (_, prog, sub, kind, _) = *op_spec(op).ok_or("unsupported")?;
        let path = |kind, name: &str| {
            spool::final_path(&self.cfg.spool, kind, name)
                .to_string_lossy()
                .into_owned()
        };
        let mut args = vec![sub.to_string()];
        match kind {
            Arg::None => {}
            Arg::Log(out) => args.push(path(XferKind::Log, out)),
            Arg::Hex => args.push(arg.iter().map(|x| format!("{x:02x}")).collect()),
            // Name becomes a spool path
            Arg::Raw | Arg::RawToLog(_) if !valid_xfer_name(arg) => return Err("bad name"),
            Arg::Raw => args.push(path(XferKind::Raw, &String::from_utf8_lossy(arg))),
            Arg::RawToLog(out) => {
                args.push(path(XferKind::Raw, &String::from_utf8_lossy(arg)));
                args.push(path(XferKind::Log, out));
            }
        }
        Ok(CmdJob { prog, args })
    }

    /// CMD active: `Busy`. Stored reply: replay. Else queue for `main`
    fn on_cmd(&mut self, buf: &[u8]) {
        let Some(req) = XferCmdReq::parse(buf) else {
            return;
        };
        let op = req.op;
        if self.cmd.is_some() {
            return self.send(cmd_reply(op, XferStatus::Busy, b""));
        }
        if let Some(reply) = self.cached_cmd(op, req.arg()) {
            return self.send(reply);
        }
        match self.plan_cmd(op, req.arg()) {
            Ok(job) => {
                self.cmd = Some(Cmd {
                    op,
                    arg: req.arg().to_vec(),
                    job: Some(job),
                })
            }
            Err(why) => self.send(cmd_reply(op, XferStatus::BadRequest, why.as_bytes())),
        }
    }

    fn on_list(&mut self, buf: &[u8]) {
        let Some(req) = XferListReq::parse(buf) else {
            return;
        };
        let r = match spool::list(&self.cfg.spool, req.kind) {
            // spool::list keeps sizes <= u32::MAX
            Ok(files) => list_reply(&req, files.iter().map(|(n, sz)| (n.as_bytes(), *sz as u32))),
            Err(e) => {
                eprintln!("xferd: list: {e}");
                list_error(req.kind, XferStatus::Io)
            }
        };
        self.send(r);
    }
}

#[cfg(test)]
mod tests;

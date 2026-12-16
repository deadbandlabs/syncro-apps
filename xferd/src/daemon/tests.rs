//! Loopback of host protocol engine against in-memory Daemon

use std::fs;
use std::path::PathBuf;

use syncro_protocol::preset::crc32;
use syncro_protocol::xfer::*;
use syncro_protocol::{CRATE_VERSION, XFER_PROTO_VERSION};

use super::*;

struct Tmp(PathBuf);

impl Tmp {
    #[track_caller]
    fn new() -> Tmp {
        let loc = std::panic::Location::caller();
        let p =
            std::env::temp_dir().join(format!("xferd-test-{}-{}", loc.line(), std::process::id()));
        let _ = fs::remove_dir_all(&p);
        fs::create_dir_all(&p).unwrap();
        Tmp(p)
    }
}

impl Drop for Tmp {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn daemon(t: &Tmp) -> Daemon {
    let boot = t.0.join("boot-state");
    let osr = t.0.join("os-release");
    fs::write(
        &boot,
        "EXPECTED=abc123\nRUNNING=abc123\nBL33_STATE=OK\nROOTFS_SLOT=A\nROOTFS_STATE=OK\n",
    )
    .unwrap();
    fs::write(&osr, "NAME=\"Syncro OS\"\nVERSION_ID='1.2.3'\n# comment\n").unwrap();
    fs::write(t.0.join("app-release"), "NAME=cogbox\nVERSION=rev123\n").unwrap();
    Daemon::new(Config {
        spool: t.0.join("spool"),
        boot_state: boot,
        os_release: osr,
        app_release: t.0.join("app-release"),
        xfer: XferConfig::default(),
        reserve: 0,
        link_stats: false,
        run_dir: t.0.join("run"),
    })
    .unwrap()
}

fn mkfile(len: usize, seed: u32) -> Vec<u8> {
    let mut x = seed | 1;
    (0..len)
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            x as u8
        })
        .collect()
}

fn open_req(
    sid: u8,
    dir: XferDir,
    kind: XferKind,
    name: &str,
    src: &[u8],
    resume: bool,
) -> XferOpen {
    let mut o = XferOpen {
        sid,
        dir,
        kind,
        flags: if resume { XFER_FLAG_RESUME } else { 0 },
        total_len: src.len() as u32,
        crc32: crc32(src),
        ..XferOpen::default()
    };
    o.set_name(name.as_bytes());
    o
}

/// Host `Sender` acts once per ms, `stop_after` DATA reports simulates unplug
/// Returns (status, None if cut; OPEN reply offset; last ms)
fn push(
    d: &mut Daemon,
    open: XferOpen,
    src: &[u8],
    stop_after: Option<u32>,
    t0: u32,
) -> (Option<XferStatus>, u32, u32) {
    let mut s = Sender::open(open, t0, XferConfig::default()).expect("push open");
    let mut opened_at = 0;
    let mut data = 0u32;
    for now in t0..t0 + 120_000 {
        match s.poll(now) {
            SenderAction::Send(r) => d.on_report(&r, now),
            SenderAction::SendData { seq, offset, len } => {
                if stop_after.is_some_and(|n| data >= n) {
                    return (None, opened_at, now);
                }
                data += 1;
                let o = offset as usize;
                d.on_report(&s.encode_data(seq, &src[o..o + len as usize]), now);
            }
            SenderAction::Done(st) => return (Some(st), opened_at, now),
            SenderAction::Idle => {}
        }
        d.tick(now);
        let back: Vec<Report> = d.outbox().drain(..).collect();
        for r in back {
            if let SenderEvent::Opened { offset, .. } = s.on_report(&r, now) {
                opened_at = offset;
            }
        }
    }
    panic!("push did not finish");
}

fn ask(d: &mut Daemon, r: &Report, now: u32) -> Vec<Report> {
    d.on_report(r, now);
    d.tick(now);
    d.outbox().drain(..).collect()
}

fn spool(t: &Tmp) -> PathBuf {
    t.0.join("spool")
}

#[test]
fn push_clean_lands() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let src = mkfile(300_000, 1);
    let o = open_req(
        1,
        XferDir::Push,
        XferKind::Firmware,
        "fw.raucb",
        &src,
        false,
    );
    let (st, _, _) = push(&mut d, o, &src, None, 0);
    assert_eq!(st, Some(XferStatus::Ok));
    let p = spool(&t).join("firmware/fw.raucb");
    assert_eq!(fs::read(&p).unwrap(), src);
    assert!(!spool(&t).join("firmware/.fw.raucb.part").exists());
    assert!(!d.busy());
}

#[test]
fn push_crc_discard() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let src = mkfile(5000, 3);
    let mut o = open_req(4, XferDir::Push, XferKind::Raw, "bad.bin", &src, false);
    o.crc32 ^= 1;
    let (st, _, _) = push(&mut d, o, &src, None, 0);
    assert_eq!(st, Some(XferStatus::CrcMismatch));
    assert!(!spool(&t).join("raw/bad.bin").exists());
    assert!(!spool(&t).join("raw/.bad.bin.part").exists());
}

#[test]
fn push_resume() {
    // unplug, stall drops session, new sid resumes
    // abort, DONE(Aborted), then same sid and request inside probe TTL resumes
    for row in ["unplug", "abort"] {
        let t = Tmp::new();
        let mut d = daemon(&t);
        let src = mkfile(100_000, 4);
        let first = open_req(5, XferDir::Push, XferKind::Firmware, "fw.raucb", &src, true);
        let (st, _, cut) = push(&mut d, first, &src, Some(40), 0);
        assert_eq!(st, None, "{row}: cut");
        let (second, start) = if row == "unplug" {
            for now in cut..cut + 3500 {
                d.tick(now);
            }
            assert!(!d.busy(), "{row}: stalled out");
            assert!(
                spool(&t).join("firmware/.fw.raucb.part").exists(),
                "{row}: partial kept"
            );
            (
                open_req(6, XferDir::Push, XferKind::Firmware, "fw.raucb", &src, true),
                cut + 4000,
            )
        } else {
            let done = XferDone {
                sid: 5,
                status: XferStatus::Aborted,
            };
            d.on_report(&done.encode(), cut);
            assert!(!d.busy(), "{row}: aborted");
            (first, cut + 10)
        };
        d.outbox().clear();
        let (st, at, _) = push(&mut d, second, &src, None, start);
        assert_eq!(st, Some(XferStatus::Ok), "{row}");
        assert!(at > 0 && at < src.len() as u32, "{row}: resumed at {at}");
        assert_eq!(
            fs::read(spool(&t).join("firmware/fw.raucb")).unwrap(),
            src,
            "{row}"
        );
    }
}

#[test]
fn push_no_resume_restarts() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let src = mkfile(50_000, 5);
    let o = open_req(7, XferDir::Push, XferKind::Raw, "a.bin", &src, false);
    let (_, _, cut) = push(&mut d, o, &src, Some(10), 0);
    let o = open_req(8, XferDir::Push, XferKind::Raw, "a.bin", &src, false);
    let (st, at, _) = push(&mut d, o, &src, None, cut + 1);
    assert_eq!(st, Some(XferStatus::Ok));
    assert_eq!(at, 0);
    assert_eq!(fs::read(spool(&t).join("raw/a.bin")).unwrap(), src);
}

#[test]
fn repeat_open_replies() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let src = mkfile(3000, 6);
    let o = open_req(9, XferDir::Push, XferKind::Raw, "r.bin", &src, false);
    let first = ask(&mut d, &o.encode(), 0);
    assert_eq!(first.len(), 1);
    let again = ask(&mut d, &o.encode(), 1);
    assert_eq!(again, first);
    assert!(d.busy());
    let (st, _, end) = push(&mut d, o, &src, None, 2);
    assert_eq!(st, Some(XferStatus::Ok));
    let r = ask(&mut d, &o.encode(), end + 1);
    assert_eq!(XferOpen::parse(&r[0]).unwrap().status, XferStatus::Ok);
    let done = XferDone::parse(&r[1]).unwrap();
    assert_eq!((done.sid, done.status), (9, XferStatus::Ok));

    let late = encode_xfer_data(9, 1, &src[XFER_DATA_MAX..]);
    let r = ask(&mut d, &late, end + 100);
    assert_eq!(
        XferDone::parse(&r[0]).unwrap().status,
        XferStatus::Ok,
        "late data"
    );
}

/// App restart resets the host sid counter, new upload repeats finished request
/// Opens past probe TTL instead of replaying DONE
#[test]
fn sid_collision_opens() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let src = mkfile(5000, 12);
    let o = open_req(1, XferDir::Push, XferKind::Firmware, "fw.raucb", &src, true);
    let (st, _, end) = push(&mut d, o, &src, None, 0);
    assert_eq!(st, Some(XferStatus::Ok));
    let ttl = XferConfig::default().stall_ms * FINISHED_TTL_STALLS;
    let r = ask(&mut d, &o.encode(), end + ttl);
    let rep = XferOpen::parse(&r[0]).expect("OPEN reply, not a stale DONE");
    assert_eq!(rep.status, XferStatus::Ok);
    assert!(rep.credit > 0);
}

#[test]
fn open_rejects() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let src = mkfile(10, 9);
    let mut o = open_req(11, XferDir::Push, XferKind::Raw, "ok", &src, false);
    o.set_name(b"../etc");
    let r = XferOpen::parse(&ask(&mut d, &o.encode(), 0)[0]).unwrap();
    assert_eq!(r.status, XferStatus::BadName);
    let o = open_req(0, XferDir::Push, XferKind::Raw, "ok", &src, false);
    let r = XferOpen::parse(&ask(&mut d, &o.encode(), 1)[0]).unwrap();
    assert_eq!(r.status, XferStatus::BadRequest);
    // Reserve forces shortfall
    d.cfg.reserve = u64::MAX / 2;
    let o = open_req(12, XferDir::Push, XferKind::Raw, "huge", &src, false);
    let r = XferOpen::parse(&ask(&mut d, &o.encode(), 2)[0]).unwrap();
    assert_eq!(r.status, XferStatus::NoSpace);
    assert!(!d.busy());
}

#[test]
fn info_blob() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let r = ask(&mut d, &XferInfoReq { offset: 0 }.encode(), 0);
    let c = XferInfoChunk::parse(&r[0]).unwrap();
    assert_eq!(c.status, XferStatus::Ok);
    assert!(!c.more);
    let text = std::str::from_utf8(c.text).unwrap();
    for k in [
        "ROOTFS_SLOT=A",
        "BL33_STATE=OK",
        "NAME=Syncro OS",   // double quotes stripped
        "VERSION_ID=1.2.3", // single quotes stripped
    ] {
        assert!(text.contains(k), "{k} missing in {text}");
    }
    assert!(!text.contains("comment"));
    for line in [
        format!("XFERD_VERSION={}\n", env!("CARGO_PKG_VERSION")),
        format!("XFER_PROTO_VERSION={XFER_PROTO_VERSION}\n"),
        format!("PROTO_CRATE_VERSION={CRATE_VERSION}\n"),
    ] {
        assert!(text.contains(&line), "{line} missing in {text}");
    }
    // PROTO_VERSION belongs to cogboxd
    assert!(!text.lines().any(|l| l.starts_with("PROTO_VERSION=")));
}

#[test]
fn list_hides_partials() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let dir = spool(&t).join("log");
    fs::write(dir.join("a.log"), b"abc").unwrap();
    fs::write(dir.join(".x.part"), b"zz").unwrap();
    fs::write(dir.join("bad name"), b"zz").unwrap();
    let r = ask(&mut d, &ListFetch::new(XferKind::Log).request(), 0);
    let rep = XferListReply::parse(&r[0]).unwrap();
    assert_eq!(rep.status, XferStatus::Ok);
    assert!(!rep.more);
    let e = rep.entries();
    assert_eq!(e.len(), 1);
    assert_eq!((e[0].name_bytes(), e[0].size), (&b"a.log"[..], 3));
}

fn pull_open(sid: u8, kind: XferKind, name: &str) -> XferOpen {
    let mut o = XferOpen {
        sid,
        dir: XferDir::Pull,
        kind,
        ..XferOpen::default()
    };
    o.set_name(name.as_bytes());
    o
}

fn pull(d: &mut Daemon, sid: u8, kind: XferKind, name: &str) -> (XferStatus, Vec<u8>) {
    let o = pull_open(sid, kind, name);
    let cfg = XferConfig::default();
    let mut rx: Option<Receiver> = None;
    let mut got = Vec::new();
    for now in 0..60_000u32 {
        if rx.is_none() && now % 50 == 0 {
            d.on_report(&o.encode(), now);
        }
        d.tick(now);
        let reps: Vec<Report> = d.outbox().drain(..).collect();
        let mut to_dev = Vec::new();
        for r in reps {
            match &mut rx {
                None => {
                    let rep = XferOpen::parse(&r).unwrap();
                    if rep.status != XferStatus::Ok {
                        return (rep.status, got);
                    }
                    rx = Some(Receiver::new(
                        sid,
                        rep.total_len,
                        rep.crc32,
                        rep.offset,
                        now,
                        cfg,
                    ));
                }
                Some(rx) => match rx.on_report(&r, now) {
                    ReceiverEvent::Data { bytes, .. } => got.extend_from_slice(bytes),
                    ReceiverEvent::Reply(a) => to_dev.push(a),
                    ReceiverEvent::Done { status, reply } => {
                        if let Some(a) = reply {
                            d.on_report(&a, now);
                        }
                        return (status, got);
                    }
                    ReceiverEvent::Ignored => {}
                },
            }
        }
        if let Some(rx) = &mut rx {
            if let Some(a) = rx.poll(now) {
                to_dev.push(a);
            }
            if let Some(st) = rx.status() {
                for a in to_dev {
                    d.on_report(&a, now);
                }
                return (st, got);
            }
        }
        for a in to_dev {
            d.on_report(&a, now);
        }
    }
    panic!("pull did not finish");
}

#[test]
fn pull_small_notfound() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let src = mkfile(7000, 10);
    fs::write(spool(&t).join("log/session.log"), &src).unwrap();
    let (st, got) = pull(&mut d, 20, XferKind::Log, "session.log");
    assert_eq!(st, XferStatus::Ok);
    assert_eq!(got, src);
    assert!(!d.busy());
    let (st, _) = pull(&mut d, 21, XferKind::Log, "nope.log");
    assert_eq!(st, XferStatus::NotFound);
}

/// Peer DONE mid-push cancels, DONE(Ok) does not publish unverified .part
#[test]
fn host_done_ok_no_publish() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let src = mkfile(100_000, 15);
    let o = open_req(1, XferDir::Push, XferKind::Firmware, "fw.raucb", &src, true);
    let (st, _, cut) = push(&mut d, o, &src, Some(10), 0);
    assert_eq!(st, None);
    d.on_report(
        &XferDone {
            sid: 1,
            status: XferStatus::Ok,
        }
        .encode(),
        cut,
    );
    assert!(!d.busy());
    let fin = spool(&t).join("firmware/fw.raucb");
    assert!(!fin.exists(), "partial published");
    assert!(spool(&t).join("firmware/.fw.raucb.part").exists());
    d.outbox().clear();
    let (st, at, _) = push(&mut d, o, &src, None, cut + 10);
    assert_eq!(st, Some(XferStatus::Ok));
    assert!(at > 0 && at < src.len() as u32, "resumed at {at}");
    assert_eq!(fs::read(fin).unwrap(), src);
}

/// Zero-length push with OPEN reply lost, repeat OPEN gets reply
/// Handshake ignores bare DONE
#[test]
fn zero_len_lost_open_reply() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let o = open_req(2, XferDir::Push, XferKind::Raw, "empty", &[], false);
    let _ = ask(&mut d, &o.encode(), 0);
    let (st, _, _) = push(&mut d, o, &[], None, 1);
    assert_eq!(st, Some(XferStatus::Ok));
    assert_eq!(fs::read(spool(&t).join("raw/empty")).unwrap(), b"");
}

/// Full outbox back-pressure stalls `Sender::poll` until abort
#[test]
fn pull_stall_abort() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let src = mkfile(100_000, 14);
    fs::write(spool(&t).join("log/session.log"), &src).unwrap();
    let o = pull_open(1, XferKind::Log, "session.log");
    d.on_report(&o.encode(), 0);
    assert!(d.busy());
    for now in 1..4000 {
        d.tick(now);
    }
    assert!(!d.busy());
}

/// Failed pull OPEN does not stop live push
#[test]
fn bad_pull_keeps_push() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let src = mkfile(50_000, 16);
    let o = open_req(1, XferDir::Push, XferKind::Raw, "a.bin", &src, false);
    let (st, _, cut) = push(&mut d, o, &src, Some(5), 0);
    assert_eq!(st, None);
    assert!(d.busy());
    let bad = pull_open(2, XferKind::Raw, "nope.bin");
    let r = ask(&mut d, &bad.encode(), cut);
    assert_eq!(XferOpen::parse(&r[0]).unwrap().status, XferStatus::NotFound);
    assert!(d.busy(), "live push dropped");
    let (st, _, _) = push(&mut d, o, &src, None, cut + 1);
    assert_eq!(st, Some(XferStatus::Ok));
    assert_eq!(fs::read(spool(&t).join("raw/a.bin")).unwrap(), src);
}

#[test]
fn prepare_drops_partials() {
    let t = Tmp::new();
    let d = daemon(&t);
    drop(d);
    let part = spool(&t).join("firmware/.old.part");
    fs::write(&part, b"x").unwrap();
    fs::write(spool(&t).join("firmware/keep.bin"), b"x").unwrap();
    let _d = daemon(&t);
    assert!(!part.exists());
    assert!(spool(&t).join("firmware/keep.bin").exists());
}

/// CMD request in, (status, text) replies out
fn cmd(d: &mut Daemon, req: &XferCmdReq, now: u32) -> Vec<(XferStatus, String)> {
    ask(d, &req.encode(), now)
        .iter()
        .map(|r| {
            let rep = XferCmdReply::parse(r).expect("CMD reply");
            (rep.status, String::from_utf8_lossy(rep.text).into_owned())
        })
        .collect()
}

/// Retransmit: `Busy` while active, stored reply within TTL, rerun after.
/// Different arg = new request
#[test]
fn cmd_retransmit_never_reruns() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let ttl = XferConfig::default().stall_ms * FINISHED_TTL_STALLS;
    let busy = vec![(XferStatus::Busy, String::new())];
    let fail = vec![(XferStatus::Io, "mismatch".to_string())];
    let req = XferCmdReq::with_arg(XFER_CMD_PROV_FUSE_PKHTH, &[0xab; 32]).unwrap();

    assert!(cmd(&mut d, &req, 0).is_empty(), "queued, no reply yet");
    assert_eq!(cmd(&mut d, &req, 1), busy, "retransmit while queued");
    assert!(d.take_cmd().is_some());
    assert!(d.busy(), "running CMD polls fast");
    assert_eq!(cmd(&mut d, &req, 2), busy, "retransmit while running");
    assert!(d.take_cmd().is_none(), "retransmit queued a second run");

    d.cmd_done(XferStatus::Io, "mismatch", 3);
    d.outbox().clear();
    assert_eq!(cmd(&mut d, &req, ttl + 2), fail, "stored failure replayed");
    assert!(d.take_cmd().is_none(), "stored reply queued a second run");

    // Past TTL: reruns
    assert!(cmd(&mut d, &req, ttl + 3).is_empty());
    assert!(d.take_cmd().is_some(), "reruns after the TTL");
    d.cmd_done(XferStatus::Io, "mismatch", ttl + 4);
    d.outbox().clear();

    // Within TTL, different arg: runs
    let other = XferCmdReq::with_arg(XFER_CMD_PROV_FUSE_PKHTH, &[0xcd; 32]).unwrap();
    assert!(cmd(&mut d, &other, ttl + 5).is_empty());
    assert!(d.take_cmd().is_some(), "other argument runs");
}

/// For every op taking a host file name: name outside spool rejected, no run
#[test]
fn cmd_name_stays_in_spool() {
    let t = Tmp::new();
    let mut d = daemon(&t);
    let named = OPS
        .iter()
        .filter(|o| matches!(o.3, Arg::Raw | Arg::RawToLog(_)));
    for &(op, _, sub, ..) in named {
        let req = XferCmdReq::with_arg(op, b"../x.bin").unwrap();
        assert_eq!(
            cmd(&mut d, &req, 0),
            vec![(XferStatus::BadRequest, "bad name".to_string())],
            "{sub}"
        );
        assert!(d.take_cmd().is_none(), "{sub}: bad name queued a run");
    }
}

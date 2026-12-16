use super::*;
use crate::test_support::{TempDir, binding_cfg, make_blob, open_store};

/// CI runner fsync may take multiple seconds per job
const DONE_TIMEOUT: Duration = Duration::from_secs(30);

fn wait_done(rx: &mpsc::Receiver<PersistDone>) -> PersistDone {
    let deadline = std::time::Instant::now() + DONE_TIMEOUT;
    loop {
        if let Ok(result) = rx.try_recv() {
            return result;
        }
        if std::time::Instant::now() >= deadline {
            panic!("PersistDone timeout");
        }
        thread::sleep(std::time::Duration::from_millis(10));
    }
}

/// Completion, new handle on same directory, dir guard
fn run_job(
    prep: impl FnOnce(&PresetStore),
    job: PersistJob,
) -> (PersistDone, PresetStore, TempDir) {
    let td = TempDir::new("persist_job");
    let store = open_store(&td);
    prep(&store);
    let writer = PersistWriter::spawn(store);
    assert!(writer.queue(job));
    let done = wait_done(&writer.rx_done);
    assert!(done.ok);
    let verify = open_store(&td);
    (done, verify, td)
}

#[test]
fn persist_jobs() {
    use crate::store::SlotLoad;

    let blob = make_blob(1, b"test", &[(1, 0.5), (2, 0.75)]);
    let (done, v, _td) = run_job(
        |_| {},
        PersistJob::Commit {
            slot: 2,
            blob: blob.clone(),
            seq: 0x77,
            revision: 42,
        },
    );
    assert_eq!(done.kind, PersistKind::Commit);
    assert!(done.should_ack, "commit acks");
    assert_eq!((done.slot, done.seq, done.revision), (2, 0x77, 42));
    assert_eq!(v.load(2), SlotLoad::Ok(blob), "commit");
    assert_eq!(v.load_last_slot(), Some(2), "commit selects slot");

    let (done, v, _td) = run_job(|_| {}, PersistJob::LastSlot { slot: 7 });
    assert_eq!(done.kind, PersistKind::RecallLastSlot);
    assert!(!done.should_ack, "last_slot no ack");
    assert_eq!(v.load_last_slot(), Some(7), "last_slot");

    let mut cfg = BindingConfig::default();
    cfg.roles[0] = crate::binding::RoleConfig {
        match_mode: crate::binding::MatchMode::Pinned,
        vendor: 0x1111,
        product: 0x2222,
        function: 1,
    };
    cfg.fn_inputs[0][0] = 0x019;
    cfg.fn_inputs[1][4] = 0x130;
    let (done, v, _td) = run_job(|_| {}, PersistJob::Binding(cfg));
    assert_eq!(done.kind, PersistKind::Binding);
    assert!(!done.should_ack, "binding no ack");
    assert_eq!(v.load_binding(), Some(cfg), "binding");

    let (done, v, _td) = run_job(
        |s| s.save_last_slot(7).unwrap(),
        PersistJob::ClearLast { seq: 0x31 },
    );
    assert_eq!(done.kind, PersistKind::ClearLast);
    assert!(done.should_ack, "clear_last acks");
    assert_eq!((done.slot, done.seq), (0, 0x31));
    assert_eq!(v.load_last_slot(), None, "clear_last");

    let (done, v, _td) = run_job(
        |s| {
            s.save(5, &make_blob(0, b"x", &[])).unwrap();
            s.save_last_slot(5).unwrap();
        },
        PersistJob::DeleteSlot { slot: 5, seq: 0x32 },
    );
    assert_eq!(done.kind, PersistKind::DeleteSlot);
    assert!(done.should_ack, "delete acks");
    assert_eq!((done.slot, done.seq), (5, 0x32));
    assert_eq!(v.load(5), SlotLoad::Empty, "delete_slot");
    assert_eq!(v.load_last_slot(), None, "delete clears selected");
}

#[test]
fn commit_garbage_fails() {
    let td = TempDir::new("failure");
    let store = open_store(&td);
    let writer = PersistWriter::spawn(store);

    let garbage = vec![0xABu8; 100];
    assert!(writer.queue(PersistJob::Commit {
        slot: 3,
        blob: garbage,
        seq: 0x22,
        revision: 9,
    }));

    let done = wait_done(&writer.rx_done);
    assert!(!done.ok);
    assert_eq!(done.slot, 3);
    assert_eq!(done.seq, 0x22);

    let verify = open_store(&td);
    assert_eq!(verify.load(3), crate::store::SlotLoad::Empty);
    assert_eq!(verify.load_last_slot(), None);
}

#[test]
fn drop_flush() {
    let td = TempDir::new("drop_flush");
    let store = open_store(&td);
    let blob = make_blob(0, b"x", &[]);

    {
        let writer = PersistWriter::spawn(store);
        assert!(writer.queue(PersistJob::Commit {
            slot: 5,
            blob: blob.clone(),
            seq: 0,
            revision: 0,
        }));
    }

    let verify = open_store(&td);
    assert_eq!(verify.load(5), crate::store::SlotLoad::Ok(blob));
    assert_eq!(verify.load_last_slot(), Some(5));
}

#[test]
fn absorb_coalesce_bound() {
    let mut queue = VecDeque::new();
    let mut binding = None;
    let mut overflowed = false;

    for v in 1..=5u16 {
        assert!(
            absorb(
                PersistJob::Binding(binding_cfg(v)),
                &mut queue,
                &mut binding,
                &mut overflowed,
            )
            .is_none()
        );
    }
    assert!(queue.is_empty());
    assert_eq!(binding.as_ref().unwrap().roles[0].vendor, 5);

    for slot in 0..(MAX_PENDING + 4) {
        let evicted = absorb(
            PersistJob::LastSlot { slot: slot as u8 },
            &mut queue,
            &mut binding,
            &mut overflowed,
        );
        match evicted {
            None => assert!(slot < MAX_PENDING),
            Some(PersistJob::LastSlot { slot: dropped }) => {
                assert!(slot >= MAX_PENDING);
                assert_eq!(dropped as usize, slot - MAX_PENDING);
            }
            Some(_) => panic!("evicted job kind"),
        }
    }
    assert_eq!(queue.len(), MAX_PENDING);
    assert!(overflowed);
    match queue.front().unwrap() {
        PersistJob::LastSlot { slot } => assert_eq!(*slot, 4),
        _ => panic!("head not LastSlot"),
    }
}

#[test]
fn evicted_reports_fail() {
    for job in [
        PersistJob::Commit {
            slot: 3,
            blob: Vec::new(),
            seq: 0x41,
            revision: 7,
        },
        PersistJob::ClearLast { seq: 0x42 },
        PersistJob::DeleteSlot { slot: 5, seq: 0x43 },
    ] {
        let done = job.completion(false);
        assert!(done.should_ack);
        assert!(!done.ok);
    }
    let done = PersistJob::Commit {
        slot: 3,
        blob: Vec::new(),
        seq: 0x41,
        revision: 7,
    }
    .completion(false);
    assert_eq!((done.slot, done.seq, done.revision), (3, 0x41, 7));

    let done = PersistJob::LastSlot { slot: 2 }.completion(false);
    assert_eq!(done.kind, PersistKind::RecallLastSlot);
    assert_eq!(done.slot, 2);
    assert!(!done.should_ack);
    assert!(!done.ok);

    // Bindings are never evicted, only failed saves use this completion
    let done = PersistJob::Binding(binding_cfg(1)).completion(false);
    assert_eq!(done.kind, PersistKind::Binding);
    assert!(!done.should_ack);
}

#[test]
fn overflow_acks_dropped() {
    let td = TempDir::new("overflow_ack");
    let store = open_store(&td);
    let writer = PersistWriter::spawn(store);

    let queued = MAX_PENDING + 16;
    for i in 0..queued {
        assert!(writer.queue(PersistJob::DeleteSlot {
            slot: (i % crate::store::MAX_SLOTS as usize) as u8,
            seq: i as u8,
        }));
    }

    let mut acked = 0;
    let deadline = Instant::now() + DONE_TIMEOUT;
    while acked < queued && Instant::now() < deadline {
        while let Some(done) = writer.poll_done() {
            assert!(done.should_ack);
            acked += 1;
        }
        thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(acked, queued, "acks");
}

#[test]
fn binding_burst_coalesce() {
    let td = TempDir::new("binding_burst");
    let store = open_store(&td);
    let mut writer = PersistWriter::spawn(store);

    const LAST: u16 = 64;
    for v in 1..=LAST {
        assert!(writer.queue(PersistJob::Binding(binding_cfg(v))));
    }

    // Wait on disk state
    // Without coalescing, 64 writes 250 ms apart outlast DONE_TIMEOUT
    let deadline = Instant::now() + DONE_TIMEOUT;
    let vendor = || open_store(&td).load_binding().map(|b| b.roles[0].vendor);
    while vendor() != Some(LAST) && Instant::now() < deadline {
        thread::sleep(Duration::from_millis(10));
    }
    assert_eq!(vendor(), Some(LAST), "newest binding persisted");
    let rx_done = std::mem::replace(&mut writer.rx_done, mpsc::channel().1);
    drop(writer);
    let writes = rx_done.try_iter().count();
    assert!((1..=3).contains(&writes), "writes {writes}");
}

#[test]
fn binding_retry_fail() {
    let td = TempDir::new("binding_retry");
    let store = open_store(&td);
    std::fs::remove_dir_all(&td.0).unwrap();
    let writer = PersistWriter::spawn(store);

    let start = Instant::now();
    assert!(writer.queue(PersistJob::Binding(binding_cfg(1))));

    let done = wait_done(&writer.rx_done);
    assert!(!done.ok);
    assert!(!done.should_ack);
    assert_eq!(done.kind, PersistKind::Binding);
    assert!(start.elapsed() >= BINDING_RETRY_BACKOFF * (BINDING_ATTEMPTS - 1));
}

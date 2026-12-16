use super::*;
use crate::test_support::{TempDir, binding_cfg, make_blob, open_store};

fn flip_at(path: &std::path::Path, idx: Option<usize>) {
    let mut data = std::fs::read(path).unwrap();
    let i = idx.unwrap_or(data.len() - 1);
    data[i] ^= 0xFF;
    std::fs::write(path, &data).unwrap();
}

fn flip_last(path: &std::path::Path) {
    flip_at(path, None);
}

/// Early binding checksum covers byte 6
fn flip_binding(path: &std::path::Path) {
    flip_at(path, Some(6));
}

#[test]
fn compressible_blob_stored_as_prsc() {
    let td = TempDir::new("prsc");
    let store = open_store(&td);
    let entries: Vec<(u16, f32)> = (0..40).map(|i| (i, 0.0)).collect();
    let blob = make_blob(0, b"zeros", &entries);
    assert!(!preset_compress::is_compressed(&blob));
    store.save(0, &blob).unwrap();

    let on_disk = std::fs::read(store.slot_path(0)).unwrap();
    assert!(preset_compress::is_compressed(&on_disk));
    assert!(on_disk.len() < blob.len());
    assert_eq!(store.load(0), SlotLoad::Ok(blob));
}

#[test]
fn corrupt_primary_keeps_backup() {
    let td = TempDir::new("keep_bak");
    let store = open_store(&td);
    let v1 = make_blob(0, b"v1", &[(0, 1.0)]);
    let v2 = make_blob(1, b"v2", &[(0, 2.0)]);
    let v3 = make_blob(0, b"v3", &[(0, 3.0)]);

    store.save(0, &v1).unwrap();
    store.save(0, &v2).unwrap();

    let main = store.slot_path(0);
    flip_last(&main);
    assert_eq!(store.load(0), SlotLoad::Ok(v1.clone()));

    store.save(0, &v3).unwrap();
    let bak_bytes = std::fs::read(store.bak_path(0)).unwrap();
    assert_eq!(PresetStore::decode_slot(bak_bytes), Some(v1.clone()));
    assert_eq!(store.load(0), SlotLoad::Ok(v3));

    flip_last(&main);
    assert_eq!(store.load(0), SlotLoad::Ok(v1));
}

#[test]
fn save_rejects() {
    let td = TempDir::new("rejects");
    let store = open_store(&td);

    let blob = make_blob(0, b"x", &[]);
    assert_eq!(
        store.save(32, &blob).unwrap_err().kind(),
        io::ErrorKind::InvalidInput
    );

    let garbage = vec![0xAB; 100];
    assert_eq!(
        store.save(0, &garbage).unwrap_err().kind(),
        io::ErrorKind::InvalidInput
    );

    assert!(!store.slot_path(0).exists());
}

fn slot_blob(g: u8) -> Vec<u8> {
    make_blob(g, b"v", &[(0, f32::from(g))])
}

#[test]
fn slot_recovery() {
    let (v1, v2) = (slot_blob(1), slot_blob(2));
    let load = |saves: &[&Vec<u8>], damage: &dyn Fn(&PresetStore)| {
        let td = TempDir::new("slot_rec");
        let s = open_store(&td);
        for b in saves {
            s.save(0, b).unwrap();
        }
        damage(&s);
        s.load(0)
    };
    let both = [&v1, &v2];
    let one = [&v1];

    assert_eq!(load(&both, &|_| {}), SlotLoad::Ok(v2.clone()), "ok");
    {
        let td = TempDir::new("slot_ok_files");
        let s = open_store(&td);
        s.save(0, &v1).unwrap();
        s.save(0, &v2).unwrap();
        assert!(s.bak_path(0).exists(), "second save: backup created");
        assert!(
            s.slot_path(0).exists() && !s.tmp_path(0).exists(),
            "ok: files"
        );
    }
    assert_eq!(
        load(&both, &|s| flip_last(&s.slot_path(0))),
        SlotLoad::Ok(v1.clone()),
        "primary corrupt"
    );
    // Power cut between save's two renames, primary missing
    assert_eq!(
        load(&both, &|s| std::fs::remove_file(s.slot_path(0)).unwrap()),
        SlotLoad::Ok(v1.clone()),
        "primary missing"
    );
    assert_eq!(
        load(&both, &|s| {
            flip_last(&s.slot_path(0));
            flip_last(&s.bak_path(0));
        }),
        SlotLoad::Corrupt,
        "both corrupt"
    );
    assert_eq!(
        load(&one, &|s| flip_last(&s.slot_path(0))),
        SlotLoad::Corrupt,
        "corrupt, no backup"
    );
    assert_eq!(
        load(&[], &|s| std::fs::write(s.tmp_path(0), vec![0xFF; 50])
            .unwrap()),
        SlotLoad::Empty,
        "stray tmp"
    );
    assert_eq!(load(&[], &|_| {}), SlotLoad::Empty, "empty");
}

#[test]
fn binding_recovery() {
    let (v1, v2) = (binding_cfg(1), binding_cfg(2));
    let load = |saves: &[&BindingConfig], damage: &dyn Fn(&PresetStore)| {
        let td = TempDir::new("binding_rec");
        let s = open_store(&td);
        for c in saves {
            s.save_binding(c).unwrap();
        }
        damage(&s);
        s.load_binding()
    };
    let main = |s: &PresetStore| s.dir.join("binding");
    let bak = |s: &PresetStore| s.dir.join("binding.bak");
    let both = [&v1, &v2];
    let one = [&v1];

    assert_eq!(load(&both, &|_| {}), Some(v2), "ok");
    {
        let td = TempDir::new("binding_ok_files");
        let s = open_store(&td);
        s.save_binding(&v1).unwrap();
        s.save_binding(&binding_cfg(2)).unwrap();
        assert!(bak(&s).exists(), "second save: backup created");
        assert!(
            main(&s).exists() && !s.dir.join("binding.tmp").exists(),
            "ok: files"
        );
    }
    assert_eq!(
        load(&both, &|s| flip_binding(&main(s))),
        Some(v1),
        "primary corrupt"
    );
    // Power cut between save's two renames, primary missing
    assert_eq!(
        load(&both, &|s| std::fs::remove_file(main(s)).unwrap()),
        Some(v1),
        "primary missing"
    );
    assert_eq!(
        load(&both, &|s| {
            flip_binding(&main(s));
            flip_binding(&bak(s));
        }),
        None,
        "both corrupt"
    );
    assert_eq!(
        load(&one, &|s| flip_binding(&main(s))),
        None,
        "corrupt, no backup"
    );
    assert_eq!(
        load(&[], &|s| std::fs::write(
            s.dir.join("binding.tmp"),
            vec![0xFF; 50]
        )
        .unwrap()),
        None,
        "stray tmp"
    );
    assert_eq!(load(&[], &|_| {}), None, "empty");
}

#[test]
fn last_slot_rw() {
    let td = TempDir::new("last_slot");
    let store = open_store(&td);
    assert_eq!(store.load_last_slot(), None, "unset");

    store.save_last_slot(3).unwrap();
    assert_eq!(store.load_last_slot(), Some(3));

    std::fs::write(store.dir.join("last_slot"), [3, 4]).unwrap();
    assert_eq!(store.load_last_slot(), None, "wrong length");
    std::fs::write(store.dir.join("last_slot"), [200]).unwrap();
    assert_eq!(store.load_last_slot(), None, "out of range");

    store.save_last_slot(3).unwrap();
    std::fs::write(store.dir.join("last_slot.tmp"), [9]).unwrap();
    store.clear_last_slot().unwrap();
    assert_eq!(store.load_last_slot(), None);
    assert!(!store.dir.join("last_slot.tmp").exists());
    store.clear_last_slot().unwrap();
}

#[test]
fn delete_slot_clears_files() {
    let td = TempDir::new("delete");
    let store = open_store(&td);
    store.save(4, &make_blob(0, b"first", &[])).unwrap();
    store.save(4, &make_blob(0, b"second", &[])).unwrap();
    std::fs::write(store.tmp_path(4), b"stale").unwrap();
    store.save_last_slot(4).unwrap();

    store.delete_slot(4).unwrap();
    assert_eq!(store.load(4), SlotLoad::Empty);
    assert!(!store.bak_path(4).exists());
    assert!(!store.tmp_path(4).exists());
    assert_eq!(store.load_last_slot(), None, "selected slot cleared");
    store.delete_slot(4).unwrap();

    store.save_last_slot(2).unwrap();
    store.delete_slot(3).unwrap();
    assert_eq!(store.load_last_slot(), Some(2), "other slot keeps last");
    assert_eq!(
        store.delete_slot(MAX_SLOTS).unwrap_err().kind(),
        io::ErrorKind::InvalidInput
    );
}

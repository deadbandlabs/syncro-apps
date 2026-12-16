use super::*;

fn flags(s: &PresetSelection) -> u8 {
    s.report(Mode::HPattern, 0).flags
}

#[test]
fn boot_flags() {
    let factory = PresetSelection::new(None, Some(3), true);
    let report = factory.report(Mode::Sequential, 7);
    assert_eq!(report.active_slot, 0);
    assert_eq!(report.startup_slot, 3);
    assert_eq!(report.mode, Mode::Sequential);
    assert_eq!(report.seq, 7);
    assert_eq!(
        report.flags,
        PRESET_STATE_STARTUP_VALID | PRESET_STATE_DIRTY
    );

    let recalled = PresetSelection::new(Some(3), Some(3), false);
    assert_eq!(
        flags(&recalled),
        PRESET_STATE_ACTIVE_VALID | PRESET_STATE_STARTUP_VALID
    );
}

#[test]
fn live_change_dirty() {
    let mut s = PresetSelection::new(Some(2), Some(2), false);
    s.live_changed();
    assert_ne!(flags(&s) & PRESET_STATE_DIRTY, 0);
    s.factory_selected();
    assert_eq!(flags(&s), PRESET_STATE_STARTUP_VALID);
    s.live_changed();
    assert_eq!(flags(&s), PRESET_STATE_STARTUP_VALID | PRESET_STATE_DIRTY);
}

#[test]
fn commit_cleans_exact_revision() {
    let mut s = PresetSelection::new(None, None, false);
    let revision = s.slot_applied(4, true);
    s.persist_queued();
    assert_eq!(
        flags(&s),
        PRESET_STATE_ACTIVE_VALID | PRESET_STATE_DIRTY | PRESET_STATE_PERSIST_PENDING
    );
    s.commit_done(4, revision, true);
    assert_eq!(
        flags(&s),
        PRESET_STATE_ACTIVE_VALID | PRESET_STATE_STARTUP_VALID
    );

    let revision = s.slot_applied(5, false);
    s.persist_queued();
    s.live_changed();
    s.commit_done(5, revision, true);
    assert_eq!(s.report(Mode::HPattern, 0).startup_slot, 5);
    assert_ne!(flags(&s) & PRESET_STATE_DIRTY, 0);
    assert_eq!(flags(&s) & PRESET_STATE_PERSIST_PENDING, 0);
}

#[test]
fn commit_fail_keeps_startup() {
    let mut s = PresetSelection::new(Some(1), Some(1), false);
    let revision = s.slot_applied(2, true);
    s.persist_queued();
    s.commit_done(2, revision, false);
    let report = s.report(Mode::HPattern, 0);
    assert_eq!(report.active_slot, 2);
    assert_eq!(report.startup_slot, 1);
    assert_ne!(report.flags & PRESET_STATE_DIRTY, 0);
}

#[test]
fn recall_clear_delete_persist() {
    let mut s = PresetSelection::new(None, Some(1), false);
    s.slot_recalled(2);
    s.persist_queued();
    s.recall_last_done(2, true);
    assert_eq!(s.report(Mode::HPattern, 0).startup_slot, 2);

    s.persist_queued();
    s.clear_last_done(false);
    assert_eq!(s.report(Mode::HPattern, 0).startup_slot, 2);
    s.persist_queued();
    s.clear_last_done(true);
    assert_eq!(flags(&s) & PRESET_STATE_STARTUP_VALID, 0);

    s.persist_queued();
    s.delete_done(2, true);
    let report = s.report(Mode::HPattern, 0);
    assert_eq!(report.flags & PRESET_STATE_ACTIVE_VALID, 0);
    assert_ne!(report.flags & PRESET_STATE_DIRTY, 0);
}

#[test]
fn pending_spans_jobs() {
    let mut s = PresetSelection::new(None, None, false);
    s.persist_queued();
    s.persist_queued();
    s.clear_last_done(true);
    assert_ne!(flags(&s) & PRESET_STATE_PERSIST_PENDING, 0);
    s.delete_done(9, true);
    assert_eq!(flags(&s) & PRESET_STATE_PERSIST_PENDING, 0);
}

use super::*;
use crate::desc::FEAT_CREATE_NEW;
use std::sync::LazyLock;
use std::time::Duration;

/// Fixed test epoch, effects started at t0() sampled at t0() until advanced
fn t0() -> Instant {
    static T0: LazyLock<Instant> = LazyLock::new(Instant::now);
    *T0
}

fn ms(n: u64) -> Instant {
    t0() + Duration::from_millis(n)
}

fn create(pid: &mut Pid, t: EffectType) -> u8 {
    pid.create_new(&[FEAT_CREATE_NEW, t as u8, 0, 0]);
    let bl = pid.block_load();
    assert_eq!(bl[2], LoadStatus::Success as u8, "create {t:?}");
    bl[1]
}

/// Set Effect id, block, type, duration, trigger interval, sample period,
/// delay, gain, trigger button, axes/direction enable, direction (0.01 deg)
fn set_effect(slot: u8, t: EffectType, duration: u16, gain: u8, dir: u16) -> [u8; 16] {
    let [d0, d1] = duration.to_le_bytes();
    let [a0, a1] = dir.to_le_bytes();
    [
        OUT_SET_EFFECT,
        slot,
        t as u8,
        d0,
        d1,
        0,
        0,
        0,
        0,
        0,
        0,
        gain,
        0,
        0x03,
        a0,
        a1,
    ]
}

/// Set Effect with Start Delay and Direction Enable choice
fn set_effect_ext(slot: u8, duration: u16, delay: u16, dir_enable: bool, dir: u16) -> [u8; 16] {
    let mut r = set_effect(slot, EffectType::Constant, duration, 255, dir);
    r[9..11].copy_from_slice(&delay.to_le_bytes());
    r[13] = if dir_enable { 0x03 } else { 0x01 };
    r
}

fn start(slot: u8) -> [u8; 4] {
    [OUT_EFFECT_OP, slot, 1, 1]
}

fn constant(slot: u8, mag: i16) -> [u8; 4] {
    let [m0, m1] = mag.to_le_bytes();
    [OUT_CONSTANT, slot, m0, m1]
}

fn condition(slot: u8, coeff: i16, sat: u16) -> [u8; 15] {
    let [c0, c1] = coeff.to_le_bytes();
    let [s0, s1] = sat.to_le_bytes();
    [
        OUT_CONDITION,
        slot,
        0,
        0,
        0,
        c0,
        c1,
        c0,
        c1,
        s0,
        s1,
        s0,
        s1,
        0,
        0,
    ]
}

/// Pool [19, ram pool 40 le, simultaneous 40, device managed]
#[test]
fn pool_bytes() {
    assert_eq!(Pid::pool(), [0x13, 40, 0, 40, 0x01]);
}

/// Block Load [18, block, status, free le]
#[test]
fn block_load_bytes() {
    let mut pid = Pid::default();
    assert_eq!(pid.block_load(), [0x12, 0, 3, 40, 0], "no create");
    pid.create_new(&[FEAT_CREATE_NEW, EffectType::Constant as u8, 0, 0]);
    assert_eq!(pid.block_load(), [0x12, 1, 1, 39, 0], "created");
}

#[test]
fn create_errors() {
    let error = [0, LoadStatus::Error as u8];
    let mut pid = Pid::default();
    create(&mut pid, EffectType::Sine);
    assert_eq!(pid.block_load()[1..3], error, "second GET");
    pid.create_new(&[FEAT_CREATE_NEW, 12, 0, 0]);
    assert_eq!(pid.block_load()[1..3], error, "type 12");
    pid.create_new(&[FEAT_CREATE_NEW, 0, 0, 0]);
    assert_eq!(pid.block_load()[1..3], error, "type 0");
}

#[test]
fn pool_full_then_reuse() {
    let mut pid = Pid::default();
    for i in 1..=MAX_EFFECTS {
        assert_eq!(create(&mut pid, EffectType::Constant), i);
    }
    pid.create_new(&[FEAT_CREATE_NEW, EffectType::Constant as u8, 0, 0]);
    assert_eq!(pid.block_load()[1..5], [0, LoadStatus::Full as u8, 0, 0]);
    pid.handle_out(&[OUT_BLOCK_FREE, 7], t0());
    assert_eq!(create(&mut pid, EffectType::Sine), 7);
}

#[test]
fn scale_full_range() {
    assert_eq!(level(10000), 32767);
    assert_eq!(level(-10000), -32767);
    assert_eq!(level(i16::MAX), 32767);
    // Saturation/deadband use evdev u16, full PID is 65535 not 32767
    assert_eq!(unsigned(10000), 65535);
    assert_eq!(unsigned(u16::MAX), 65535);
    // 9000 * 65535 / 36000 = 16383.75, 35999 * 65535 / 36000 = 65533.2
    assert_eq!(angle(9000), 16383);
    assert_eq!(angle(35999), 65533);
}

/// Mixed types play through the mixer, never as a wheel upload
#[test]
fn constant_start_mixed_only() {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Constant);
    pid.handle_out(
        &set_effect(s, EffectType::Constant, 0xFFFF, 255, 9000),
        t0(),
    );
    pid.handle_out(&constant(s, 5000), t0());
    assert!(pid.handle_out(&start(s), t0()).is_empty());
    assert_eq!(pid.game_constant(t0()), level(5000) as i32);
    assert_eq!(pid.wheel_effect(s), None);
}

/// Game sign passes through, per-effect gain folds in (AC gain 127 halves)
#[test]
fn constant_sign_and_gain() {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Constant);
    pid.handle_out(
        &set_effect(s, EffectType::Constant, 0xFFFF, 127, 9000),
        t0(),
    );
    pid.handle_out(&constant(s, -10000), t0());
    pid.handle_out(&start(s), t0());
    assert_eq!(pid.game_constant(t0()), -32767 * 127 / 255);
    pid.handle_out(&constant(s, 10000), t0());
    assert_eq!(pid.game_constant(t0()), 32767 * 127 / 255);
}

#[test]
fn constant_stopped_noop() {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Constant);
    pid.handle_out(&constant(s, 5000), t0());
    assert_eq!(pid.game_constant(t0()), 0);
    pid.handle_out(&start(s), t0());
    assert_ne!(pid.game_constant(t0()), 0);
    assert!(pid.handle_out(&[OUT_EFFECT_OP, s, 3, 0], t0()).is_empty());
    assert_eq!(pid.game_constant(t0()), 0);
}

/// Damper uploads with u16 saturation, gain folded into coeffs and
/// saturations, positive coeffs stay positive (negated = anti-damper on bench)
#[test]
fn damper_upload_scaled() {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Damper);
    pid.handle_out(&set_effect(s, EffectType::Damper, 0xFFFF, 127, 0), t0());
    pid.handle_out(&condition(s, 10000, 10000), t0());
    let cmds = pid.handle_out(&start(s), t0());
    let Some(Cmd::Upload { slot, effect }) = cmds.first() else {
        panic!("no upload: {cmds:?}")
    };
    assert_eq!(*slot, s);
    assert_eq!(effect.length_ms, 0, "PID infinite -> evdev 0");
    let Payload::Damper(c) = effect.payload else {
        panic!("{:?}", effect.payload)
    };
    let (k, sat) = (32767 * 127 / 255, 65535 * 127 / 255);
    assert_eq!((c.right_coeff as i32, c.left_coeff as i32), (k, k));
    assert_eq!(
        (c.right_saturation as i32, c.left_saturation as i32),
        (sat, sat)
    );
    assert_eq!(cmds[1], Cmd::Play { slot: s, loops: 1 });
}

/// Live parameter change on a playing wheel effect re-uploads in place
#[test]
fn playing_update_reuploads() {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Damper);
    pid.handle_out(&set_effect(s, EffectType::Damper, 0xFFFF, 255, 0), t0());
    assert!(pid.handle_out(&condition(s, 1000, 10000), t0()).is_empty());
    pid.handle_out(&start(s), t0());
    let cmds = pid.handle_out(&condition(s, 2000, 10000), t0());
    assert!(matches!(cmds.as_slice(), [Cmd::Upload { slot, .. }] if *slot == s));
}

/// Spring pushes back toward centre, positive deflection -> negative force
#[test]
fn spring_opposes_deflection() {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Spring);
    pid.handle_out(&set_effect(s, EffectType::Spring, 0xFFFF, 255, 0), t0());
    pid.handle_out(&condition(s, 10000, 10000), t0());
    assert!(pid.handle_out(&start(s), t0()).is_empty());
    // Positive level pushes toward -X, centring level carries deflection sign
    assert_eq!(pid.game_springs(16384, t0()), 16384);
    assert_eq!(pid.game_springs(-16384, t0()), -16384);
    assert_eq!(pid.game_springs(0, t0()), 0);
}

#[test]
fn block_free_erases_wheel_effect() {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Sine);
    assert_eq!(
        pid.handle_out(&[OUT_BLOCK_FREE, s], t0()),
        [Cmd::Erase { slot: s }]
    );
    assert_eq!(pid.free_blocks(), MAX_EFFECTS as usize);
    let c = create(&mut pid, EffectType::Constant);
    assert!(pid.handle_out(&[OUT_BLOCK_FREE, c], t0()).is_empty());
}

/// Retype erases wheel upload and stops block, same-type Set Effect does neither
#[test]
fn retype_stops_block() {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Sine);
    let cmds = pid.handle_out(&set_effect(s, EffectType::Square, 0xFFFF, 255, 0), t0());
    assert_eq!(cmds, [Cmd::Erase { slot: s }], "wheel -> wheel");
    assert!(
        pid.handle_out(&set_effect(s, EffectType::Square, 100, 255, 0), t0())
            .is_empty(),
        "same type"
    );

    let mut pid = timed(set_effect_ext(1, 0xFFFF, 0, false, 0), 1);
    let cmds = pid.handle_out(&set_effect(1, EffectType::Sine, 0xFFFF, 255, 0), t0());
    assert!(cmds.is_empty(), "mixed -> wheel: no wheel upload yet");
    assert_eq!(pid.game_constant(t0()), 0, "mixed stopped");
    assert!(
        pid.playing_wheel_effects(t0()).is_empty(),
        "stopped until Start"
    );
}

/// Reports on unallocated blocks are dropped (no auto-alloc)
#[test]
fn unallocated_block_dropped() {
    let mut pid = Pid::default();
    for slot in [0, 1, MAX_EFFECTS + 1] {
        let free = pid.handle_out(&[OUT_BLOCK_FREE, slot], t0());
        assert!(free.is_empty(), "free block {slot}");
        assert!(
            pid.handle_out(&start(slot), t0()).is_empty(),
            "start block {slot}"
        );
    }
    let s = create(&mut pid, EffectType::Sine);
    let free = pid.handle_out(&[OUT_BLOCK_FREE, s], t0());
    assert_eq!(free, [Cmd::Erase { slot: s }], "allocated");
}

#[test]
fn short_report_dropped() {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Constant);
    pid.handle_out(&start(s), t0());
    assert!(pid.handle_out(&constant(s, 5000)[..3], t0()).is_empty());
    assert_eq!(pid.game_constant(t0()), 0, "3 bytes");
    assert!(pid.handle_out(&[], t0()).is_empty());
    pid.handle_out(&constant(s, 5000), t0());
    assert_ne!(pid.game_constant(t0()), 0, "4 bytes");
}

#[test]
fn reset_frees_all() {
    let mut pid = Pid::default();
    let c = create(&mut pid, EffectType::Constant);
    let d = create(&mut pid, EffectType::Damper);
    pid.handle_out(&constant(c, 5000), t0());
    pid.handle_out(&start(c), t0());
    pid.handle_out(&[OUT_DEVICE_GAIN, 100], t0());
    let cmds = pid.handle_out(&[OUT_DEVICE_CONTROL, DeviceControl::Reset as u8], t0());
    assert_eq!(cmds[0], Cmd::StopAll);
    assert!(cmds.contains(&Cmd::Erase { slot: d }));
    assert!(!cmds.contains(&Cmd::Erase { slot: c }));
    assert_eq!(pid.free_blocks(), MAX_EFFECTS as usize);
    assert_eq!(pid.game_constant(t0()), 0);
    assert_eq!(pid.device_gain, 255);
}

#[test]
fn start_solo_stops_others() {
    let mut pid = Pid::default();
    let a = create(&mut pid, EffectType::Constant);
    let b = create(&mut pid, EffectType::Constant);
    pid.handle_out(&constant(a, 5000), t0());
    pid.handle_out(&constant(b, 2000), t0());
    pid.handle_out(&start(a), t0());
    pid.handle_out(&[OUT_EFFECT_OP, b, 2, 1], t0());
    assert_eq!(pid.game_constant(t0()), level(2000) as i32);
}

/// PID State [2, enabled bit 1, playing/index 0]
#[test]
fn state_report_bytes() {
    let mut pid = Pid::default();
    assert_eq!(pid.state_report(), [0x02, 0x02, 0x00]);
    pid.handle_out(
        &[OUT_DEVICE_CONTROL, DeviceControl::DisableActuators as u8],
        t0(),
    );
    assert_eq!(pid.state_report(), [0x02, 0x00, 0x00]);
}

/// Every GET-able ID preloaded with full length, only Block Load waits on userspace
#[test]
fn preload_covers_get_ids() {
    use crate::desc::{IN_JOY, IN_STATE, Kind, reports};
    let pre = Pid::default().preload();
    let ids: Vec<(u8, usize, bool)> = pre.iter().map(|(d, u)| (d[0], d.len(), *u)).collect();
    assert_eq!(
        ids,
        [
            (IN_JOY, 7, false),
            (IN_STATE, 3, false),
            (FEAT_CREATE_NEW, 4, false),
            (FEAT_BLOCK_LOAD, 5, true),
            (FEAT_POOL, 5, false),
        ]
    );
    let gets = reports().iter().filter(|r| r.kind != Kind::Output).count();
    assert_eq!(pre.len(), gets);
}

#[test]
fn playing_wheel_effects_skip_mixed() {
    let mut pid = Pid::default();
    let c = create(&mut pid, EffectType::Constant);
    let d = create(&mut pid, EffectType::Damper);
    let s = create(&mut pid, EffectType::Sine);
    pid.handle_out(&start(c), t0());
    pid.handle_out(&start(d), t0());
    let playing = |pid: &Pid| -> Vec<(u8, i32)> {
        pid.playing_wheel_effects(t0())
            .iter()
            .map(|(s, _, l)| (*s, *l))
            .collect()
    };
    assert_eq!(playing(&pid), [(d, 1)]);
    pid.handle_out(&[OUT_EFFECT_OP, s, 1, 3], t0());
    assert_eq!(playing(&pid), [(d, 1), (s, 3)]);
}

/// Disable Actuators gates wheel effects too, not only the mixer
#[test]
fn actuators_off_no_wheel_start() {
    let mut pid = Pid::default();
    let d = create(&mut pid, EffectType::Damper);
    pid.handle_out(
        &[OUT_DEVICE_CONTROL, DeviceControl::DisableActuators as u8],
        t0(),
    );
    assert!(pid.handle_out(&start(d), t0()).is_empty());
    assert!(pid.playing_wheel_effects(t0()).is_empty());
    pid.handle_out(
        &[OUT_DEVICE_CONTROL, DeviceControl::EnableActuators as u8],
        t0(),
    );
    assert!(matches!(pid.handle_out(&start(d), t0())[0], Cmd::Upload { slot, .. } if slot == d));
}

/// One constant at full PID magnitude, `set` applied, started with `loops` at t0
fn timed(set: [u8; 16], loops: u8) -> Pid {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Constant);
    assert_eq!(s, set[1]);
    pid.handle_out(&set, t0());
    pid.handle_out(&constant(s, 10000), t0());
    pid.handle_out(&[OUT_EFFECT_OP, s, 1, loops], t0());
    pid
}

/// Catches: finite constant held until Stop (stuck force), Start Delay
/// ignored, loops not repeating delay + duration, 0 / 0xFFFF / 255 not infinite
#[test]
fn constant_timeline() {
    // 100 ms delay, 200 ms duration, 2 loops: on 100..300 and 400..600
    let pid = timed(set_effect_ext(1, 200, 100, false, 0), 2);
    for t in [100, 299, 400, 599] {
        assert_ne!(pid.game_constant(ms(t)), 0, "on at {t} ms");
    }
    for t in [0, 99, 300, 399, 600, 10_000] {
        assert_eq!(pid.game_constant(ms(t)), 0, "off at {t} ms");
    }
    assert!(pid.mix_live(ms(350)), "between loops: still timed");
    assert!(!pid.mix_live(ms(600)), "finished: idle wake");

    for (duration, loops) in [(0, 1), (0xFFFF, 1), (200, 255)] {
        let pid = timed(set_effect_ext(1, duration, 0, false, 0), loops);
        assert_eq!(
            pid.game_constant(ms(3_600_000)),
            32767,
            "{duration} x{loops}"
        );
    }
}

/// Catches: envelope ignored on mixed constants, fade applied to infinite
/// effect (attack then infinite sustain per spec), sign lost
#[test]
fn constant_envelope() {
    let env = |s: u8| {
        let mut r = [OUT_ENVELOPE, s, 0, 0, 0, 0, 0, 0, 0, 0];
        r[2..4].copy_from_slice(&0u16.to_le_bytes()); // attack from 0
        r[4..6].copy_from_slice(&5000u16.to_le_bytes()); // fade to half
        r[6..8].copy_from_slice(&100u16.to_le_bytes());
        r[8..10].copy_from_slice(&100u16.to_le_bytes());
        r
    };
    let mut pid = timed(set_effect_ext(1, 1000, 0, false, 0), 1);
    pid.handle_out(&env(1), t0());
    pid.handle_out(&constant(1, -10000), t0());
    let at = |t| pid.game_constant(ms(t));
    assert_eq!(
        [at(0), at(50), at(100), at(500)],
        [0, -16383, -32767, -32767]
    );
    // Fade 900..1000 toward level(5000) = 16383
    assert_eq!(at(950), -(16383 + (32767 - 16383) / 2));

    let mut inf = timed(set_effect_ext(1, 0xFFFF, 0, false, 0), 1);
    inf.handle_out(&env(1), t0());
    assert_eq!(inf.game_constant(ms(50)), 16383, "attack applies");
    assert_eq!(
        inf.game_constant(ms(65_534)),
        32767,
        "no fade when infinite"
    );
}

/// Catches: direction dropped (pidff encodes sign as 90 vs 270 deg), projection
/// applied without Direction Enable, direction 0 zeroing force (games sign
/// magnitude instead, hid-fanatecff)
#[test]
fn constant_direction() {
    let x = |dir_enable, deg: u16| {
        timed(set_effect_ext(1, 0xFFFF, 0, dir_enable, deg * 100), 1).game_constant(t0())
    };
    assert_eq!(x(true, 90), 32767);
    assert_eq!(x(true, 270), -32767);
    assert_eq!(x(true, 0), 32767, "direction 0: signed magnitude on X");
    assert_eq!(x(true, 30), 16383);
    assert_eq!(x(false, 270), 32767, "no Direction Enable: magnitude on X");
}

/// Finished wheel effect not replayed on wheel reattach
#[test]
fn finished_effect_no_replay() {
    let mut pid = Pid::default();
    let s = create(&mut pid, EffectType::Sine);
    pid.handle_out(&set_effect(s, EffectType::Sine, 200, 255, 0), t0());
    pid.handle_out(&start(s), t0());
    assert_eq!(pid.playing_wheel_effects(ms(199)).len(), 1);
    assert!(pid.playing_wheel_effects(ms(200)).is_empty(), "elapsed");
}

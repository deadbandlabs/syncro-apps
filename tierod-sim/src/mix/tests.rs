use super::*;
use crate::desc::{FEAT_CREATE_NEW, OUT_CONSTANT, OUT_DEVICE_CONTROL, OUT_EFFECT_OP};
use crate::pid::{DeviceControl, EffectType};
use std::sync::LazyLock;

fn t0() -> Instant {
    static T0: LazyLock<Instant> = LazyLock::new(Instant::now);
    *T0
}

/// One playing constant at PID magnitude `mag`, gain 255
fn playing(mag: i16) -> Pid {
    let mut pid = Pid::default();
    pid.create_new(&[FEAT_CREATE_NEW, EffectType::Constant as u8, 0, 0]);
    let s = pid.block_load()[1];
    let [m0, m1] = mag.to_le_bytes();
    pid.handle_out(&[OUT_CONSTANT, s, m0, m1], t0());
    pid.handle_out(&[OUT_EFFECT_OP, s, 1, 1], t0());
    pid
}

#[test]
fn cap_clamps_both_signs() {
    let cfg = MixConfig {
        cap: 0.1,
        ..MixConfig::default()
    };
    // cap 0.1 * 32767
    assert_eq!(level(&playing(10000), 0, &cfg, t0()), 3277);
    assert_eq!(level(&playing(-10000), 0, &cfg, t0()), -3277);
    assert_eq!(level(&playing(500), 0, &cfg, t0()), 1638);
}

/// Catches: spring pushing away from centre
#[test]
fn own_spring_opposes_deflection() {
    let cfg = MixConfig {
        spring_k: 0.5,
        ..MixConfig::default()
    };
    let pid = Pid::default();
    assert_eq!(level(&pid, 10000, &cfg, t0()), 5000);
    assert_eq!(level(&pid, -10000, &cfg, t0()), -5000);
    assert_eq!(level(&pid, 0, &cfg, t0()), 0);
}

#[test]
fn actuators_off_zero() {
    let mut pid = playing(10000);
    let cfg = MixConfig {
        spring_k: 0.5,
        ..MixConfig::default()
    };
    assert_ne!(level(&pid, 1000, &cfg, t0()), 0);
    pid.handle_out(
        &[OUT_DEVICE_CONTROL, DeviceControl::DisableActuators as u8],
        t0(),
    );
    assert_eq!(level(&pid, 1000, &cfg, t0()), 0);
}

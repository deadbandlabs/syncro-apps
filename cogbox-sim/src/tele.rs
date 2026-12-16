//! Telemetry predicate and unit conversions shared by the shift paths

use syncro_protocol::Telemetry;

/// Telemetry usable this tick: engine running and not paused
pub(crate) fn live(t: Option<&Telemetry>) -> Option<&Telemetry> {
    t.filter(|t| t.running && !t.paused)
}

/// True when `t` is usable this tick (running, not paused)
pub(crate) fn is_live(t: &Telemetry) -> bool {
    live(Some(t)).is_some()
}

/// Throttle pedal `[0,1]`
pub(crate) fn throttle_frac(throttle: u8) -> f32 {
    throttle as f32 / u8::MAX as f32
}

/// Clutch pedal `[0,1]`
pub(crate) fn clutch_frac(clutch: u8) -> f32 {
    clutch as f32 / u8::MAX as f32
}

/// RPM as a fraction of redline `[0,1]`
pub(crate) fn rpm_frac(rpm_percent: u8) -> f32 {
    rpm_percent as f32 / 100.0
}

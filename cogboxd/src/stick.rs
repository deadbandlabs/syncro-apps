use std::io;

use evdev::{AbsoluteAxisCode, Device};

/// Preferred ABS axes, first two present become X/Y
pub(crate) const ABS_PREF: [AbsoluteAxisCode; 11] = [
    AbsoluteAxisCode::ABS_X,
    AbsoluteAxisCode::ABS_Y,
    AbsoluteAxisCode::ABS_Z,
    AbsoluteAxisCode::ABS_RX,
    AbsoluteAxisCode::ABS_RY,
    AbsoluteAxisCode::ABS_RZ,
    AbsoluteAxisCode::ABS_THROTTLE,
    AbsoluteAxisCode::ABS_RUDDER,
    AbsoluteAxisCode::ABS_WHEEL,
    AbsoluteAxisCode::ABS_GAS,
    AbsoluteAxisCode::ABS_BRAKE,
];

/// Pick the first two supported ABS axes from the preference for non-X/Y sticks.
pub(crate) fn pick_axes(dev: &Device) -> io::Result<(AbsoluteAxisCode, AbsoluteAxisCode)> {
    let supported = dev.supported_absolute_axes();
    let mut present = ABS_PREF
        .into_iter()
        .filter(|a| supported.is_some_and(|s| s.contains(*a)));
    match (present.next(), present.next()) {
        (Some(x), Some(y)) => Ok((x, y)),
        _ => Err(io::Error::new(
            io::ErrorKind::NotFound,
            "joystick needs at least 2 absolute axes",
        )),
    }
}

/// Open joystick and selected axes.
pub(crate) struct Stick {
    pub(crate) dev: Device,
    pub(crate) xa: AbsoluteAxisCode,
    pub(crate) ya: AbsoluteAxisCode,
}

/// Open joystick and select axes.
pub(crate) fn open(path: &str) -> io::Result<Stick> {
    let dev = Device::open(path)?;
    let (xa, ya) = pick_axes(&dev)?;
    Ok(Stick { dev, xa, ya })
}

/// One polled stick sample: normalized [-1,1] floats for sim, raw counts
/// for unambiguous debug.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct StickReading {
    pub(crate) x: f32,
    pub(crate) y: f32,
    pub(crate) raw_x: i32,
    pub(crate) raw_y: i32,
}

impl Stick {
    /// Read selected axes.
    pub(crate) fn read(&self) -> io::Result<StickReading> {
        let abs = self.dev.get_abs_state()?;
        let x = abs[self.xa.0 as usize];
        let y = abs[self.ya.0 as usize];
        Ok(StickReading {
            x: norm(x.value, x.minimum, x.maximum),
            y: norm(y.value, y.minimum, y.maximum),
            raw_x: x.value,
            raw_y: y.value,
        })
    }
}

/// Map a raw absolute-axis reading onto [-1, 1] using the axis' reported range
pub(crate) fn norm(value: i32, min: i32, max: i32) -> f32 {
    if max <= min {
        return 0.0; // degenerate / unreported range
    }
    // i64: `min + max` overflows i32 for a full-range axis
    let center = (min as i64 + max as i64) as f32 / 2.0;
    let half = (max as i64 - min as i64) as f32 / 2.0;
    ((value as f32 - center) / half).clamp(-1.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn norm_range_pm1() {
        // 8-bit and 16-bit axes reach same endpoints
        assert_eq!(norm(0, 0, 255), -1.0);
        assert_eq!(norm(255, 0, 255), 1.0);
        assert_eq!(norm(-32768, -32768, 32767), -1.0);
        assert_eq!(norm(32767, -32768, 32767), 1.0);
        assert!(norm(128, 0, 255).abs() < 0.01); // ~center
        // Degenerate and inverted ranges map to 0
        assert_eq!(norm(5, 5, 5), 0.0);
        assert_eq!(norm(5, 9, 3), 0.0);
    }
}

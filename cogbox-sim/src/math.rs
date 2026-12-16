use std::time::Duration;

/// Deterministic random in [0, 1) via SplitMix64
pub(crate) fn hash01(seed: u64) -> f32 {
    let mut z = seed.wrapping_add(0x9E3779B97F4A7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D049BB133111EB);
    z = z ^ (z >> 31);
    (z as f64 / u64::MAX as f64) as f32
}

/// Raw signed device unit as a normalized float
pub const fn s16(raw: i32) -> f32 {
    raw as f32 / 32767.0
}

/// Raw unsigned device unit as a normalized float
pub const fn u16n(raw: u32) -> f32 {
    raw as f32 / 65535.0
}

/// Half-scale saturation, default for every `*_sat` field
pub const SAT_HALF: f32 = u16n(0x7FFF);

/// 2D vector in stick-normalized space ([-1, 1], Y inverted)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    pub x: f32,
    pub y: f32,
}

impl Vec2 {
    pub const ZERO: Vec2 = Vec2 { x: 0.0, y: 0.0 };

    pub fn len(self) -> f32 {
        (self.x * self.x + self.y * self.y).sqrt()
    }

    pub fn distance(self, other: Vec2) -> f32 {
        let dx = other.x - self.x;
        let dy = other.y - self.y;
        (dx * dx + dy * dy).sqrt()
    }

    pub fn scale(self, s: f32) -> Vec2 {
        Vec2 {
            x: self.x * s,
            y: self.y * s,
        }
    }

    pub fn dot(self, o: Vec2) -> f32 {
        self.x * o.x + self.y * o.y
    }

    /// Left-hand perpendicular
    pub fn perp(self) -> Vec2 {
        Vec2 {
            x: -self.y,
            y: self.x,
        }
    }

    pub fn mid(self, o: Vec2) -> Vec2 {
        Vec2 {
            x: (self.x + o.x) * 0.5,
            y: (self.y + o.y) * 0.5,
        }
    }

    /// Per-component EMA step toward `target` at weight `a`
    pub fn lerp_to(&mut self, target: Vec2, a: f32) {
        self.x += a * (target.x - self.x);
        self.y += a * (target.y - self.y);
    }
}

impl std::ops::Add for Vec2 {
    type Output = Vec2;
    fn add(self, o: Vec2) -> Vec2 {
        Vec2 {
            x: self.x + o.x,
            y: self.y + o.y,
        }
    }
}

impl std::ops::Sub for Vec2 {
    type Output = Vec2;
    fn sub(self, o: Vec2) -> Vec2 {
        Vec2 {
            x: self.x - o.x,
            y: self.y - o.y,
        }
    }
}

/// Unit direction of segment `a->b`, falls back to `{0,1}` if degenerate/overlap
pub fn segment_dir(a: Vec2, b: Vec2) -> Vec2 {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let len = (dx * dx + dy * dy).sqrt();
    if len > 1e-6 {
        Vec2 {
            x: dx / len,
            y: dy / len,
        }
    } else {
        Vec2 { x: 0.0, y: 1.0 }
    }
}

/// EMA smoothing factor: 1-pole filter at timestep `dt`, time constant `tau`
pub(crate) fn ema_alpha(dt: f32, tau: Duration) -> f32 {
    let t = tau.as_secs_f32();
    if t <= 0.0 { 1.0 } else { dt / (t + dt) }
}

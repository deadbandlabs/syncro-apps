//! Per-lane edge distances, exponential smooth-min for C^1 corner force

pub use crate::limits::MAX_REGION_LANES;

/// Blend weights for lane edge distances smoothly between nearby lanes
/// Used at gate corners to rotate force direction continuously around radius
///
/// `w_i = exp(−(d_i−dmin)/r) / sum()`
///
/// `r > 0`: soft blend -> nearby lanes both contribute
/// `r ≤ 0`: hard pick -> only the nearest lane gets weight 1.0
///   When two lanes tie for nearest, lane 0 is resolved
///
/// Returns the index of the nearest lane
/// Infinities get weight 0 (lane is past its extent)
/// All-inf input -> `None` (all weights stay 0)
pub fn smin_weights(ds: &[f32], r: f32, w: &mut [f32; MAX_REGION_LANES]) -> Option<usize> {
    let mut nearest = None;
    let mut dmin = f32::INFINITY;
    for (i, &d) in ds.iter().enumerate() {
        w[i] = 0.0;
        if d < dmin {
            dmin = d;
            nearest = Some(i);
        }
    }
    let ni = nearest?;
    if !dmin.is_finite() {
        return None;
    }
    if r <= 0.0 {
        w[ni] = 1.0;
        return Some(ni);
    }
    let mut sum = 0.0;
    for (i, &d) in ds.iter().enumerate() {
        let e = if d.is_finite() {
            (-(d - dmin) / r).exp()
        } else {
            0.0
        };
        w[i] = e;
        sum += e;
    }
    for wi in w[..ds.len()].iter_mut() {
        *wi /= sum;
    }
    Some(ni)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn smin_hard() {
        let mut w = [0.0; MAX_REGION_LANES];
        let ni = smin_weights(&[0.5, 0.5, 1.0], 0.0, &mut w).unwrap();
        assert_eq!(ni, 0, "tie: first wins");
        assert_eq!(w[..3], [1.0, 0.0, 0.0], "tie weights");

        let ni = smin_weights(&[f32::INFINITY, 0.2], 0.1, &mut w).unwrap();
        assert_eq!(ni, 1, "infinite drops out");
        assert_eq!(w[0], 0.0, "infinite weight");
        assert!((w[1] - 1.0).abs() < 1e-6, "finite weight");

        assert!(
            smin_weights(&[f32::INFINITY; 2], 0.1, &mut w).is_none(),
            "all infinite"
        );
    }

    #[test]
    fn smin_soft_even() {
        let mut w = [0.0; MAX_REGION_LANES];
        smin_weights(&[0.3, 0.3], 0.1, &mut w).unwrap();
        assert!((w[0] - 0.5).abs() < 1e-6 && (w[1] - 0.5).abs() < 1e-6);
    }
}

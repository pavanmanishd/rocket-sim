//! Summary statistics: percentiles, distributions and the landing dispersion
//! ellipse.

use serde::Serialize;

/// Linear-interpolated percentile of an ascending-sorted slice (`p` in 0..=100).
pub fn percentile(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    let rank = (p / 100.0) * (sorted.len() - 1) as f64;
    let lo = rank.floor() as usize;
    let hi = rank.ceil() as usize;
    let f = rank - lo as f64;
    sorted[lo] + (sorted[hi] - sorted[lo]) * f
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct Dist {
    pub n: usize,
    pub mean: f64,
    pub min: f64,
    pub p5: f64,
    pub p50: f64,
    pub p95: f64,
    pub p99: f64,
    pub max: f64,
}

impl Dist {
    pub fn of(values: impl IntoIterator<Item = f64>) -> Dist {
        let mut v: Vec<f64> = values.into_iter().filter(|x| x.is_finite()).collect();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let n = v.len();
        let mean = if n > 0 {
            v.iter().sum::<f64>() / n as f64
        } else {
            f64::NAN
        };
        Dist {
            n,
            mean,
            min: v.first().copied().unwrap_or(f64::NAN),
            p5: percentile(&v, 5.0),
            p50: percentile(&v, 50.0),
            p95: percentile(&v, 95.0),
            p99: percentile(&v, 99.0),
            max: v.last().copied().unwrap_or(f64::NAN),
        }
    }
}

/// Confidence ellipse of 2-D points from their sample covariance.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Ellipse {
    pub confidence: f64,
    pub center: [f64; 2],
    pub covariance: [[f64; 2]; 2],
    pub semi_major: f64,
    pub semi_minor: f64,
    /// Angle of the major axis from +x (East), radians.
    pub angle: f64,
}

/// Chi-square quantile with 2 degrees of freedom: -2 ln(1 - p).
pub fn chi2_2dof(p: f64) -> f64 {
    -2.0 * (1.0 - p).ln()
}

pub fn ellipse(points: &[[f64; 2]], confidence: f64) -> Ellipse {
    let n = points.len().max(1) as f64;
    let mx = points.iter().map(|p| p[0]).sum::<f64>() / n;
    let my = points.iter().map(|p| p[1]).sum::<f64>() / n;
    let denom = (points.len().max(2) - 1) as f64;
    let (mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0);
    for p in points {
        let (dx, dy) = (p[0] - mx, p[1] - my);
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
    }
    sxx /= denom;
    syy /= denom;
    sxy /= denom;
    let tr = sxx + syy;
    let det = sxx * syy - sxy * sxy;
    let disc = (0.25 * tr * tr - det).max(0.0).sqrt();
    let l1 = 0.5 * tr + disc;
    let l2 = (0.5 * tr - disc).max(0.0);
    let angle = 0.5 * (2.0 * sxy).atan2(sxx - syy);
    let k = chi2_2dof(confidence);
    Ellipse {
        confidence,
        center: [mx, my],
        covariance: [[sxx, sxy], [sxy, syy]],
        semi_major: (k * l1).sqrt(),
        semi_minor: (k * l2).sqrt(),
        angle,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn percentiles() {
        let v = [1.0, 2.0, 3.0, 4.0, 5.0];
        assert_eq!(percentile(&v, 50.0), 3.0);
        assert_eq!(percentile(&v, 100.0), 5.0);
        assert!((percentile(&v, 25.0) - 2.0).abs() < 1e-12);
        let d = Dist::of([3.0, 1.0, f64::NAN, 2.0]);
        assert_eq!(d.n, 3);
        assert_eq!(d.p50, 2.0);
    }

    #[test]
    fn ellipse_of_axis_aligned_cloud() {
        // Points on a 2:1 ellipse: variance along x four times that along y.
        let pts: Vec<[f64; 2]> = (0..360)
            .map(|i| {
                let a = (i as f64).to_radians();
                [2.0 * a.cos() + 1.0, a.sin() - 3.0]
            })
            .collect();
        let e = ellipse(&pts, 0.95);
        assert!((e.center[0] - 1.0).abs() < 1e-9 && (e.center[1] + 3.0).abs() < 1e-9);
        assert!((e.semi_major / e.semi_minor - 2.0).abs() < 1e-6);
        assert!(e.angle.abs() < 1e-6);
        assert!((chi2_2dof(0.95) - 5.991).abs() < 1e-3);
    }
}

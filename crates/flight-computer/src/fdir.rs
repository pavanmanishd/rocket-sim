//! Fault detection: thrust efficiency (derating / engine-out), stuck gimbal
//! and sensor staleness.

use math3d::{clamp, cos, exp};

/// Fault flag bits reported in telemetry.
pub mod flags {
    pub const THRUST_DERATED: u16 = 1 << 0;
    pub const GIMBAL_STUCK_X: u16 = 1 << 1;
    pub const GIMBAL_STUCK_Y: u16 = 1 << 2;
    pub const GNSS_STALE: u16 = 1 << 3;
    pub const ALTIMETER_STALE: u16 = 1 << 4;
    pub const IMU_DROPOUT: u16 = 1 << 5;
    pub const NAV_DEGRADED: u16 = 1 << 6;
    pub const GUIDANCE_FALLBACK: u16 = 1 << 7;
}

/// Estimates the ratio of actual to modelled thrust from the axial specific
/// force: `eta = (m f_z - D_z) / (T_model cos(gx) cos(gy))`, low-pass filtered.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThrustMonitor {
    pub eta: f64,
    pub time_constant: f64,
    pub threshold: f64,
    pub persistence: f64,
    below_for: f64,
    pub derated: bool,
}

impl ThrustMonitor {
    pub(crate) fn below_for(&self) -> f64 {
        self.below_for
    }

    pub(crate) const fn from_parts(
        eta: f64,
        time_constant: f64,
        threshold: f64,
        persistence: f64,
        below_for: f64,
        derated: bool,
    ) -> Self {
        ThrustMonitor {
            eta,
            time_constant,
            threshold,
            persistence,
            below_for,
            derated,
        }
    }

    pub const fn new(time_constant: f64, threshold: f64, persistence: f64) -> Self {
        ThrustMonitor {
            eta: 1.0,
            time_constant,
            threshold,
            persistence,
            below_for: 0.0,
            derated: false,
        }
    }

    /// Returns true on the tick a derating is first declared.
    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        accel_z: f64,
        mass: f64,
        drag_body_z: f64,
        thrust_model: f64,
        gimbal: [f64; 2],
        min_thrust_for_estimate: f64,
        dt: f64,
    ) -> bool {
        if thrust_model < min_thrust_for_estimate {
            return false;
        }
        let measured = (mass * accel_z - drag_body_z) / (cos(gimbal[0]) * cos(gimbal[1]));
        let raw = clamp(measured / thrust_model, 0.2, 1.3);
        let a = 1.0 - exp(-dt / self.time_constant);
        self.eta += (raw - self.eta) * a;
        if self.eta < self.threshold {
            self.below_for += dt;
        } else {
            self.below_for = 0.0;
        }
        if !self.derated && self.below_for >= self.persistence {
            self.derated = true;
            return true;
        }
        false
    }
}

/// Compares measured gimbal angles with a model of the servo driven by the
/// commands; a persistent residual latches the axis as stuck.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GimbalMonitor {
    pub model: [f64; 2],
    pub max_angle: f64,
    pub max_rate: f64,
    pub time_constant: f64,
    pub threshold: f64,
    pub persistence: f64,
    residual_for: [f64; 2],
    pub stuck: [bool; 2],
}

impl GimbalMonitor {
    pub(crate) fn residual_for(&self) -> [f64; 2] {
        self.residual_for
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) const fn from_parts(
        model: [f64; 2],
        max_angle: f64,
        max_rate: f64,
        time_constant: f64,
        threshold: f64,
        persistence: f64,
        residual_for: [f64; 2],
        stuck: [bool; 2],
    ) -> Self {
        GimbalMonitor {
            model,
            max_angle,
            max_rate,
            time_constant,
            threshold,
            persistence,
            residual_for,
            stuck,
        }
    }

    pub const fn new(
        max_angle: f64,
        max_rate: f64,
        time_constant: f64,
        threshold: f64,
        persistence: f64,
    ) -> Self {
        GimbalMonitor {
            model: [0.0; 2],
            max_angle,
            max_rate,
            time_constant,
            threshold,
            persistence,
            residual_for: [0.0; 2],
            stuck: [false; 2],
        }
    }

    /// Check the measurement against the model, then advance the model with
    /// the new command. Returns a mask of axes newly declared stuck.
    pub fn update(&mut self, measured: [f64; 2], command: [f64; 2], dt: f64) -> [bool; 2] {
        let mut newly = [false; 2];
        for i in 0..2 {
            if self.stuck[i] {
                continue;
            }
            if (measured[i] - self.model[i]).abs() > self.threshold {
                self.residual_for[i] += dt;
            } else {
                self.residual_for[i] = 0.0;
            }
            if self.residual_for[i] >= self.persistence {
                self.stuck[i] = true;
                newly[i] = true;
            }
        }
        for i in 0..2 {
            let target = clamp(command[i], -self.max_angle, self.max_angle);
            let step = (target - self.model[i]) * (1.0 - exp(-dt / self.time_constant));
            let lim = self.max_rate * dt;
            self.model[i] = clamp(
                self.model[i] + clamp(step, -lim, lim),
                -self.max_angle,
                self.max_angle,
            );
        }
        newly
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detects_derating_and_estimates_eta() {
        let mut m = ThrustMonitor::new(0.3, 0.92, 0.5);
        let mass = 1800.0;
        let t_model = 30_000.0;
        let mut declared_at = None;
        for k in 0..300 {
            let eta = if k < 100 { 1.0 } else { 0.75 };
            let accel = eta * t_model / mass;
            if m.update(accel, mass, 0.0, t_model, [0.0, 0.0], 5000.0, 0.01) {
                declared_at = Some(k);
            }
        }
        let k = declared_at.expect("derating declared");
        assert!(k > 100 && k < 200, "declared at tick {k}");
        assert!((m.eta - 0.75).abs() < 0.01);
        assert!(m.derated);
    }

    #[test]
    fn no_false_derate_on_healthy_engine_with_noise() {
        let mut m = ThrustMonitor::new(0.3, 0.92, 0.5);
        let mut s = 1u64;
        for _ in 0..5000 {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1);
            let noise = ((s >> 40) as f64 / (1u64 << 24) as f64 - 0.5) * 0.2;
            m.update(
                15.0 + noise,
                2000.0,
                0.0,
                30_000.0,
                [0.01, -0.01],
                5000.0,
                0.01,
            );
        }
        assert!(!m.derated && (m.eta - 1.0).abs() < 0.02);
    }

    #[test]
    fn detects_stuck_gimbal_axis() {
        let mut g = GimbalMonitor::new(0.14, 0.44, 0.04, 0.005, 0.15);
        let mut actual = [0.0f64; 2];
        let mut detected = None;
        for k in 0..200 {
            let cmd = [0.05 * (k as f64 * 0.05).sin(), 0.02];
            let newly = g.update(actual, cmd, 0.01);
            if newly[0] {
                detected = Some(k);
            }
            // Axis 0 sticks at tick 50; axis 1 follows the servo model exactly.
            for i in 0..2 {
                if !(i == 0 && k >= 50) {
                    let step = (cmd[i] - actual[i]) * (1.0 - (-0.01f64 / 0.04).exp());
                    actual[i] += step.clamp(-0.0044, 0.0044);
                }
            }
        }
        let k = detected.expect("stuck axis detected");
        assert!(k > 50 && k < 120, "detected at {k}");
        assert!(g.stuck[0] && !g.stuck[1]);
    }
}

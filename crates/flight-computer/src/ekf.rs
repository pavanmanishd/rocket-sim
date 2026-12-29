//! Error-state (multiplicative) extended Kalman filter.
//!
//! Nominal state: position and velocity (ENU world), attitude quaternion
//! (body-to-world) and gyro bias. Error state (12): `[dp, dv, dtheta, db_g]`
//! with the attitude error defined in body axes, `q_true = q_hat (x) exp(dtheta)`.
//!
//! The IMU drives propagation: specific force rotated to world plus gravity
//! integrates velocity/position; bias-corrected gyro integrates attitude.
//! GNSS position/velocity, the altimeter and the magnetometer are fused with
//! sequential scalar updates (no matrix inversion) behind an innovation gate.
//! The magnetometer measures the unit field direction in body axes,
//! `m_b = R^T m_w`, with sensitivity `d m_b / d dtheta = [m_b x]`; it makes
//! heading (rotation about the thrust axis) observable, which accelerometer
//! aiding alone does not when the specific force is nearly vertical.

use math3d::{sqrt, Mat3, Quat, Vec3, G0};

pub const NX: usize = 12;
type Cov = [[f64; NX]; NX];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EkfConfig {
    /// Accelerometer process noise (white, per-sample sigma), m/s^2.
    pub accel_noise: f64,
    /// Gyro process noise (white, per-sample sigma), rad/s.
    pub gyro_noise: f64,
    /// Gyro bias random walk, rad/s/sqrt(s).
    pub gyro_bias_walk: f64,
    pub gnss_pos_sigma: Vec3,
    pub gnss_vel_sigma: f64,
    pub altimeter_sigma: f64,
    /// Innovation gate in standard deviations.
    pub gate_sigma: f64,
    /// Process-noise inflation while coasting on a held IMU sample.
    pub imu_dropout_inflation: f64,
    /// Magnetometer per-axis noise on the unit field direction.
    pub magnetometer_sigma: f64,
    /// Local geomagnetic field direction (unit, ENU).
    pub mag_field_world: Vec3,
}

impl Default for EkfConfig {
    fn default() -> Self {
        EkfConfig {
            accel_noise: 0.25,
            gyro_noise: 0.002,
            gyro_bias_walk: 1e-5,
            gnss_pos_sigma: Vec3::new(0.8, 0.8, 1.2),
            gnss_vel_sigma: 0.05,
            altimeter_sigma: 0.3,
            gate_sigma: 5.0,
            imu_dropout_inflation: 25.0,
            magnetometer_sigma: 0.005,
            mag_field_world: Vec3::new(0.0, 0.469_472, -0.882_948),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavInit {
    pub pos: Vec3,
    pub vel: Vec3,
    pub att: Quat,
    pub pos_sigma: f64,
    pub vel_sigma: f64,
    pub att_sigma: f64,
    pub gyro_bias_sigma: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Ekf {
    pub cfg: EkfConfig,
    pub pos: Vec3,
    pub vel: Vec3,
    pub att: Quat,
    pub gyro_bias: Vec3,
    pub p: Cov,
    last_imu: Option<(Vec3, Vec3)>,
    pub rejected: u32,
}

impl Ekf {
    pub(crate) fn last_imu(&self) -> Option<(Vec3, Vec3)> {
        self.last_imu
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn from_parts(
        cfg: EkfConfig,
        pos: Vec3,
        vel: Vec3,
        att: Quat,
        gyro_bias: Vec3,
        p: Cov,
        last_imu: Option<(Vec3, Vec3)>,
        rejected: u32,
    ) -> Self {
        Ekf {
            cfg,
            pos,
            vel,
            att,
            gyro_bias,
            p,
            last_imu,
            rejected,
        }
    }

    pub fn new(cfg: EkfConfig, init: &NavInit) -> Self {
        let mut p = [[0.0; NX]; NX];
        for i in 0..3 {
            p[i][i] = init.pos_sigma * init.pos_sigma;
            p[3 + i][3 + i] = init.vel_sigma * init.vel_sigma;
            p[6 + i][6 + i] = init.att_sigma * init.att_sigma;
            p[9 + i][9 + i] = init.gyro_bias_sigma * init.gyro_bias_sigma;
        }
        Ekf {
            cfg,
            pos: init.pos,
            vel: init.vel,
            att: init.att,
            gyro_bias: Vec3::ZERO,
            p,
            last_imu: None,
            rejected: 0,
        }
    }

    /// Propagate by `dt` using the IMU sample for the elapsed interval. With no
    /// sample, the last one is held and process noise is inflated. Returns
    /// whether a fresh sample was used.
    pub fn propagate(&mut self, imu: Option<(Vec3, Vec3)>, dt: f64) -> bool {
        let fresh = imu.is_some();
        let (f_b, w_m) = match imu.or(self.last_imu) {
            Some(v) => v,
            None => (Vec3::new(0.0, 0.0, G0), Vec3::ZERO),
        };
        if fresh {
            self.last_imu = imu;
        }
        let omega = w_m - self.gyro_bias;
        let r = self.att.to_mat3();
        let accel = r.mul_vec(f_b) + Vec3::new(0.0, 0.0, -G0);
        self.pos += self.vel * dt + accel * (0.5 * dt * dt);
        self.vel += accel * dt;
        self.att = (self.att * Quat::from_rotation_vector(omega * dt)).normalized();

        // Phi = I + F dt.
        let mut phi = [[0.0; NX]; NX];
        for (i, row) in phi.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        for i in 0..3 {
            phi[i][3 + i] = dt;
            phi[6 + i][9 + i] = -dt;
        }
        let rf = r.mul_mat(&Mat3::skew(f_b));
        let sw = Mat3::skew(omega);
        for i in 0..3 {
            for j in 0..3 {
                phi[3 + i][6 + j] = -rf.m[i][j] * dt;
                phi[6 + i][6 + j] -= sw.m[i][j] * dt;
            }
        }
        // P = Phi P Phi' + Q.
        let mut tmp = [[0.0; NX]; NX];
        for i in 0..NX {
            for j in 0..NX {
                let mut acc = 0.0;
                for k in 0..NX {
                    acc += phi[i][k] * self.p[k][j];
                }
                tmp[i][j] = acc;
            }
        }
        for i in 0..NX {
            for j in 0..NX {
                let mut acc = 0.0;
                for k in 0..NX {
                    acc += tmp[i][k] * phi[j][k];
                }
                self.p[i][j] = acc;
            }
        }
        let infl = if fresh {
            1.0
        } else {
            self.cfg.imu_dropout_inflation
        };
        let qv = (self.cfg.accel_noise * dt) * (self.cfg.accel_noise * dt) * infl;
        let qt = (self.cfg.gyro_noise * dt) * (self.cfg.gyro_noise * dt) * infl;
        let qb = self.cfg.gyro_bias_walk * self.cfg.gyro_bias_walk * dt;
        for i in 0..3 {
            self.p[i][i] += 0.25 * qv * dt * dt;
            self.p[3 + i][3 + i] += qv;
            self.p[6 + i][6 + i] += qt;
            self.p[9 + i][9 + i] += qb;
        }
        fresh
    }

    /// Scalar update for a measurement of error-state component `idx`
    /// (H = unit row). Returns false if gated out.
    fn scalar_update(&mut self, idx: usize, innovation: f64, var: f64) -> bool {
        let mut h = [0.0; NX];
        h[idx] = 1.0;
        self.row_update(&h, innovation, var)
    }

    /// Scalar update with a general measurement row `h`. Returns false if
    /// gated out.
    fn row_update(&mut self, h: &[f64; NX], innovation: f64, var: f64) -> bool {
        let mut ph = [0.0; NX];
        for i in 0..NX {
            let mut acc = 0.0;
            for j in 0..NX {
                acc += self.p[i][j] * h[j];
            }
            ph[i] = acc;
        }
        let mut s = var;
        for i in 0..NX {
            s += h[i] * ph[i];
        }
        if innovation * innovation > self.cfg.gate_sigma * self.cfg.gate_sigma * s {
            self.rejected += 1;
            return false;
        }
        let mut k = [0.0; NX];
        for i in 0..NX {
            k[i] = ph[i] / s;
        }
        for i in 0..NX {
            for j in 0..NX {
                self.p[i][j] -= k[i] * ph[j];
            }
        }
        // Keep P symmetric.
        for i in 0..NX {
            for j in 0..i {
                let v = 0.5 * (self.p[i][j] + self.p[j][i]);
                self.p[i][j] = v;
                self.p[j][i] = v;
            }
        }
        let mut dx = [0.0; NX];
        for i in 0..NX {
            dx[i] = k[i] * innovation;
        }
        self.inject(&dx);
        true
    }

    fn inject(&mut self, dx: &[f64; NX]) {
        self.pos += Vec3::new(dx[0], dx[1], dx[2]);
        self.vel += Vec3::new(dx[3], dx[4], dx[5]);
        let dth = Vec3::new(dx[6], dx[7], dx[8]);
        self.att = (self.att * Quat::from_rotation_vector(dth)).normalized();
        self.gyro_bias += Vec3::new(dx[9], dx[10], dx[11]);
    }

    pub fn update_gnss(&mut self, pos: Vec3, vel: Vec3) -> u32 {
        let mut used = 0;
        let sp = self.cfg.gnss_pos_sigma;
        let sig = [sp.x, sp.y, sp.z];
        for i in 0..3 {
            if self.scalar_update(i, pos[i] - self.pos[i], sig[i] * sig[i]) {
                used += 1;
            }
        }
        let vs = self.cfg.gnss_vel_sigma;
        for i in 0..3 {
            if self.scalar_update(3 + i, vel[i] - self.vel[i], vs * vs) {
                used += 1;
            }
        }
        used
    }

    pub fn update_altimeter(&mut self, alt: f64) -> bool {
        let s = self.cfg.altimeter_sigma;
        self.scalar_update(2, alt - self.pos.z, s * s)
    }

    /// Fuse a magnetometer sample (unit field direction in body axes).
    pub fn update_magnetometer(&mut self, m_meas: Vec3) -> u32 {
        let var = self.cfg.magnetometer_sigma * self.cfg.magnetometer_sigma;
        let mut used = 0;
        for i in 0..3 {
            let m_hat = self.att.rotate_inv(self.cfg.mag_field_world);
            let sk = Mat3::skew(m_hat);
            let mut h = [0.0; NX];
            h[6..9].copy_from_slice(&sk.m[i]);
            if self.row_update(&h, m_meas[i] - m_hat[i], var) {
                used += 1;
            }
        }
        used
    }

    /// Standard deviation of heading (rotation about world vertical), rad.
    pub fn heading_sigma(&self) -> f64 {
        let b = self.att.rotate_inv(Vec3::Z);
        let bv = [b.x, b.y, b.z];
        let mut acc = 0.0;
        for i in 0..3 {
            for j in 0..3 {
                acc += bv[i] * self.p[6 + i][6 + j] * bv[j];
            }
        }
        sqrt(acc.max(0.0))
    }

    /// RMS position standard deviation (sqrt of the position covariance trace).
    pub fn pos_sigma(&self) -> f64 {
        sqrt(self.p[0][0] + self.p[1][1] + self.p[2][2])
    }

    pub fn vel_sigma(&self) -> f64 {
        sqrt(self.p[3][3] + self.p[4][4] + self.p[5][5])
    }

    pub fn att_sigma(&self) -> f64 {
        sqrt(self.p[6][6] + self.p[7][7] + self.p[8][8])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use math3d::{cos, sin};

    /// Small deterministic generator for test noise.
    struct Lcg(u64);
    impl Lcg {
        fn gauss(&mut self) -> f64 {
            let mut u = || {
                self.0 = self
                    .0
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
            };
            let (a, b) = (u(), u());
            sqrt(-2.0 * math3d::ln(a)) * cos(2.0 * core::f64::consts::PI * b)
        }
        fn vec(&mut self, s: f64) -> Vec3 {
            Vec3::new(self.gauss() * s, self.gauss() * s, self.gauss() * s)
        }
    }

    struct Truth {
        pos: Vec3,
        vel: Vec3,
        att: Quat,
    }

    /// Thrusting, slowly rotating vehicle: body rate omega(t), body specific force
    /// f(t). Integrated finely so the filter sees consistent IMU data.
    fn truth_step(tr: &mut Truth, t: f64, dt: f64) -> (Vec3, Vec3) {
        let sub = 20;
        let h = dt / sub as f64;
        let mut f_sum = Vec3::ZERO;
        let mut w_sum = Vec3::ZERO;
        for i in 0..sub {
            let tt = t + i as f64 * h;
            let w = Vec3::new(0.05 * sin(0.7 * tt), 0.04 * cos(0.5 * tt), 0.02);
            let f = Vec3::new(0.3 * sin(0.3 * tt), -0.2, 11.0 + sin(0.2 * tt));
            let a = tr.att.rotate(f) + Vec3::new(0.0, 0.0, -G0);
            tr.pos += tr.vel * h + a * (0.5 * h * h);
            tr.vel += a * h;
            tr.att = (tr.att * Quat::from_rotation_vector(w * h)).normalized();
            f_sum += f;
            w_sum += w;
        }
        (f_sum / sub as f64, w_sum / sub as f64)
    }

    /// (time, position error, velocity error, tilt error) per step.
    type ErrorLog = std::vec::Vec<(f64, f64, f64, f64)>;

    fn run(dropout: Option<(f64, f64)>) -> (ErrorLog, Ekf, Vec3, Truth) {
        let mut tr = Truth {
            pos: Vec3::new(100.0, -50.0, 1500.0),
            vel: Vec3::new(-5.0, 3.0, -60.0),
            att: Quat::from_axis_angle(Vec3::new(1.0, 1.0, 0.0), 0.05),
        };
        let bias = Vec3::new(0.003, -0.002, 0.001);
        let init = NavInit {
            pos: tr.pos + Vec3::new(4.0, -3.0, 5.0),
            vel: tr.vel + Vec3::new(0.4, -0.3, 0.5),
            att: (tr.att * Quat::from_rotation_vector(Vec3::new(0.01, -0.012, 0.005))).normalized(),
            pos_sigma: 6.0,
            vel_sigma: 0.6,
            att_sigma: 0.02,
            gyro_bias_sigma: 0.004,
        };
        let cfg = EkfConfig::default();
        let mut ekf = Ekf::new(cfg, &init);
        let mut rng = Lcg(99);
        let dt = 0.01;
        let mut log = std::vec::Vec::new();
        for k in 1..=3000 {
            let t0 = (k - 1) as f64 * dt;
            let (f, w) = truth_step(&mut tr, t0, dt);
            let t = k as f64 * dt;
            let imu = (f + rng.vec(0.03), w + bias + rng.vec(0.001));
            ekf.propagate(Some(imu), dt);
            let dropped = dropout.is_some_and(|(a, b)| t >= a && t < b);
            if k % 20 == 0 && !dropped {
                let sp = cfg.gnss_pos_sigma;
                let pn = Vec3::new(rng.gauss() * sp.x, rng.gauss() * sp.y, rng.gauss() * sp.z);
                ekf.update_gnss(tr.pos + pn, tr.vel + rng.vec(0.05));
            }
            if k % 5 == 0 && !dropped {
                ekf.update_altimeter(tr.pos.z + rng.gauss() * 0.3);
            }
            // Tilt error: angle between estimated and true body +z axes. Heading
            // about the thrust axis is only weakly observable and is checked
            // separately.
            let bz_hat = ekf.att.rotate(Vec3::Z);
            let bz = tr.att.rotate(Vec3::Z);
            let tilt_err = math3d::acos(bz_hat.dot(bz).clamp(-1.0, 1.0));
            log.push((
                t,
                (ekf.pos - tr.pos).norm(),
                (ekf.vel - tr.vel).norm(),
                tilt_err,
            ));
        }
        (log, ekf, bias, tr)
    }

    #[test]
    fn converges_under_noise() {
        let (log, ekf, bias, tr) = run(None);
        let (_, p0, v0, _) = log[0];
        let tail = &log[log.len() - 500..];
        let max_p = tail.iter().map(|e| e.1).fold(0.0, f64::max);
        let max_v = tail.iter().map(|e| e.2).fold(0.0, f64::max);
        let max_a = tail.iter().map(|e| e.3).fold(0.0, f64::max);
        assert!(p0 > 5.0 && v0 > 0.5);
        assert!(max_p < 1.2, "pos err {max_p}");
        assert!(max_v < 0.15, "vel err {max_v}");
        assert!(max_a < 0.003, "tilt err {max_a}");
        let full_att_err = (ekf.att.conj() * tr.att).vec().norm() * 2.0;
        assert!(full_att_err < 0.03, "attitude err {full_att_err}");
        // Tilt-axis gyro bias is observable through the thrust acceleration.
        assert!((ekf.gyro_bias.x - bias.x).abs() < 1e-3 && (ekf.gyro_bias.y - bias.y).abs() < 1e-3);
        assert!(ekf.pos_sigma() < 1.5);
    }

    #[test]
    fn survives_gnss_and_altimeter_dropout() {
        let (log, _, _, _) = run(Some((12.0, 18.0)));
        let at = |t: f64| {
            log.iter()
                .find(|e| (e.0 - t).abs() < 1e-9)
                .copied()
                .unwrap()
        };
        let before = at(11.9);
        let during = at(17.9);
        let after = at(29.9);
        assert!(before.1 < 1.5);
        // Dead reckoning on the IMU keeps the error bounded through the outage.
        assert!(during.1 < 10.0, "dead-reckoning error {}", during.1);
        assert!(after.1 < 1.2 && after.2 < 0.15, "recovery {after:?}");
    }

    #[test]
    fn covariance_grows_without_aiding_and_imu_hold() {
        let init = NavInit {
            pos: Vec3::ZERO,
            vel: Vec3::ZERO,
            att: Quat::IDENTITY,
            pos_sigma: 1.0,
            vel_sigma: 0.1,
            att_sigma: 0.01,
            gyro_bias_sigma: 0.001,
        };
        let mut ekf = Ekf::new(EkfConfig::default(), &init);
        let s0 = ekf.pos_sigma();
        assert!(ekf.propagate(Some((Vec3::new(0.0, 0.0, G0), Vec3::ZERO)), 0.01));
        for _ in 0..100 {
            assert!(!ekf.propagate(None, 0.01));
        }
        assert!(ekf.pos_sigma() > s0);
        // Held sample was a hover: the state barely moves.
        assert!(ekf.vel.norm() < 1e-9);
    }

    #[test]
    fn outlier_is_gated() {
        let init = NavInit {
            pos: Vec3::new(0.0, 0.0, 100.0),
            vel: Vec3::ZERO,
            att: Quat::IDENTITY,
            pos_sigma: 1.0,
            vel_sigma: 0.1,
            att_sigma: 0.01,
            gyro_bias_sigma: 0.001,
        };
        let mut ekf = Ekf::new(EkfConfig::default(), &init);
        assert!(!ekf.update_altimeter(180.0));
        assert_eq!(ekf.rejected, 1);
        assert!(ekf.update_altimeter(100.5));
    }

    #[test]
    fn magnetometer_makes_heading_observable() {
        // Hovering, upright, 3 deg heading error: accelerometer aiding cannot see
        // rotation about the (vertical) thrust axis, the magnetometer can.
        let truth = Quat::from_axis_angle(Vec3::Z, 0.4);
        let init = NavInit {
            pos: Vec3::new(0.0, 0.0, 500.0),
            vel: Vec3::ZERO,
            att: (truth * Quat::from_axis_angle(Vec3::Z, 3f64.to_radians())).normalized(),
            pos_sigma: 1.0,
            vel_sigma: 0.1,
            att_sigma: 0.06,
            gyro_bias_sigma: 0.001,
        };
        let cfg = EkfConfig::default();
        let mut rng = Lcg(5);
        let yaw_err = |e: &Ekf| {
            let q = e.att.conj() * truth;
            2.0 * math3d::atan2(q.z, q.w)
        };
        let mut with = Ekf::new(cfg, &init);
        let mut without = Ekf::new(cfg, &init);
        let s0 = with.heading_sigma();
        for k in 1..=2000 {
            let f = Vec3::new(0.0, 0.0, G0) + rng.vec(0.03);
            let w = rng.vec(0.001);
            for e in [&mut with, &mut without] {
                e.propagate(Some((f, w)), 0.01);
                if k % 20 == 0 {
                    e.update_gnss(Vec3::new(0.0, 0.0, 500.0), Vec3::ZERO);
                }
            }
            if k % 10 == 0 {
                let m = truth.rotate_inv(cfg.mag_field_world) + rng.vec(cfg.magnetometer_sigma);
                with.update_magnetometer(m);
            }
        }
        assert!(
            yaw_err(&with).abs() < 0.3f64.to_radians(),
            "{}",
            yaw_err(&with)
        );
        assert!(yaw_err(&without).abs() > 2.5f64.to_radians());
        assert!(with.heading_sigma() < 0.1 * s0);
        assert!(without.heading_sigma() > 0.8 * s0);
    }
}

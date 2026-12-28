//! Flight-computer sensors: IMU, radar altimeter, GNSS-like fixes,
//! magnetometer and gimbal position feedback, with seeded noise and scheduled
//! dropout windows.

use crate::plant::Plant;
use crate::rng::Rng;
use math3d::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorKind {
    Imu,
    Altimeter,
    Gnss,
    Magnetometer,
}

/// Interval `[start, end)` during which a sensor delivers nothing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DropoutWindow {
    pub sensor: SensorKind,
    pub start: f64,
    pub end: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorConfig {
    /// Accelerometer white noise per sample (1 sigma), m/s^2.
    pub accel_sigma: f64,
    /// Gyro white noise per sample (1 sigma), rad/s.
    pub gyro_sigma: f64,
    /// Altimeter noise (1 sigma), m.
    pub altimeter_sigma: f64,
    /// Altimeter maximum range, m.
    pub altimeter_max_range: f64,
    /// Altimeter delivers every `altimeter_divider` control ticks.
    pub altimeter_divider: u32,
    pub gnss_pos_sigma: Vec3,
    pub gnss_vel_sigma: f64,
    pub gnss_divider: u32,
    /// Magnetometer: unit field direction in body axes, per-axis noise (1 sigma).
    pub magnetometer_sigma: f64,
    pub magnetometer_divider: u32,
    /// Local geomagnetic field direction (unit, ENU).
    pub mag_field_world: Vec3,
    /// Gimbal resolver noise (1 sigma), rad.
    pub gimbal_sigma: f64,
}

/// Unit geomagnetic field at a mid-northern-latitude site (about 62 deg dip).
pub const MAG_FIELD_ENU: Vec3 = Vec3::new(0.0, 0.469_472, -0.882_948);

impl Default for SensorConfig {
    fn default() -> Self {
        SensorConfig {
            accel_sigma: 0.03,
            gyro_sigma: 0.001,
            altimeter_sigma: 0.3,
            altimeter_max_range: 2500.0,
            altimeter_divider: 5,
            gnss_pos_sigma: Vec3::new(0.8, 0.8, 1.2),
            gnss_vel_sigma: 0.05,
            gnss_divider: 20,
            magnetometer_sigma: 0.005,
            magnetometer_divider: 10,
            mag_field_world: MAG_FIELD_ENU,
            gimbal_sigma: 2e-4,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    /// Specific force in body axes, m/s^2.
    pub accel: Vec3,
    /// Angular rate in body axes, rad/s.
    pub gyro: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssFix {
    pub pos: Vec3,
    pub vel: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorReadings {
    pub imu: Option<ImuSample>,
    /// CoM height above the pad plane (lever arm compensated), m.
    pub altimeter: Option<f64>,
    pub gnss: Option<GnssFix>,
    /// Unit magnetic field direction in body axes.
    pub magnetometer: Option<Vec3>,
    pub gimbal: [f64; 2],
    /// Landing-leg contact switches.
    pub contact: bool,
}

#[derive(Clone, Debug)]
pub struct SensorSuite {
    pub config: SensorConfig,
    pub gyro_bias: Vec3,
    pub dropouts: Vec<DropoutWindow>,
    rng: Rng,
}

impl SensorSuite {
    pub fn new(
        config: SensorConfig,
        gyro_bias: Vec3,
        dropouts: Vec<DropoutWindow>,
        seed: u64,
    ) -> Self {
        SensorSuite {
            config,
            gyro_bias,
            dropouts,
            rng: Rng::new(seed),
        }
    }

    pub fn is_dropped(&self, sensor: SensorKind, t: f64) -> bool {
        self.dropouts
            .iter()
            .any(|w| w.sensor == sensor && t >= w.start && t < w.end)
    }

    /// Sample all sensors due on control tick `tick` at the plant's current time.
    pub fn sample(&mut self, tick: u64, plant: &Plant) -> SensorReadings {
        let t = plant.time;
        let c = self.config;
        let s = &plant.state;

        let imu = if self.is_dropped(SensorKind::Imu, t) {
            None
        } else {
            let sd_a = Vec3::new(c.accel_sigma, c.accel_sigma, c.accel_sigma);
            let sd_g = Vec3::new(c.gyro_sigma, c.gyro_sigma, c.gyro_sigma);
            Some(ImuSample {
                accel: plant.imu_truth.specific_force + self.rng.normal_vec3(sd_a),
                gyro: plant.imu_truth.omega + self.gyro_bias + self.rng.normal_vec3(sd_g),
            })
        };

        let altimeter = if tick.is_multiple_of(c.altimeter_divider as u64)
            && s.pos.z <= c.altimeter_max_range
            && !self.is_dropped(SensorKind::Altimeter, t)
        {
            Some(s.pos.z + self.rng.normal(0.0, c.altimeter_sigma))
        } else {
            None
        };

        let gnss = if tick.is_multiple_of(c.gnss_divider as u64)
            && !self.is_dropped(SensorKind::Gnss, t)
        {
            let sd_v = Vec3::new(c.gnss_vel_sigma, c.gnss_vel_sigma, c.gnss_vel_sigma);
            Some(GnssFix {
                pos: s.pos + self.rng.normal_vec3(c.gnss_pos_sigma),
                vel: s.vel + self.rng.normal_vec3(sd_v),
            })
        } else {
            None
        };

        let magnetometer = if tick.is_multiple_of(c.magnetometer_divider as u64)
            && !self.is_dropped(SensorKind::Magnetometer, t)
        {
            let sd = Vec3::new(
                c.magnetometer_sigma,
                c.magnetometer_sigma,
                c.magnetometer_sigma,
            );
            Some(s.att.rotate_inv(c.mag_field_world) + self.rng.normal_vec3(sd))
        } else {
            None
        };

        let g = plant.gimbal.angle;
        let gimbal = [
            g[0] + self.rng.normal(0.0, c.gimbal_sigma),
            g[1] + self.rng.normal(0.0, c.gimbal_sigma),
        ];

        SensorReadings {
            imu,
            altimeter,
            gnss,
            magnetometer,
            gimbal,
            contact: plant.touchdown.is_some(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{PlantFaults, RigidState, VehicleParams, WindProfile};
    use math3d::Quat;

    fn plant() -> Plant {
        let state = RigidState::new(
            Vec3::new(10.0, -5.0, 800.0),
            Vec3::new(1.0, 2.0, -30.0),
            Quat::from_axis_angle(Vec3::Z, 0.3),
            Vec3::new(0.01, 0.0, 0.0),
            300.0,
        );
        Plant::new(
            VehicleParams::default(),
            state,
            WindProfile::CALM,
            PlantFaults::default(),
            0.001,
        )
    }

    #[test]
    fn rates_noise_and_bias() {
        let p = plant();
        let bias = Vec3::new(0.002, -0.001, 0.0005);
        let mut s = SensorSuite::new(SensorConfig::default(), bias, vec![], 9);
        let (mut n_alt, mut n_gnss) = (0, 0);
        let mut sum_gyro = Vec3::ZERO;
        let mut sum_alt_err2 = 0.0;
        let n = 20_000u64;
        for k in 0..n {
            let r = s.sample(k, &p);
            sum_gyro += r.imu.unwrap().gyro;
            if let Some(a) = r.altimeter {
                n_alt += 1;
                sum_alt_err2 += (a - 800.0) * (a - 800.0);
            }
            if r.gnss.is_some() {
                n_gnss += 1;
            }
        }
        assert_eq!(n_alt, n / 5);
        assert_eq!(n_gnss, n / 20);
        let m = s.sample(0, &p).magnetometer.unwrap();
        let expect = p.state.att.rotate_inv(MAG_FIELD_ENU);
        assert!((m - expect).norm() < 0.03);
        let mean_gyro = sum_gyro / n as f64;
        assert!((mean_gyro - (bias + Vec3::new(0.01, 0.0, 0.0))).norm() < 5e-5);
        let alt_sd = (sum_alt_err2 / n_alt as f64).sqrt();
        assert!((alt_sd - 0.3).abs() < 0.02);
    }

    #[test]
    fn dropout_windows_suppress_measurements() {
        let mut p = plant();
        let drops = vec![
            DropoutWindow {
                sensor: SensorKind::Gnss,
                start: 1.0,
                end: 2.0,
            },
            DropoutWindow {
                sensor: SensorKind::Imu,
                start: 1.5,
                end: 1.6,
            },
        ];
        let mut s = SensorSuite::new(SensorConfig::default(), Vec3::ZERO, drops, 1);
        p.time = 1.5;
        let r = s.sample(0, &p);
        assert!(r.gnss.is_none() && r.imu.is_none() && r.altimeter.is_some());
        p.time = 2.0;
        let r = s.sample(0, &p);
        assert!(r.gnss.is_some() && r.imu.is_some());
    }

    #[test]
    fn same_seed_same_readings() {
        let p = plant();
        let mut a = SensorSuite::new(SensorConfig::default(), Vec3::ZERO, vec![], 5);
        let mut b = SensorSuite::new(SensorConfig::default(), Vec3::ZERO, vec![], 5);
        for k in 0..100 {
            assert_eq!(a.sample(k, &p), b.sample(k, &p));
        }
    }
}

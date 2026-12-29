//! Startup configuration serialized once before launch (never on the tick path)
//! so `fc-node` receives the exact scenario `FcConfig` and `NavInit`.

use flight_computer::{
    AbortConfig, ControlConfig, EkfConfig, FcConfig, FdirConfig, GuidanceConfig, NavInit,
    VehicleModel,
};
use math3d::{Quat, Vec3};
use serde::{Deserialize, Serialize};
use std::fs;
use std::io;
use std::path::Path;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FcInitSpec {
    pub dt: f64,
    pub pad: [f64; 3],
    pub initial_throttle: f64,
    pub vehicle: VehicleSpec,
    pub nav_pos: [f64; 3],
    pub nav_vel: [f64; 3],
    pub nav_att: [f64; 4],
    pub nav_pos_sigma: f64,
    pub nav_vel_sigma: f64,
    pub nav_att_sigma: f64,
    pub nav_gyro_bias_sigma: f64,
    pub ekf_accel_noise: f64,
    pub ekf_gyro_noise: f64,
    pub ekf_gyro_bias_walk: f64,
    pub ekf_gnss_pos_sigma: [f64; 3],
    pub ekf_gnss_vel_sigma: f64,
    pub ekf_altimeter_sigma: f64,
    pub ekf_magnetometer_sigma: f64,
    pub ekf_mag_field_world: [f64; 3],
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VehicleSpec {
    pub dry_mass: f64,
    pub initial_mass: f64,
    pub prop_capacity: f64,
    pub isp: f64,
    pub max_thrust: f64,
    pub min_throttle: f64,
    pub body_radius: f64,
    pub body_length: f64,
    pub tank_radius: f64,
    pub tank_length: f64,
    pub dry_com_station: f64,
    pub tank_bottom_station: f64,
    pub gimbal_station: f64,
    pub cd_area: f64,
    pub gimbal_max: f64,
    pub gimbal_rate: f64,
    pub gimbal_tau: f64,
    pub engine_tau: f64,
    pub rcs_max: [f64; 3],
}

impl FcInitSpec {
    pub fn from_parts(cfg: &FcConfig, init: &NavInit, initial_throttle: f64) -> Self {
        let v = cfg.vehicle;
        let e = cfg.ekf;
        Self {
            dt: cfg.dt,
            pad: [cfg.pad.x, cfg.pad.y, cfg.pad.z],
            initial_throttle,
            vehicle: VehicleSpec {
                dry_mass: v.dry_mass,
                initial_mass: v.initial_mass,
                prop_capacity: v.prop_capacity,
                isp: v.isp,
                max_thrust: v.max_thrust,
                min_throttle: v.min_throttle,
                body_radius: v.body_radius,
                body_length: v.body_length,
                tank_radius: v.tank_radius,
                tank_length: v.tank_length,
                dry_com_station: v.dry_com_station,
                tank_bottom_station: v.tank_bottom_station,
                gimbal_station: v.gimbal_station,
                cd_area: v.cd_area,
                gimbal_max: v.gimbal_max,
                gimbal_rate: v.gimbal_rate,
                gimbal_tau: v.gimbal_tau,
                engine_tau: v.engine_tau,
                rcs_max: [v.rcs_max.x, v.rcs_max.y, v.rcs_max.z],
            },
            nav_pos: [init.pos.x, init.pos.y, init.pos.z],
            nav_vel: [init.vel.x, init.vel.y, init.vel.z],
            nav_att: [init.att.w, init.att.x, init.att.y, init.att.z],
            nav_pos_sigma: init.pos_sigma,
            nav_vel_sigma: init.vel_sigma,
            nav_att_sigma: init.att_sigma,
            nav_gyro_bias_sigma: init.gyro_bias_sigma,
            ekf_accel_noise: e.accel_noise,
            ekf_gyro_noise: e.gyro_noise,
            ekf_gyro_bias_walk: e.gyro_bias_walk,
            ekf_gnss_pos_sigma: [e.gnss_pos_sigma.x, e.gnss_pos_sigma.y, e.gnss_pos_sigma.z],
            ekf_gnss_vel_sigma: e.gnss_vel_sigma,
            ekf_altimeter_sigma: e.altimeter_sigma,
            ekf_magnetometer_sigma: e.magnetometer_sigma,
            ekf_mag_field_world: [
                e.mag_field_world.x,
                e.mag_field_world.y,
                e.mag_field_world.z,
            ],
        }
    }

    pub fn to_parts(&self) -> (FcConfig, NavInit, f64) {
        let v = &self.vehicle;
        let ekf = EkfConfig {
            accel_noise: self.ekf_accel_noise,
            gyro_noise: self.ekf_gyro_noise,
            gyro_bias_walk: self.ekf_gyro_bias_walk,
            gnss_pos_sigma: Vec3::new(
                self.ekf_gnss_pos_sigma[0],
                self.ekf_gnss_pos_sigma[1],
                self.ekf_gnss_pos_sigma[2],
            ),
            gnss_vel_sigma: self.ekf_gnss_vel_sigma,
            altimeter_sigma: self.ekf_altimeter_sigma,
            magnetometer_sigma: self.ekf_magnetometer_sigma,
            mag_field_world: Vec3::new(
                self.ekf_mag_field_world[0],
                self.ekf_mag_field_world[1],
                self.ekf_mag_field_world[2],
            ),
            ..Default::default()
        };
        let cfg = FcConfig {
            dt: self.dt,
            vehicle: VehicleModel {
                dry_mass: v.dry_mass,
                initial_mass: v.initial_mass,
                prop_capacity: v.prop_capacity,
                isp: v.isp,
                max_thrust: v.max_thrust,
                min_throttle: v.min_throttle,
                body_radius: v.body_radius,
                body_length: v.body_length,
                tank_radius: v.tank_radius,
                tank_length: v.tank_length,
                dry_com_station: v.dry_com_station,
                tank_bottom_station: v.tank_bottom_station,
                gimbal_station: v.gimbal_station,
                cd_area: v.cd_area,
                gimbal_max: v.gimbal_max,
                gimbal_rate: v.gimbal_rate,
                gimbal_tau: v.gimbal_tau,
                engine_tau: v.engine_tau,
                rcs_max: Vec3::new(v.rcs_max[0], v.rcs_max[1], v.rcs_max[2]),
            },
            guidance: GuidanceConfig::default(),
            control: ControlConfig::default(),
            ekf,
            fdir: FdirConfig::default(),
            abort: AbortConfig::default(),
            pad: Vec3::new(self.pad[0], self.pad[1], self.pad[2]),
        };
        let init = NavInit {
            pos: Vec3::new(self.nav_pos[0], self.nav_pos[1], self.nav_pos[2]),
            vel: Vec3::new(self.nav_vel[0], self.nav_vel[1], self.nav_vel[2]),
            att: Quat {
                w: self.nav_att[0],
                x: self.nav_att[1],
                y: self.nav_att[2],
                z: self.nav_att[3],
            },
            pos_sigma: self.nav_pos_sigma,
            vel_sigma: self.nav_vel_sigma,
            att_sigma: self.nav_att_sigma,
            gyro_bias_sigma: self.nav_gyro_bias_sigma,
        };
        (cfg, init, self.initial_throttle)
    }

    pub fn save(&self, path: &Path) -> io::Result<()> {
        let data = serde_json::to_vec_pretty(self).map_err(io::Error::other)?;
        fs::write(path, data)
    }

    pub fn load(path: &Path) -> io::Result<Self> {
        let data = fs::read(path)?;
        serde_json::from_slice(&data).map_err(io::Error::other)
    }
}

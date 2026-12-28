//! Run scenarios: nominal case and seeded Monte Carlo dispersions with fault
//! injection.

use flight_computer::{FcConfig, GuidanceConfig, NavInit, VehicleModel};
use math3d::{Quat, Vec3};
use physics_plant::plant::{StuckGimbal, ThrustDerate};
use physics_plant::rng::derive_seed;
use physics_plant::sensors::SensorKind;
use physics_plant::{
    DropoutWindow, PlantFaults, RigidState, Rng, SensorConfig, VehicleParams, WindProfile,
};
use serde::Serialize;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum FaultKind {
    None,
    ThrustDerate,
    StuckGimbal,
    SensorDropout,
}

impl FaultKind {
    pub fn name(self) -> &'static str {
        match self {
            FaultKind::None => "none",
            FaultKind::ThrustDerate => "thrust_derate",
            FaultKind::StuckGimbal => "stuck_gimbal",
            FaultKind::SensorDropout => "sensor_dropout",
        }
    }

    pub fn parse(s: &str) -> Option<FaultKind> {
        match s {
            "none" => Some(FaultKind::None),
            "derate" | "thrust_derate" => Some(FaultKind::ThrustDerate),
            "stuck" | "stuck_gimbal" => Some(FaultKind::StuckGimbal),
            "dropout" | "sensor_dropout" => Some(FaultKind::SensorDropout),
            _ => None,
        }
    }

    pub const ALL: [FaultKind; 4] = [
        FaultKind::None,
        FaultKind::ThrustDerate,
        FaultKind::StuckGimbal,
        FaultKind::SensorDropout,
    ];
}

/// Fraction of Monte Carlo runs per fault class (sums to 1).
pub const FAULT_MIX: [(FaultKind, f64); 4] = [
    (FaultKind::None, 0.60),
    (FaultKind::ThrustDerate, 0.15),
    (FaultKind::StuckGimbal, 0.10),
    (FaultKind::SensorDropout, 0.15),
];

#[derive(Clone, Debug)]
pub struct Scenario {
    pub seed: u64,
    pub index: u64,
    pub fault: FaultKind,
    pub vehicle: VehicleParams,
    pub initial: RigidState,
    pub initial_throttle: f64,
    pub wind: WindProfile,
    pub plant_faults: PlantFaults,
    pub sensors: SensorConfig,
    pub gyro_bias: Vec3,
    pub dropouts: Vec<DropoutWindow>,
    pub sensor_seed: u64,
    pub nav_init: NavInit,
    pub fc: FcConfig,
}

pub const DT: f64 = 0.01;
pub const SUBSTEP: f64 = 0.001;
pub const NOMINAL_POS: Vec3 = Vec3::new(200.0, -150.0, 1500.0);
pub const NOMINAL_VEL: Vec3 = Vec3::new(-12.0, 10.0, -60.0);
pub const NOMINAL_PROP: f64 = 500.0;
pub const INITIAL_THROTTLE: f64 = 0.55;

/// The flight software's (nominal) knowledge of the vehicle.
pub fn vehicle_model(v: &VehicleParams, initial_mass: f64) -> VehicleModel {
    VehicleModel {
        dry_mass: v.dry_mass,
        initial_mass,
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
        gimbal_max: v.gimbal.max_angle,
        gimbal_rate: v.gimbal.max_rate,
        gimbal_tau: v.gimbal.time_constant,
        engine_tau: v.engine_time_constant,
        rcs_max: v.rcs_max_torque,
    }
}

pub fn fc_config(sensors: &SensorConfig) -> FcConfig {
    let v = VehicleParams::default();
    let ekf = flight_computer::EkfConfig {
        gnss_pos_sigma: sensors.gnss_pos_sigma,
        gnss_vel_sigma: sensors.gnss_vel_sigma,
        altimeter_sigma: sensors.altimeter_sigma,
        magnetometer_sigma: sensors.magnetometer_sigma,
        mag_field_world: sensors.mag_field_world,
        ..Default::default()
    };
    FcConfig {
        dt: DT,
        vehicle: vehicle_model(&v, v.dry_mass + NOMINAL_PROP),
        guidance: GuidanceConfig::default(),
        control: Default::default(),
        ekf,
        fdir: Default::default(),
        abort: Default::default(),
        pad: Vec3::ZERO,
    }
}

impl Scenario {
    /// Undispersed vehicle and initial state, calm air, perfect initial
    /// navigation knowledge; sensor noise still seeded by `seed`.
    pub fn nominal(seed: u64) -> Scenario {
        let vehicle = VehicleParams::default();
        let sensors = SensorConfig::default();
        let initial = RigidState::new(
            NOMINAL_POS,
            NOMINAL_VEL,
            Quat::IDENTITY,
            Vec3::ZERO,
            NOMINAL_PROP,
        );
        Scenario {
            seed,
            index: 0,
            fault: FaultKind::None,
            vehicle,
            initial,
            initial_throttle: INITIAL_THROTTLE,
            wind: WindProfile::CALM,
            plant_faults: PlantFaults::default(),
            sensors,
            gyro_bias: Vec3::ZERO,
            dropouts: Vec::new(),
            sensor_seed: derive_seed(seed, 0x5E45),
            nav_init: NavInit {
                pos: initial.pos,
                vel: initial.vel,
                att: initial.att,
                pos_sigma: 3.0,
                vel_sigma: 0.3,
                att_sigma: 0.01,
                gyro_bias_sigma: 0.003,
            },
            fc: fc_config(&sensors),
        }
    }

    /// Dispersed scenario `index` of a Monte Carlo campaign seeded by `seed`.
    /// The fault class follows [`FAULT_MIX`] unless `force_fault` is given.
    pub fn dispersed(seed: u64, index: u64, force_fault: Option<FaultKind>) -> Scenario {
        let run_seed = derive_seed(seed, index);
        let mut rng = Rng::new(run_seed);
        let mut s = Scenario::nominal(run_seed);
        s.seed = seed;
        s.index = index;
        s.sensor_seed = derive_seed(run_seed, 0x5E45);

        let n3 = |rng: &mut Rng, sd: f64| rng.normal(0.0, sd).clamp(-3.0 * sd, 3.0 * sd);

        // Vehicle dispersions (unknown to the flight computer).
        let v = &mut s.vehicle;
        v.dry_mass *= 1.0 + n3(&mut rng, 0.01);
        v.isp *= 1.0 + n3(&mut rng, 0.01);
        v.max_thrust *= 1.0 + n3(&mut rng, 0.015);
        v.cd_area *= 1.0 + n3(&mut rng, 0.10);
        let prop = NOMINAL_PROP + n3(&mut rng, 15.0);

        // Initial state.
        let pos =
            NOMINAL_POS + Vec3::new(n3(&mut rng, 60.0), n3(&mut rng, 60.0), n3(&mut rng, 60.0));
        let vel = NOMINAL_VEL + Vec3::new(n3(&mut rng, 4.0), n3(&mut rng, 4.0), n3(&mut rng, 4.0));
        let tilt = n3(&mut rng, 1.5f64.to_radians()).abs();
        let azimuth = rng.uniform(0.0, 2.0 * core::f64::consts::PI);
        let att = Quat::from_axis_angle(
            Vec3::new(math3d::cos(azimuth), math3d::sin(azimuth), 0.0),
            tilt,
        );
        let rate_sd = 0.5f64.to_radians();
        let omega = Vec3::new(
            n3(&mut rng, rate_sd),
            n3(&mut rng, rate_sd),
            n3(&mut rng, rate_sd),
        );
        s.initial = RigidState::new(pos, vel, att, omega, prop);

        s.wind = WindProfile {
            speed_ref: rng.uniform(0.0, 10.0),
            direction: rng.uniform(0.0, 2.0 * core::f64::consts::PI),
            exponent: rng.uniform(0.10, 0.20),
            ..WindProfile::CALM
        };
        let bsd = 0.002;
        s.gyro_bias = Vec3::new(n3(&mut rng, bsd), n3(&mut rng, bsd), n3(&mut rng, bsd));

        // Initial navigation error (pre-descent alignment quality).
        let perr = Vec3::new(n3(&mut rng, 3.0), n3(&mut rng, 3.0), n3(&mut rng, 3.0));
        let verr = Vec3::new(n3(&mut rng, 0.3), n3(&mut rng, 0.3), n3(&mut rng, 0.3));
        let aerr = Vec3::new(
            n3(&mut rng, 0.5f64.to_radians()),
            n3(&mut rng, 0.5f64.to_radians()),
            n3(&mut rng, 0.5f64.to_radians()),
        );
        s.nav_init.pos = pos + perr;
        s.nav_init.vel = vel + verr;
        s.nav_init.att = (att * Quat::from_rotation_vector(aerr)).normalized();

        // Fault class.
        let u = rng.next_f64();
        let mut acc = 0.0;
        let mut fault = FaultKind::None;
        for (kind, frac) in FAULT_MIX {
            acc += frac;
            if u < acc {
                fault = kind;
                break;
            }
        }
        let fault = force_fault.unwrap_or(fault);
        s.fault = fault;
        // Draw fault parameters for every run so the stream stays aligned.
        let engine_out = rng.next_f64() < 0.5;
        let eta = if engine_out {
            0.75
        } else {
            rng.uniform(0.70, 0.90)
        };
        let derate_onset = rng.uniform(1.0, 15.0);
        let stuck_axis = rng.below(2) as usize;
        let stuck_onset = rng.uniform(2.0, 20.0);
        let gnss_start = rng.uniform(2.0, 15.0);
        let gnss_len = rng.uniform(2.0, 6.0);
        let alt_start = rng.uniform(2.0, 15.0);
        let alt_len = rng.uniform(1.0, 5.0);
        let imu_start = rng.uniform(2.0, 18.0);
        let imu_len = rng.uniform(0.05, 0.3);
        match fault {
            FaultKind::None => {}
            FaultKind::ThrustDerate => {
                s.plant_faults.derate = Some(ThrustDerate {
                    onset: derate_onset,
                    eta,
                });
            }
            FaultKind::StuckGimbal => {
                s.plant_faults.stuck_gimbal = Some(StuckGimbal {
                    onset: stuck_onset,
                    axis: stuck_axis,
                });
            }
            FaultKind::SensorDropout => {
                s.dropouts = vec![
                    DropoutWindow {
                        sensor: SensorKind::Gnss,
                        start: gnss_start,
                        end: gnss_start + gnss_len,
                    },
                    DropoutWindow {
                        sensor: SensorKind::Altimeter,
                        start: alt_start,
                        end: alt_start + alt_len,
                    },
                    DropoutWindow {
                        sensor: SensorKind::Imu,
                        start: imu_start,
                        end: imu_start + imu_len,
                    },
                ];
            }
        }
        s
    }

    /// Nominal scenario with one specific fault injected (for demos/tests).
    pub fn nominal_with_fault(seed: u64, fault: FaultKind) -> Scenario {
        let mut s = Scenario::nominal(seed);
        s.fault = fault;
        match fault {
            FaultKind::None => {}
            FaultKind::ThrustDerate => {
                s.plant_faults.derate = Some(ThrustDerate {
                    onset: 6.0,
                    eta: 0.75,
                });
            }
            FaultKind::StuckGimbal => {
                s.plant_faults.stuck_gimbal = Some(StuckGimbal {
                    onset: 14.0,
                    axis: 0,
                });
            }
            FaultKind::SensorDropout => {
                s.dropouts = vec![
                    DropoutWindow {
                        sensor: SensorKind::Gnss,
                        start: 5.0,
                        end: 10.0,
                    },
                    DropoutWindow {
                        sensor: SensorKind::Altimeter,
                        start: 7.0,
                        end: 10.0,
                    },
                    DropoutWindow {
                        sensor: SensorKind::Imu,
                        start: 12.0,
                        end: 12.2,
                    },
                ];
            }
        }
        s
    }
}

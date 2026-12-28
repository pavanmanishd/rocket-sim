//! Shared setup: a flight computer and a matching physics plant.

use flight_computer::{
    FcConfig, FlightComputer, GnssMeas, ImuMeas, NavInit, SensorFrame, VehicleModel,
};
use math3d::{Quat, Vec3};
use physics_plant::{
    Plant, PlantFaults, RigidState, SensorConfig, SensorReadings, SensorSuite, VehicleParams,
    WindProfile,
};

pub const THROTTLE0: f64 = 0.55;

pub fn setup() -> (Box<FlightComputer>, Plant, SensorSuite) {
    let v = VehicleParams::default();
    let initial = RigidState::new(
        Vec3::new(200.0, -150.0, 1500.0),
        Vec3::new(-12.0, 10.0, -60.0),
        Quat::IDENTITY,
        Vec3::ZERO,
        500.0,
    );
    let sensors = SensorConfig::default();
    let cfg = FcConfig {
        dt: 0.01,
        vehicle: VehicleModel {
            dry_mass: v.dry_mass,
            initial_mass: v.dry_mass + 500.0,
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
        },
        guidance: Default::default(),
        control: Default::default(),
        ekf: Default::default(),
        fdir: Default::default(),
        abort: Default::default(),
        pad: Vec3::ZERO,
    };
    let init = NavInit {
        pos: initial.pos,
        vel: initial.vel,
        att: initial.att,
        pos_sigma: 3.0,
        vel_sigma: 0.3,
        att_sigma: 0.01,
        gyro_bias_sigma: 0.003,
    };
    let fc = Box::new(FlightComputer::new(cfg, &init, THROTTLE0));
    let plant = Plant::new(
        v,
        initial,
        WindProfile::new(5.0, 1.0),
        PlantFaults::default(),
        0.001,
    )
    .with_engine_lit(THROTTLE0);
    let suite = SensorSuite::new(sensors, Vec3::new(0.001, -0.001, 0.0005), Vec::new(), 7);
    (fc, plant, suite)
}

pub fn frame(r: &SensorReadings) -> SensorFrame {
    SensorFrame {
        imu: r.imu.map(|m| ImuMeas {
            accel: m.accel,
            gyro: m.gyro,
        }),
        altimeter: r.altimeter,
        gnss: r.gnss.map(|g| GnssMeas {
            pos: g.pos,
            vel: g.vel,
        }),
        magnetometer: r.magnetometer,
        gimbal: r.gimbal,
        contact: r.contact,
    }
}

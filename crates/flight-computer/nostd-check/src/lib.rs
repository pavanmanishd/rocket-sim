#![no_std]

use core::mem::MaybeUninit;
use flight_computer::{FcConfig, FlightComputer, NavInit, SensorFrame, VehicleModel};
use math3d::{Quat, Vec3};

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}

static mut FC: MaybeUninit<FlightComputer> = MaybeUninit::uninit();

fn config() -> FcConfig {
    FcConfig {
        dt: 0.01,
        vehicle: VehicleModel {
            dry_mass: 1500.0,
            initial_mass: 2000.0,
            prop_capacity: 520.0,
            isp: 260.0,
            max_thrust: 40_000.0,
            min_throttle: 0.3,
            body_radius: 0.9,
            body_length: 8.0,
            tank_radius: 0.85,
            tank_length: 3.0,
            dry_com_station: 3.8,
            tank_bottom_station: 1.2,
            gimbal_station: 0.5,
            cd_area: 1.6,
            gimbal_max: 0.14,
            gimbal_rate: 0.44,
            gimbal_tau: 0.04,
            engine_tau: 0.08,
            rcs_max: Vec3::new(1500.0, 1500.0, 300.0),
        },
        guidance: Default::default(),
        control: Default::default(),
        ekf: Default::default(),
        fdir: Default::default(),
        abort: Default::default(),
        pad: Vec3::ZERO,
    }
}

/// Initialize the statically allocated flight computer.
#[no_mangle]
pub extern "C" fn fc_init(x: f64, y: f64, z: f64, vz: f64) {
    let init = NavInit {
        pos: Vec3::new(x, y, z),
        vel: Vec3::new(0.0, 0.0, vz),
        att: Quat::IDENTITY,
        pos_sigma: 3.0,
        vel_sigma: 0.3,
        att_sigma: 0.01,
        gyro_bias_sigma: 0.003,
    };
    unsafe {
        let fc = &mut *core::ptr::addr_of_mut!(FC);
        fc.write(FlightComputer::new(config(), &init, 0.5));
    }
}

/// Run one tick with an IMU-only frame; returns the throttle command.
#[no_mangle]
pub extern "C" fn fc_tick(ax: f64, ay: f64, az: f64) -> f64 {
    let frame = SensorFrame {
        imu: Some(flight_computer::ImuMeas {
            accel: Vec3::new(ax, ay, az),
            gyro: Vec3::ZERO,
        }),
        altimeter: None,
        gnss: None,
        magnetometer: None,
        gimbal: [0.0; 2],
        contact: false,
    };
    unsafe { (*core::ptr::addr_of_mut!(FC)).assume_init_mut().tick(&frame).command.throttle }
}

//! Vehicle mass properties and engine/actuator parameters.

use crate::actuators::GimbalParams;
use math3d::{Vec3, G0};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleParams {
    /// Mass without propellant, kg.
    pub dry_mass: f64,
    /// Propellant tank capacity, kg (sets the propellant inertia model).
    pub prop_capacity: f64,
    /// Specific impulse, s.
    pub isp: f64,
    /// Full-throttle thrust of a healthy engine, N.
    pub max_thrust: f64,
    /// Minimum throttle fraction while lit (deep-throttling limit).
    pub min_throttle: f64,
    /// Dry structure modelled as a solid cylinder of this radius and length, m.
    pub body_radius: f64,
    pub body_length: f64,
    /// Propellant modelled as a solid cylinder of this radius centred on the CoM;
    /// its length scales with the remaining propellant (no slosh).
    pub tank_radius: f64,
    pub tank_length: f64,
    /// Distance from the CoM down the body axis to the gimbal pivot, m.
    pub gimbal_arm: f64,
    /// Distance from the CoM down the body axis to the landing-gear plane, m.
    pub gear_height: f64,
    /// Drag coefficient times reference area, m^2.
    pub cd_area: f64,
    pub gimbal: GimbalParams,
    /// First-order lag of the engine thrust response, s.
    pub engine_time_constant: f64,
    /// Saturation of the reaction-control torque per body axis, N m.
    pub rcs_max_torque: Vec3,
}

impl Default for VehicleParams {
    fn default() -> Self {
        VehicleParams {
            dry_mass: 1500.0,
            prop_capacity: 520.0,
            isp: 260.0,
            max_thrust: 40_000.0,
            min_throttle: 0.3,
            body_radius: 0.9,
            body_length: 8.0,
            tank_radius: 0.85,
            tank_length: 3.0,
            gimbal_arm: 3.0,
            gear_height: 3.5,
            cd_area: 1.6,
            gimbal: GimbalParams::default(),
            engine_time_constant: 0.08,
            rcs_max_torque: Vec3::new(1500.0, 1500.0, 300.0),
        }
    }
}

impl VehicleParams {
    /// Mass flow per newton of thrust, kg/(N s).
    pub fn alpha(&self) -> f64 {
        1.0 / (self.isp * G0)
    }

    /// Principal moments of inertia about the CoM (body axes), kg m^2.
    pub fn inertia(&self, prop_mass: f64) -> Vec3 {
        let m = self.dry_mass;
        let r2 = self.body_radius * self.body_radius;
        let l2 = self.body_length * self.body_length;
        let ixx_dry = m * (3.0 * r2 + l2) / 12.0;
        let izz_dry = 0.5 * m * r2;

        let mp = prop_mass.max(0.0);
        let fill = (mp / self.prop_capacity).clamp(0.0, 1.0);
        let lp = self.tank_length * fill;
        let rt2 = self.tank_radius * self.tank_radius;
        let ixx_p = mp * (3.0 * rt2 + lp * lp) / 12.0;
        let izz_p = 0.5 * mp * rt2;

        Vec3::new(ixx_dry + ixx_p, ixx_dry + ixx_p, izz_dry + izz_p)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inertia_decreases_with_propellant() {
        let v = VehicleParams::default();
        let full = v.inertia(v.prop_capacity);
        let empty = v.inertia(0.0);
        assert!(full.x > empty.x && full.z > empty.z);
        assert!((full.x - full.y).abs() < 1e-12);
        let dry_x = v.dry_mass * (3.0 * 0.81 + 64.0) / 12.0;
        assert!((empty.x - dry_x).abs() < 1e-9);
    }
}

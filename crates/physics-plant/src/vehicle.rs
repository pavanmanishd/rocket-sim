//! Vehicle geometry, mass properties (moving CoM, inertia, slosh split) and
//! engine/actuator parameters.
//!
//! Axial positions are body *stations*: metres along body +z measured from the
//! landing-gear plane (station 0) towards the nose.

use crate::actuators::GimbalParams;
use math3d::{tanh, Vec3, G0};

/// First root of J1'(x) = 0, governing the first lateral slosh mode of a
/// cylindrical tank.
pub const XI_1: f64 = 1.841_18;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleParams {
    /// Mass without propellant, kg.
    pub dry_mass: f64,
    /// Propellant tank capacity, kg.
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
    /// Station of the dry-structure CoM, m.
    pub dry_com_station: f64,
    /// Propellant tank: radius, station of the tank bottom and length, m. The
    /// liquid fills the tank from the bottom (thrust-settled).
    pub tank_radius: f64,
    pub tank_bottom_station: f64,
    pub tank_length: f64,
    /// Station of the gimbal pivot (thrust application point), m.
    pub gimbal_station: f64,
    /// Station of the nozzle exit plane (jet-damping lever arm), m.
    pub nozzle_exit_station: f64,
    /// Station of the aerodynamic centre of pressure, m.
    pub cp_station: f64,
    /// Axial-force coefficient times reference area, m^2.
    pub cd_area: f64,
    /// Normal-force slope times reference area, m^2/rad.
    pub cn_alpha_area: f64,
    /// Damping ratio of the first slosh mode (baffled tank).
    pub slosh_damping: f64,
    /// Model lateral slosh (an equivalent spring-mass in the tank).
    pub slosh_enabled: bool,
    /// Largest slosh-mass excursion before it meets the tank wall, m.
    pub slosh_max_displacement: f64,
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
            dry_com_station: 3.8,
            tank_radius: 0.85,
            tank_bottom_station: 1.2,
            tank_length: 3.0,
            gimbal_station: 0.5,
            nozzle_exit_station: 0.0,
            cp_station: 4.6,
            cd_area: 1.6,
            cn_alpha_area: 1.5,
            slosh_damping: 0.03,
            slosh_enabled: true,
            slosh_max_displacement: 0.6,
            gimbal: GimbalParams::default(),
            engine_time_constant: 0.08,
            rcs_max_torque: Vec3::new(1500.0, 1500.0, 300.0),
        }
    }
}

/// Equivalent mechanical model of the first lateral slosh mode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SloshProps {
    /// Sloshing mass, kg (0 when slosh is disabled or the tank is empty).
    pub mass: f64,
    /// Station of the slosh mass neutral position, m.
    pub station: f64,
    /// `omega^2 = omega2_per_accel * f_axial` (rad^2/s^2 per m/s^2).
    pub omega2_per_accel: f64,
    pub damping: f64,
}

/// Mass properties for a given propellant load.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassProps {
    /// Total mass including the slosh mass, kg.
    pub mass: f64,
    /// Rigid-body mass (everything except the slosh mass), kg.
    pub rigid_mass: f64,
    /// Station of the rigid-body CoM, m.
    pub com_station: f64,
    /// Station of the whole-vehicle CoM with the slosh mass at rest, m.
    pub total_com_station: f64,
    /// Principal inertia of the rigid body about its CoM, kg m^2.
    pub inertia: Vec3,
    pub slosh: SloshProps,
}

impl VehicleParams {
    /// Mass flow per newton of thrust, kg/(N s).
    pub fn alpha(&self) -> f64 {
        1.0 / (self.isp * G0)
    }

    /// Mass properties for `prop_mass` kg of propellant.
    ///
    /// The liquid occupies a cylinder of height `h = L_tank * m_p / capacity`
    /// on the tank bottom. Its first slosh mode is split off as a point mass
    /// (cylindrical-tank equivalent model):
    /// `m_s / m_p = 2R / (xi (xi^2 - 1) h) * tanh(xi h / R)` (capped at 0.8),
    /// `omega^2 = (xi f_axial / R) tanh(xi h / R)`, placed `R / xi` below the
    /// free surface (not below mid-depth). The remaining liquid is rigid and
    /// placed so the propellant CoM is unchanged with the slosh mass at rest.
    pub fn mass_props(&self, prop_mass: f64) -> MassProps {
        let md = self.dry_mass;
        let mp = prop_mass.max(0.0);
        let r_t = self.tank_radius;
        let h = self.tank_length * (mp / self.prop_capacity).clamp(0.0, 1.0);
        let z_liquid = self.tank_bottom_station + 0.5 * h;

        let (ms, zs, w2) = if self.slosh_enabled && h > 1e-3 && mp > 1e-6 {
            let th = tanh(XI_1 * h / r_t);
            let frac = (2.0 * r_t / (XI_1 * (XI_1 * XI_1 - 1.0) * h) * th).min(0.8);
            let zs = self.tank_bottom_station + (h - r_t / XI_1).max(0.5 * h);
            (frac * mp, zs, XI_1 / r_t * th)
        } else {
            (0.0, z_liquid, 0.0)
        };
        let m0 = mp - ms;
        let z0 = if m0 > 1e-9 {
            (mp * z_liquid - ms * zs) / m0
        } else {
            z_liquid
        };
        let mr = md + m0;
        let zr = (md * self.dry_com_station + m0 * z0) / mr;

        let rb2 = self.body_radius * self.body_radius;
        let rt2 = r_t * r_t;
        let dd = self.dry_com_station - zr;
        let dp = z0 - zr;
        let ixx = md * (3.0 * rb2 + self.body_length * self.body_length) / 12.0
            + md * dd * dd
            + m0 * (3.0 * rt2 + h * h) / 12.0
            + m0 * dp * dp;
        let izz = 0.5 * md * rb2 + 0.5 * m0 * rt2;
        MassProps {
            mass: md + mp,
            rigid_mass: mr,
            com_station: zr,
            total_com_station: (mr * zr + ms * zs) / (md + mp),
            inertia: Vec3::new(ixx, ixx, izz),
            slosh: SloshProps {
                mass: ms,
                station: zs,
                omega2_per_accel: w2,
                damping: self.slosh_damping,
            },
        }
    }

    /// Rigid-body inertia and its derivative with respect to propellant mass.
    pub fn inertia_and_slope(&self, prop_mass: f64) -> (Vec3, Vec3) {
        let eps = 0.05;
        let i0 = self.mass_props(prop_mass).inertia;
        if prop_mass <= eps {
            return (i0, Vec3::ZERO);
        }
        let ip = self.mass_props(prop_mass + eps).inertia;
        let im = self.mass_props(prop_mass - eps).inertia;
        (i0, (ip - im) / (2.0 * eps))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn com_moves_up_and_inertia_shrinks_as_propellant_burns() {
        let v = VehicleParams::default();
        let full = v.mass_props(500.0);
        let half = v.mass_props(250.0);
        let empty = v.mass_props(0.0);
        // Propellant sits below the dry CoM, so burning it raises the CoM.
        assert!(full.total_com_station < half.total_com_station);
        assert!(half.total_com_station < empty.total_com_station);
        assert!((empty.com_station - v.dry_com_station).abs() < 1e-12);
        // Analytic whole-vehicle CoM with a full-height liquid column.
        let h = 3.0 * 500.0 / 520.0;
        let z_expect = (1500.0 * 3.8 + 500.0 * (1.2 + 0.5 * h)) / 2000.0;
        assert!((full.total_com_station - z_expect).abs() < 1e-9);
        assert!(full.inertia.x > empty.inertia.x && full.inertia.z > empty.inertia.z);
        assert!((full.inertia.x - full.inertia.y).abs() < 1e-12);
        let dry_x = 1500.0 * (3.0 * 0.81 + 64.0) / 12.0;
        assert!((empty.inertia.x - dry_x).abs() < 1e-9);
    }

    #[test]
    fn slosh_split_follows_tank_model() {
        let v = VehicleParams::default();
        let p = v.mass_props(500.0);
        let h: f64 = 3.0 * 500.0 / 520.0;
        let th = (XI_1 * h / 0.85).tanh();
        let frac = 2.0 * 0.85 / (XI_1 * (XI_1 * XI_1 - 1.0) * h) * th;
        assert!((p.slosh.mass - frac * 500.0).abs() < 1e-9);
        assert!((p.rigid_mass + p.slosh.mass - p.mass).abs() < 1e-9);
        // About 0.8 Hz at 12 m/s^2 axial acceleration.
        let f = (p.slosh.omega2_per_accel * 12.0).sqrt() / (2.0 * core::f64::consts::PI);
        assert!(f > 0.6 && f < 1.0, "slosh frequency {f}");
        let off = VehicleParams {
            slosh_enabled: false,
            ..v
        }
        .mass_props(500.0);
        assert_eq!(off.slosh.mass, 0.0);
        assert!((off.com_station - p.total_com_station).abs() < 1e-9);
    }

    #[test]
    fn inertia_slope_matches_difference() {
        let v = VehicleParams::default();
        let (i0, di) = v.inertia_and_slope(300.0);
        let i1 = v.mass_props(301.0).inertia;
        assert!(((i1.x - i0.x) - di.x).abs() < 0.05 * di.x.abs().max(1e-3));
        assert!(di.x > 0.0);
    }
}

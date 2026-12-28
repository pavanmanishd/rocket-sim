//! Atmosphere and drag model used by the flight software.

use math3d::{clamp, powf, Vec3};

/// Tropospheric ISA density, kg/m^3.
pub fn air_density(h: f64) -> f64 {
    let h = clamp(h, 0.0, 11_000.0);
    1.225 * powf(1.0 - 2.255_77e-5 * h, 4.255_88)
}

/// Axial-drag model the flight software uses for feedforward: still air,
/// drag along the ground-relative velocity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DragModel {
    pub cd_area: f64,
    /// World z of the ground (pad plane), m.
    pub ground_z: f64,
}

impl DragModel {
    /// Drag acceleration at position `pos`, velocity `vel` and mass `mass`.
    pub fn accel(&self, pos: Vec3, vel: Vec3, mass: f64) -> Vec3 {
        let rho = air_density(pos.z - self.ground_z);
        vel * (-0.5 * rho * self.cd_area * vel.norm() / mass.max(1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn density_and_drag() {
        assert!((air_density(0.0) - 1.225).abs() < 1e-9);
        assert!((air_density(5000.0) - 0.7364).abs() < 2e-3);
        let d = DragModel {
            cd_area: 1.6,
            ground_z: 0.0,
        };
        let a = d.accel(Vec3::ZERO, Vec3::new(0.0, 0.0, -50.0), 2000.0);
        assert!((a.z - 0.5 * 1.225 * 1.6 * 2500.0 / 2000.0).abs() < 1e-9);
    }
}

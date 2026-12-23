//! International Standard Atmosphere and an altitude-dependent wind profile.

use math3d::{cos, exp, powf, sin, Vec3, G0};

/// Specific gas constant of dry air, J/(kg K).
pub const R_AIR: f64 = 287.052_87;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Atmosphere {
    pub temperature: f64,
    pub pressure: f64,
    pub density: f64,
}

/// ISA troposphere (0-11 km, lapse rate 6.5 K/km) and isothermal lower
/// stratosphere (11-20 km). Altitudes below 0 are clamped to sea level and above
/// 20 km to 20 km; descent scenarios stay far inside the troposphere.
pub fn isa(altitude: f64) -> Atmosphere {
    const T0: f64 = 288.15;
    const P0: f64 = 101_325.0;
    const LAPSE: f64 = 0.0065;
    const H_TROPO: f64 = 11_000.0;
    let h = altitude.clamp(0.0, 20_000.0);
    let exponent = G0 / (R_AIR * LAPSE);
    let (temperature, pressure) = if h <= H_TROPO {
        let t = T0 - LAPSE * h;
        (t, P0 * powf(t / T0, exponent))
    } else {
        let t11 = T0 - LAPSE * H_TROPO;
        let p11 = P0 * powf(t11 / T0, exponent);
        (t11, p11 * exp(-G0 * (h - H_TROPO) / (R_AIR * t11)))
    };
    Atmosphere {
        temperature,
        pressure,
        density: pressure / (R_AIR * temperature),
    }
}

/// Power-law boundary-layer wind: `|w|(z) = speed_ref * (z / z_ref)^exponent`,
/// blowing horizontally toward heading `direction` (radians from +x/East,
/// counter-clockwise). Below `z_floor` the speed is held at its floor value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WindProfile {
    pub speed_ref: f64,
    pub z_ref: f64,
    pub exponent: f64,
    pub direction: f64,
    pub z_floor: f64,
}

impl WindProfile {
    pub const CALM: WindProfile = WindProfile {
        speed_ref: 0.0,
        z_ref: 10.0,
        exponent: 1.0 / 7.0,
        direction: 0.0,
        z_floor: 0.5,
    };

    pub fn new(speed_ref: f64, direction: f64) -> Self {
        WindProfile {
            speed_ref,
            direction,
            ..WindProfile::CALM
        }
    }

    pub fn speed(&self, z: f64) -> f64 {
        if self.speed_ref == 0.0 {
            return 0.0;
        }
        self.speed_ref * powf(z.max(self.z_floor) / self.z_ref, self.exponent)
    }

    pub fn velocity(&self, z: f64) -> Vec3 {
        let s = self.speed(z);
        Vec3::new(s * cos(self.direction), s * sin(self.direction), 0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isa_reference_values() {
        let sl = isa(0.0);
        assert!((sl.density - 1.225).abs() < 1e-3);
        assert!((sl.temperature - 288.15).abs() < 1e-9);
        let h5 = isa(5000.0);
        assert!((h5.density - 0.7364).abs() < 1e-3);
        let h11 = isa(11_000.0);
        assert!((h11.temperature - 216.65).abs() < 1e-9);
        assert!((h11.density - 0.3639).abs() < 1e-3);
        assert!(isa(15_000.0).density < h11.density);
    }

    #[test]
    fn wind_power_law() {
        let w = WindProfile::new(6.0, 0.0);
        assert!((w.speed(10.0) - 6.0).abs() < 1e-12);
        let ratio = w.speed(1000.0) / w.speed(10.0);
        assert!((ratio - powf(100.0, 1.0 / 7.0)).abs() < 1e-12);
        assert!(w.speed(-5.0) > 0.0);
        let v = WindProfile::new(5.0, core::f64::consts::FRAC_PI_2).velocity(10.0);
        assert!(v.x.abs() < 1e-12 && (v.y - 5.0).abs() < 1e-12);
    }
}

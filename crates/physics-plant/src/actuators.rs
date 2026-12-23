//! Thrust-vector-control gimbal and engine thrust response.

use math3d::clamp;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GimbalParams {
    /// Deflection limit per axis, rad.
    pub max_angle: f64,
    /// Slew-rate limit per axis, rad/s.
    pub max_rate: f64,
    /// First-order servo time constant, s.
    pub time_constant: f64,
}

impl Default for GimbalParams {
    fn default() -> Self {
        GimbalParams {
            max_angle: 8f64.to_radians(),
            max_rate: 25f64.to_radians(),
            time_constant: 0.04,
        }
    }
}

/// Two-axis gimbal servo: first-order lag towards the (clamped) command, with
/// the commanded slew rate saturated. A stuck axis holds its position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GimbalActuator {
    pub params: GimbalParams,
    pub angle: [f64; 2],
    pub stuck: [bool; 2],
}

impl GimbalActuator {
    pub fn new(params: GimbalParams) -> Self {
        GimbalActuator {
            params,
            angle: [0.0; 2],
            stuck: [false; 2],
        }
    }

    /// Advance the servo by `dt` towards `command` (rad per axis).
    pub fn step(&mut self, command: [f64; 2], dt: f64) {
        let p = self.params;
        for i in 0..2 {
            if self.stuck[i] {
                continue;
            }
            let target = clamp(command[i], -p.max_angle, p.max_angle);
            // Exact first-order response over dt, capped by the slew limit.
            let lag_step = (target - self.angle[i]) * (1.0 - math3d::exp(-dt / p.time_constant));
            let max_step = p.max_rate * dt;
            self.angle[i] = clamp(
                self.angle[i] + clamp(lag_step, -max_step, max_step),
                -p.max_angle,
                p.max_angle,
            );
        }
    }
}

/// Engine thrust with a first-order response, throttle limits and an
/// efficiency factor `eta` that models derating or engine-out in a cluster
/// (actual thrust = throttle * max_thrust * eta).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EngineModel {
    pub max_thrust: f64,
    pub min_throttle: f64,
    pub time_constant: f64,
    pub eta: f64,
    pub thrust: f64,
}

impl EngineModel {
    pub fn new(max_thrust: f64, min_throttle: f64, time_constant: f64) -> Self {
        EngineModel {
            max_thrust,
            min_throttle,
            time_constant,
            eta: 1.0,
            thrust: 0.0,
        }
    }

    /// Throttle as the engine executes it: zero (shutdown) or within
    /// `[min_throttle, 1]`.
    pub fn effective_throttle(&self, throttle: f64) -> f64 {
        if throttle <= 0.0 {
            0.0
        } else {
            clamp(throttle, self.min_throttle, 1.0)
        }
    }

    pub fn step(&mut self, throttle: f64, has_propellant: bool, dt: f64) {
        let target = if has_propellant {
            self.effective_throttle(throttle) * self.max_thrust * self.eta
        } else {
            0.0
        };
        let a = 1.0 - math3d::exp(-dt / self.time_constant);
        self.thrust += (target - self.thrust) * a;
        if !has_propellant {
            self.thrust = 0.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gimbal_first_order_step() {
        let mut g = GimbalActuator::new(GimbalParams {
            max_angle: 0.2,
            max_rate: 10.0,
            time_constant: 0.05,
        });
        let cmd = 0.01;
        let dt = 0.001;
        for k in 1..=200 {
            g.step([cmd, 0.0], dt);
            let t = k as f64 * dt;
            let expected = cmd * (1.0 - (-t / 0.05f64).exp());
            assert!((g.angle[0] - expected).abs() < 1e-12, "t={t}");
        }
    }

    #[test]
    fn gimbal_rate_and_angle_limits() {
        let p = GimbalParams::default();
        let mut g = GimbalActuator::new(p);
        let dt = 0.001;
        let mut prev = 0.0;
        for _ in 0..2000 {
            g.step([1.0, -1.0], dt);
            let rate = (g.angle[0] - prev) / dt;
            assert!(rate <= p.max_rate + 1e-9);
            prev = g.angle[0];
        }
        assert!((g.angle[0] - p.max_angle).abs() < 1e-12);
        assert!((g.angle[1] + p.max_angle).abs() < 1e-12);
    }

    #[test]
    fn stuck_axis_holds() {
        let mut g = GimbalActuator::new(GimbalParams::default());
        g.step([0.05, 0.05], 0.1);
        let held = g.angle[1];
        g.stuck[1] = true;
        for _ in 0..100 {
            g.step([-0.1, -0.1], 0.01);
        }
        assert_eq!(g.angle[1], held);
        assert!(g.angle[0] < 0.0);
    }

    #[test]
    fn engine_limits_and_derate() {
        let mut e = EngineModel::new(1000.0, 0.3, 0.05);
        assert_eq!(e.effective_throttle(0.1), 0.3);
        assert_eq!(e.effective_throttle(0.0), 0.0);
        assert_eq!(e.effective_throttle(2.0), 1.0);
        e.eta = 0.75;
        for _ in 0..1000 {
            e.step(1.0, true, 0.001);
        }
        assert!((e.thrust - 750.0).abs() < 1e-3);
        e.step(1.0, false, 0.001);
        assert_eq!(e.thrust, 0.0);
    }
}

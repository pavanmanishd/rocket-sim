//! Rigid-body equations of motion and the fixed-step RK4 integrator.

use crate::atmosphere::{isa, WindProfile};
use crate::vehicle::VehicleParams;
use math3d::{cos, sin, Quat, Vec3, G0};

/// Full plant state. Position/velocity in the ENU world frame (CoM), attitude
/// body-to-world, angular rate in body axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidState {
    pub pos: Vec3,
    pub vel: Vec3,
    pub att: Quat,
    pub omega: Vec3,
    pub prop_mass: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Derivative {
    pub dpos: Vec3,
    pub dvel: Vec3,
    pub datt: Quat,
    pub domega: Vec3,
    pub dprop: f64,
}

impl RigidState {
    pub fn add_scaled(&self, d: &Derivative, h: f64) -> RigidState {
        RigidState {
            pos: self.pos + d.dpos * h,
            vel: self.vel + d.dvel * h,
            att: self.att.add_scaled(d.datt, h),
            omega: self.omega + d.domega * h,
            prop_mass: self.prop_mass + d.dprop * h,
        }
    }

    pub fn mass(&self, params: &VehicleParams) -> f64 {
        params.dry_mass + self.prop_mass.max(0.0)
    }

    /// World-frame position of the landing-gear reference point.
    pub fn gear_point(&self, params: &VehicleParams) -> Vec3 {
        self.pos + self.att.rotate(Vec3::new(0.0, 0.0, -params.gear_height))
    }
}

/// Inputs held constant across one integration substep.
#[derive(Clone, Copy, Debug)]
pub struct ForceInputs {
    /// Thrust magnitude, N.
    pub thrust: f64,
    /// Gimbal deflections (rad): axis 0 tilts thrust towards body +x, axis 1
    /// towards body +y.
    pub gimbal: [f64; 2],
    /// Reaction-control torque in body axes, N m.
    pub rcs_torque: Vec3,
    pub wind: WindProfile,
}

/// Unit thrust direction in body axes for the given gimbal deflections.
pub fn thrust_direction_body(gimbal: [f64; 2]) -> Vec3 {
    let (gx, gy) = (gimbal[0], gimbal[1]);
    Vec3::new(sin(gx) * cos(gy), sin(gy), cos(gx) * cos(gy))
}

/// Aerodynamic drag in the world frame, acting through the CoM.
pub fn drag_force(params: &VehicleParams, s: &RigidState, wind: &WindProfile) -> Vec3 {
    let v_rel = s.vel - wind.velocity(s.pos.z);
    let rho = isa(s.pos.z).density;
    v_rel * (-0.5 * rho * params.cd_area * v_rel.norm())
}

/// Non-gravitational force in body axes (thrust + drag), N.
fn contact_free_force_body(
    params: &VehicleParams,
    s: &RigidState,
    inp: &ForceInputs,
) -> (Vec3, Vec3) {
    let thrust_b = thrust_direction_body(inp.gimbal) * inp.thrust;
    let drag_b = s.att.rotate_inv(drag_force(params, s, &inp.wind));
    (thrust_b, drag_b)
}

/// Specific force an ideal body-mounted accelerometer at the CoM measures.
pub fn specific_force_body(params: &VehicleParams, s: &RigidState, inp: &ForceInputs) -> Vec3 {
    let (thrust_b, drag_b) = contact_free_force_body(params, s, inp);
    (thrust_b + drag_b) / s.mass(params)
}

pub fn derivative(params: &VehicleParams, s: &RigidState, inp: &ForceInputs) -> Derivative {
    let m = s.mass(params);
    let (thrust_b, drag_b) = contact_free_force_body(params, s, inp);
    let accel = s.att.rotate((thrust_b + drag_b) / m) + Vec3::new(0.0, 0.0, -G0);

    let lever = Vec3::new(0.0, 0.0, -params.gimbal_arm);
    let torque = lever.cross(thrust_b) + inp.rcs_torque;
    let inertia = params.inertia(s.prop_mass);
    let h = s.omega.hadamard(inertia);
    let rhs = torque - s.omega.cross(h);
    let domega = Vec3::new(rhs.x / inertia.x, rhs.y / inertia.y, rhs.z / inertia.z);

    let dprop = if s.prop_mass > 0.0 {
        -inp.thrust * params.alpha()
    } else {
        0.0
    };

    Derivative {
        dpos: s.vel,
        dvel: accel,
        datt: s.att.derivative(s.omega),
        domega,
        dprop,
    }
}

/// One classical fourth-order Runge-Kutta step; the attitude quaternion is
/// renormalized afterwards.
pub fn rk4_step<F: Fn(&RigidState) -> Derivative>(s: &RigidState, h: f64, f: F) -> RigidState {
    let k1 = f(s);
    let k2 = f(&s.add_scaled(&k1, 0.5 * h));
    let k3 = f(&s.add_scaled(&k2, 0.5 * h));
    let k4 = f(&s.add_scaled(&k3, h));
    let sum = Derivative {
        dpos: k1.dpos + (k2.dpos + k3.dpos) * 2.0 + k4.dpos,
        dvel: k1.dvel + (k2.dvel + k3.dvel) * 2.0 + k4.dvel,
        datt: Quat::new(
            k1.datt.w + 2.0 * (k2.datt.w + k3.datt.w) + k4.datt.w,
            k1.datt.x + 2.0 * (k2.datt.x + k3.datt.x) + k4.datt.x,
            k1.datt.y + 2.0 * (k2.datt.y + k3.datt.y) + k4.datt.y,
            k1.datt.z + 2.0 * (k2.datt.z + k3.datt.z) + k4.datt.z,
        ),
        domega: k1.domega + (k2.domega + k3.domega) * 2.0 + k4.domega,
        dprop: k1.dprop + 2.0 * (k2.dprop + k3.dprop) + k4.dprop,
    };
    let mut next = s.add_scaled(&sum, h / 6.0);
    next.att = next.att.normalized();
    next
}

#[cfg(test)]
mod tests {
    use super::*;
    use math3d::ln;

    fn vacuum_params() -> VehicleParams {
        VehicleParams {
            cd_area: 0.0,
            ..VehicleParams::default()
        }
    }

    fn inputs(thrust: f64) -> ForceInputs {
        ForceInputs {
            thrust,
            gimbal: [0.0; 2],
            rcs_torque: Vec3::ZERO,
            wind: WindProfile::CALM,
        }
    }

    fn state(pos: Vec3, vel: Vec3, omega: Vec3, prop: f64) -> RigidState {
        RigidState {
            pos,
            vel,
            att: Quat::IDENTITY,
            omega,
            prop_mass: prop,
        }
    }

    #[test]
    fn free_fall_matches_analytic() {
        let p = vacuum_params();
        let mut s = state(
            Vec3::new(1.0, 2.0, 1000.0),
            Vec3::new(3.0, -1.0, 5.0),
            Vec3::ZERO,
            100.0,
        );
        let inp = inputs(0.0);
        let h = 0.001;
        let n = 8000;
        for _ in 0..n {
            s = rk4_step(&s, h, |x| derivative(&p, x, &inp));
        }
        let t = h * n as f64;
        let z = 1000.0 + 5.0 * t - 0.5 * G0 * t * t;
        assert!((s.pos.z - z).abs() < 1e-8);
        assert!((s.pos.x - (1.0 + 3.0 * t)).abs() < 1e-9);
        assert!((s.vel.z - (5.0 - G0 * t)).abs() < 1e-9);
        assert_eq!(s.prop_mass, 100.0);
    }

    /// Vertical burn at constant thrust: closed-form rocket equation with gravity.
    fn rocket_analytic(m0: f64, mdot: f64, thrust: f64, t: f64) -> (f64, f64) {
        let ve = thrust / mdot;
        let m = m0 - mdot * t;
        let v = ve * ln(m0 / m) - G0 * t;
        let int_ln = t * ln(m0) + t - (m0 * ln(m0) - m * ln(m)) / mdot;
        let z = ve * int_ln - 0.5 * G0 * t * t;
        (z, v)
    }

    fn integrate_burn(h: f64, t_end: f64) -> RigidState {
        let p = vacuum_params();
        let inp = inputs(30_000.0);
        let mut s = state(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, 400.0);
        let n = (t_end / h).round() as usize;
        for _ in 0..n {
            s = rk4_step(&s, h, |x| derivative(&p, x, &inp));
        }
        s
    }

    #[test]
    fn rk4_rocket_equation_and_fourth_order_convergence() {
        let p = vacuum_params();
        let thrust = 30_000.0;
        let mdot = thrust * p.alpha();
        let m0 = p.dry_mass + 400.0;
        let t_end = 10.0;
        let (z_ref, v_ref) = rocket_analytic(m0, mdot, thrust, t_end);

        let fine = integrate_burn(0.001, t_end);
        assert!(
            (fine.pos.z - z_ref).abs() < 1e-7,
            "{} vs {}",
            fine.pos.z,
            z_ref
        );
        assert!((fine.vel.z - v_ref).abs() < 1e-8);
        assert!((fine.prop_mass - (400.0 - mdot * t_end)).abs() < 1e-9);

        let e1 = (integrate_burn(2.0, t_end).pos.z - z_ref).abs();
        let e2 = (integrate_burn(1.0, t_end).pos.z - z_ref).abs();
        let ratio = e1 / e2;
        assert!(ratio > 12.0 && ratio < 20.0, "convergence ratio {ratio}");
    }

    #[test]
    fn mass_depletion_rate() {
        let p = vacuum_params();
        let inp = inputs(20_000.0);
        let mut s = state(Vec3::new(0.0, 0.0, 5000.0), Vec3::ZERO, Vec3::ZERO, 300.0);
        for _ in 0..5000 {
            s = rk4_step(&s, 0.001, |x| derivative(&p, x, &inp));
        }
        let expected = 300.0 - 20_000.0 * 5.0 / (p.isp * G0);
        assert!((s.prop_mass - expected).abs() < 1e-9);
    }

    #[test]
    fn torque_free_motion_conserves_momentum_and_unit_quaternion() {
        let p = vacuum_params();
        let inp = inputs(0.0);
        let mut s = state(
            Vec3::new(0.0, 0.0, 1e4),
            Vec3::ZERO,
            Vec3::new(0.4, -0.25, 3.0),
            250.0,
        );
        let inertia = p.inertia(s.prop_mass);
        let momentum = |s: &RigidState| s.att.rotate(s.omega.hadamard(inertia));
        let energy = |s: &RigidState| 0.5 * s.omega.dot(s.omega.hadamard(inertia));
        let h0 = momentum(&s);
        let e0 = energy(&s);
        for _ in 0..20_000 {
            s = rk4_step(&s, 0.001, |x| derivative(&p, x, &inp));
            assert!((s.att.norm() - 1.0).abs() < 1e-12);
        }
        assert!((momentum(&s) - h0).norm() / h0.norm() < 1e-9);
        assert!((energy(&s) - e0).abs() / e0 < 1e-9);
        // The body rate precesses: it must not have stayed fixed.
        assert!((s.omega - Vec3::new(0.4, -0.25, 3.0)).norm() > 0.1);
    }

    #[test]
    fn gimbal_torque_sign() {
        // Thrust tilted towards body +x pushes the tail +x, pitching the nose to -x
        // (negative rotation about body y).
        let p = vacuum_params();
        let mut inp = inputs(30_000.0);
        inp.gimbal = [0.02, 0.0];
        let s = state(Vec3::new(0.0, 0.0, 1e3), Vec3::ZERO, Vec3::ZERO, 300.0);
        let d = derivative(&p, &s, &inp);
        assert!(d.domega.y < 0.0 && d.domega.x.abs() < 1e-12);
        inp.gimbal = [0.0, 0.02];
        let d = derivative(&p, &s, &inp);
        assert!(d.domega.x > 0.0 && d.domega.y.abs() < 1e-12);
    }

    #[test]
    fn drag_opposes_relative_wind() {
        let p = VehicleParams::default();
        let s = state(
            Vec3::new(0.0, 0.0, 100.0),
            Vec3::new(0.0, 0.0, -50.0),
            Vec3::ZERO,
            300.0,
        );
        let f = drag_force(&p, &s, &WindProfile::CALM);
        let expected = 0.5 * isa(100.0).density * p.cd_area * 2500.0;
        assert!((f.z - expected).abs() < 1e-9 && f.x == 0.0);
        let windy = WindProfile::new(10.0, 0.0);
        assert!(drag_force(&p, &s, &windy).x > 0.0);
    }
}

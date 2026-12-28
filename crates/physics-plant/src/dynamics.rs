//! Equations of motion: variable-mass rigid body with a moving CoM, centre-of-
//! pressure aerodynamics, live thrust lever arm, jet damping and a coupled
//! two-axis propellant slosh mode; plus the fixed-step RK4 integrator.
//!
//! Notation (body axes unless stated): `m_r` rigid mass, `z_r` rigid CoM
//! station, `r_x = (0, 0, z_x - z_r)` lever arm of station `z_x`.
//!
//! ```text
//! translation   m_r a = R (F_T + F_A + F_S) + m_r g
//! rotation      I w' = tau - w x (I w) - I' w - mdot_e r_e x (w x r_e)
//!               tau  = r_g x F_T + r_cp x F_A + r_s x F_S + tau_RCS
//! slosh         d'' = -F_lat / m_s - f_lat - [w' x p + w x (w x p) + 2 w x d']_lat,
//!               F_lat = k d + c d',  k = m_s w_s^2,  c = 2 zeta m_s w_s,  p = r_s + d
//! ```
//!
//! `F_S = (F_lat, -N)` is the force of the slosh mass on the tank; `N` is the
//! axial constraint force that makes the tank carry the slosh mass, solved in
//! closed form. `f = (F_T + F_A + F_S) / m_r` is the specific force the IMU
//! measures at the rigid CoM.

use crate::atmosphere::{isa, WindProfile};
use crate::vehicle::VehicleParams;
use math3d::{cos, sin, sqrt, Quat, Vec3, G0};

/// Full plant state. Position/velocity of the rigid-body CoM in the ENU world
/// frame, attitude body-to-world, angular rate in body axes, and the slosh
/// mass displacement / velocity relative to its neutral point (body x/y; the z
/// component is always zero).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidState {
    pub pos: Vec3,
    pub vel: Vec3,
    pub att: Quat,
    pub omega: Vec3,
    pub prop_mass: f64,
    pub slosh_pos: Vec3,
    pub slosh_vel: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct Derivative {
    pub dpos: Vec3,
    pub dvel: Vec3,
    pub datt: Quat,
    pub domega: Vec3,
    pub dprop: f64,
    pub dslosh_pos: Vec3,
    pub dslosh_vel: Vec3,
}

impl RigidState {
    /// Upright, at rest relative to its own motion, no slosh.
    pub fn new(pos: Vec3, vel: Vec3, att: Quat, omega: Vec3, prop_mass: f64) -> Self {
        RigidState {
            pos,
            vel,
            att,
            omega,
            prop_mass,
            slosh_pos: Vec3::ZERO,
            slosh_vel: Vec3::ZERO,
        }
    }

    pub fn add_scaled(&self, d: &Derivative, h: f64) -> RigidState {
        RigidState {
            pos: self.pos + d.dpos * h,
            vel: self.vel + d.dvel * h,
            att: self.att.add_scaled(d.datt, h),
            omega: self.omega + d.domega * h,
            prop_mass: self.prop_mass + d.dprop * h,
            slosh_pos: self.slosh_pos + d.dslosh_pos * h,
            slosh_vel: self.slosh_vel + d.dslosh_vel * h,
        }
    }

    pub fn mass(&self, params: &VehicleParams) -> f64 {
        params.dry_mass + self.prop_mass.max(0.0)
    }

    /// World-frame position of the landing-gear reference point (station 0).
    pub fn gear_point(&self, params: &VehicleParams) -> Vec3 {
        let z_r = params.mass_props(self.prop_mass).com_station;
        self.pos + self.att.rotate(Vec3::new(0.0, 0.0, -z_r))
    }

    /// Tank wall: keep the slosh mass within `max` of its neutral point and
    /// remove any outward velocity on contact (inelastic). The linear spring
    /// model only holds for small excursions; in a tumbling vehicle the
    /// centrifugal load would otherwise push the mass out without bound.
    pub fn constrain_slosh(&mut self, max: f64) {
        let n = self.slosh_pos.norm();
        if n > max {
            let u = self.slosh_pos / n;
            self.slosh_pos = u * max;
            let vr = self.slosh_vel.dot(u);
            if vr > 0.0 {
                self.slosh_vel -= u * vr;
            }
        }
    }

    /// Kinetic plus potential energy of the slosh oscillator, J.
    pub fn slosh_energy(&self, params: &VehicleParams, axial_accel: f64) -> f64 {
        let sp = params.mass_props(self.prop_mass).slosh;
        let k = sp.mass * sp.omega2_per_accel * axial_accel.max(0.0);
        0.5 * sp.mass * self.slosh_vel.norm_sq() + 0.5 * k * self.slosh_pos.norm_sq()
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

/// Everything one evaluation of the equations of motion produces.
#[derive(Clone, Copy, Debug)]
pub struct Eval {
    pub deriv: Derivative,
    /// Specific force at the rigid CoM (IMU), body axes, m/s^2.
    pub specific_force: Vec3,
    /// Aerodynamic force and its torque about the rigid CoM, body axes.
    pub aero_force: Vec3,
    pub aero_torque: Vec3,
    /// Force of the slosh mass on the tank, body axes.
    pub slosh_force: Vec3,
    /// Rigid CoM station, m.
    pub com_station: f64,
    /// Slosh natural frequency, rad/s.
    pub slosh_omega: f64,
}

/// Aerodynamic force at the centre of pressure, body axes: axial
/// `-q A C_A sign` along body z and normal `-q A C_N_alpha alpha` across it,
/// written as `-1/2 rho |v| (C_A A v_z e_z + C_N_alpha A v_lat)` using
/// `sin(alpha) = |v_lat| / |v|`. `v_air` is the air-relative velocity of the CP.
pub fn aero_force_body(params: &VehicleParams, rho: f64, v_air: Vec3) -> Vec3 {
    let k = -0.5 * rho * v_air.norm();
    Vec3::new(
        k * params.cn_alpha_area * v_air.x,
        k * params.cn_alpha_area * v_air.y,
        k * params.cd_area * v_air.z,
    )
}

pub fn evaluate(params: &VehicleParams, s: &RigidState, inp: &ForceInputs) -> Eval {
    let mp = params.mass_props(s.prop_mass);
    let m = mp.mass;
    let m_r = mp.rigid_mass;
    let z_r = mp.com_station;
    let w = s.omega;
    let lever = |station: f64| Vec3::new(0.0, 0.0, station - z_r);

    // Thrust at the gimbal pivot.
    let f_t = thrust_direction_body(inp.gimbal) * inp.thrust;
    let r_g = lever(params.gimbal_station);

    // Aerodynamics at the centre of pressure (includes rotation-induced flow).
    let r_cp = lever(params.cp_station);
    let v_air = s.att.rotate_inv(s.vel - inp.wind.velocity(s.pos.z)) + w.cross(r_cp);
    let f_a = aero_force_body(params, isa(s.pos.z).density, v_air);

    // Slosh mode.
    let sp = mp.slosh;
    let r_s = lever(sp.station);
    let p = r_s + s.slosh_pos;
    let axial = ((f_t.z + f_a.z) / m).max(0.0);
    let (f_lat, n_axial, w_s) = if sp.mass > 0.0 {
        let w_s = sqrt(sp.omega2_per_accel * axial);
        let k = sp.mass * w_s * w_s;
        let c = 2.0 * sp.damping * sp.mass * w_s;
        let f_lat = s.slosh_pos * k + s.slosh_vel * c;
        let e = w.cross(w.cross(p)) + w.cross(s.slosh_vel) * 2.0;
        let n = sp.mass / m * (f_t.z + f_a.z) + sp.mass * m_r / m * e.z;
        (Vec3::new(f_lat.x, f_lat.y, 0.0), n, w_s)
    } else {
        (Vec3::ZERO, 0.0, 0.0)
    };
    let f_s = Vec3::new(f_lat.x, f_lat.y, -n_axial);

    // Translation of the rigid CoM.
    let f_body = (f_t + f_a + f_s) / m_r;
    let accel = s.att.rotate(f_body) + Vec3::new(0.0, 0.0, -G0);

    // Rotation: variable-mass Euler equations with jet damping.
    let aero_torque = r_cp.cross(f_a);
    let torque = r_g.cross(f_t) + aero_torque + r_s.cross(f_s) + inp.rcs_torque;
    let (inertia, slope) = params.inertia_and_slope(s.prop_mass);
    let mdot_exhaust = if s.prop_mass > 0.0 {
        inp.thrust * params.alpha()
    } else {
        0.0
    };
    let i_dot = slope * (-mdot_exhaust);
    let r_e = lever(params.nozzle_exit_station);
    let jet = (w * r_e.norm_sq() - r_e * r_e.dot(w)) * mdot_exhaust;
    let rhs = torque - w.cross(w.hadamard(inertia)) - i_dot.hadamard(w) - jet;
    let domega = Vec3::new(rhs.x / inertia.x, rhs.y / inertia.y, rhs.z / inertia.z);

    // Slosh mass relative acceleration (lateral plane of the tank).
    let dslosh_vel = if sp.mass > 0.0 {
        let rel = domega.cross(p) + w.cross(w.cross(p)) + w.cross(s.slosh_vel) * 2.0;
        let a = -(f_lat / sp.mass) - f_body - rel;
        Vec3::new(a.x, a.y, 0.0)
    } else {
        // No sloshing liquid: the mode is frozen at rest.
        Vec3::ZERO
    };
    let dslosh_pos = if sp.mass > 0.0 {
        Vec3::new(s.slosh_vel.x, s.slosh_vel.y, 0.0)
    } else {
        Vec3::ZERO
    };

    Eval {
        deriv: Derivative {
            dpos: s.vel,
            dvel: accel,
            datt: s.att.derivative(w),
            domega,
            dprop: -mdot_exhaust,
            dslosh_pos,
            dslosh_vel,
        },
        specific_force: f_body,
        aero_force: f_a,
        aero_torque,
        slosh_force: f_s,
        com_station: z_r,
        slosh_omega: w_s,
    }
}

pub fn derivative(params: &VehicleParams, s: &RigidState, inp: &ForceInputs) -> Derivative {
    evaluate(params, s, inp).deriv
}

/// Specific force an ideal accelerometer at the rigid CoM measures.
pub fn specific_force_body(params: &VehicleParams, s: &RigidState, inp: &ForceInputs) -> Vec3 {
    evaluate(params, s, inp).specific_force
}

/// One classical fourth-order Runge-Kutta step; the attitude quaternion is
/// renormalized afterwards.
pub fn rk4_step<F: Fn(&RigidState) -> Derivative>(s: &RigidState, h: f64, f: F) -> RigidState {
    let k1 = f(s);
    let k2 = f(&s.add_scaled(&k1, 0.5 * h));
    let k3 = f(&s.add_scaled(&k2, 0.5 * h));
    let k4 = f(&s.add_scaled(&k3, h));
    let comb = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| a + (b + c) * 2.0 + d;
    let sum = Derivative {
        dpos: comb(k1.dpos, k2.dpos, k3.dpos, k4.dpos),
        dvel: comb(k1.dvel, k2.dvel, k3.dvel, k4.dvel),
        datt: Quat::new(
            k1.datt.w + 2.0 * (k2.datt.w + k3.datt.w) + k4.datt.w,
            k1.datt.x + 2.0 * (k2.datt.x + k3.datt.x) + k4.datt.x,
            k1.datt.y + 2.0 * (k2.datt.y + k3.datt.y) + k4.datt.y,
            k1.datt.z + 2.0 * (k2.datt.z + k3.datt.z) + k4.datt.z,
        ),
        domega: comb(k1.domega, k2.domega, k3.domega, k4.domega),
        dprop: k1.dprop + 2.0 * (k2.dprop + k3.dprop) + k4.dprop,
        dslosh_pos: comb(k1.dslosh_pos, k2.dslosh_pos, k3.dslosh_pos, k4.dslosh_pos),
        dslosh_vel: comb(k1.dslosh_vel, k2.dslosh_vel, k3.dslosh_vel, k4.dslosh_vel),
    };
    let mut next = s.add_scaled(&sum, h / 6.0);
    next.att = next.att.normalized();
    next
}

#[cfg(test)]
mod tests {
    use super::*;
    use math3d::ln;

    /// Pure rigid body in vacuum: no aerodynamics, no slosh.
    fn rigid_vacuum() -> VehicleParams {
        VehicleParams {
            cd_area: 0.0,
            cn_alpha_area: 0.0,
            slosh_enabled: false,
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
        RigidState::new(pos, vel, Quat::IDENTITY, omega, prop)
    }

    fn integrate(
        p: &VehicleParams,
        s: RigidState,
        inp: &ForceInputs,
        h: f64,
        t: f64,
    ) -> RigidState {
        let mut s = s;
        for _ in 0..(t / h).round() as usize {
            s = rk4_step(&s, h, |x| derivative(p, x, inp));
        }
        s
    }

    #[test]
    fn free_fall_matches_analytic() {
        let p = rigid_vacuum();
        let s0 = state(
            Vec3::new(1.0, 2.0, 1000.0),
            Vec3::new(3.0, -1.0, 5.0),
            Vec3::ZERO,
            100.0,
        );
        let s = integrate(&p, s0, &inputs(0.0), 0.001, 8.0);
        let t = 8.0;
        assert!((s.pos.z - (1000.0 + 5.0 * t - 0.5 * G0 * t * t)).abs() < 1e-8);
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
        (ve * int_ln - 0.5 * G0 * t * t, v)
    }

    #[test]
    fn rk4_rocket_equation_and_fourth_order_convergence() {
        // Slosh stays enabled: the axial constraint force must make the tank
        // carry the slosh mass, so the vehicle accelerates as its total mass.
        let p = VehicleParams {
            cd_area: 0.0,
            cn_alpha_area: 0.0,
            ..VehicleParams::default()
        };
        let thrust = 30_000.0;
        let mdot = thrust * p.alpha();
        let m0 = p.dry_mass + 400.0;
        let (z_ref, v_ref) = rocket_analytic(m0, mdot, thrust, 10.0);
        let s0 = state(Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, 400.0);
        let fine = integrate(&p, s0, &inputs(thrust), 0.001, 10.0);
        assert!(
            (fine.pos.z - z_ref).abs() < 1e-7,
            "{} vs {z_ref}",
            fine.pos.z
        );
        assert!((fine.vel.z - v_ref).abs() < 1e-8);
        assert!((fine.prop_mass - (400.0 - mdot * 10.0)).abs() < 1e-9);
        assert_eq!(fine.slosh_pos, Vec3::ZERO);
        let e1 = (integrate(&p, s0, &inputs(thrust), 2.0, 10.0).pos.z - z_ref).abs();
        let e2 = (integrate(&p, s0, &inputs(thrust), 1.0, 10.0).pos.z - z_ref).abs();
        let ratio = e1 / e2;
        assert!(ratio > 12.0 && ratio < 20.0, "convergence ratio {ratio}");
    }

    #[test]
    fn imu_reads_total_mass_specific_force_with_slosh_carried() {
        let p = VehicleParams::default();
        let s = state(Vec3::new(0.0, 0.0, 3000.0), Vec3::ZERO, Vec3::ZERO, 400.0);
        let e = evaluate(&p, &s, &inputs(30_000.0));
        let m = p.dry_mass + 400.0;
        assert!(e.slosh_force.z < 0.0);
        assert!((e.specific_force.z - 30_000.0 / m).abs() < 1e-9);
    }

    #[test]
    fn torque_free_motion_conserves_momentum_and_unit_quaternion() {
        let p = rigid_vacuum();
        let mut s = state(
            Vec3::new(0.0, 0.0, 1e4),
            Vec3::ZERO,
            Vec3::new(0.4, -0.25, 3.0),
            250.0,
        );
        let inertia = p.mass_props(s.prop_mass).inertia;
        let momentum = |s: &RigidState| s.att.rotate(s.omega.hadamard(inertia));
        let energy = |s: &RigidState| 0.5 * s.omega.dot(s.omega.hadamard(inertia));
        let (h0, e0) = (momentum(&s), energy(&s));
        let inp = inputs(0.0);
        for _ in 0..20_000 {
            s = rk4_step(&s, 0.001, |x| derivative(&p, x, &inp));
            assert!((s.att.norm() - 1.0).abs() < 1e-12);
        }
        assert!((momentum(&s) - h0).norm() / h0.norm() < 1e-9);
        assert!((energy(&s) - e0).abs() / e0 < 1e-9);
        assert!((s.omega - Vec3::new(0.4, -0.25, 3.0)).norm() > 0.1);
    }

    #[test]
    fn gimbal_torque_uses_live_lever_arm() {
        let p = rigid_vacuum();
        let mut inp = inputs(30_000.0);
        inp.gimbal = [0.02, 0.0];
        let at = |prop: f64| {
            let s = state(Vec3::new(0.0, 0.0, 1e3), Vec3::ZERO, Vec3::ZERO, prop);
            let i = p.mass_props(prop).inertia;
            derivative(&p, &s, &inp).domega.y * i.y
        };
        // Thrust tilted towards +x pitches the nose to -x: negative torque about y.
        let (full, empty) = (at(500.0), at(1.0));
        assert!(full < 0.0 && empty < 0.0);
        // tau_y = -(z_cm - z_gimbal) T sin(gx): the arm grows as the CoM rises.
        for (tau, prop) in [(full, 500.0), (empty, 1.0)] {
            let arm = p.mass_props(prop).com_station - p.gimbal_station;
            assert!((tau + arm * 30_000.0 * 0.02f64.sin()).abs() < 1e-6, "{tau}");
        }
        assert!(empty.abs() > full.abs());
        inp.gimbal = [0.0, 0.02];
        let s = state(Vec3::new(0.0, 0.0, 1e3), Vec3::ZERO, Vec3::ZERO, 300.0);
        let d = derivative(&p, &s, &inp);
        assert!(d.domega.x > 0.0 && d.domega.y.abs() < 1e-12);
    }

    #[test]
    fn centre_of_pressure_torque_sign_and_magnitude() {
        let p = VehicleParams {
            slosh_enabled: false,
            ..VehicleParams::default()
        };
        // Descending at 50 m/s through a 10 m/s wind blowing towards +x.
        let s = state(
            Vec3::new(0.0, 0.0, 100.0),
            Vec3::new(0.0, 0.0, -50.0),
            Vec3::ZERO,
            300.0,
        );
        let mut inp = inputs(0.0);
        inp.wind = WindProfile::new(10.0, 0.0);
        let e = evaluate(&p, &s, &inp);
        let w = inp.wind.speed(100.0);
        let v_air = Vec3::new(-w, 0.0, -50.0);
        let rho = isa(100.0).density;
        let fx = 0.5 * rho * v_air.norm() * p.cn_alpha_area * w;
        assert!((e.aero_force.x - fx).abs() < 1e-9);
        assert!((e.aero_force.z - 0.5 * rho * v_air.norm() * p.cd_area * 50.0).abs() < 1e-9);
        // CP above the CoM: the normal force tips the nose downwind, aligning the
        // leading (engine) end with the relative flow (static stability, tail first).
        let arm = p.cp_station - e.com_station;
        assert!(arm > 0.0);
        assert!((e.aero_torque.y - arm * fx).abs() < 1e-9);
        assert!(e.aero_torque.x.abs() < 1e-12 && e.aero_torque.z.abs() < 1e-12);
        // Pitch rate induces a restoring (damping) normal force at the CP.
        let mut spin = s;
        spin.vel = Vec3::new(0.0, 0.0, -50.0);
        spin.omega = Vec3::new(0.0, 0.1, 0.0);
        let e = evaluate(&p, &spin, &inputs(0.0));
        assert!(e.aero_torque.y < 0.0, "aero damping {}", e.aero_torque.y);
    }

    #[test]
    fn jet_damping_and_inertia_rate_terms() {
        let p = rigid_vacuum();
        let thrust = 30_000.0;
        let s = state(
            Vec3::new(0.0, 0.0, 5e3),
            Vec3::ZERO,
            Vec3::new(0.2, 0.0, 0.0),
            400.0,
        );
        let d = derivative(&p, &s, &inputs(thrust));
        let mp = p.mass_props(400.0);
        let (i, slope) = p.inertia_and_slope(400.0);
        let mdot = thrust * p.alpha();
        let l_e = mp.com_station - p.nozzle_exit_station;
        let expected = -(slope.x * (-mdot) + mdot * l_e * l_e) / i.x * 0.2;
        assert!(
            (d.domega.x - expected).abs() < 1e-12,
            "{} vs {expected}",
            d.domega.x
        );
        assert!(d.domega.x < 0.0);
        // Net effect over a burn: the transverse rate decays; with no burn it holds.
        let burned = integrate(&p, s, &inputs(thrust), 0.002, 8.0);
        assert!(burned.omega.x < 0.2 * 0.95, "{}", burned.omega.x);
        let coast = integrate(&p, s, &inputs(0.0), 0.002, 8.0);
        assert!((coast.omega.x - 0.2).abs() < 1e-12);
    }

    fn hover_with_slosh(slosh_enabled: bool, d0: f64) -> Vec<(f64, RigidState)> {
        let p = VehicleParams {
            cd_area: 0.0,
            cn_alpha_area: 0.0,
            slosh_enabled,
            ..VehicleParams::default()
        };
        let mut s = state(Vec3::new(0.0, 0.0, 5e3), Vec3::ZERO, Vec3::ZERO, 300.0);
        s.slosh_pos = Vec3::new(d0, 0.0, 0.0);
        let thrust = s.mass(&p) * G0;
        let inp = inputs(thrust);
        let mut out = Vec::new();
        for k in 0..20_000 {
            if k % 10 == 0 {
                out.push((k as f64 * 0.001, s));
            }
            s = rk4_step(&s, 0.001, |x| derivative(&p, x, &inp));
        }
        out
    }

    #[test]
    fn slosh_decays_without_forcing() {
        let p = VehicleParams::default();
        let hist = hover_with_slosh(true, 0.1);
        let energy = |s: &RigidState| s.slosh_energy(&p, G0);
        let e0 = energy(&hist[0].1);
        let e_end = energy(&hist.last().unwrap().1);
        assert!(e0 > 0.0);
        // zeta = 0.03 at ~0.75 Hz: amplitude decays by exp(-zeta w t).
        assert!(e_end < 0.05 * e0, "slosh energy {e0} -> {e_end}");
        // Oscillation period close to the mode model (the body's reaction shifts it slightly).
        let w_s = (p.mass_props(300.0).slosh.omega2_per_accel * G0).sqrt();
        let crossings: Vec<f64> = hist
            .windows(2)
            .filter(|w| w[0].1.slosh_pos.x > 0.0 && w[1].1.slosh_pos.x <= 0.0)
            .map(|w| w[1].0)
            .collect();
        let period = (crossings[5] - crossings[1]) / 4.0;
        let model = 2.0 * core::f64::consts::PI / w_s;
        assert!(
            (period - model).abs() / model < 0.1,
            "period {period} vs {model}"
        );
    }

    #[test]
    fn slosh_reaction_moves_the_body() {
        let with = hover_with_slosh(true, 0.1);
        let without = hover_with_slosh(false, 0.1);
        let max_rate =
            |h: &Vec<(f64, RigidState)>| h.iter().map(|(_, s)| s.omega.norm()).fold(0.0, f64::max);
        let max_lat = |h: &Vec<(f64, RigidState)>| {
            h.iter()
                .map(|(_, s)| s.vel.horizontal_norm())
                .fold(0.0, f64::max)
        };
        assert!(max_rate(&with) > 1e-4, "slosh did not couple into attitude");
        assert!(max_lat(&with) > 1e-4);
        assert_eq!(max_rate(&without), 0.0);
        // Momentum exchange is oscillatory, not a runaway.
        assert!(max_rate(&with) < 0.05);
    }

    #[test]
    fn slosh_is_bounded_by_the_tank_wall_in_a_tumble() {
        let p = VehicleParams::default();
        let mut s = state(
            Vec3::new(0.0, 0.0, 5e3),
            Vec3::ZERO,
            Vec3::new(6.0, 0.0, 0.0),
            300.0,
        );
        s.slosh_pos = Vec3::new(0.1, 0.1, 0.0);
        let inp = inputs(35_000.0);
        for _ in 0..5000 {
            s = rk4_step(&s, 0.001, |x| derivative(&p, x, &inp));
            s.constrain_slosh(p.slosh_max_displacement);
            assert!(s.slosh_pos.norm() <= p.slosh_max_displacement + 1e-12);
            assert!(s.omega.is_finite() && s.vel.is_finite());
        }
    }
}

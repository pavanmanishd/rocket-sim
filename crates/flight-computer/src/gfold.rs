//! G-FOLD minimum-fuel powered-descent guidance via lossless convexification
//! (Acikmese & Ploen 2007; Blackmore, Acikmese & Scharf 2010).
//!
//! Change of variables: `z = ln m`, `u = Tc / m`, `sigma = Gamma / m`. Controls
//! are piecewise constant over `N` intervals of `dt = tf / N`, so the
//! discretized dynamics are exact for the convexified problem:
//!
//! ```text
//!   v[k+1] = v[k] + dt (u[k] + g + a_d[k])
//!   r[k+1] = r[k] + dt v[k] + dt^2/2 (u[k] + g + a_d[k])
//!   z[k+1] = z[k] - alpha dt sigma[k]
//! ```
//!
//! `a_d[k]` is a known non-thrust acceleration per interval; the flight
//! computer passes aerodynamic drag evaluated along the previous plan
//! (successive approximation), so the convex program stays exact in `u`.
//!
//! Objective: minimize `dt * sum(sigma)` (delta-v, equivalent to maximizing
//! final mass) plus a small tilt regularizer and the terminal-slack penalty.
//!
//! Constraints per node: `||u|| <= sigma`; pointing `u_z >= cos(theta_k) sigma`
//! (tighter on the last few intervals so the gate is reached upright);
//! thrust bounds expanded about `z0(t) = ln(m0 - alpha rho2 t)` (the
//! lowest reachable log-mass, so `z >= z0`): the upper bound
//! `sigma <= rho2 e^-z0 (1 - (z - z0))` is first order and conservative; the
//! lower bound `sigma >= rho1 e^-z0 (1 - (z - z0) + (z - z0)^2 / 2)` is second
//! order, written as a rotated second-order cone, and is conservative for
//! `z >= z0` because `e^-d <= 1 - d + d^2/2` for `d >= 0`;
//! glide slope `||r_xy - apex_xy|| tan(gamma) <= r_z - apex_z`; `||v|| <= v_max`;
//! `z[N] >= ln(m_dry)`. Terminal position/velocity are equalities made elastic
//! with an exact L1 penalty so every `tf` gives a solvable program; a candidate
//! counts as feasible only when the elastic slack is ~0.
//!
//! The states are eliminated (condensed), leaving `4N` control variables plus 12
//! slack variables, laid out as `[u_x(N), u_y(N), u_z(N), sigma(N), e+(6), e-(6)]`
//! so every constraint touches contiguous column runs. The program is solved by
//! [`crate::socp::Socp`].

use crate::socp::{Run, Settings, Socp, SolveInfo, SolveStatus};
use math3d::{cos, exp, ln, tan, Vec3, G0};

/// Number of discretization intervals.
pub const N: usize = 30;
/// No known non-thrust acceleration.
pub const NO_ACCEL: [Vec3; N] = [Vec3::ZERO; N];
const NVAR: usize = 4 * N + 12;
const UX: usize = 0;
const UY: usize = N;
const UZ: usize = 2 * N;
const SIG: usize = 3 * N;
const E_PLUS: usize = 4 * N;
const E_MINUS: usize = 4 * N + 6;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GfoldParams {
    pub isp: f64,
    pub dry_mass: f64,
    /// Lower / upper thrust bounds used by the planner, N.
    pub thrust_min: f64,
    pub thrust_max: f64,
    /// Maximum thrust tilt from vertical, rad.
    pub pointing_max: f64,
    /// Tighter pointing limit on the last `terminal_pointing_nodes` intervals
    /// so the vehicle reaches the terminal gate upright, rad.
    pub terminal_pointing_max: f64,
    pub terminal_pointing_nodes: usize,
    /// Glide-slope angle above the horizontal, rad.
    pub glide_slope: f64,
    pub v_max: f64,
    /// Cone apex for the glide slope (the touchdown CoM point).
    pub glide_apex: Vec3,
    pub target_pos: Vec3,
    pub target_vel: Vec3,
    /// L1 penalty per metre (or m/s) of terminal error, in m/s of delta-v.
    pub terminal_weight: f64,
    /// Weight of the tilt regularizer `dt * sum(sigma - u_z)` relative to
    /// delta-v. Thrust direction is free along minimum-thrust arcs; this small
    /// term picks the most vertical of the otherwise equal-fuel solutions.
    pub tilt_weight: f64,
    /// Total L1 terminal slack below which a solution counts as feasible.
    pub terminal_tol: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InitialState {
    pub pos: Vec3,
    pub vel: Vec3,
    pub mass: f64,
}

/// A solved trajectory, referenced to absolute flight-computer time `t0`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plan {
    pub t0: f64,
    pub tf: f64,
    pub dt: f64,
    pub r: [Vec3; N + 1],
    pub v: [Vec3; N + 1],
    pub z: [f64; N + 1],
    pub u: [Vec3; N],
    pub sigma: [f64; N],
    /// Known non-thrust acceleration per interval (drag feedforward), m/s^2.
    pub accel: [Vec3; N],
    /// Propellant used over the plan, kg.
    pub fuel: f64,
    /// L1 norm of the terminal elastic slack.
    pub terminal_error: f64,
    /// Penalized objective (delta-v plus weighted terminal error).
    pub cost: f64,
    pub iterations: usize,
}

impl Plan {
    pub const EMPTY: Plan = Plan {
        t0: 0.0,
        tf: 0.0,
        dt: 0.0,
        r: [Vec3::ZERO; N + 1],
        v: [Vec3::ZERO; N + 1],
        z: [0.0; N + 1],
        u: [Vec3::ZERO; N],
        sigma: [0.0; N],
        accel: [Vec3::ZERO; N],
        fuel: 0.0,
        terminal_error: 0.0,
        cost: f64::INFINITY,
        iterations: 0,
    };

    /// Reference position, velocity and thrust acceleration at absolute time `t`
    /// (exact within each zero-order-hold interval; clamped to the plan span).
    pub fn reference(&self, t: f64) -> (Vec3, Vec3, Vec3) {
        let g = Vec3::new(0.0, 0.0, -G0);
        let tau = (t - self.t0).clamp(0.0, self.tf);
        let mut k = (tau / self.dt) as usize;
        if k >= N {
            k = N - 1;
        }
        let s = tau - k as f64 * self.dt;
        let a = self.u[k] + g + self.accel[k];
        (
            self.r[k] + self.v[k] * s + a * (0.5 * s * s),
            self.v[k] + a * s,
            self.u[k],
        )
    }

    pub fn time_to_go(&self, t: f64) -> f64 {
        self.t0 + self.tf - t
    }
}

/// Fuel-optimal descent problem builder and solver for a fixed time of flight.
pub struct Gfold {
    socp: Socp,
}

impl Default for Gfold {
    fn default() -> Self {
        Gfold::new()
    }
}

impl Gfold {
    pub const fn new() -> Self {
        Gfold { socp: Socp::new() }
    }

    /// Solve for time of flight `tf` with known per-interval acceleration
    /// `accel` (e.g. drag); writes the result into `plan` (with `plan.t0 = t0`).
    /// Returns the solver report.
    pub fn solve(
        &mut self,
        p: &GfoldParams,
        x0: &InitialState,
        accel: &[Vec3; N],
        tf: f64,
        t0: f64,
        plan: &mut Plan,
    ) -> SolveInfo {
        let dt = tf / N as f64;
        let alpha = 1.0 / (p.isp * G0);
        let g = Vec3::new(0.0, 0.0, -G0);
        let z_init = ln(x0.mass);
        let cos_theta = cos(p.pointing_max);
        let tan_gamma = tan(p.glide_slope);
        let s = &mut self.socp;
        let built = (|| -> Result<(), crate::socp::BuildError> {
            s.reset(NVAR)?;
            for k in 0..N {
                s.set_cost(SIG + k, dt * (1.0 + p.tilt_weight));
                s.set_cost(UZ + k, -dt * p.tilt_weight);
            }
            for i in 0..12 {
                s.set_cost(E_PLUS + i, p.terminal_weight);
            }

            // Pointing: -u_z + cos(theta_k) sigma <= 0.
            let cos_terminal = cos(p.terminal_pointing_max);
            for k in 0..N {
                let c = if k + p.terminal_pointing_nodes >= N {
                    cos_terminal
                } else {
                    cos_theta
                };
                s.add_block(
                    false,
                    &[Run::col(UZ + k), Run::col(SIG + k)],
                    &[-1.0, c],
                    &[0.0],
                )?;
            }
            // Free response (zero thrust) under gravity plus the known accel.
            let free = |k: usize| {
                let mut r = x0.pos + x0.vel * (k as f64 * dt);
                let mut v = x0.vel;
                for j in 0..k {
                    let b = g + accel[j];
                    r += b * (dt * dt * (k as f64 - j as f64 - 0.5));
                    v += b * dt;
                }
                (r, v)
            };
            // Upper thrust bound (first order) about the reference log-mass
            // profile; row k touches sigma_0..=sigma_k.
            let z_ref =
                |k: usize| ln((x0.mass - alpha * p.thrust_max * k as f64 * dt).max(p.dry_mass));
            let mut val = [0.0; N];
            for k in 0..N {
                let z0 = z_ref(k);
                let a = p.thrust_max * exp(-z0);
                for v in &mut val[..k] {
                    *v = -a * alpha * dt;
                }
                val[k] = 1.0;
                s.add_block(
                    false,
                    &[Run::new(SIG, k + 1)],
                    &val[..=k],
                    &[a * (1.0 + z0 - z_init)],
                )?;
            }
            // Mass: alpha dt sum(sigma) <= z_init - ln(m_dry).
            val.fill(alpha * dt);
            s.add_block(false, &[Run::new(SIG, N)], &val, &[z_init - ln(p.dry_mass)])?;
            // Elastic slack non-negativity.
            for i in 0..12 {
                s.add_block(false, &[Run::col(E_PLUS + i)], &[-1.0], &[0.0])?;
            }

            // ||u_k|| <= sigma_k.
            for k in 0..N {
                s.add_block(
                    true,
                    &[
                        Run::col(SIG + k),
                        Run::col(UX + k),
                        Run::col(UY + k),
                        Run::col(UZ + k),
                    ],
                    &[
                        -1.0, 0.0, 0.0, 0.0, //
                        0.0, -1.0, 0.0, 0.0, //
                        0.0, 0.0, -1.0, 0.0, //
                        0.0, 0.0, 0.0, -1.0,
                    ],
                    &[0.0; 4],
                )?;
            }

            // Lower thrust bound (second order): with d = z_k - z0_k and
            // a = rho1 e^-z0, t = sigma_k - a (1 - d) >= a d^2 / 2, i.e. the
            // rotated cone ||(d, t - q)|| <= t + q with q = 1 / (2a).
            let mut lval = [0.0; 3 * N];
            for k in 0..N {
                let z0 = z_ref(k);
                let a = p.thrust_min * exp(-z0);
                let q = 0.5 / a;
                let len = k + 1;
                // s = h - G x rows: t + q, d, t - q.
                for j in 0..k {
                    lval[j] = a * alpha * dt;
                    lval[len + j] = alpha * dt;
                    lval[2 * len + j] = a * alpha * dt;
                }
                lval[k] = -1.0;
                lval[len + k] = 0.0;
                lval[2 * len + k] = -1.0;
                let h_d = z_init - z0;
                let h_t = a * (h_d - 1.0);
                s.add_block(
                    true,
                    &[Run::new(SIG, len)],
                    &lval[..3 * len],
                    &[h_t + q, h_d, h_t - q],
                )?;
            }

            // Glide slope and speed limit at nodes 1..=N. Both are prefix
            // cones: r_k depends on u_j (j < k) through dt^2 (k - j - 1/2) and
            // v_k through dt.
            s.set_prefix_layout([UX, UY, UZ], N)?;
            for k in 1..=N {
                let (rk_free, vk_free) = free(k);
                // Glide slope: (t, ex, ey) = ((r_z - apex_z)/tan(gamma), r_x - apex_x, r_y - apex_y).
                let h = [
                    (rk_free.z - p.glide_apex.z) / tan_gamma,
                    rk_free.x - p.glide_apex.x,
                    rk_free.y - p.glide_apex.y,
                ];
                s.add_prefix_cone(
                    k,
                    dt * dt * (k as f64 - 0.5),
                    -dt * dt,
                    &[2, 0, 1],
                    &[-1.0 / tan_gamma, -1.0, -1.0],
                    &h,
                )?;
                // Speed: (v_max, vx, vy, vz).
                let h = [p.v_max, vk_free.x, vk_free.y, vk_free.z];
                s.add_prefix_cone(k, dt, 0.0, &[-1, 0, 1, 2], &[0.0, -1.0, -1.0, -1.0], &h)?;
            }

            // Terminal equalities with elastic slack.
            let mut row = [0.0; NVAR];
            let (r_free, v_free) = free(N);
            for axis in 0..3 {
                row.fill(0.0);
                for j in 0..N {
                    row[axis * N + j] = dt * dt * (N as f64 - j as f64 - 0.5);
                }
                row[E_PLUS + axis] = -1.0;
                row[E_MINUS + axis] = 1.0;
                s.add_equality(&row, p.target_pos[axis] - r_free[axis])?;
            }
            for axis in 0..3 {
                row.fill(0.0);
                for j in 0..N {
                    row[axis * N + j] = dt;
                }
                row[E_PLUS + 3 + axis] = -1.0;
                row[E_MINUS + 3 + axis] = 1.0;
                s.add_equality(&row, p.target_vel[axis] - v_free[axis])?;
            }
            Ok(())
        })();

        if built.is_err() {
            plan.cost = f64::INFINITY;
            return SolveInfo {
                status: SolveStatus::NumericalError,
                iterations: 0,
                primal_cost: f64::NAN,
                dual_cost: f64::NAN,
                primal_residual: f64::NAN,
                dual_residual: f64::NAN,
                gap: f64::NAN,
            };
        }

        let info = s.solve(&Settings::default());
        let x = s.x();
        plan.t0 = t0;
        plan.tf = tf;
        plan.dt = dt;
        plan.iterations = info.iterations;
        plan.r[0] = x0.pos;
        plan.v[0] = x0.vel;
        plan.z[0] = z_init;
        plan.accel = *accel;
        for k in 0..N {
            let u = Vec3::new(x[UX + k], x[UY + k], x[UZ + k]);
            plan.u[k] = u;
            plan.sigma[k] = x[SIG + k];
            let a = u + g + accel[k];
            plan.r[k + 1] = plan.r[k] + plan.v[k] * dt + a * (0.5 * dt * dt);
            plan.v[k + 1] = plan.v[k] + a * dt;
            plan.z[k + 1] = plan.z[k] - alpha * dt * plan.sigma[k];
        }
        let mut err = 0.0;
        for i in 0..12 {
            err += x[E_PLUS + i].abs();
        }
        plan.terminal_error = err;
        plan.fuel = x0.mass - exp(plan.z[N]);
        plan.cost = if info.status == SolveStatus::Optimal {
            info.primal_cost
        } else {
            f64::INFINITY
        };
        info
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;

    pub(crate) fn params() -> GfoldParams {
        GfoldParams {
            isp: 260.0,
            dry_mass: 1500.0,
            thrust_min: 0.33 * 40_000.0,
            thrust_max: 0.85 * 40_000.0,
            pointing_max: 20f64.to_radians(),
            terminal_pointing_max: 20f64.to_radians(),
            terminal_pointing_nodes: 0,
            glide_slope: 45f64.to_radians(),
            v_max: 100.0,
            glide_apex: Vec3::new(0.0, 0.0, 3.5),
            target_pos: Vec3::new(0.0, 0.0, 18.5),
            target_vel: Vec3::new(0.0, 0.0, -4.0),
            terminal_weight: 10.0,
            tilt_weight: 0.0,
            terminal_tol: 0.05,
        }
    }

    fn x0() -> InitialState {
        InitialState {
            pos: Vec3::new(180.0, -120.0, 1500.0),
            vel: Vec3::new(-10.0, 8.0, -60.0),
            mass: 2020.0,
        }
    }

    fn check_constraints(p: &GfoldParams, x0: &InitialState, plan: &Plan) {
        let tol = 1e-4;
        let alpha = 1.0 / (p.isp * G0);
        assert_eq!(plan.r[0], x0.pos);
        assert_eq!(plan.v[0], x0.vel);
        assert!(
            plan.terminal_error < p.terminal_tol,
            "terminal error {}",
            plan.terminal_error
        );
        assert!(
            (plan.r[N] - p.target_pos).norm() < 0.05,
            "r_N {:?}",
            plan.r[N]
        );
        assert!(
            (plan.v[N] - p.target_vel).norm() < 0.05,
            "v_N {:?}",
            plan.v[N]
        );
        assert!(exp(plan.z[N]) >= p.dry_mass - 1e-6);
        for k in 0..N {
            let u = plan.u[k];
            let sigma = plan.sigma[k];
            // Lossless convexification: the relaxation is tight.
            assert!(
                (u.norm() - sigma).abs() < 1e-3 * sigma.max(1.0),
                "k={k} |u|={} sigma={sigma}",
                u.norm()
            );
            // Pointing cone.
            assert!(
                u.z >= cos(p.pointing_max) * u.norm() - tol,
                "pointing k={k}"
            );
            // Thrust bounds on the physical thrust T = sigma * m: both
            // expansions are conservative, so neither bound may be violated
            // beyond solver tolerance.
            let m = exp(plan.z[k]);
            let thrust = sigma * m;
            assert!(
                thrust <= p.thrust_max * (1.0 + 1e-6),
                "upper k={k} T={thrust}"
            );
            assert!(
                thrust >= p.thrust_min * (1.0 - 5e-3),
                "lower k={k} T={thrust}"
            );
            // Mass flow consistency.
            let dz = plan.z[k] - plan.z[k + 1];
            assert!((dz - alpha * plan.dt * sigma).abs() < 1e-12);
        }
        let tan_gamma = tan(p.glide_slope);
        for k in 1..=N {
            let d = plan.r[k] - p.glide_apex;
            assert!(
                d.horizontal_norm() * tan_gamma <= d.z + 1e-3,
                "glide slope k={k}"
            );
            assert!(plan.v[k].norm() <= p.v_max + 1e-3, "speed k={k}");
        }
    }

    #[test]
    fn nominal_solution_satisfies_constraints() {
        let p = params();
        let x0 = x0();
        let mut g = std::boxed::Box::new(Gfold::new());
        let mut plan = Plan::EMPTY;
        let info = g.solve(&p, &x0, &NO_ACCEL, 30.0, 0.0, &mut plan);
        assert_eq!(info.status, SolveStatus::Optimal, "{info:?}");
        check_constraints(&p, &x0, &plan);
        assert!(plan.fuel > 100.0 && plan.fuel < 400.0, "fuel {}", plan.fuel);
    }

    #[test]
    fn plan_reference_interpolates_nodes_exactly() {
        let p = params();
        let x0 = x0();
        let mut g = std::boxed::Box::new(Gfold::new());
        let mut plan = Plan::EMPTY;
        g.solve(&p, &x0, &NO_ACCEL, 28.0, 5.0, &mut plan);
        for k in [0usize, 7, 19] {
            let (r, v, u) = plan.reference(5.0 + k as f64 * plan.dt);
            assert!((r - plan.r[k]).norm() < 1e-9 && (v - plan.v[k]).norm() < 1e-9);
            assert_eq!(u, plan.u[k]);
        }
        let (r, v, _) = plan.reference(5.0 + 28.0);
        assert!((r - plan.r[N]).norm() < 1e-6 && (v - plan.v[N]).norm() < 1e-6);
    }

    #[test]
    fn vertical_fixed_tf_delta_v_matches_boundary_conditions() {
        // In 1-D with fixed tf the delta-v is pinned by the boundary conditions:
        // sum(sigma) dt = (v_f - v_0)_z + g tf. The solution must reproduce it and
        // stay vertical.
        let p = params();
        let x0 = InitialState {
            pos: Vec3::new(0.0, 0.0, 1200.0),
            vel: Vec3::new(0.0, 0.0, -50.0),
            mass: 2000.0,
        };
        let mut g = std::boxed::Box::new(Gfold::new());
        let mut plan = Plan::EMPTY;
        let tf = 26.0;
        let info = g.solve(&p, &x0, &NO_ACCEL, tf, 0.0, &mut plan);
        assert_eq!(info.status, SolveStatus::Optimal);
        check_constraints(&p, &x0, &plan);
        let dv: f64 = plan.sigma.iter().sum::<f64>() * plan.dt;
        let expected = (p.target_vel.z - x0.vel.z) + G0 * tf;
        assert!((dv - expected).abs() < 1e-4, "{dv} vs {expected}");
        for k in 0..N {
            assert!(plan.u[k].horizontal_norm() < 1e-4);
        }
    }

    #[test]
    fn known_acceleration_enters_the_dynamics() {
        // Constant 1.5 m/s^2 upward "drag": the vertical fixed-tf delta-v drops by
        // exactly 1.5 * tf and the propagated trajectory still meets the target.
        let p = params();
        let x0 = InitialState {
            pos: Vec3::new(0.0, 0.0, 1200.0),
            vel: Vec3::new(0.0, 0.0, -50.0),
            mass: 2000.0,
        };
        let accel = [Vec3::new(0.0, 0.0, 1.5); N];
        let mut g = std::boxed::Box::new(Gfold::new());
        let mut plan = Plan::EMPTY;
        let tf = 26.0;
        let info = g.solve(&p, &x0, &accel, tf, 0.0, &mut plan);
        assert_eq!(info.status, SolveStatus::Optimal);
        check_constraints(&p, &x0, &plan);
        let dv: f64 = plan.sigma.iter().sum::<f64>() * plan.dt;
        let expected = (p.target_vel.z - x0.vel.z) + (G0 - 1.5) * tf;
        assert!((dv - expected).abs() < 1e-4, "{dv} vs {expected}");
        let (r, _, _) = plan.reference(tf);
        assert!((r - p.target_pos).norm() < 0.05);
    }

    #[test]
    #[ignore]
    fn solve_timing() {
        let p = params();
        let x0 = x0();
        let mut g = std::boxed::Box::new(Gfold::new());
        let mut plan = Plan::EMPTY;
        let t = std::time::Instant::now();
        let mut iters = 0;
        for i in 0..50 {
            iters += g
                .solve(&p, &x0, &NO_ACCEL, 25.0 + 0.2 * i as f64, 0.0, &mut plan)
                .iterations;
        }
        std::eprintln!(
            "mean solve {:?}, mean iterations {}",
            t.elapsed() / 50,
            iters as f64 / 50.0
        );
    }

    #[test]
    fn too_short_time_of_flight_is_flagged_infeasible() {
        let p = params();
        let x0 = x0();
        let mut g = std::boxed::Box::new(Gfold::new());
        let mut plan = Plan::EMPTY;
        g.solve(&p, &x0, &NO_ACCEL, 8.0, 0.0, &mut plan);
        assert!(plan.terminal_error > p.terminal_tol);
    }

    #[test]
    fn fuel_grows_with_lower_max_thrust_or_is_infeasible() {
        let mut p = params();
        let x0 = x0();
        let mut g = std::boxed::Box::new(Gfold::new());
        let mut nominal = Plan::EMPTY;
        g.solve(&p, &x0, &NO_ACCEL, 30.0, 0.0, &mut nominal);
        p.thrust_max *= 0.75;
        p.thrust_min *= 0.75;
        let mut derated = Plan::EMPTY;
        let info = g.solve(&p, &x0, &NO_ACCEL, 30.0, 0.0, &mut derated);
        assert_eq!(info.status, SolveStatus::Optimal);
        check_constraints(&p, &x0, &derated);
        assert!(derated.cost >= nominal.cost - 1e-6);
    }
}

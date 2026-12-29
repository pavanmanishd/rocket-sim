//! Replanning scheduler: golden-section search over the time of flight, one
//! SOCP solve per control tick so the per-tick cost stays bounded.

use crate::atmos::DragModel;
use crate::gfold::{Gfold, GfoldParams, InitialState, Plan, N};
use crate::socp::SolveStatus;
use math3d::Vec3;

const PHI: f64 = 0.618_033_988_749_894_9;

/// Incremental golden-section minimizer over `[lo, hi]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct GoldenState {
    pub lo: f64,
    pub hi: f64,
    pub c: f64,
    pub d: f64,
    pub fc: f64,
    pub fd: f64,
    pub have_c: bool,
    pub have_d: bool,
    pub pending_c: bool,
}

pub(crate) struct GuidanceCheckpoint<'a> {
    pub active: &'a Plan,
    pub has_plan: bool,
    pub previous: &'a Plan,
    pub has_previous: bool,
    pub best: &'a Plan,
    pub drag: Option<DragModel>,
    pub cycle_active: bool,
    pub snapshot: InitialState,
    pub t_snap: f64,
    pub params: &'a GfoldParams,
    pub golden: GoldenState,
    pub evals_left: u32,
    pub best_found: bool,
    pub stats: GuidanceStats,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Golden {
    lo: f64,
    hi: f64,
    c: f64,
    d: f64,
    fc: f64,
    fd: f64,
    have_c: bool,
    have_d: bool,
    pending_c: bool,
}

impl Golden {
    const fn new(lo: f64, hi: f64) -> Self {
        Golden {
            lo,
            hi,
            c: hi - PHI * (hi - lo),
            d: lo + PHI * (hi - lo),
            fc: 0.0,
            fd: 0.0,
            have_c: false,
            have_d: false,
            pending_c: true,
        }
    }

    fn next(&mut self) -> f64 {
        if !self.have_c {
            self.pending_c = true;
            return self.c;
        }
        if !self.have_d {
            self.pending_c = false;
            return self.d;
        }
        if self.fc <= self.fd {
            self.hi = self.d;
            self.d = self.c;
            self.fd = self.fc;
            self.c = self.hi - PHI * (self.hi - self.lo);
            self.have_c = false;
            self.pending_c = true;
            self.c
        } else {
            self.lo = self.c;
            self.c = self.d;
            self.fc = self.fd;
            self.d = self.lo + PHI * (self.hi - self.lo);
            self.have_d = false;
            self.pending_c = false;
            self.d
        }
    }

    fn report(&mut self, f: f64) {
        if self.pending_c {
            self.fc = f;
            self.have_c = true;
        } else {
            self.fd = f;
            self.have_d = true;
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GuidanceStats {
    /// SOCP solves performed.
    pub solves: u32,
    /// Solves that did not reach optimality (numerical failure / iteration cap).
    pub solve_failures: u32,
    /// Of those: stopped by the iteration cap,
    pub iteration_cap_hits: u32,
    /// returned an infeasibility certificate (e.g. tf too long for the fuel),
    pub infeasible_certificates: u32,
    /// or hit a numerical breakdown (non-positive pivot / scaling).
    pub numerical_errors: u32,
    /// Optimal solves whose terminal slack showed the tf candidate infeasible.
    pub infeasible_candidates: u32,
    /// Completed replanning cycles.
    pub cycles: u32,
    /// Cycles that found no feasible tf (previous plan kept).
    pub cycle_failures: u32,
    pub consecutive_failures: u32,
    pub last_iterations: u32,
    pub total_iterations: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GuidanceEvent {
    Idle,
    Evaluated,
    Adopted,
    Failed,
}

pub struct Guidance {
    gfold: Gfold,
    scratch: Plan,
    best: Plan,
    active: Plan,
    has_plan: bool,
    previous: Plan,
    has_previous: bool,
    drag: Option<DragModel>,
    accel: [Vec3; N],
    cycle_active: bool,
    snapshot: InitialState,
    t_snap: f64,
    params: GfoldParams,
    golden: Golden,
    evals_left: u32,
    best_found: bool,
    pub stats: GuidanceStats,
}

impl Guidance {
    pub const fn new(params: GfoldParams) -> Self {
        Guidance {
            gfold: Gfold::new(),
            scratch: Plan::EMPTY,
            best: Plan::EMPTY,
            active: Plan::EMPTY,
            has_plan: false,
            previous: Plan::EMPTY,
            has_previous: false,
            drag: None,
            accel: [Vec3::ZERO; N],
            cycle_active: false,
            snapshot: InitialState {
                pos: math3d::Vec3::ZERO,
                vel: math3d::Vec3::ZERO,
                mass: 0.0,
            },
            t_snap: 0.0,
            params,
            golden: Golden::new(0.0, 1.0),
            evals_left: 0,
            best_found: false,
            stats: GuidanceStats {
                solves: 0,
                solve_failures: 0,
                iteration_cap_hits: 0,
                infeasible_certificates: 0,
                numerical_errors: 0,
                infeasible_candidates: 0,
                cycles: 0,
                cycle_failures: 0,
                consecutive_failures: 0,
                last_iterations: 0,
                total_iterations: 0,
            },
        }
    }

    pub(crate) fn checkpoint_parts(&self) -> GuidanceCheckpoint<'_> {
        GuidanceCheckpoint {
            active: &self.active,
            has_plan: self.has_plan,
            previous: &self.previous,
            has_previous: self.has_previous,
            best: &self.best,
            drag: self.drag,
            cycle_active: self.cycle_active,
            snapshot: self.snapshot,
            t_snap: self.t_snap,
            params: &self.params,
            golden: GoldenState {
                lo: self.golden.lo,
                hi: self.golden.hi,
                c: self.golden.c,
                d: self.golden.d,
                fc: self.golden.fc,
                fd: self.golden.fd,
                have_c: self.golden.have_c,
                have_d: self.golden.have_d,
                pending_c: self.golden.pending_c,
            },
            evals_left: self.evals_left,
            best_found: self.best_found,
            stats: self.stats,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn from_checkpoint(
        active: Plan,
        has_plan: bool,
        previous: Plan,
        has_previous: bool,
        best: Plan,
        drag: Option<DragModel>,
        cycle_active: bool,
        snapshot: InitialState,
        t_snap: f64,
        params: GfoldParams,
        golden: GoldenState,
        evals_left: u32,
        best_found: bool,
        stats: GuidanceStats,
    ) -> Self {
        Guidance {
            gfold: Gfold::new(),
            scratch: Plan::EMPTY,
            best,
            active,
            has_plan,
            previous,
            has_previous,
            drag,
            accel: [Vec3::ZERO; N],
            cycle_active,
            snapshot,
            t_snap,
            params,
            golden: Golden {
                lo: golden.lo,
                hi: golden.hi,
                c: golden.c,
                d: golden.d,
                fc: golden.fc,
                fd: golden.fd,
                have_c: golden.have_c,
                have_d: golden.have_d,
                pending_c: golden.pending_c,
            },
            evals_left,
            best_found,
            stats,
        }
    }

    pub fn plan(&self) -> Option<&Plan> {
        if self.has_plan {
            Some(&self.active)
        } else {
            None
        }
    }

    /// The plan replaced by the most recent adoption (for blending references
    /// across replans).
    pub fn previous_plan(&self) -> Option<&Plan> {
        if self.has_previous {
            Some(&self.previous)
        } else {
            None
        }
    }

    /// Enable drag feedforward: each candidate is planned with drag evaluated
    /// along a straight-line reference from the snapshot state to the target.
    pub fn set_drag_model(&mut self, drag: Option<DragModel>) {
        self.drag = drag;
    }

    /// Fill `self.accel` with drag at the midpoint of each interval of a
    /// candidate with time of flight `tf`. The reference velocity is linear
    /// from the snapshot to the terminal velocity, the position its integral
    /// and the mass linear at the planner's mean thrust. The profile depends
    /// only on the snapshot and `tf`, never on earlier plans, so successive
    /// replans cannot feed back into one another.
    fn drag_profile(&mut self, tf: f64) {
        self.accel = [Vec3::ZERO; N];
        let Some(drag) = self.drag else { return };
        let x0 = self.snapshot;
        let p = &self.params;
        let alpha = 1.0 / (p.isp * math3d::G0);
        let mdot = alpha * 0.5 * (p.thrust_min + p.thrust_max);
        let dt = tf / N as f64;
        for k in 0..N {
            let t = (k as f64 + 0.5) * dt;
            let f = t / tf;
            let v = x0.vel.lerp(p.target_vel, f);
            let r = x0.pos + x0.vel * t + (p.target_vel - x0.vel) * (0.5 * t * f);
            let m = (x0.mass - mdot * t).max(p.dry_mass);
            self.accel[k] = drag.accel(r, v, m);
        }
    }

    pub fn cycle_active(&self) -> bool {
        self.cycle_active
    }

    pub fn cancel_cycle(&mut self) {
        self.cycle_active = false;
    }

    /// Begin a replanning cycle from state `x0` captured at time `t_snap`,
    /// searching `tf` in `[lo, hi]` with `evals` solves.
    pub fn start_cycle(
        &mut self,
        t_snap: f64,
        x0: InitialState,
        params: GfoldParams,
        lo: f64,
        hi: f64,
        evals: u32,
    ) {
        self.snapshot = x0;
        self.t_snap = t_snap;
        self.params = params;
        self.golden = Golden::new(lo, hi);
        self.evals_left = evals.max(1);
        self.best_found = false;
        self.best.cost = f64::INFINITY;
        self.cycle_active = true;
    }

    /// Perform at most one SOCP solve of the active cycle.
    pub fn step(&mut self) -> GuidanceEvent {
        if !self.cycle_active {
            return GuidanceEvent::Idle;
        }
        let tf = self.golden.next();
        self.drag_profile(tf);
        let info = self.gfold.solve(
            &self.params,
            &self.snapshot,
            &self.accel,
            tf,
            self.t_snap,
            &mut self.scratch,
        );
        self.stats.solves += 1;
        self.stats.last_iterations = info.iterations as u32;
        self.stats.total_iterations += info.iterations as u64;
        let optimal = info.status == SolveStatus::Optimal;
        let feasible = optimal && self.scratch.terminal_error <= self.params.terminal_tol;
        if !optimal {
            self.stats.solve_failures += 1;
            match info.status {
                SolveStatus::MaxIterations => self.stats.iteration_cap_hits += 1,
                SolveStatus::PrimalInfeasible | SolveStatus::DualInfeasible => {
                    self.stats.infeasible_certificates += 1
                }
                _ => self.stats.numerical_errors += 1,
            }
        } else if !feasible {
            self.stats.infeasible_candidates += 1;
        }
        self.golden.report(self.scratch.cost);
        if feasible && self.scratch.cost < self.best.cost {
            self.best = self.scratch;
            self.best_found = true;
        }
        self.evals_left -= 1;
        if self.evals_left > 0 {
            return GuidanceEvent::Evaluated;
        }
        self.cycle_active = false;
        self.stats.cycles += 1;
        if self.best_found {
            self.previous = self.active;
            self.has_previous = self.has_plan;
            self.active = self.best;
            self.has_plan = true;
            self.stats.consecutive_failures = 0;
            GuidanceEvent::Adopted
        } else {
            self.stats.cycle_failures += 1;
            self.stats.consecutive_failures += 1;
            GuidanceEvent::Failed
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use math3d::exp;
    extern crate std;
    use std::boxed::Box;

    fn params() -> GfoldParams {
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

    #[test]
    fn golden_section_finds_minimum() {
        let mut g = Golden::new(0.0, 10.0);
        for _ in 0..30 {
            let x = g.next();
            g.report((x - 3.7) * (x - 3.7));
        }
        assert!((0.5 * (g.lo + g.hi) - 3.7).abs() < 1e-3);
    }

    fn run_cycle(x0: InitialState, evals: u32) -> (Box<Guidance>, GuidanceEvent) {
        let mut g = Box::new(Guidance::new(params()));
        g.start_cycle(0.0, x0, params(), 5.0, 60.0, evals);
        let mut ev = GuidanceEvent::Idle;
        for _ in 0..evals {
            ev = g.step();
        }
        (g, ev)
    }

    #[test]
    fn search_returns_min_fuel_feasible_tf() {
        let x0 = InitialState {
            pos: Vec3::new(180.0, -120.0, 1500.0),
            vel: Vec3::new(-10.0, 8.0, -60.0),
            mass: 2020.0,
        };
        let (g, ev) = run_cycle(x0, 14);
        assert_eq!(ev, GuidanceEvent::Adopted);
        let plan = *g.plan().unwrap();
        assert!(plan.terminal_error <= params().terminal_tol);
        // Neighbouring times of flight are either infeasible or cost more fuel.
        let mut gf = Box::new(Gfold::new());
        for dtf in [-0.5, 0.5] {
            let mut other = Plan::EMPTY;
            gf.solve(
                &params(),
                &x0,
                &crate::gfold::NO_ACCEL,
                plan.tf + dtf,
                0.0,
                &mut other,
            );
            let worse =
                other.terminal_error > params().terminal_tol || other.fuel >= plan.fuel - 0.5;
            assert!(
                worse,
                "tf {} fuel {} beats {} fuel {}",
                plan.tf + dtf,
                other.fuel,
                plan.tf,
                plan.fuel
            );
        }
    }

    #[test]
    fn optimal_tf_vertical_profile_is_min_max() {
        // At the fuel-optimal time of flight the 1-D profile is bang-bang:
        // minimum thrust first, then maximum thrust (Pontryagin).
        let x0 = InitialState {
            pos: Vec3::new(0.0, 0.0, 1200.0),
            vel: Vec3::new(0.0, 0.0, -50.0),
            mass: 2000.0,
        };
        let (g, ev) = run_cycle(x0, 24);
        assert_eq!(ev, GuidanceEvent::Adopted);
        let p = params();
        let plan = g.plan().unwrap();
        let mut interior = 0;
        for k in 0..N {
            let thrust = plan.sigma[k] * exp(plan.z[k]);
            let near = |b: f64| (thrust - b).abs() < 0.03 * b;
            if !(near(p.thrust_min) || near(p.thrust_max)) {
                interior += 1;
            }
        }
        assert!(interior <= 3, "{interior} interior nodes at tf {}", plan.tf);
        assert!(plan.sigma[0] * exp(plan.z[0]) < 0.5 * (p.thrust_min + p.thrust_max));
        assert!(plan.sigma[N - 1] * exp(plan.z[N - 1]) > 0.5 * (p.thrust_min + p.thrust_max));
    }

    #[test]
    fn impossible_problem_fails_cycle_and_keeps_no_plan() {
        // Far too fast and low to stop: no feasible tf.
        let x0 = InitialState {
            pos: Vec3::new(0.0, 0.0, 120.0),
            vel: Vec3::new(0.0, 0.0, -90.0),
            mass: 2000.0,
        };
        let (g, ev) = run_cycle(x0, 6);
        assert_eq!(ev, GuidanceEvent::Failed);
        assert!(g.plan().is_none());
        assert_eq!(g.stats.cycle_failures, 1);
        assert_eq!(g.stats.solves, 6);
    }
}

//! Seeded, multi-core Monte Carlo campaign. Run `i` depends only on
//! `(seed, i)`, and results are collected in index order, so the campaign is
//! identical for any thread count.

use crate::closed_loop::{run, Criteria, RunResult, CRITERIA};
use crate::metrics::{ellipse, Dist, Ellipse};
use crate::scenario::{FaultKind, Scenario, FAULT_MIX};
use rayon::prelude::*;
use serde::Serialize;
use std::collections::BTreeMap;
use std::time::Instant;

#[derive(Clone, Copy, Debug, Serialize)]
pub struct McConfig {
    pub runs: u64,
    pub seed: u64,
    pub threads: usize,
}

#[derive(Clone, Debug, Serialize)]
pub struct ClassStats {
    pub runs: usize,
    pub successes: usize,
    pub success_rate: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct LandingMiss {
    pub cep50: f64,
    pub cep95: f64,
    /// Empirical 99.73rd percentile of radial miss (the 3-sigma level for a
    /// normal population).
    pub radial_3sigma: f64,
    pub max: f64,
    pub mean: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct GuidanceTotals {
    pub solves: u64,
    pub solve_failures: u64,
    pub iteration_cap_hits: u64,
    pub infeasible_certificates: u64,
    pub numerical_errors: u64,
    pub infeasible_candidates: u64,
    pub cycles: u64,
    pub cycle_failures: u64,
    pub mean_iterations_per_solve: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct Latency {
    pub all_ticks_us: Dist,
    pub solve_ticks_us: Dist,
    pub control_only_ticks_us: Dist,
}

#[derive(Clone, Debug, Serialize)]
pub struct Timing {
    pub wall_clock_s: f64,
    pub runs_per_sec: f64,
    pub threads: usize,
    pub total_ticks: u64,
    pub simulated_seconds: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct Summary {
    pub runs: usize,
    pub landed: usize,
    pub successes: usize,
    pub success_rate: f64,
    pub by_fault: BTreeMap<&'static str, ClassStats>,
    pub failed_criteria: BTreeMap<&'static str, usize>,
    pub aborts: BTreeMap<&'static str, usize>,
    pub miss: LandingMiss,
    /// 95% confidence ellipse of touchdown points of successful landings.
    pub ellipse95: Ellipse,
    /// Same over every touchdown, including failed landings.
    pub ellipse95_all_touchdowns: Ellipse,
    pub vertical_speed: Dist,
    pub horizontal_speed: Dist,
    pub tilt_deg: Dist,
    pub rate_deg_s: Dist,
    pub prop_remaining_kg: Dist,
    pub guidance: GuidanceTotals,
    pub latency: Latency,
    pub timing: Timing,
}

#[derive(Clone, Debug, Serialize)]
pub struct McReport {
    pub schema_version: u32,
    pub config: McConfig,
    pub criteria: Criteria,
    pub fault_mix: Vec<(&'static str, f64)>,
    pub summary: Summary,
    pub runs: Vec<RunResult>,
}

/// Run all scenarios on a pool of `threads` workers.
pub fn run_all(cfg: &McConfig) -> (Vec<RunResult>, f64) {
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(cfg.threads)
        .stack_size(32 << 20)
        .build()
        .expect("thread pool");
    let start = Instant::now();
    let results = pool.install(|| {
        (0..cfg.runs)
            .into_par_iter()
            .map(|i| run(&Scenario::dispersed(cfg.seed, i, None), None))
            .collect::<Vec<_>>()
    });
    (results, start.elapsed().as_secs_f64())
}

pub fn summarize(cfg: &McConfig, results: &[RunResult], wall: f64) -> Summary {
    let landed: Vec<&RunResult> = results.iter().filter(|r| r.landed).collect();
    let successes = results.iter().filter(|r| r.success).count();
    let mut by_fault = BTreeMap::new();
    for kind in FaultKind::ALL {
        let class: Vec<&RunResult> = results.iter().filter(|r| r.fault == kind).collect();
        let ok = class.iter().filter(|r| r.success).count();
        by_fault.insert(
            kind.name(),
            ClassStats {
                runs: class.len(),
                successes: ok,
                success_rate: if class.is_empty() {
                    f64::NAN
                } else {
                    ok as f64 / class.len() as f64
                },
            },
        );
    }
    let mut failed_criteria = BTreeMap::new();
    let mut aborts = BTreeMap::new();
    for r in results {
        for c in &r.failed_criteria {
            *failed_criteria.entry(*c).or_insert(0) += 1;
        }
        if r.abort_reason != "none" {
            *aborts.entry(r.abort_reason).or_insert(0) += 1;
        }
    }
    let miss = Dist::of(landed.iter().map(|r| r.radial_miss));
    let mut sorted: Vec<f64> = landed.iter().map(|r| r.radial_miss).collect();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let pts_all: Vec<[f64; 2]> = landed
        .iter()
        .map(|r| [r.touchdown_pos[0], r.touchdown_pos[1]])
        .collect();
    let pts_ok: Vec<[f64; 2]> = landed
        .iter()
        .filter(|r| r.success)
        .map(|r| [r.touchdown_pos[0], r.touchdown_pos[1]])
        .collect();

    let solves: u64 = results.iter().map(|r| r.guidance.solves as u64).sum();
    let iters: u64 = results.iter().map(|r| r.guidance.total_iterations).sum();
    let flat = |f: fn(&RunResult) -> &Vec<f32>| {
        Dist::of(results.iter().flat_map(|r| f(r).iter().map(|&x| x as f64)))
    };

    Summary {
        runs: results.len(),
        landed: landed.len(),
        successes,
        success_rate: successes as f64 / results.len().max(1) as f64,
        by_fault,
        failed_criteria,
        aborts,
        miss: LandingMiss {
            cep50: crate::metrics::percentile(&sorted, 50.0),
            cep95: crate::metrics::percentile(&sorted, 95.0),
            radial_3sigma: crate::metrics::percentile(&sorted, 99.73),
            max: miss.max,
            mean: miss.mean,
        },
        ellipse95: ellipse(&pts_ok, 0.95),
        ellipse95_all_touchdowns: ellipse(&pts_all, 0.95),
        vertical_speed: Dist::of(landed.iter().map(|r| r.vertical_speed)),
        horizontal_speed: Dist::of(landed.iter().map(|r| r.horizontal_speed)),
        tilt_deg: Dist::of(landed.iter().map(|r| r.tilt_deg)),
        rate_deg_s: Dist::of(landed.iter().map(|r| r.rate_deg_s)),
        prop_remaining_kg: Dist::of(results.iter().map(|r| r.prop_remaining)),
        guidance: GuidanceTotals {
            solves,
            solve_failures: results
                .iter()
                .map(|r| r.guidance.solve_failures as u64)
                .sum(),
            iteration_cap_hits: results
                .iter()
                .map(|r| r.guidance.iteration_cap_hits as u64)
                .sum(),
            infeasible_certificates: results
                .iter()
                .map(|r| r.guidance.infeasible_certificates as u64)
                .sum(),
            numerical_errors: results
                .iter()
                .map(|r| r.guidance.numerical_errors as u64)
                .sum(),
            infeasible_candidates: results
                .iter()
                .map(|r| r.guidance.infeasible_candidates as u64)
                .sum(),
            cycles: results.iter().map(|r| r.guidance.cycles as u64).sum(),
            cycle_failures: results
                .iter()
                .map(|r| r.guidance.cycle_failures as u64)
                .sum(),
            mean_iterations_per_solve: iters as f64 / solves.max(1) as f64,
        },
        latency: Latency {
            all_ticks_us: flat(|r| &r.tick_latency_us),
            solve_ticks_us: flat(|r| &r.solve_latency_us),
            control_only_ticks_us: flat(|r| &r.control_latency_us),
        },
        timing: Timing {
            wall_clock_s: wall,
            runs_per_sec: results.len() as f64 / wall,
            threads: cfg.threads,
            total_ticks: results.iter().map(|r| r.ticks).sum(),
            simulated_seconds: results
                .iter()
                .map(|r| r.ticks as f64 * crate::scenario::DT)
                .sum(),
        },
    }
}

pub fn campaign(cfg: McConfig) -> McReport {
    let (runs, wall) = run_all(&cfg);
    let summary = summarize(&cfg, &runs, wall);
    McReport {
        schema_version: crate::telemetry::SCHEMA_VERSION,
        config: cfg,
        criteria: CRITERIA,
        fault_mix: FAULT_MIX.iter().map(|(k, f)| (k.name(), *f)).collect(),
        summary,
        runs,
    }
}

pub fn print_summary(r: &McReport) {
    let s = &r.summary;
    let c = &r.criteria;
    println!();
    println!(
        "Monte Carlo: {} runs, seed {}, {} threads",
        s.runs, r.config.seed, s.timing.threads
    );
    println!(
        "Success criteria: |vz| <= {} m/s, |vh| <= {} m/s, tilt <= {} deg, |w| <= {} deg/s, miss <= {} m",
        c.max_vertical_speed, c.max_horizontal_speed, c.max_tilt_deg, c.max_rate_deg_s, c.pad_radius
    );
    println!("------------------------------------------------------------------");
    println!(
        "success rate            {:>6.1}%  ({}/{}; touchdowns {})",
        100.0 * s.success_rate,
        s.successes,
        s.runs,
        s.landed
    );
    for (name, cs) in &s.by_fault {
        println!(
            "  {:<22}{:>6.1}%  ({}/{})",
            name,
            100.0 * cs.success_rate,
            cs.successes,
            cs.runs
        );
    }
    if !s.failed_criteria.is_empty() {
        println!("failed criteria         {:?}", s.failed_criteria);
    }
    if !s.aborts.is_empty() {
        println!("aborts                  {:?}", s.aborts);
    }
    println!(
        "landing miss [m]        CEP50 {:.3}  CEP95 {:.3}  3-sigma {:.3}  max {:.3}",
        s.miss.cep50, s.miss.cep95, s.miss.radial_3sigma, s.miss.max
    );
    println!(
        "95% ellipse [m]         a {:.3}  b {:.3}  angle {:.1} deg  centre ({:.3}, {:.3})  (successful landings)",
        s.ellipse95.semi_major,
        s.ellipse95.semi_minor,
        s.ellipse95.angle.to_degrees(),
        s.ellipse95.center[0],
        s.ellipse95.center[1]
    );
    let d = |name: &str, x: &Dist, unit: &str| {
        println!(
            "{:<24}mean {:.3}  p95 {:.3}  max {:.3} {}",
            name, x.mean, x.p95, x.max, unit
        )
    };
    d("touchdown vz", &s.vertical_speed, "m/s");
    d("touchdown vh", &s.horizontal_speed, "m/s");
    d("touchdown tilt", &s.tilt_deg, "deg");
    d("touchdown rate", &s.rate_deg_s, "deg/s");
    println!(
        "propellant left [kg]    mean {:.1}  p5 {:.1}  min {:.1}",
        s.prop_remaining_kg.mean, s.prop_remaining_kg.p5, s.prop_remaining_kg.min
    );
    let g = &s.guidance;
    println!(
        "guidance                {} solves ({:.1} IPM iterations/solve), {} not optimal ({} infeasibility certificates, {} numerical, {} iteration cap), {} elastic-infeasible tf candidates",
        g.solves,
        g.mean_iterations_per_solve,
        g.solve_failures,
        g.infeasible_certificates,
        g.numerical_errors,
        g.iteration_cap_hits,
        g.infeasible_candidates
    );
    println!(
        "                        {} replan cycles, {} failed (previous plan kept)",
        g.cycles, g.cycle_failures
    );
    let l = &s.latency;
    println!(
        "FC tick latency [us]    all: mean {:.1}  p99 {:.1}  max {:.1}",
        l.all_ticks_us.mean, l.all_ticks_us.p99, l.all_ticks_us.max
    );
    println!(
        "                        solve ticks: mean {:.1}  p99 {:.1}  max {:.1}  (n={})",
        l.solve_ticks_us.mean, l.solve_ticks_us.p99, l.solve_ticks_us.max, l.solve_ticks_us.n
    );
    println!(
        "                        control-only ticks: mean {:.1}  p99 {:.1}  max {:.1}",
        l.control_only_ticks_us.mean, l.control_only_ticks_us.p99, l.control_only_ticks_us.max
    );
    println!(
        "wall clock              {:.2} s  ({:.1} runs/s, {:.0} simulated s, {} ticks)",
        s.timing.wall_clock_s,
        s.timing.runs_per_sec,
        s.timing.simulated_seconds,
        s.timing.total_ticks
    );
}

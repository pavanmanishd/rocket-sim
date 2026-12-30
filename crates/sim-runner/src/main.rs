//! Command-line entry point.
//!
//! ```text
//! sim-runner single      [--seed N] [--fault none|derate|stuck|dropout] [--dispersed INDEX] [--out FILE]
//! sim-runner monte-carlo [--runs N] [--seed N] [--threads N] [--out DIR]
//! ```

use sim_runner::fault_campaign::{
    print_campaign_table, run_campaign, run_supervised, ProcessFault, SupervisedConfig,
};
use sim_runner::monte_carlo::{campaign, print_summary, McConfig};
use sim_runner::scenario::DT;
use sim_runner::{run, FaultKind, Scenario};
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::PathBuf;
use std::process::ExitCode;

const USAGE: &str = "usage:
  sim-runner single      [--seed N] [--fault none|derate|stuck|dropout] [--dispersed INDEX] [--out FILE]
  sim-runner monte-carlo [--runs N] [--seed N] [--threads N] [--out DIR]
  sim-runner supervised  [--seed N] [--fault baseline|sigstop|sigkill|panic|hang|dropped|corrupt|delayed|starvation|corrupt_ckpt] [--fault-time S] [--out FILE]
  sim-runner faults      [--runs N] [--seed N] [--threads N] [--deadline-ms N] [--timeout-ms N] [--fault NAME] [--rt-priority N] [--starved-nice N] [--out DIR]";

struct Args {
    command: String,
    opts: Vec<(String, String)>,
}

fn parse() -> Result<Args, String> {
    let mut it = std::env::args().skip(1);
    let command = it.next().ok_or_else(|| USAGE.to_string())?;
    let mut opts = Vec::new();
    while let Some(k) = it.next() {
        let key = k
            .strip_prefix("--")
            .ok_or_else(|| format!("unexpected argument '{k}'\n{USAGE}"))?;
        let v = it
            .next()
            .ok_or_else(|| format!("missing value for --{key}"))?;
        opts.push((key.to_string(), v));
    }
    Ok(Args { command, opts })
}

impl Args {
    fn get(&self, key: &str) -> Option<&str> {
        self.opts
            .iter()
            .rev()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }
    fn num<T: std::str::FromStr>(&self, key: &str, default: T) -> Result<T, String> {
        match self.get(key) {
            None => Ok(default),
            Some(v) => v
                .parse()
                .map_err(|_| format!("invalid value for --{key}: {v}")),
        }
    }
    fn check_known(&self, known: &[&str]) -> Result<(), String> {
        for (k, _) in &self.opts {
            if !known.contains(&k.as_str()) {
                return Err(format!("unknown option --{k}\n{USAGE}"));
            }
        }
        Ok(())
    }
}

fn single(a: &Args) -> Result<(), String> {
    a.check_known(&["seed", "fault", "dispersed", "out"])?;
    let seed: u64 = a.num("seed", 42)?;
    let fault = match a.get("fault") {
        None => None,
        Some(f) => Some(FaultKind::parse(f).ok_or_else(|| format!("unknown fault '{f}'"))?),
    };
    let scenario = match a.get("dispersed") {
        Some(i) => {
            let i: u64 = i.parse().map_err(|_| format!("invalid --dispersed {i}"))?;
            Scenario::dispersed(seed, i, fault)
        }
        None => Scenario::nominal_with_fault(seed, fault.unwrap_or(FaultKind::None)),
    };
    let out = PathBuf::from(a.get("out").unwrap_or("results/flight.jsonl"));
    if let Some(dir) = out.parent().filter(|d| !d.as_os_str().is_empty()) {
        fs::create_dir_all(dir).map_err(|e| format!("create {}: {e}", dir.display()))?;
    }
    let file = File::create(&out).map_err(|e| format!("create {}: {e}", out.display()))?;
    let mut w = BufWriter::new(file);
    let r = run(&scenario, Some(&mut w));
    drop(w);
    println!("telemetry: {}", out.display());
    println!(
        "fault {} | landed {} | success {} | t {:.2} s | miss {:.3} m | vz {:.3} m/s | vh {:.3} m/s | tilt {:.3} deg | rate {:.3} deg/s | prop left {:.1} kg | mode {} | abort {}",
        r.fault.name(),
        r.landed,
        r.success,
        r.touchdown_time,
        r.radial_miss,
        r.vertical_speed,
        r.horizontal_speed,
        r.tilt_deg,
        r.rate_deg_s,
        r.prop_remaining,
        r.final_mode,
        r.abort_reason
    );
    if !r.failed_criteria.is_empty() {
        println!("failed criteria: {:?}", r.failed_criteria);
    }
    println!(
        "guidance: {} solves, {} cycles, {} failed cycles",
        r.guidance.solves, r.guidance.cycles, r.guidance.cycle_failures
    );
    Ok(())
}

fn monte_carlo(a: &Args) -> Result<(), String> {
    a.check_known(&["runs", "seed", "threads", "out"])?;
    let default_threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let cfg = McConfig {
        runs: a.num("runs", 1000)?,
        seed: a.num("seed", 42)?,
        threads: a.num("threads", default_threads)?.max(1),
    };
    let dir = PathBuf::from(a.get("out").unwrap_or("results"));
    fs::create_dir_all(&dir).map_err(|e| format!("create {}: {e}", dir.display()))?;
    let report = campaign(cfg);
    print_summary(&report);
    let path = dir.join("monte_carlo.json");
    let file = File::create(&path).map_err(|e| format!("create {}: {e}", path.display()))?;
    serde_json::to_writer_pretty(BufWriter::new(file), &report).map_err(|e| e.to_string())?;
    println!("results: {}", path.display());
    Ok(())
}

fn supervised_single(a: &Args) -> Result<(), String> {
    a.check_known(&[
        "seed",
        "fault",
        "fault-time",
        "deadline-ms",
        "timeout-ms",
        "out",
    ])?;
    let seed: u64 = a.num("seed", 42)?;
    let fault_str = a.get("fault").unwrap_or("sigkill");
    let fault = ProcessFault::parse(fault_str)
        .ok_or_else(|| format!("unknown process fault '{fault_str}'"))?;
    let fault_time: f64 = a.num("fault-time", 10.0)?;
    let fault_tick = if fault == ProcessFault::Baseline {
        None
    } else {
        Some((fault_time / DT).round() as u64)
    };
    let mut cfg = SupervisedConfig::discover()?;
    cfg.heartbeat_deadline_ms = a.num("deadline-ms", cfg.heartbeat_deadline_ms)?;
    cfg.frame_timeout_ms = a.num("timeout-ms", cfg.frame_timeout_ms)?;

    let scenario = Scenario::nominal_with_fault(seed, FaultKind::None);
    let out = PathBuf::from(a.get("out").unwrap_or("results/supervised.jsonl"));
    if let Some(dir) = out.parent().filter(|d| !d.as_os_str().is_empty()) {
        fs::create_dir_all(dir).map_err(|e| format!("create {}: {e}", dir.display()))?;
    }
    let file = File::create(&out).map_err(|e| format!("create {}: {e}", out.display()))?;
    let mut w = BufWriter::new(file);
    let r = run_supervised(&scenario, fault, fault_tick, &cfg, Some(&mut w))?;
    drop(w);
    println!("telemetry: {}", out.display());
    println!(
        "fault {} | landed {} | success {} | miss {:.3} m | vz {:.3} m/s | tilt {:.3} deg | detect {:?} ms | recov {:?} ms | stale {} | lost {} | restarts {} | fallback {}",
        r.fault.name(),
        r.landed,
        r.success,
        r.radial_miss,
        r.vertical_speed,
        r.tilt_deg,
        r.detection_ms,
        r.recovery_ms,
        r.stale_ticks,
        r.lost_state_ticks,
        r.restarts,
        r.fallback_used
    );
    Ok(())
}

fn faults_campaign(a: &Args) -> Result<(), String> {
    a.check_known(&[
        "runs",
        "seed",
        "threads",
        "deadline-ms",
        "timeout-ms",
        "fault",
        "rt-priority",
        "starved-nice",
        "out",
    ])?;
    let runs: usize = a.num("runs", 50)?;
    let seed: u64 = a.num("seed", 42)?;
    let default_threads = std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(2);
    let threads: usize = a.num("threads", default_threads)?.max(1);
    let mut cfg = SupervisedConfig::discover()?;
    cfg.heartbeat_deadline_ms = a.num("deadline-ms", cfg.heartbeat_deadline_ms)?;
    cfg.frame_timeout_ms = a.num("timeout-ms", cfg.frame_timeout_ms)?;
    cfg.starved_nice = a.num("starved-nice", cfg.starved_nice)?;
    cfg.rt_priority = match a.get("rt-priority") {
        None => None,
        Some(v) => Some(
            v.parse()
                .map_err(|_| format!("invalid value for --rt-priority: {v}"))?,
        ),
    };
    let only = match a.get("fault") {
        None => None,
        Some(f) => {
            Some(ProcessFault::parse(f).ok_or_else(|| format!("unknown process fault '{f}'"))?)
        }
    };

    let dir = PathBuf::from(a.get("out").unwrap_or("results"));
    fs::create_dir_all(&dir).map_err(|e| format!("create {}: {e}", dir.display()))?;
    let report = run_campaign(runs, seed, threads, &cfg, only)?;
    print_campaign_table(&report);
    let path = dir.join("fault_campaign.json");
    let file = File::create(&path).map_err(|e| format!("create {}: {e}", path.display()))?;
    serde_json::to_writer_pretty(BufWriter::new(file), &report).map_err(|e| e.to_string())?;
    println!("results: {}", path.display());
    Ok(())
}

fn main() -> ExitCode {
    let result = parse().and_then(|a| match a.command.as_str() {
        "single" => single(&a),
        "monte-carlo" => monte_carlo(&a),
        "supervised" => supervised_single(&a),
        "faults" => faults_campaign(&a),
        "-h" | "--help" | "help" => {
            println!("{USAGE}");
            Ok(())
        }
        other => Err(format!("unknown command '{other}'\n{USAGE}")),
    });
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

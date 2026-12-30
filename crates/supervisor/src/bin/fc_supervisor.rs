//! Standalone Linux watchdog supervisor binary (`fc-supervisor`).
//!
//! Spawns and monitors `fc-node` as a child process, detects hangs and crashes,
//! restarts from the latest valid checkpoint, and writes a JSON event log.

use std::env;
use std::path::PathBuf;
use std::process::ExitCode;
use supervisor::sched::set_fifo;
use supervisor::watchdog::{Supervisor, SupervisorConfig};

fn parse_cli() -> Result<SupervisorConfig, String> {
    let mut args = env::args().skip(1);
    let mut fc_node_bin = None;
    let mut plant_sock = None;
    let mut fc_sock = None;
    let mut ckpt_dir = None;
    let mut shm_hb = None;
    let mut init_file = None;
    let mut event_log = None;
    let mut heartbeat_deadline_ms = 35u64;
    let mut poll_interval_ms = 1u64;
    let mut max_restarts = 3u32;
    let mut restart_window_ms = 10_000u64;
    let mut pin_cpu = None;
    let mut nice_delta = None;
    let mut rt_priority = None;

    while let Some(a) = args.next() {
        match a.as_str() {
            "--fc-node" => fc_node_bin = args.next().map(PathBuf::from),
            "--plant-sock" => plant_sock = args.next().map(PathBuf::from),
            "--fc-sock" => fc_sock = args.next().map(PathBuf::from),
            "--ckpt-dir" => ckpt_dir = args.next().map(PathBuf::from),
            "--shm-hb" => shm_hb = args.next().map(PathBuf::from),
            "--init-file" => init_file = args.next().map(PathBuf::from),
            "--event-log" => event_log = args.next().map(PathBuf::from),
            "--deadline-ms" => {
                let v = args.next().ok_or("--deadline-ms requires value")?;
                heartbeat_deadline_ms = v.parse().map_err(|_| "bad --deadline-ms")?;
            }
            "--poll-ms" => {
                let v = args.next().ok_or("--poll-ms requires value")?;
                poll_interval_ms = v.parse().map_err(|_| "bad --poll-ms")?;
            }
            "--max-restarts" => {
                let v = args.next().ok_or("--max-restarts requires value")?;
                max_restarts = v.parse().map_err(|_| "bad --max-restarts")?;
            }
            "--restart-window-ms" => {
                let v = args.next().ok_or("--restart-window-ms requires value")?;
                restart_window_ms = v.parse().map_err(|_| "bad --restart-window-ms")?;
            }
            "--pin-cpu" => {
                let v = args.next().ok_or("--pin-cpu requires value")?;
                pin_cpu = Some(v.parse().map_err(|_| "bad --pin-cpu")?);
            }
            "--nice" => {
                let v = args.next().ok_or("--nice requires value")?;
                nice_delta = Some(v.parse().map_err(|_| "bad --nice")?);
            }
            "--rt-priority" => {
                let v = args.next().ok_or("--rt-priority requires value")?;
                rt_priority = Some(v.parse().map_err(|_| "bad --rt-priority")?);
            }
            other => return Err(format!("unknown argument: {other}")),
        }
    }

    Ok(SupervisorConfig {
        fc_node_bin: fc_node_bin.ok_or("missing --fc-node")?,
        plant_sock: plant_sock.ok_or("missing --plant-sock")?,
        fc_sock: fc_sock.ok_or("missing --fc-sock")?,
        ckpt_dir: ckpt_dir.ok_or("missing --ckpt-dir")?,
        shm_hb: shm_hb.ok_or("missing --shm-hb")?,
        init_file: init_file.ok_or("missing --init-file")?,
        event_log: event_log.ok_or("missing --event-log")?,
        heartbeat_deadline_ms,
        poll_interval_ms,
        max_restarts,
        restart_window_ms,
        pin_cpu,
        nice_delta,
        rt_priority,
    })
}

fn main() -> ExitCode {
    let cfg = match parse_cli() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("fc-supervisor: {e}");
            return ExitCode::FAILURE;
        }
    };
    if let Some(priority) = cfg.rt_priority {
        // One level above fc-node, so a stuck fc-node cannot starve its watchdog.
        if let Err(e) = set_fifo(priority + 1) {
            eprintln!("fc-supervisor: set SCHED_FIFO: {e}");
            return ExitCode::FAILURE;
        }
    }
    let mut sup = Supervisor::new(cfg);
    match sup.run() {
        Ok(_) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("fc-supervisor: {e}");
            ExitCode::FAILURE
        }
    }
}

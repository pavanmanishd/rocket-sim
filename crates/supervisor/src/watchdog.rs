//! Linux/POSIX watchdog supervisor for `fc-node`.
//!
//! Monitors the child process via `waitpid(WNOHANG)` (for immediate crash
//! detection) and a shared-memory atomic heartbeat page (for hang / freeze
//! detection). On hang or crash, kills the child if needed, restarts it with
//! `--restore` from the double-buffered checkpoint store, and enforces a
//! sliding-window restart rate limit that escalates to safe abort mode.

use crate::heartbeat::{
    monotonic_ns, SharedHeartbeat, STATE_DEAD, STATE_INIT, STATE_RUNNING, STATE_STOPPING,
};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::fs;
use std::io;
use std::os::unix::process::ExitStatusExt;
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::Ordering;
use std::thread;
use std::time::Duration;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SupervisorConfig {
    pub fc_node_bin: PathBuf,
    pub plant_sock: PathBuf,
    pub fc_sock: PathBuf,
    pub ckpt_dir: PathBuf,
    pub shm_hb: PathBuf,
    pub init_file: PathBuf,
    pub event_log: PathBuf,
    pub heartbeat_deadline_ms: u64,
    pub poll_interval_ms: u64,
    pub max_restarts: u32,
    pub restart_window_ms: u64,
    pub pin_cpu: Option<usize>,
    pub nice_delta: Option<i32>,
    /// `SCHED_FIFO` priority of `fc-node`. The watchdog runs one level above it.
    pub rt_priority: Option<i32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SupervisorState {
    Starting,
    Running,
    HangDetected,
    CrashDetected,
    Restarting,
    EscalatedAbort,
    Stopped,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SupervisorEvent {
    pub timestamp_ns: u64,
    pub state: SupervisorState,
    pub kind: String,
    pub pid: u32,
    pub tick: u64,
    pub detail: String,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct SupervisorReport {
    pub restarts: u32,
    pub hang_detections: u32,
    pub crash_detections: u32,
    pub escalated: bool,
    pub events: Vec<SupervisorEvent>,
}

pub struct Supervisor {
    cfg: SupervisorConfig,
    state: SupervisorState,
    report: SupervisorReport,
    restart_times_ns: VecDeque<u64>,
}

impl Supervisor {
    pub fn new(cfg: SupervisorConfig) -> Self {
        Self {
            cfg,
            state: SupervisorState::Starting,
            report: SupervisorReport::default(),
            restart_times_ns: VecDeque::new(),
        }
    }

    fn log(&mut self, state: SupervisorState, kind: &str, pid: u32, tick: u64, detail: String) {
        self.state = state;
        self.report.events.push(SupervisorEvent {
            timestamp_ns: monotonic_ns(),
            state,
            kind: kind.to_string(),
            pid,
            tick,
            detail,
        });
    }

    fn spawn_fc(&self, restore: bool, force_abort: bool) -> io::Result<Child> {
        let mut cmd = Command::new(&self.cfg.fc_node_bin);
        cmd.arg("--plant-sock")
            .arg(&self.cfg.plant_sock)
            .arg("--fc-sock")
            .arg(&self.cfg.fc_sock)
            .arg("--ckpt-dir")
            .arg(&self.cfg.ckpt_dir)
            .arg("--shm-hb")
            .arg(&self.cfg.shm_hb)
            .arg("--init-file")
            .arg(&self.cfg.init_file);
        if restore {
            cmd.arg("--restore");
        }
        if force_abort {
            cmd.arg("--force-abort");
        }
        if let Some(cpu) = self.cfg.pin_cpu {
            cmd.arg("--pin-cpu").arg(cpu.to_string());
        }
        if let Some(nice) = self.cfg.nice_delta {
            cmd.arg("--nice").arg(nice.to_string());
        }
        if let Some(priority) = self.cfg.rt_priority {
            cmd.arg("--rt-priority").arg(priority.to_string());
        }
        cmd.stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        cmd.spawn()
    }

    fn kill_and_reap(child: &mut Child) {
        let pid = child.id() as libc::pid_t;
        unsafe {
            libc::kill(pid, libc::SIGKILL);
        }
        let _ = child.wait();
    }

    fn record_restart_and_check_escalation(&mut self, now_ns: u64) -> bool {
        let window_ns = self.cfg.restart_window_ms.saturating_mul(1_000_000);
        self.restart_times_ns.push_back(now_ns);
        while let Some(&front) = self.restart_times_ns.front() {
            if now_ns.saturating_sub(front) > window_ns {
                self.restart_times_ns.pop_front();
            } else {
                break;
            }
        }
        self.report.restarts += 1;
        self.restart_times_ns.len() as u32 > self.cfg.max_restarts
    }

    /// Run the supervision loop until `fc-node` exits cleanly (code 0) or
    /// the supervisor is terminated.
    pub fn run(&mut self) -> io::Result<SupervisorReport> {
        let hb = if self.cfg.shm_hb.exists() {
            SharedHeartbeat::open(&self.cfg.shm_hb)?
        } else {
            SharedHeartbeat::create(&self.cfg.shm_hb)?
        };

        let deadline_ns = self.cfg.heartbeat_deadline_ms.saturating_mul(1_000_000);
        let startup_grace_ns =
            (self.cfg.heartbeat_deadline_ms.max(100) * 5).saturating_mul(1_000_000);
        let poll = Duration::from_millis(self.cfg.poll_interval_ms.max(1));

        hb.inner().state.store(STATE_INIT, Ordering::Release);
        hb.inner()
            .heartbeat_ns
            .store(monotonic_ns(), Ordering::Release);

        let mut child = self.spawn_fc(false, false)?;
        let mut spawn_ns = monotonic_ns();
        self.log(
            SupervisorState::Running,
            "spawn",
            child.id(),
            0,
            "initial fc-node start".into(),
        );

        loop {
            // 1. Check if child exited or died by signal.
            if let Some(status) = child.try_wait()? {
                let tick = hb.last_tick();
                let pid = child.id();
                if status.success() {
                    hb.inner().state.store(STATE_STOPPING, Ordering::Release);
                    self.log(
                        SupervisorState::Stopped,
                        "graceful_exit",
                        pid,
                        tick,
                        "fc-node exited cleanly".into(),
                    );
                    break;
                }
                let detail = match status.signal() {
                    Some(sig) => format!("terminated by signal {sig}"),
                    None => format!("exited with code {:?}", status.code()),
                };
                self.report.crash_detections += 1;
                self.log(
                    SupervisorState::CrashDetected,
                    "crash_detected",
                    pid,
                    tick,
                    detail,
                );

                let now_ns = monotonic_ns();
                let escalate = self.record_restart_and_check_escalation(now_ns);
                hb.inner()
                    .restarts
                    .store(self.report.restarts, Ordering::Release);
                if escalate {
                    self.report.escalated = true;
                    hb.inner().force_abort.store(1, Ordering::Release);
                    self.log(
                        SupervisorState::EscalatedAbort,
                        "escalated_abort",
                        pid,
                        tick,
                        format!(
                            "restart limit ({} in {} ms) exceeded; commanding safe abort",
                            self.cfg.max_restarts, self.cfg.restart_window_ms
                        ),
                    );
                }

                hb.inner().state.store(STATE_INIT, Ordering::Release);
                hb.inner()
                    .heartbeat_ns
                    .store(monotonic_ns(), Ordering::Release);
                child = self.spawn_fc(true, self.report.escalated)?;
                spawn_ns = monotonic_ns();
                self.log(
                    SupervisorState::Restarting,
                    "restart",
                    child.id(),
                    tick,
                    format!("restarted after crash (attempt #{})", self.report.restarts),
                );
                continue;
            }

            // 2. Check heartbeat deadline (catches SIGSTOP, infinite loops, severe starvation).
            let now_ns = monotonic_ns();
            let hb_state = hb.inner().state.load(Ordering::Acquire);
            let last_hb = hb.last_beat_ns();
            let limit = if hb_state == STATE_RUNNING {
                deadline_ns
            } else {
                startup_grace_ns
            };
            let elapsed = now_ns.saturating_sub(last_hb.max(spawn_ns));
            if elapsed > limit {
                let tick = hb.last_tick();
                let pid = child.id();
                self.report.hang_detections += 1;
                self.log(
                    SupervisorState::HangDetected,
                    "hang_detected",
                    pid,
                    tick,
                    format!(
                        "heartbeat stale for {:.2} ms (deadline {} ms)",
                        elapsed as f64 / 1e6,
                        limit / 1_000_000
                    ),
                );
                hb.inner().state.store(STATE_DEAD, Ordering::Release);
                Self::kill_and_reap(&mut child);

                let escalate = self.record_restart_and_check_escalation(monotonic_ns());
                hb.inner()
                    .restarts
                    .store(self.report.restarts, Ordering::Release);
                if escalate {
                    self.report.escalated = true;
                    hb.inner().force_abort.store(1, Ordering::Release);
                    self.log(
                        SupervisorState::EscalatedAbort,
                        "escalated_abort",
                        pid,
                        tick,
                        format!(
                            "restart limit ({} in {} ms) exceeded; commanding safe abort",
                            self.cfg.max_restarts, self.cfg.restart_window_ms
                        ),
                    );
                }

                hb.inner().state.store(STATE_INIT, Ordering::Release);
                hb.inner()
                    .heartbeat_ns
                    .store(monotonic_ns(), Ordering::Release);
                child = self.spawn_fc(true, self.report.escalated)?;
                spawn_ns = monotonic_ns();
                self.log(
                    SupervisorState::Restarting,
                    "restart",
                    child.id(),
                    tick,
                    format!("restarted after hang (attempt #{})", self.report.restarts),
                );
                continue;
            }

            thread::sleep(poll);
        }

        self.write_event_log()?;
        Ok(self.report.clone())
    }

    fn write_event_log(&self) -> io::Result<()> {
        if let Some(parent) = self.cfg.event_log.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)?;
            }
        }
        let data = serde_json::to_vec_pretty(&self.report).map_err(io::Error::other)?;
        fs::write(&self.cfg.event_log, data)
    }
}

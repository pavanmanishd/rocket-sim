//! Out-of-process supervised flight runner and fault-injection campaign.
//!
//! Runs `physics-plant` in this process while `fc-supervisor` (a separate OS
//! process) spawns and monitors `fc-node` (a third OS process) over a local
//! Unix datagram socket with CRC-32 framing, double-buffered `/dev/shm`
//! checkpoints, and an mmap'd shared-memory heartbeat page.

use crate::closed_loop::{CRITERIA, MAX_TIME};
use crate::scenario::{FaultKind, Scenario, DT, SUBSTEP};
use crate::telemetry::{abort_name, mode_name, TickRec, SCHEMA_VERSION};
use flight_computer::{ActuatorCmd, FcOutput, GnssMeas, ImuMeas, SensorFrame};
use physics_plant::rng::derive_seed;
use physics_plant::{ActuatorCommand, Plant, Rng, SensorReadings, SensorSuite, StepOutcome};
use rayon::prelude::*;
use serde::Serialize;
use serde_json::json;
use std::fs;
use std::io::{self, Write};
use std::os::unix::net::UnixDatagram;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};
use supervisor::heartbeat::{monotonic_ns, SharedHeartbeat, STATE_RUNNING};
use supervisor::init::FcInitSpec;
use supervisor::protocol::{
    actuator_flags, decode_actuator, encode_sensor, encode_shutdown, sensor_flags, ActuatorPacket,
    SensorPacket, ShutdownPacket, ACTUATOR_FRAME_SIZE, SENSOR_FRAME_SIZE, SHUTDOWN_FRAME_SIZE,
};
use supervisor::watchdog::SupervisorReport;

static RUN_COUNTER: AtomicU64 = AtomicU64::new(0);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum ProcessFault {
    Baseline,
    SigStop,
    SigKill,
    Panic,
    InfiniteLoop,
    DroppedFrames,
    CorruptFrames,
    DelayedFrames,
    CpuStarvation,
    CorruptCheckpoint,
}

impl ProcessFault {
    pub const ALL: [ProcessFault; 10] = [
        ProcessFault::Baseline,
        ProcessFault::SigStop,
        ProcessFault::SigKill,
        ProcessFault::Panic,
        ProcessFault::InfiniteLoop,
        ProcessFault::DroppedFrames,
        ProcessFault::CorruptFrames,
        ProcessFault::DelayedFrames,
        ProcessFault::CpuStarvation,
        ProcessFault::CorruptCheckpoint,
    ];

    pub fn name(self) -> &'static str {
        match self {
            ProcessFault::Baseline => "baseline",
            ProcessFault::SigStop => "sigstop_hang",
            ProcessFault::SigKill => "sigkill_crash",
            ProcessFault::Panic => "in_process_panic",
            ProcessFault::InfiniteLoop => "infinite_loop_hang",
            ProcessFault::DroppedFrames => "dropped_frames",
            ProcessFault::CorruptFrames => "corrupt_frames",
            ProcessFault::DelayedFrames => "delayed_frames",
            ProcessFault::CpuStarvation => "cpu_starvation",
            ProcessFault::CorruptCheckpoint => "corrupt_checkpoint",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "none" | "baseline" => Some(Self::Baseline),
            "sigstop" | "sigstop_hang" => Some(Self::SigStop),
            "sigkill" | "sigkill_crash" => Some(Self::SigKill),
            "panic" | "in_process_panic" => Some(Self::Panic),
            "hang" | "loop" | "infinite_loop" | "infinite_loop_hang" => Some(Self::InfiniteLoop),
            "dropped" | "dropped_frames" => Some(Self::DroppedFrames),
            "corrupt" | "corrupt_frames" => Some(Self::CorruptFrames),
            "delayed" | "delayed_frames" => Some(Self::DelayedFrames),
            "starvation" | "cpu_starvation" => Some(Self::CpuStarvation),
            "corrupt_ckpt" | "corrupt_checkpoint" => Some(Self::CorruptCheckpoint),
            _ => None,
        }
    }

    pub fn expects_restart(self) -> bool {
        matches!(
            self,
            Self::SigStop
                | Self::SigKill
                | Self::Panic
                | Self::InfiniteLoop
                | Self::CorruptCheckpoint
        )
    }
}

#[derive(Clone, Debug)]
pub struct SupervisedConfig {
    pub fc_node_bin: PathBuf,
    pub fc_supervisor_bin: PathBuf,
    pub heartbeat_deadline_ms: u64,
    pub frame_timeout_ms: u64,
    pub max_restarts: u32,
    pub restart_window_ms: u64,
    /// `SCHED_FIFO` priority for `fc-node`, or `None` for normal scheduling.
    pub rt_priority: Option<i32>,
    /// Nice value of `fc-node` in the CPU starvation runs.
    pub starved_nice: i32,
}

impl SupervisedConfig {
    /// Discover `fc-node` and `fc-supervisor` alongside the current binary.
    pub fn discover() -> Result<Self, String> {
        let exe = std::env::current_exe().map_err(|e| format!("current_exe: {e}"))?;
        let dir = exe
            .parent()
            .ok_or_else(|| "executable has no parent dir".to_string())?;
        let found = dir.ancestors().find_map(|anc| {
            let n = anc.join("fc-node");
            let s = anc.join("fc-supervisor");
            if n.exists() && s.exists() {
                Some((n, s))
            } else {
                None
            }
        });
        let Some((fc_node_bin, fc_supervisor_bin)) = found else {
            return Err(format!(
                "missing fc-node or fc-supervisor above {} (build workspace binaries first with cargo build --bins)",
                dir.display()
            ));
        };
        Ok(Self {
            fc_node_bin,
            fc_supervisor_bin,
            heartbeat_deadline_ms: 35,
            frame_timeout_ms: 15,
            max_restarts: 3,
            restart_window_ms: 10_000,
            rt_priority: None,
            starved_nice: 19,
        })
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct SupervisedRunResult {
    pub index: u64,
    pub fault: ProcessFault,
    pub fault_tick: Option<u64>,
    pub landed: bool,
    pub success: bool,
    pub radial_miss: f64,
    pub vertical_speed: f64,
    pub horizontal_speed: f64,
    pub tilt_deg: f64,
    pub rate_deg_s: f64,
    pub prop_remaining: f64,
    pub final_mode: &'static str,
    pub abort_reason: &'static str,
    pub detection_ms: Option<f64>,
    pub recovery_ms: Option<f64>,
    pub stale_ticks: u64,
    pub lost_state_ticks: u64,
    pub restarts: u32,
    pub hang_detections: u32,
    pub crash_detections: u32,
    pub escalated: bool,
    pub fallback_used: bool,
    pub corrupt_frames_rejected: u32,
    pub ticks: u64,
}

struct RunDir(PathBuf);
impl Drop for RunDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn to_frame(r: &SensorReadings) -> SensorFrame {
    SensorFrame {
        imu: r.imu.map(|m| ImuMeas {
            accel: m.accel,
            gyro: m.gyro,
        }),
        altimeter: r.altimeter,
        gnss: r.gnss.map(|m| GnssMeas {
            pos: m.pos,
            vel: m.vel,
        }),
        magnetometer: r.magnetometer,
        gimbal: r.gimbal,
        contact: r.contact,
    }
}

fn write_line<T: Serialize>(w: &mut dyn Write, v: &T) {
    serde_json::to_writer(&mut *w, v).expect("telemetry serialization");
    w.write_all(
        b"
",
    )
    .expect("telemetry write");
}

fn spawn_cpu_hogs(cpu: usize, stop: Arc<AtomicBool>) -> Vec<thread::JoinHandle<()>> {
    (0..3)
        .map(|_| {
            let flag = Arc::clone(&stop);
            thread::spawn(move || {
                unsafe {
                    let mut set: libc::cpu_set_t = std::mem::zeroed();
                    libc::CPU_ZERO(&mut set);
                    libc::CPU_SET(cpu, &mut set);
                    libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set);
                }
                let mut x = 1u64;
                while !flag.load(Ordering::Relaxed) {
                    x = x.wrapping_mul(6364136223846793005).wrapping_add(1);
                    std::hint::black_box(x);
                }
            })
        })
        .collect()
}

fn wait_for_fc_ready(hb: &SharedHeartbeat, fc_sock: &Path, timeout_ms: u64) -> Result<(), String> {
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(timeout_ms) {
        if hb.inner().state.load(Ordering::Acquire) == STATE_RUNNING && fc_sock.exists() {
            return Ok(());
        }
        thread::sleep(Duration::from_millis(2));
    }
    Err("timed out waiting for fc-node startup".into())
}

fn recv_matching_actuator(
    sock: &UnixDatagram,
    expected_seq: u64,
    deadline: Instant,
    rx_buf: &mut [u8; ACTUATOR_FRAME_SIZE],
) -> Option<ActuatorPacket> {
    loop {
        let now = Instant::now();
        if now >= deadline {
            return None;
        }
        let rem = deadline.saturating_duration_since(now);
        let _ = sock.set_read_timeout(Some(rem));
        match sock.recv(rx_buf) {
            Ok(n) => {
                if let Ok(ack) = decode_actuator(&rx_buf[..n]) {
                    if ack.seq == expected_seq {
                        return Some(ack);
                    }
                    // Stale/late frame from earlier tick: discard and keep waiting.
                }
            }
            Err(e)
                if e.kind() == io::ErrorKind::WouldBlock || e.kind() == io::ErrorKind::TimedOut =>
            {
                return None;
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(_) => return None,
        }
    }
}

/// Run one full closed-loop descent with `fc-supervisor` + `fc-node` as
/// separate OS processes, optionally injecting `fault` at `fault_tick`.
pub fn run_supervised(
    s: &Scenario,
    fault: ProcessFault,
    fault_tick: Option<u64>,
    cfg: &SupervisedConfig,
    mut telemetry: Option<&mut dyn Write>,
) -> Result<SupervisedRunResult, String> {
    let id = RUN_COUNTER.fetch_add(1, Ordering::Relaxed);
    let base = if Path::new("/dev/shm").is_dir() {
        PathBuf::from("/dev/shm")
    } else {
        std::env::temp_dir()
    };
    let run_dir = RunDir(base.join(format!("rsim-ft-{}-{id}", std::process::id())));
    fs::create_dir_all(&run_dir.0).map_err(|e| format!("create run dir: {e}"))?;

    let plant_sock_path = run_dir.0.join("plant.sock");
    let fc_sock_path = run_dir.0.join("fc.sock");
    let ckpt_dir = run_dir.0.join("ckpt");
    let shm_hb_path = run_dir.0.join("hb.shm");
    let init_file = run_dir.0.join("init.json");
    let event_log = run_dir.0.join("events.json");

    FcInitSpec::from_parts(&s.fc, &s.nav_init, s.initial_throttle)
        .save(&init_file)
        .map_err(|e| format!("save init: {e}"))?;
    let hb = SharedHeartbeat::create(&shm_hb_path).map_err(|e| format!("create shm hb: {e}"))?;

    let plant_sock =
        UnixDatagram::bind(&plant_sock_path).map_err(|e| format!("bind plant sock: {e}"))?;

    let mut sup_cmd = Command::new(&cfg.fc_supervisor_bin);
    sup_cmd
        .arg("--fc-node")
        .arg(&cfg.fc_node_bin)
        .arg("--plant-sock")
        .arg(&plant_sock_path)
        .arg("--fc-sock")
        .arg(&fc_sock_path)
        .arg("--ckpt-dir")
        .arg(&ckpt_dir)
        .arg("--shm-hb")
        .arg(&shm_hb_path)
        .arg("--init-file")
        .arg(&init_file)
        .arg("--event-log")
        .arg(&event_log)
        .arg("--deadline-ms")
        .arg(cfg.heartbeat_deadline_ms.to_string())
        .arg("--poll-ms")
        .arg("1")
        .arg("--max-restarts")
        .arg(cfg.max_restarts.to_string())
        .arg("--restart-window-ms")
        .arg(cfg.restart_window_ms.to_string());

    let starvation_cpu = 0usize;
    if fault == ProcessFault::CpuStarvation {
        sup_cmd
            .arg("--pin-cpu")
            .arg(starvation_cpu.to_string())
            .arg("--nice")
            .arg(cfg.starved_nice.to_string());
    }
    if let Some(priority) = cfg.rt_priority {
        sup_cmd.arg("--rt-priority").arg(priority.to_string());
    }
    sup_cmd
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());

    let mut sup_child: Child = sup_cmd
        .spawn()
        .map_err(|e| format!("spawn fc-supervisor: {e}"))?;

    if let Err(e) = wait_for_fc_ready(&hb, &fc_sock_path, 3000) {
        let _ = sup_child.kill();
        let _ = sup_child.wait();
        return Err(e);
    }

    let mut plant = Plant::new(s.vehicle, s.initial, s.wind, s.plant_faults, SUBSTEP)
        .with_engine_lit(s.initial_throttle);
    let mut sensors = SensorSuite::new(s.sensors, s.gyro_bias, s.dropouts.clone(), s.sensor_seed);

    if let Some(w) = telemetry.as_deref_mut() {
        let v = &s.vehicle;
        let meta = json!({
            "type": "meta",
            "schema_version": SCHEMA_VERSION,
            "dt": DT,
            "seed": s.seed,
            "index": s.index,
            "fault": fault.name(),
            "frame": "ENU (x East, y North, z Up), origin at pad centre on the ground",
            "pad": s.fc.pad.to_array(),
            "pad_radius": CRITERIA.pad_radius,
            "gate_height": s.fc.guidance.gate_height,
            "criteria": CRITERIA,
            "vehicle": {
                "dry_mass": v.dry_mass,
                "prop_capacity": v.prop_capacity,
                "max_thrust": v.max_thrust,
                "min_throttle": v.min_throttle,
                "body_radius": v.body_radius,
                "body_length": v.body_length,
                "gimbal_max": v.gimbal.max_angle,
                "gimbal_station": v.gimbal_station,
                "cp_station": v.cp_station,
                "tank_bottom_station": v.tank_bottom_station,
                "tank_length": v.tank_length,
                "rcs_max_torque": v.rcs_max_torque.to_array(),
                "com_station_full": v.mass_props(s.initial.prop_mass).total_com_station,
                "com_station_dry": v.dry_com_station,
            },
            "wind": {"speed_ref": s.wind.speed_ref, "direction": s.wind.direction, "exponent": s.wind.exponent},
            "injected": {
                "process_fault": fault.name(),
                "fault_tick": fault_tick,
            },
        });
        write_line(w, &meta);
    }

    let max_ticks = (MAX_TIME / DT).round() as u64;
    let frame_timeout = Duration::from_millis(cfg.frame_timeout_ms);
    let mut tx_buf = [0u8; SENSOR_FRAME_SIZE];
    let mut rx_buf = [0u8; ACTUATOR_FRAME_SIZE];

    let mut last_cmd = ActuatorCommand {
        throttle: s.initial_throttle,
        gimbal: [0.0; 2],
        rcs_torque: math3d::Vec3::ZERO,
    };
    let mut last_out: Option<FcOutput> = None;
    let mut touchdown = None;
    let mut ticks = 0u64;
    let mut stale_ticks = 0u64;

    let mut fault_injected_ns: Option<u64> = None;
    let mut pre_fault_seq: u64 = 0;
    let mut recovery_ns: Option<u64> = None;
    let mut link_detect_ns: Option<u64> = None;
    let mut restored_seq: Option<u64> = None;
    let mut fallback_used = false;

    let burst_len: u64 = 5;
    let delay_burst: u64 = 3;
    let delay_ms: u64 = cfg.frame_timeout_ms + 8;
    let starvation_ms: u64 = 180;

    let mut hog_stop: Option<Arc<AtomicBool>> = None;
    let mut hog_handles: Vec<thread::JoinHandle<()>> = Vec::new();
    let mut hog_end: Option<Instant> = None;
    let mut delayed_threads: Vec<thread::JoinHandle<()>> = Vec::new();

    for k in 0..=max_ticks {
        if let Some(end) = hog_end {
            if Instant::now() >= end {
                if let Some(flag) = hog_stop.take() {
                    flag.store(true, Ordering::Relaxed);
                }
                for h in hog_handles.drain(..) {
                    let _ = h.join();
                }
                hog_end = None;
            }
        }

        let readings = sensors.sample(k, &plant);
        let frame = to_frame(&readings);

        let mut control_flags = 0u16;
        let mut drop_this = false;
        let mut corrupt_this = false;
        let mut delay_this = false;

        if let Some(ft) = fault_tick {
            match fault {
                ProcessFault::Baseline => {}
                ProcessFault::SigStop if k == ft => {
                    pre_fault_seq = hb.last_tick();
                    let pid = hb.pid();
                    fault_injected_ns = Some(monotonic_ns());
                    unsafe {
                        libc::kill(pid as libc::pid_t, libc::SIGSTOP);
                    }
                    if let Some(w) = telemetry.as_deref_mut() {
                        write_line(
                            w,
                            &json!({"type": "event", "t": plant.time, "kind": "fault_injected", "label": "SIGSTOP"}),
                        );
                    }
                }
                ProcessFault::SigKill if k == ft => {
                    pre_fault_seq = hb.last_tick();
                    let pid = hb.pid();
                    fault_injected_ns = Some(monotonic_ns());
                    unsafe {
                        libc::kill(pid as libc::pid_t, libc::SIGKILL);
                    }
                    if let Some(w) = telemetry.as_deref_mut() {
                        write_line(
                            w,
                            &json!({"type": "event", "t": plant.time, "kind": "fault_injected", "label": "SIGKILL"}),
                        );
                    }
                }
                ProcessFault::Panic if k == ft => {
                    pre_fault_seq = hb.last_tick();
                    fault_injected_ns = Some(monotonic_ns());
                    control_flags |= sensor_flags::INJECT_PANIC;
                    if let Some(w) = telemetry.as_deref_mut() {
                        write_line(
                            w,
                            &json!({"type": "event", "t": plant.time, "kind": "fault_injected", "label": "PANIC"}),
                        );
                    }
                }
                ProcessFault::InfiniteLoop if k == ft => {
                    pre_fault_seq = hb.last_tick();
                    fault_injected_ns = Some(monotonic_ns());
                    control_flags |= sensor_flags::INJECT_HANG;
                    if let Some(w) = telemetry.as_deref_mut() {
                        write_line(
                            w,
                            &json!({"type": "event", "t": plant.time, "kind": "fault_injected", "label": "HANG"}),
                        );
                    }
                }
                ProcessFault::CorruptCheckpoint if k == ft => {
                    pre_fault_seq = hb.last_tick();
                    fault_injected_ns = Some(monotonic_ns());
                    control_flags |= sensor_flags::INJECT_CORRUPT_CKPT;
                    if let Some(w) = telemetry.as_deref_mut() {
                        write_line(
                            w,
                            &json!({"type": "event", "t": plant.time, "kind": "fault_injected", "label": "CORRUPT CKPT"}),
                        );
                    }
                }
                ProcessFault::DroppedFrames if k >= ft && k < ft + burst_len => {
                    if k == ft {
                        pre_fault_seq = hb.last_tick();
                        fault_injected_ns = Some(monotonic_ns());
                        if let Some(w) = telemetry.as_deref_mut() {
                            write_line(
                                w,
                                &json!({"type": "event", "t": plant.time, "kind": "fault_injected", "label": "DROP BURST"}),
                            );
                        }
                    }
                    drop_this = true;
                }
                ProcessFault::CorruptFrames if k >= ft && k < ft + burst_len => {
                    if k == ft {
                        pre_fault_seq = hb.last_tick();
                        fault_injected_ns = Some(monotonic_ns());
                        if let Some(w) = telemetry.as_deref_mut() {
                            write_line(
                                w,
                                &json!({"type": "event", "t": plant.time, "kind": "fault_injected", "label": "CORRUPT BURST"}),
                            );
                        }
                    }
                    corrupt_this = true;
                }
                ProcessFault::DelayedFrames if k >= ft && k < ft + delay_burst => {
                    if k == ft {
                        pre_fault_seq = hb.last_tick();
                        fault_injected_ns = Some(monotonic_ns());
                        if let Some(w) = telemetry.as_deref_mut() {
                            write_line(
                                w,
                                &json!({"type": "event", "t": plant.time, "kind": "fault_injected", "label": "DELAY BURST"}),
                            );
                        }
                    }
                    delay_this = true;
                }
                ProcessFault::CpuStarvation if k == ft => {
                    pre_fault_seq = hb.last_tick();
                    fault_injected_ns = Some(monotonic_ns());
                    let stop = Arc::new(AtomicBool::new(false));
                    hog_handles = spawn_cpu_hogs(starvation_cpu, Arc::clone(&stop));
                    hog_stop = Some(stop);
                    hog_end = Some(Instant::now() + Duration::from_millis(starvation_ms));
                    if let Some(w) = telemetry.as_deref_mut() {
                        write_line(
                            w,
                            &json!({"type": "event", "t": plant.time, "kind": "fault_injected", "label": "CPU STARVE"}),
                        );
                    }
                }
                _ => {}
            }
        }

        let pkt = SensorPacket {
            seq: k,
            timestamp_ns: monotonic_ns(),
            control_flags,
            frame,
        };
        encode_sensor(&pkt, &mut tx_buf);

        let deadline = Instant::now() + frame_timeout;
        let ack = if drop_this {
            thread::sleep(frame_timeout);
            None
        } else if delay_this {
            let delayed_bytes = tx_buf;
            let dst = fc_sock_path.clone();
            let sender = plant_sock.try_clone().ok();
            delayed_threads.push(thread::spawn(move || {
                thread::sleep(Duration::from_millis(delay_ms));
                if let Some(s) = sender {
                    let _ = s.send_to(&delayed_bytes, &dst);
                }
            }));
            recv_matching_actuator(&plant_sock, k, deadline, &mut rx_buf)
        } else {
            if corrupt_this {
                tx_buf[SENSOR_FRAME_SIZE / 2] ^= 0x5A;
            }
            match plant_sock.send_to(&tx_buf, &fc_sock_path) {
                Ok(_) => recv_matching_actuator(&plant_sock, k, deadline, &mut rx_buf),
                Err(_) => {
                    // fc-node is mid-restart and hasn't rebound fc.sock yet.
                    thread::sleep(frame_timeout);
                    None
                }
            }
        };

        ticks += 1;

        if let Some(ack) = ack {
            let out = ack.output;
            if fault_injected_ns.is_some() && recovery_ns.is_none() {
                if fault.expects_restart() {
                    if ack.flags & actuator_flags::RESTORED != 0 {
                        recovery_ns = Some(monotonic_ns());
                        restored_seq = Some(ack.restored_seq);
                        fallback_used = (ack.flags & actuator_flags::CKPT_FALLBACK) != 0;
                        if let Some(w) = telemetry.as_deref_mut() {
                            write_line(
                                w,
                                &json!({"type": "event", "t": plant.time, "kind": "fc_recovered", "label": "FC RESTORED"}),
                            );
                        }
                    }
                } else {
                    let fault_done = match fault {
                        ProcessFault::DroppedFrames | ProcessFault::CorruptFrames => {
                            k >= fault_tick.unwrap_or(0) + burst_len
                        }
                        ProcessFault::DelayedFrames => k >= fault_tick.unwrap_or(0) + delay_burst,
                        ProcessFault::CpuStarvation => {
                            hog_end.is_none() || (ack.flags & actuator_flags::RESTORED != 0)
                        }
                        _ => true,
                    };
                    if fault_done {
                        recovery_ns = Some(monotonic_ns());
                        if ack.flags & actuator_flags::RESTORED != 0 {
                            restored_seq = Some(ack.restored_seq);
                            fallback_used = (ack.flags & actuator_flags::CKPT_FALLBACK) != 0;
                        }
                        if let Some(w) = telemetry.as_deref_mut() {
                            write_line(
                                w,
                                &json!({"type": "event", "t": plant.time, "kind": "fc_recovered", "label": "LINK OK"}),
                            );
                        }
                    }
                }
            }
            last_cmd = ActuatorCommand {
                throttle: out.command.throttle,
                gimbal: out.command.gimbal,
                rcs_torque: out.command.rcs_torque,
            };
            last_out = Some(out);
            if let Some(w) = telemetry.as_deref_mut() {
                write_line(w, &TickRec::new(&plant, &out));
            }
        } else {
            stale_ticks += 1;
            if fault_injected_ns.is_some() && link_detect_ns.is_none() {
                link_detect_ns = Some(monotonic_ns());
            }
            if let (Some(w), Some(out)) = (telemetry.as_deref_mut(), last_out.as_ref()) {
                write_line(w, &TickRec::new(&plant, out));
            }
        }

        if plant.touchdown.is_some() {
            break;
        }
        if let StepOutcome::Touchdown(td) = plant.step(DT, &last_cmd) {
            touchdown = Some(td);
        }
    }

    // Stop any active CPU hogs or delayed senders.
    if let Some(flag) = hog_stop.take() {
        flag.store(true, Ordering::Relaxed);
    }
    for h in hog_handles {
        let _ = h.join();
    }
    for h in delayed_threads {
        let _ = h.join();
    }

    // Send clean shutdown to fc-node so fc-supervisor writes events.json and exits.
    let mut sd_buf = [0u8; SHUTDOWN_FRAME_SIZE];
    encode_shutdown(
        &ShutdownPacket {
            seq: ticks,
            timestamp_ns: monotonic_ns(),
        },
        &mut sd_buf,
    );
    let shut_start = Instant::now();
    loop {
        let _ = plant_sock.send_to(&sd_buf, &fc_sock_path);
        match sup_child.try_wait() {
            Ok(Some(_)) => break,
            _ if shut_start.elapsed() > Duration::from_secs(2) => {
                let _ = sup_child.kill();
                let _ = sup_child.wait();
                break;
            }
            _ => thread::sleep(Duration::from_millis(5)),
        }
    }

    let sup_report: SupervisorReport = fs::read(&event_log)
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .unwrap_or_default();

    let corrupt_frames_rejected = hb.inner().corrupt_frames_rx.load(Ordering::Relaxed);

    // Detection latency: supervisor hang/crash detection timestamp minus fault_ns;
    // for pure link faults (no restart), first timeout / CRC rejection timestamp.
    let detection_ms = fault_injected_ns.and_then(|f_ns| {
        let sup_detect = sup_report
            .events
            .iter()
            .find(|e| {
                e.timestamp_ns >= f_ns && (e.kind == "hang_detected" || e.kind == "crash_detected")
            })
            .map(|e| e.timestamp_ns);
        sup_detect
            .or(link_detect_ns)
            .map(|d_ns| d_ns.saturating_sub(f_ns) as f64 / 1e6)
    });

    let recovery_ms = fault_injected_ns
        .zip(recovery_ns)
        .map(|(f_ns, r_ns)| r_ns.saturating_sub(f_ns) as f64 / 1e6);

    let lost_state_ticks = match restored_seq {
        Some(r_seq) => pre_fault_seq.saturating_sub(r_seq),
        None => 0,
    };

    let out = last_out.unwrap_or(FcOutput {
        time: plant.time,
        command: ActuatorCmd::default(),
        mode: flight_computer::FlightMode::PoweredDescent,
        abort_reason: flight_computer::AbortReason::None,
        nav: flight_computer::NavSolution {
            pos: plant.state.pos,
            vel: plant.state.vel,
            att: plant.state.att,
            gyro_bias: math3d::Vec3::ZERO,
            mass: plant.mass(),
            pos_sigma: 0.0,
            vel_sigma: 0.0,
            heading_sigma: 0.0,
        },
        guidance: flight_computer::GuidanceTelemetry {
            has_plan: false,
            plan_t0: 0.0,
            plan_tf: 0.0,
            t_go: 0.0,
            plan_fuel: 0.0,
            cycle_active: false,
            event: flight_computer::GuidanceEvent::Idle,
            stats: flight_computer::GuidanceStats::default(),
        },
        faults: 0,
        eta: 1.0,
        thrust_cmd: math3d::Vec3::ZERO,
        pointing_error: 0.0,
    });

    let (landed, success, radial_miss, vertical_speed, horizontal_speed, tilt_deg, rate_deg_s) =
        if let Some(td) = touchdown {
            let d = td.gear_point - s.fc.pad;
            let miss = d.x.hypot(d.y);
            let vz = (-td.state.vel.z).max(0.0);
            let vh = td.state.vel.x.hypot(td.state.vel.y);
            let up = td.state.att.rotate(math3d::Vec3::Z);
            let tilt = up.z.clamp(-1.0, 1.0).acos().to_degrees();
            let rate = td.state.omega.norm().to_degrees();
            let ok = vz <= CRITERIA.max_vertical_speed
                && vh <= CRITERIA.max_horizontal_speed
                && tilt <= CRITERIA.max_tilt_deg
                && rate <= CRITERIA.max_rate_deg_s
                && miss <= CRITERIA.pad_radius;
            (true, ok, miss, vz, vh, tilt, rate)
        } else {
            (
                false,
                false,
                f64::NAN,
                f64::NAN,
                f64::NAN,
                f64::NAN,
                f64::NAN,
            )
        };

    let res = SupervisedRunResult {
        index: s.index,
        fault,
        fault_tick,
        landed,
        success,
        radial_miss,
        vertical_speed,
        horizontal_speed,
        tilt_deg,
        rate_deg_s,
        prop_remaining: plant.state.prop_mass,
        final_mode: mode_name(out.mode),
        abort_reason: abort_name(out.abort_reason),
        detection_ms,
        recovery_ms,
        stale_ticks,
        lost_state_ticks,
        restarts: sup_report.restarts,
        hang_detections: sup_report.hang_detections,
        crash_detections: sup_report.crash_detections,
        escalated: sup_report.escalated,
        fallback_used,
        corrupt_frames_rejected,
        ticks,
    };

    if let Some(w) = telemetry.as_deref_mut() {
        write_line(w, &json!({"type": "summary", "result": res}));
    }

    Ok(res)
}

#[derive(Clone, Debug, Serialize)]
pub struct DistStats {
    pub p50: f64,
    pub p95: f64,
    pub max: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct FaultClassReport {
    pub fault: &'static str,
    pub runs: usize,
    pub successes: usize,
    pub success_rate: f64,
    pub detection_ms: Option<DistStats>,
    pub recovery_ms: Option<DistStats>,
    pub stale_ticks_p50: f64,
    pub stale_ticks_p95: f64,
    pub stale_ticks_max: u64,
    pub lost_state_ticks_mean: f64,
    pub lost_state_ticks_max: u64,
    pub total_restarts: u32,
    pub total_fallbacks: u32,
    pub total_corrupt_rejected: u32,
    pub radial_miss_p50: f64,
    pub radial_miss_p95: f64,
    pub vz_p95: f64,
    pub tilt_p95: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct FaultCampaignReport {
    pub seed: u64,
    pub runs_per_fault: usize,
    pub heartbeat_deadline_ms: u64,
    pub frame_timeout_ms: u64,
    pub wall_time_s: f64,
    pub classes: Vec<FaultClassReport>,
}

fn percentile(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

fn dist(vals: &[f64]) -> Option<DistStats> {
    let mut v: Vec<f64> = vals.iter().copied().filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return None;
    }
    v.sort_by(f64::total_cmp);
    Some(DistStats {
        p50: percentile(&v, 0.50),
        p95: percentile(&v, 0.95),
        max: *v.last().unwrap(),
    })
}

fn summarize_class(fault: ProcessFault, runs: &[SupervisedRunResult]) -> FaultClassReport {
    let n = runs.len();
    let successes = runs.iter().filter(|r| r.success).count();
    let det: Vec<f64> = runs.iter().filter_map(|r| r.detection_ms).collect();
    let rec: Vec<f64> = runs.iter().filter_map(|r| r.recovery_ms).collect();
    let mut stale: Vec<f64> = runs.iter().map(|r| r.stale_ticks as f64).collect();
    stale.sort_by(f64::total_cmp);
    let stale_max = runs.iter().map(|r| r.stale_ticks).max().unwrap_or(0);
    let lost_sum: u64 = runs.iter().map(|r| r.lost_state_ticks).sum();
    let lost_max = runs.iter().map(|r| r.lost_state_ticks).max().unwrap_or(0);
    let mut miss: Vec<f64> = runs
        .iter()
        .map(|r| r.radial_miss)
        .filter(|x| x.is_finite())
        .collect();
    miss.sort_by(f64::total_cmp);
    let mut vz: Vec<f64> = runs
        .iter()
        .map(|r| r.vertical_speed)
        .filter(|x| x.is_finite())
        .collect();
    vz.sort_by(f64::total_cmp);
    let mut tilt: Vec<f64> = runs
        .iter()
        .map(|r| r.tilt_deg)
        .filter(|x| x.is_finite())
        .collect();
    tilt.sort_by(f64::total_cmp);

    FaultClassReport {
        fault: fault.name(),
        runs: n,
        successes,
        success_rate: if n > 0 {
            successes as f64 / n as f64
        } else {
            0.0
        },
        detection_ms: dist(&det),
        recovery_ms: dist(&rec),
        stale_ticks_p50: percentile(&stale, 0.50),
        stale_ticks_p95: percentile(&stale, 0.95),
        stale_ticks_max: stale_max,
        lost_state_ticks_mean: if n > 0 {
            lost_sum as f64 / n as f64
        } else {
            0.0
        },
        lost_state_ticks_max: lost_max,
        total_restarts: runs.iter().map(|r| r.restarts).sum(),
        total_fallbacks: runs.iter().filter(|r| r.fallback_used).count() as u32,
        total_corrupt_rejected: runs.iter().map(|r| r.corrupt_frames_rejected).sum(),
        radial_miss_p50: percentile(&miss, 0.50),
        radial_miss_p95: percentile(&miss, 0.95),
        vz_p95: percentile(&vz, 0.95),
        tilt_p95: percentile(&tilt, 0.95),
    }
}

/// Run the fault-injection campaign across baseline and all 9 fault types, or
/// for `only` one of them with the same seeds and fault times.
pub fn run_campaign(
    runs_per_fault: usize,
    seed: u64,
    threads: usize,
    cfg: &SupervisedConfig,
    only: Option<ProcessFault>,
) -> Result<FaultCampaignReport, String> {
    let t0 = Instant::now();
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(threads.max(1))
        .build()
        .map_err(|e| format!("thread pool: {e}"))?;

    let mut classes = Vec::with_capacity(ProcessFault::ALL.len());
    for (ci, &fault) in ProcessFault::ALL.iter().enumerate() {
        if only.is_some_and(|f| f != fault) {
            continue;
        }
        let items: Vec<(Scenario, Option<u64>)> = (0..runs_per_fault)
            .map(|i| {
                let sc = Scenario::dispersed(seed, i as u64, Some(FaultKind::None));
                let mut rng = Rng::new(derive_seed(seed ^ 0xF417, (ci as u64) * 10_000 + i as u64));
                let ft = if fault == ProcessFault::Baseline {
                    None
                } else {
                    // Randomized fault time during active descent: 4.0 s .. 20.0 s.
                    let t_s = rng.uniform(4.0, 20.0);
                    Some((t_s / DT).round() as u64)
                };
                (sc, ft)
            })
            .collect();

        // Run CPU starvation sequentially so competing runs don't perturb core 0.
        let results: Result<Vec<SupervisedRunResult>, String> =
            if fault == ProcessFault::CpuStarvation {
                items
                    .iter()
                    .map(|(sc, ft)| run_supervised(sc, fault, *ft, cfg, None))
                    .collect()
            } else {
                pool.install(|| {
                    items
                        .par_iter()
                        .map(|(sc, ft)| run_supervised(sc, fault, *ft, cfg, None))
                        .collect()
                })
            };
        let results = results?;
        classes.push(summarize_class(fault, &results));
    }

    Ok(FaultCampaignReport {
        seed,
        runs_per_fault,
        heartbeat_deadline_ms: cfg.heartbeat_deadline_ms,
        frame_timeout_ms: cfg.frame_timeout_ms,
        wall_time_s: t0.elapsed().as_secs_f64(),
        classes,
    })
}

pub fn print_campaign_table(r: &FaultCampaignReport) {
    println!(
        "Fault-injection campaign: {} runs/fault ({} total), seed {}, deadline {} ms, frame timeout {} ms, wall {:.1} s",
        r.runs_per_fault,
        r.runs_per_fault * r.classes.len(),
        r.seed,
        r.heartbeat_deadline_ms,
        r.frame_timeout_ms,
        r.wall_time_s
    );
    println!(
        "{:<20} {:>5} {:>18} {:>18} {:>10} {:>8} {:>8} {:>8}",
        "fault",
        "runs",
        "detect p50/95/max",
        "recov p50/95/max",
        "stale p95",
        "lost",
        "land%",
        "miss p95"
    );
    for c in &r.classes {
        let det = match &c.detection_ms {
            Some(d) => format!("{:4.1}/{:4.1}/{:4.1}", d.p50, d.p95, d.max),
            None => "-".into(),
        };
        let rec = match &c.recovery_ms {
            Some(d) => format!("{:4.1}/{:4.1}/{:4.1}", d.p50, d.p95, d.max),
            None => "-".into(),
        };
        println!(
            "{:<20} {:>5} {:>18} {:>18} {:>10.1} {:>8} {:>7.1}% {:>7.3}m",
            c.fault,
            c.runs,
            det,
            rec,
            c.stale_ticks_p95,
            c.lost_state_ticks_max,
            100.0 * c.success_rate,
            c.radial_miss_p95
        );
    }
}

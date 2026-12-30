//! Standalone Linux flight-computer process (`fc-node`).
//!
//! Exchanges versioned CRC-32 binary frames with the physics plant over a Unix
//! datagram socket, writes double-buffered zero-allocation checkpoints on every
//! tick, and updates a shared-memory atomic heartbeat page.

use flight_computer::{AbortReason, FlightComputer};
use std::env;
use std::fs;
use std::io;
use std::os::unix::net::UnixDatagram;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::Ordering;
use std::time::Duration;
use supervisor::checkpoint_store::{load_latest, CheckpointWriter};
use supervisor::heartbeat::{monotonic_ns, SharedHeartbeat, STATE_RUNNING, STATE_STOPPING};
use supervisor::init::FcInitSpec;
use supervisor::protocol::{
    actuator_flags, decode_sensor, decode_shutdown, encode_actuator, peek_kind, sensor_flags,
    ActuatorPacket, ACTUATOR_FRAME_SIZE, KIND_SENSOR, KIND_SHUTDOWN, SENSOR_FRAME_SIZE,
};
use supervisor::sched::set_fifo;

struct Cli {
    plant_sock: PathBuf,
    fc_sock: PathBuf,
    ckpt_dir: PathBuf,
    shm_hb: PathBuf,
    init_file: PathBuf,
    restore: bool,
    force_abort: bool,
    pin_cpu: Option<usize>,
    nice_delta: Option<i32>,
    rt_priority: Option<i32>,
}

fn parse_cli() -> Result<Cli, String> {
    let mut args = env::args().skip(1);
    let mut plant_sock = None;
    let mut fc_sock = None;
    let mut ckpt_dir = None;
    let mut shm_hb = None;
    let mut init_file = None;
    let mut restore = false;
    let mut force_abort = false;
    let mut pin_cpu = None;
    let mut nice_delta = None;
    let mut rt_priority = None;

    while let Some(a) = args.next() {
        match a.as_str() {
            "--plant-sock" => plant_sock = args.next().map(PathBuf::from),
            "--fc-sock" => fc_sock = args.next().map(PathBuf::from),
            "--ckpt-dir" => ckpt_dir = args.next().map(PathBuf::from),
            "--shm-hb" => shm_hb = args.next().map(PathBuf::from),
            "--init-file" => init_file = args.next().map(PathBuf::from),
            "--restore" => restore = true,
            "--force-abort" => force_abort = true,
            "--pin-cpu" => {
                let v = args.next().ok_or("--pin-cpu requires value")?;
                pin_cpu = Some(v.parse::<usize>().map_err(|_| "bad --pin-cpu")?);
            }
            "--nice" => {
                let v = args.next().ok_or("--nice requires value")?;
                nice_delta = Some(v.parse::<i32>().map_err(|_| "bad --nice")?);
            }
            "--rt-priority" => {
                let v = args.next().ok_or("--rt-priority requires value")?;
                rt_priority = Some(v.parse::<i32>().map_err(|_| "bad --rt-priority")?);
            }
            other => return Err(format!("unknown argument: {other}")),
        }
    }

    Ok(Cli {
        plant_sock: plant_sock.ok_or("missing --plant-sock")?,
        fc_sock: fc_sock.ok_or("missing --fc-sock")?,
        ckpt_dir: ckpt_dir.ok_or("missing --ckpt-dir")?,
        shm_hb: shm_hb.ok_or("missing --shm-hb")?,
        init_file: init_file.ok_or("missing --init-file")?,
        restore,
        force_abort,
        pin_cpu,
        nice_delta,
        rt_priority,
    })
}

fn apply_scheduling(pin_cpu: Option<usize>, nice_delta: Option<i32>) {
    if let Some(cpu) = pin_cpu {
        unsafe {
            let mut set: libc::cpu_set_t = std::mem::zeroed();
            libc::CPU_ZERO(&mut set);
            libc::CPU_SET(cpu, &mut set);
            libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set);
        }
    }
    if let Some(delta) = nice_delta {
        unsafe {
            libc::setpriority(libc::PRIO_PROCESS, 0, delta);
        }
    }
}

fn run(cli: Cli) -> Result<(), String> {
    apply_scheduling(cli.pin_cpu, cli.nice_delta);
    if let Some(priority) = cli.rt_priority {
        set_fifo(priority).map_err(|e| format!("set SCHED_FIFO: {e}"))?;
    }

    let spec = FcInitSpec::load(&cli.init_file).map_err(|e| format!("load init: {e}"))?;
    let (cfg, init, initial_throttle) = spec.to_parts();

    let hb = SharedHeartbeat::open(&cli.shm_hb).map_err(|e| format!("open shm hb: {e}"))?;
    hb.inner().pid.store(std::process::id(), Ordering::Release);

    let mut restored_seq = 0u64;
    let mut restored_flag = 0u32;
    let (mut fc, start_slot) = if cli.restore {
        match load_latest(&cli.ckpt_dir, cfg) {
            Ok(r) => {
                restored_seq = r.seq;
                restored_flag = actuator_flags::RESTORED;
                hb.inner().restored_seq.store(r.seq, Ordering::Release);
                if r.fallback_used {
                    restored_flag |= actuator_flags::CKPT_FALLBACK;
                    hb.inner().fallback_count.fetch_add(1, Ordering::Relaxed);
                }
                (r.fc, r.slot ^ 1)
            }
            Err(_) => (
                Box::new(FlightComputer::new(cfg, &init, initial_throttle)),
                0,
            ),
        }
    } else {
        (
            Box::new(FlightComputer::new(cfg, &init, initial_throttle)),
            0,
        )
    };

    if cli.force_abort || hb.inner().force_abort.load(Ordering::Acquire) != 0 {
        fc.force_abort(AbortReason::SupervisorEscalation);
    }

    let mut ckpt =
        CheckpointWriter::open(&cli.ckpt_dir, start_slot).map_err(|e| format!("open ckpt: {e}"))?;

    let _ = fs::remove_file(&cli.fc_sock);
    let sock = UnixDatagram::bind(&cli.fc_sock).map_err(|e| format!("bind fc sock: {e}"))?;
    sock.set_read_timeout(Some(Duration::from_millis(4)))
        .map_err(|e| format!("set_read_timeout: {e}"))?;

    // Signal ready and beat immediately.
    hb.beat(fc.tick_count());
    hb.inner().state.store(STATE_RUNNING, Ordering::Release);

    let mut rx_buf = [0u8; SENSOR_FRAME_SIZE];
    let mut tx_buf = [0u8; ACTUATOR_FRAME_SIZE];
    let mut first_post_restore = restored_flag != 0;

    loop {
        let n = match sock.recv(&mut rx_buf) {
            Ok(n) => n,
            Err(e)
                if e.kind() == io::ErrorKind::WouldBlock
                    || e.kind() == io::ErrorKind::TimedOut
                    || e.kind() == io::ErrorKind::Interrupted =>
            {
                // Alive and idle waiting for next sensor frame: keep heartbeat fresh.
                hb.beat(fc.tick_count());
                continue;
            }
            Err(e) => return Err(format!("recv: {e}")),
        };

        let kind = match peek_kind(&rx_buf[..n]) {
            Ok(k) => k,
            Err(_) => {
                hb.inner().corrupt_frames_rx.fetch_add(1, Ordering::Relaxed);
                hb.beat(fc.tick_count());
                continue;
            }
        };

        if kind == KIND_SHUTDOWN {
            if decode_shutdown(&rx_buf[..n]).is_ok() {
                hb.inner().state.store(STATE_STOPPING, Ordering::Release);
                hb.beat(fc.tick_count());
                break;
            }
            hb.inner().corrupt_frames_rx.fetch_add(1, Ordering::Relaxed);
            continue;
        }

        if kind != KIND_SENSOR {
            hb.inner().corrupt_frames_rx.fetch_add(1, Ordering::Relaxed);
            continue;
        }

        let pkt = match decode_sensor(&rx_buf[..n]) {
            Ok(p) => p,
            Err(_) => {
                hb.inner().corrupt_frames_rx.fetch_add(1, Ordering::Relaxed);
                hb.beat(fc.tick_count());
                continue;
            }
        };

        // Fault-injection triggers (only active when explicitly requested by campaign).
        if pkt.control_flags & sensor_flags::INJECT_PANIC != 0 {
            panic!("injected flight-computer panic at seq {}", pkt.seq);
        }
        if pkt.control_flags & sensor_flags::INJECT_HANG != 0 {
            loop {
                std::hint::spin_loop();
            }
        }
        if pkt.control_flags & sensor_flags::INJECT_CORRUPT_CKPT != 0 {
            let _ = ckpt.corrupt_latest();
            std::process::exit(99);
        }
        if pkt.control_flags & sensor_flags::FORCE_ABORT != 0
            || hb.inner().force_abort.load(Ordering::Acquire) != 0
        {
            fc.force_abort(AbortReason::SupervisorEscalation);
        }

        // Resync internal time across any ticks missed during restart.
        if pkt.seq > fc.tick_count() {
            fc.resync_missed_ticks(pkt.seq - fc.tick_count());
        } else if pkt.seq < fc.tick_count() {
            // Duplicate or stale delayed sensor frame: ignore.
            hb.beat(fc.tick_count());
            continue;
        }

        let out = fc.tick(&pkt.frame);

        // Zero-allocation double-buffered checkpoint before sending command.
        if let Err(e) = ckpt.write_tick(&fc) {
            return Err(format!("checkpoint write: {e}"));
        }
        hb.beat(fc.tick_count());

        let flags = if first_post_restore {
            first_post_restore = false;
            restored_flag
        } else {
            0
        };
        let ack = ActuatorPacket {
            seq: pkt.seq,
            timestamp_ns: monotonic_ns(),
            fc_tick: fc.tick_count(),
            restored_seq,
            flags,
            output: out,
        };
        encode_actuator(&ack, &mut tx_buf);
        let _ = sock.send_to(&tx_buf, &cli.plant_sock);
    }

    let _ = fs::remove_file(&cli.fc_sock);
    Ok(())
}

fn main() -> ExitCode {
    match parse_cli().and_then(run) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("fc-node: {e}");
            ExitCode::FAILURE
        }
    }
}

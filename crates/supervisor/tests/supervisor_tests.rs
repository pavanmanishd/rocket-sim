//! Unit/integration tests for supervisor hang detection, crash detection,
//! checkpoint restoration, and restart-rate escalation.

use flight_computer::{EkfConfig, FcConfig, GnssMeas, ImuMeas, NavInit, SensorFrame, VehicleModel};
use math3d::{Quat, Vec3, G0};
use std::fs;
use std::os::unix::net::UnixDatagram;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::Ordering;
use std::thread;
use std::time::Duration;
use supervisor::heartbeat::{monotonic_ns, SharedHeartbeat, STATE_RUNNING};
use supervisor::init::FcInitSpec;
use supervisor::protocol::{
    actuator_flags, decode_actuator, encode_sensor, encode_shutdown, SensorPacket, ShutdownPacket,
    ACTUATOR_FRAME_SIZE, SENSOR_FRAME_SIZE, SHUTDOWN_FRAME_SIZE,
};
use supervisor::watchdog::SupervisorReport;

fn test_init() -> FcInitSpec {
    let cfg = FcConfig {
        dt: 0.01,
        vehicle: VehicleModel {
            dry_mass: 1500.0,
            initial_mass: 2000.0,
            prop_capacity: 500.0,
            isp: 282.0,
            max_thrust: 60_000.0,
            min_throttle: 0.25,
            body_radius: 0.7,
            body_length: 8.0,
            tank_radius: 0.65,
            tank_length: 3.5,
            dry_com_station: 3.8,
            tank_bottom_station: 1.5,
            gimbal_station: 0.5,
            cd_area: 1.6,
            gimbal_max: 0.1745,
            gimbal_rate: 1.0,
            gimbal_tau: 0.03,
            engine_tau: 0.05,
            rcs_max: Vec3::new(1500.0, 1500.0, 400.0),
        },
        guidance: Default::default(),
        control: Default::default(),
        ekf: EkfConfig::default(),
        fdir: Default::default(),
        abort: Default::default(),
        pad: Vec3::ZERO,
    };
    let init = NavInit {
        pos: Vec3::new(0.0, 0.0, 400.0),
        vel: Vec3::new(0.0, 0.0, -20.0),
        att: Quat::IDENTITY,
        pos_sigma: 1.0,
        vel_sigma: 0.2,
        att_sigma: 0.01,
        gyro_bias_sigma: 0.001,
    };
    FcInitSpec::from_parts(&cfg, &init, 0.6)
}

fn sample_frame() -> SensorFrame {
    SensorFrame {
        imu: Some(ImuMeas {
            accel: Vec3::new(0.0, 0.0, G0 * 1.2),
            gyro: Vec3::ZERO,
        }),
        altimeter: Some(400.0),
        gnss: Some(GnssMeas {
            pos: Vec3::new(0.0, 0.0, 400.0),
            vel: Vec3::new(0.0, 0.0, -20.0),
        }),
        magnetometer: Some(Vec3::new(0.0, 0.8, -0.6).normalized_or(Vec3::Y)),
        gimbal: [0.0, 0.0],
        contact: false,
    }
}

#[test]
fn supervisor_detects_sigstop_hang_and_sigkill_crash_and_restores_state() {
    let dir = PathBuf::from(format!("/dev/shm/rsim-sup-test-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();

    let plant_sock_path = dir.join("plant.sock");
    let fc_sock_path = dir.join("fc.sock");
    let ckpt_dir = dir.join("ckpt");
    let shm_hb_path = dir.join("hb.shm");
    let init_file = dir.join("init.json");
    let event_log = dir.join("events.json");

    test_init().save(&init_file).unwrap();
    let hb = SharedHeartbeat::create(&shm_hb_path).unwrap();

    let plant_sock = UnixDatagram::bind(&plant_sock_path).unwrap();
    plant_sock
        .set_read_timeout(Some(Duration::from_millis(50)))
        .unwrap();

    let fc_node_bin = env!("CARGO_BIN_EXE_fc-node");
    let fc_sup_bin = env!("CARGO_BIN_EXE_fc-supervisor");

    let mut sup = Command::new(fc_sup_bin)
        .args([
            "--fc-node",
            fc_node_bin,
            "--plant-sock",
            plant_sock_path.to_str().unwrap(),
            "--fc-sock",
            fc_sock_path.to_str().unwrap(),
            "--ckpt-dir",
            ckpt_dir.to_str().unwrap(),
            "--shm-hb",
            shm_hb_path.to_str().unwrap(),
            "--init-file",
            init_file.to_str().unwrap(),
            "--event-log",
            event_log.to_str().unwrap(),
            "--deadline-ms",
            "30",
            "--poll-ms",
            "1",
            "--max-restarts",
            "5",
        ])
        .spawn()
        .unwrap();

    // Wait for fc-node to reach STATE_RUNNING.
    for _ in 0..200 {
        if hb.inner().state.load(Ordering::Acquire) == STATE_RUNNING && fc_sock_path.exists() {
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(hb.inner().state.load(Ordering::Acquire), STATE_RUNNING);

    let mut tx = [0u8; SENSOR_FRAME_SIZE];
    let mut rx = [0u8; ACTUATOR_FRAME_SIZE];

    // Send 5 healthy ticks.
    for seq in 0..5u64 {
        let pkt = SensorPacket {
            seq,
            timestamp_ns: monotonic_ns(),
            control_flags: 0,
            frame: sample_frame(),
        };
        encode_sensor(&pkt, &mut tx);
        plant_sock.send_to(&tx, &fc_sock_path).unwrap();
        let n = plant_sock.recv(&mut rx).unwrap();
        let ack = decode_actuator(&rx[..n]).unwrap();
        assert_eq!(ack.seq, seq);
    }

    // 1. Inject SIGSTOP hang.
    let old_pid = hb.pid();
    unsafe {
        libc::kill(old_pid as libc::pid_t, libc::SIGSTOP);
    }

    // Wait for supervisor to detect hang, kill, and restart fc-node with a new PID.
    let mut new_pid = old_pid;
    for _ in 0..200 {
        let p = hb.pid();
        if p != 0 && p != old_pid && hb.inner().state.load(Ordering::Acquire) == STATE_RUNNING {
            new_pid = p;
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }
    assert_ne!(new_pid, old_pid, "supervisor did not restart after SIGSTOP");

    // Next tick should be restored from seq 5.
    let pkt = SensorPacket {
        seq: 5,
        timestamp_ns: monotonic_ns(),
        control_flags: 0,
        frame: sample_frame(),
    };
    encode_sensor(&pkt, &mut tx);
    plant_sock.send_to(&tx, &fc_sock_path).unwrap();
    let n = plant_sock.recv(&mut rx).unwrap();
    let ack = decode_actuator(&rx[..n]).unwrap();
    assert_eq!(ack.restored_seq, 5);
    assert_ne!(ack.flags & actuator_flags::RESTORED, 0);

    // 2. Inject SIGKILL crash.
    unsafe {
        libc::kill(new_pid as libc::pid_t, libc::SIGKILL);
    }
    let mut pid3 = new_pid;
    for _ in 0..200 {
        let p = hb.pid();
        if p != 0 && p != new_pid && hb.inner().state.load(Ordering::Acquire) == STATE_RUNNING {
            pid3 = p;
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }
    assert_ne!(pid3, new_pid, "supervisor did not restart after SIGKILL");

    // Clean shutdown.
    let mut sd = [0u8; SHUTDOWN_FRAME_SIZE];
    encode_shutdown(
        &ShutdownPacket {
            seq: 6,
            timestamp_ns: monotonic_ns(),
        },
        &mut sd,
    );
    plant_sock.send_to(&sd, &fc_sock_path).unwrap();
    let status = sup.wait().unwrap();
    assert!(status.success());

    let report: SupervisorReport = serde_json::from_slice(&fs::read(&event_log).unwrap()).unwrap();
    assert_eq!(report.hang_detections, 1);
    assert_eq!(report.crash_detections, 1);
    assert_eq!(report.restarts, 2);
    assert!(!report.escalated);

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn supervisor_escalates_to_safe_abort_when_restart_rate_limit_exceeded() {
    let dir = PathBuf::from(format!("/dev/shm/rsim-sup-esc-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();

    let plant_sock_path = dir.join("plant.sock");
    let fc_sock_path = dir.join("fc.sock");
    let ckpt_dir = dir.join("ckpt");
    let shm_hb_path = dir.join("hb.shm");
    let init_file = dir.join("init.json");
    let event_log = dir.join("events.json");

    test_init().save(&init_file).unwrap();
    let hb = SharedHeartbeat::create(&shm_hb_path).unwrap();
    let plant_sock = UnixDatagram::bind(&plant_sock_path).unwrap();
    plant_sock
        .set_read_timeout(Some(Duration::from_millis(80)))
        .unwrap();

    let fc_node_bin = env!("CARGO_BIN_EXE_fc-node");
    let fc_sup_bin = env!("CARGO_BIN_EXE_fc-supervisor");

    let mut sup = Command::new(fc_sup_bin)
        .args([
            "--fc-node",
            fc_node_bin,
            "--plant-sock",
            plant_sock_path.to_str().unwrap(),
            "--fc-sock",
            fc_sock_path.to_str().unwrap(),
            "--ckpt-dir",
            ckpt_dir.to_str().unwrap(),
            "--shm-hb",
            shm_hb_path.to_str().unwrap(),
            "--init-file",
            init_file.to_str().unwrap(),
            "--event-log",
            event_log.to_str().unwrap(),
            "--deadline-ms",
            "50",
            "--poll-ms",
            "1",
            "--max-restarts",
            "2",
            "--restart-window-ms",
            "10000",
        ])
        .spawn()
        .unwrap();

    for _ in 0..200 {
        if hb.inner().state.load(Ordering::Acquire) == STATE_RUNNING && fc_sock_path.exists() {
            break;
        }
        thread::sleep(Duration::from_millis(5));
    }

    // Kill fc-node 3 times within the window (exceeding max_restarts = 2).
    for _ in 0..3 {
        let pid = hb.pid();
        unsafe {
            libc::kill(pid as libc::pid_t, libc::SIGKILL);
        }
        for _ in 0..200 {
            let p = hb.pid();
            if p != 0 && p != pid && hb.inner().state.load(Ordering::Acquire) == STATE_RUNNING {
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
    }

    // Next sensor frame must receive Abort / SupervisorEscalation.
    let mut tx = [0u8; SENSOR_FRAME_SIZE];
    let mut rx = [0u8; ACTUATOR_FRAME_SIZE];
    let pkt = SensorPacket {
        seq: 0,
        timestamp_ns: monotonic_ns(),
        control_flags: 0,
        frame: sample_frame(),
    };
    encode_sensor(&pkt, &mut tx);
    plant_sock.send_to(&tx, &fc_sock_path).unwrap();
    let n = plant_sock.recv(&mut rx).unwrap();
    let ack = decode_actuator(&rx[..n]).unwrap();
    assert_eq!(ack.output.mode, flight_computer::FlightMode::Abort);
    assert_eq!(
        ack.output.abort_reason,
        flight_computer::AbortReason::SupervisorEscalation
    );

    let mut sd = [0u8; SHUTDOWN_FRAME_SIZE];
    encode_shutdown(
        &ShutdownPacket {
            seq: 1,
            timestamp_ns: monotonic_ns(),
        },
        &mut sd,
    );
    plant_sock.send_to(&sd, &fc_sock_path).unwrap();
    assert!(sup.wait().unwrap().success());

    let report: SupervisorReport = serde_json::from_slice(&fs::read(&event_log).unwrap()).unwrap();
    assert!(report.escalated);
    assert_eq!(report.restarts, 3);

    let _ = fs::remove_dir_all(&dir);
}

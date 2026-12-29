//! End-to-end integration tests for supervised out-of-process recovery.
//!
//! Spawns real `fc-supervisor` + `fc-node` processes, kills or freezes the
//! flight computer mid-descent, and verifies that it restores state from
//! checkpoint and lands softly on the pad.

use sim_runner::fault_campaign::{run_supervised, ProcessFault, SupervisedConfig};
use sim_runner::{FaultKind, Scenario};

fn supervised_cfg() -> SupervisedConfig {
    let mut cfg = SupervisedConfig::discover()
        .expect("fc-node and fc-supervisor binaries must be built alongside tests");
    // Give debug builds slightly more headroom on SOCP solve ticks.
    if cfg!(debug_assertions) {
        cfg.heartbeat_deadline_ms = 120;
        cfg.frame_timeout_ms = 60;
    }
    cfg
}

#[test]
fn sigkill_mid_descent_recovers_with_zero_lost_state_and_lands() {
    let cfg = supervised_cfg();
    let sc = Scenario::nominal_with_fault(42, FaultKind::None);
    let r = run_supervised(&sc, ProcessFault::SigKill, Some(1000), &cfg, None).unwrap();
    assert!(r.landed, "rocket did not touch down after SIGKILL");
    assert!(r.success, "landing failed criteria after SIGKILL: {r:?}");
    assert_eq!(r.restarts, 1);
    assert_eq!(r.crash_detections, 1);
    assert_eq!(r.lost_state_ticks, 0);
    assert!(r.detection_ms.is_some());
    assert!(r.recovery_ms.is_some());
}

#[test]
fn sigstop_hang_mid_descent_is_detected_killed_restored_and_lands() {
    let cfg = supervised_cfg();
    let sc = Scenario::nominal_with_fault(42, FaultKind::None);
    let r = run_supervised(&sc, ProcessFault::SigStop, Some(800), &cfg, None).unwrap();
    assert!(r.landed, "rocket did not touch down after SIGSTOP");
    assert!(r.success, "landing failed criteria after SIGSTOP: {r:?}");
    assert_eq!(r.restarts, 1);
    assert_eq!(r.hang_detections, 1);
    assert_eq!(r.lost_state_ticks, 0);
}

#[test]
fn corrupt_checkpoint_falls_back_to_previous_valid_slot_and_lands() {
    let cfg = supervised_cfg();
    let sc = Scenario::nominal_with_fault(42, FaultKind::None);
    let r = run_supervised(&sc, ProcessFault::CorruptCheckpoint, Some(900), &cfg, None).unwrap();
    assert!(
        r.landed,
        "rocket did not touch down after corrupt checkpoint"
    );
    assert!(
        r.success,
        "landing failed criteria after corrupt checkpoint: {r:?}"
    );
    assert_eq!(r.restarts, 1);
    assert!(
        r.fallback_used,
        "expected fallback to previous valid checkpoint slot"
    );
    assert!(
        r.lost_state_ticks <= 1,
        "lost too many ticks: {}",
        r.lost_state_ticks
    );
}

#[test]
fn corrupt_frames_are_rejected_by_crc_and_rocket_lands() {
    let cfg = supervised_cfg();
    let sc = Scenario::nominal_with_fault(42, FaultKind::None);
    let r = run_supervised(&sc, ProcessFault::CorruptFrames, Some(700), &cfg, None).unwrap();
    assert!(r.landed);
    assert!(r.success, "landing failed after corrupt frame burst: {r:?}");
    assert_eq!(r.restarts, 0);
    assert!(
        r.corrupt_frames_rejected >= 5,
        "expected >= 5 CRC rejections, got {}",
        r.corrupt_frames_rejected
    );
}

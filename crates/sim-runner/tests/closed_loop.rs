//! Closed-loop integration tests: nominal landing, fault handling, determinism
//! of single runs and of the Monte Carlo campaign, and the telemetry schema.

use sim_runner::monte_carlo::{run_all, McConfig};
use sim_runner::{run, FaultKind, Scenario, CRITERIA};

fn assert_soft_landing(r: &sim_runner::RunResult) {
    assert!(r.landed, "no touchdown: {r:?}");
    assert!(r.success, "failed {:?}: {r:?}", r.failed_criteria);
    assert!(r.vertical_speed <= CRITERIA.max_vertical_speed);
    assert!(r.horizontal_speed <= CRITERIA.max_horizontal_speed);
    assert!(r.tilt_deg <= CRITERIA.max_tilt_deg);
    assert!(r.radial_miss <= CRITERIA.pad_radius);
    assert_eq!(r.final_mode, "landed");
    assert_eq!(r.abort_reason, "none");
}

#[test]
fn nominal_descent_lands_softly_on_the_pad() {
    let r = run(&Scenario::nominal(42), None);
    assert_soft_landing(&r);
    assert!(r.radial_miss < 1.0, "miss {}", r.radial_miss);
    assert!(r.prop_remaining > 100.0);
    // An occasional replan cycle may find no feasible tf; the previous plan is kept.
    assert!(r.guidance.cycles > 20 && r.guidance.cycle_failures <= 2);
    assert_eq!(r.faults_detected, 0);
}

#[test]
fn engine_out_is_detected_and_guidance_replans_within_new_bounds() {
    let r = run(
        &Scenario::nominal_with_fault(42, FaultKind::ThrustDerate),
        None,
    );
    assert_soft_landing(&r);
    assert!(r.faults_detected & flight_computer::fdir::flags::THRUST_DERATED != 0);
    // Less thrust means a longer, costlier descent than nominal.
    let nominal = run(&Scenario::nominal(42), None);
    assert!(r.touchdown_time > nominal.touchdown_time);
}

#[test]
fn stuck_gimbal_is_flagged_and_compensated() {
    let r = run(
        &Scenario::nominal_with_fault(42, FaultKind::StuckGimbal),
        None,
    );
    assert_soft_landing(&r);
    assert!(r.faults_detected & flight_computer::fdir::flags::GIMBAL_STUCK_X != 0);
}

#[test]
fn sensor_dropouts_are_ridden_through() {
    let mut buf = Vec::new();
    let r = run(
        &Scenario::nominal_with_fault(42, FaultKind::SensorDropout),
        Some(&mut buf),
    );
    assert_soft_landing(&r);
    let text = String::from_utf8(buf).unwrap();
    for flag in ["gnss_stale", "altimeter_stale", "imu_dropout"] {
        assert!(text.contains(flag), "telemetry never flagged {flag}");
    }
}

#[test]
fn closed_loop_is_bit_for_bit_deterministic() {
    let s = Scenario::dispersed(42, 3, None);
    let mut a = Vec::new();
    let mut b = Vec::new();
    run(&s, Some(&mut a));
    run(&s, Some(&mut b));
    assert!(!a.is_empty());
    assert!(a == b, "telemetry differs between identical runs");
    // A different seed gives a different flight.
    let mut c = Vec::new();
    run(&Scenario::dispersed(43, 3, None), Some(&mut c));
    assert!(a != c);
}

#[test]
fn monte_carlo_is_independent_of_thread_count() {
    let cfg1 = McConfig {
        runs: 12,
        seed: 9,
        threads: 1,
    };
    let cfg4 = McConfig { threads: 4, ..cfg1 };
    let (r1, _) = run_all(&cfg1);
    let (r4, _) = run_all(&cfg4);
    let key = |r: &sim_runner::RunResult| serde_json::to_string(r).unwrap();
    assert_eq!(r1.len(), 12);
    for (a, b) in r1.iter().zip(&r4) {
        assert_eq!(key(a), key(b));
    }
}

#[test]
fn telemetry_schema() {
    let mut buf = Vec::new();
    let r = run(&Scenario::nominal(1), Some(&mut buf));
    let lines: Vec<serde_json::Value> = std::str::from_utf8(&buf)
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(lines[0]["type"], "meta");
    assert_eq!(lines[0]["schema_version"], 2);
    assert_eq!(lines.last().unwrap()["type"], "summary");
    assert_eq!(lines.last().unwrap()["success"], r.success);
    let ticks: Vec<_> = lines.iter().filter(|l| l["type"] == "tick").collect();
    let plans: Vec<_> = lines.iter().filter(|l| l["type"] == "plan").collect();
    assert!(ticks.len() > 1000 && !plans.is_empty());
    let t = ticks[10];
    for path in [
        "/t",
        "/mode",
        "/truth/pos",
        "/truth/vel",
        "/truth/quat",
        "/truth/omega",
        "/truth/mass",
        "/truth/prop",
        "/truth/com_station",
        "/truth/aero_torque",
        "/truth/slosh/disp",
        "/truth/slosh/vel",
        "/truth/slosh/mass",
        "/truth/slosh/freq_hz",
        "/est/heading_sigma",
        "/act/rcs",
        "/est/pos",
        "/est/vel",
        "/est/quat",
        "/est/mass",
        "/cmd/throttle",
        "/cmd/gimbal",
        "/act/thrust",
        "/act/gimbal",
        "/guidance/event",
        "/guidance/t_go",
        "/faults",
        "/fault_names",
        "/eta",
        "/wind",
    ] {
        assert!(t.pointer(path).is_some(), "tick record lacks {path}");
    }
    assert_eq!(t["truth"]["quat"].as_array().unwrap().len(), 4);
    // The CoM rises as propellant burns.
    let com = |r: &serde_json::Value| r["truth"]["com_station"].as_f64().unwrap();
    assert!(com(ticks.last().unwrap()) > com(ticks[0]));
    assert!(ticks
        .iter()
        .any(|t| t["truth"]["slosh"]["disp"][0].as_f64().unwrap().abs() > 1e-4));
    assert_eq!(
        plans[0]["pos"].as_array().unwrap().len(),
        flight_computer::gfold::N + 1
    );
    // Time is strictly increasing.
    let times: Vec<f64> = ticks.iter().map(|t| t["t"].as_f64().unwrap()).collect();
    assert!(times.windows(2).all(|w| w[1] > w[0]));
    assert_eq!(ticks.last().unwrap()["mode"], "landed");
}

#[test]
fn dispersed_campaign_mixes_fault_classes() {
    let kinds: Vec<FaultKind> = (0..200)
        .map(|i| Scenario::dispersed(42, i, None).fault)
        .collect();
    for k in FaultKind::ALL {
        let n = kinds.iter().filter(|&&f| f == k).count();
        assert!(n > 5, "{k:?} appears {n} times");
    }
    let none = kinds.iter().filter(|&&f| f == FaultKind::None).count();
    assert!((90..150).contains(&none), "nominal share {none}");
}

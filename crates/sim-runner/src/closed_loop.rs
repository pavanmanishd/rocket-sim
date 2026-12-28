//! Deterministic in-process closed loop: sensors -> flight computer -> plant.

use crate::scenario::{FaultKind, Scenario, DT, SUBSTEP};
use crate::telemetry::{abort_name, mode_name, PlanRec, TickRec, SCHEMA_VERSION};
use flight_computer::{FcOutput, FlightComputer, GnssMeas, GuidanceEvent, ImuMeas, SensorFrame};
use physics_plant::{ActuatorCommand, Plant, SensorReadings, SensorSuite, StepOutcome};
use serde::Serialize;
use serde_json::json;
use std::io::Write;
use std::time::Instant;

/// Soft-landing success criteria, all evaluated at touchdown.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Criteria {
    pub max_vertical_speed: f64,
    pub max_horizontal_speed: f64,
    pub max_tilt_deg: f64,
    pub max_rate_deg_s: f64,
    pub pad_radius: f64,
}

pub const CRITERIA: Criteria = Criteria {
    max_vertical_speed: 2.0,
    max_horizontal_speed: 1.0,
    max_tilt_deg: 5.0,
    max_rate_deg_s: 5.0,
    pad_radius: 5.0,
};

/// Simulation stops (as a failure) if there is no touchdown by this time.
pub const MAX_TIME: f64 = 120.0;

#[derive(Clone, Debug, Default, Serialize)]
pub struct GuidanceSummary {
    pub solves: u32,
    pub solve_failures: u32,
    pub iteration_cap_hits: u32,
    pub infeasible_certificates: u32,
    pub numerical_errors: u32,
    pub infeasible_candidates: u32,
    pub cycles: u32,
    pub cycle_failures: u32,
    pub total_iterations: u64,
}

#[derive(Clone, Debug, Serialize)]
pub struct RunResult {
    pub index: u64,
    pub fault: FaultKind,
    pub landed: bool,
    pub success: bool,
    pub failed_criteria: Vec<&'static str>,
    pub touchdown_time: f64,
    /// Gear reference point at touchdown (ENU, m).
    pub touchdown_pos: [f64; 3],
    pub radial_miss: f64,
    pub vertical_speed: f64,
    pub horizontal_speed: f64,
    pub tilt_deg: f64,
    pub rate_deg_s: f64,
    pub prop_remaining: f64,
    pub final_mode: &'static str,
    pub abort_reason: &'static str,
    pub faults_detected: u16,
    pub guidance: GuidanceSummary,
    pub ticks: u64,
    #[serde(skip)]
    pub tick_latency_us: Vec<f32>,
    /// Latency of ticks that ran a guidance SOCP solve.
    #[serde(skip)]
    pub solve_latency_us: Vec<f32>,
    /// Latency of ticks without a solve (estimation + control only).
    #[serde(skip)]
    pub control_latency_us: Vec<f32>,
}

fn to_frame(r: &SensorReadings) -> SensorFrame {
    SensorFrame {
        imu: r.imu.map(|m| ImuMeas {
            accel: m.accel,
            gyro: m.gyro,
        }),
        altimeter: r.altimeter,
        gnss: r.gnss.map(|g| GnssMeas {
            pos: g.pos,
            vel: g.vel,
        }),
        magnetometer: r.magnetometer,
        gimbal: r.gimbal,
        contact: r.contact,
    }
}

fn evaluate(result: &mut RunResult) {
    let c = CRITERIA;
    let mut failed = Vec::new();
    if !result.landed {
        failed.push("no_touchdown");
    } else {
        if result.vertical_speed > c.max_vertical_speed {
            failed.push("vertical_speed");
        }
        if result.horizontal_speed > c.max_horizontal_speed {
            failed.push("horizontal_speed");
        }
        if result.tilt_deg > c.max_tilt_deg {
            failed.push("tilt");
        }
        if result.rate_deg_s > c.max_rate_deg_s {
            failed.push("angular_rate");
        }
        if result.radial_miss > c.pad_radius {
            failed.push("pad_radius");
        }
    }
    result.success = failed.is_empty();
    result.failed_criteria = failed;
}

fn write_line<T: Serialize>(w: &mut dyn Write, v: &T) {
    serde_json::to_writer(&mut *w, v).expect("telemetry serialization");
    w.write_all(b"\n").expect("telemetry write");
}

/// Run one closed-loop descent. If `telemetry` is given, JSON lines are
/// written to it.
pub fn run(s: &Scenario, mut telemetry: Option<&mut dyn Write>) -> RunResult {
    let mut plant = Plant::new(s.vehicle, s.initial, s.wind, s.plant_faults, SUBSTEP)
        .with_engine_lit(s.initial_throttle);
    let mut sensors = SensorSuite::new(s.sensors, s.gyro_bias, s.dropouts.clone(), s.sensor_seed);
    let mut fc = Box::new(FlightComputer::new(s.fc, &s.nav_init, s.initial_throttle));

    if let Some(w) = telemetry.as_deref_mut() {
        let v = &s.vehicle;
        let meta = json!({
            "type": "meta",
            "schema_version": SCHEMA_VERSION,
            "dt": DT,
            "seed": s.seed,
            "index": s.index,
            "fault": s.fault.name(),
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
                "derate": s.plant_faults.derate.map(|d| json!({"onset": d.onset, "eta": d.eta})),
                "stuck_gimbal": s.plant_faults.stuck_gimbal.map(|g| json!({"onset": g.onset, "axis": g.axis})),
                "dropouts": s.dropouts.iter().map(|d| json!({
                    "sensor": format!("{:?}", d.sensor).to_lowercase(), "start": d.start, "end": d.end
                })).collect::<Vec<_>>(),
            },
        });
        write_line(w, &meta);
    }

    let max_ticks = (MAX_TIME / DT).round() as u64;
    let mut tick_lat = Vec::with_capacity(4096);
    let mut solve_lat = Vec::with_capacity(512);
    let mut ctrl_lat = Vec::with_capacity(4096);
    let mut last_out: Option<FcOutput> = None;
    let mut touchdown = None;
    let mut ticks = 0;

    for k in 0..=max_ticks {
        let readings = sensors.sample(k, &plant);
        let frame = to_frame(&readings);
        let t0 = Instant::now();
        let out = fc.tick(&frame);
        let us = t0.elapsed().as_secs_f64() * 1e6;
        ticks += 1;
        tick_lat.push(us as f32);
        let prev_solves = last_out.map_or(0, |p: FcOutput| p.guidance.stats.solves);
        if out.guidance.stats.solves > prev_solves {
            solve_lat.push(us as f32);
        } else {
            ctrl_lat.push(us as f32);
        }
        if let Some(w) = telemetry.as_deref_mut() {
            write_line(w, &TickRec::new(&plant, &out));
            if out.guidance.event == GuidanceEvent::Adopted {
                if let Some(p) = fc.plan() {
                    write_line(w, &PlanRec::new(plant.time, p));
                }
            }
        }
        last_out = Some(out);
        if plant.touchdown.is_some() {
            break;
        }
        let cmd = ActuatorCommand {
            throttle: out.command.throttle,
            gimbal: out.command.gimbal,
            rcs_torque: out.command.rcs_torque,
        };
        if let StepOutcome::Touchdown(td) = plant.step(DT, &cmd) {
            touchdown = Some(td);
        }
    }

    let out = last_out.expect("at least one tick");
    let gs = out.guidance.stats;
    let mut result = RunResult {
        index: s.index,
        fault: s.fault,
        landed: touchdown.is_some(),
        success: false,
        failed_criteria: Vec::new(),
        touchdown_time: f64::NAN,
        touchdown_pos: [f64::NAN; 3],
        radial_miss: f64::NAN,
        vertical_speed: f64::NAN,
        horizontal_speed: f64::NAN,
        tilt_deg: f64::NAN,
        rate_deg_s: f64::NAN,
        prop_remaining: plant.state.prop_mass,
        final_mode: mode_name(out.mode),
        abort_reason: abort_name(out.abort_reason),
        faults_detected: out.faults,
        guidance: GuidanceSummary {
            solves: gs.solves,
            solve_failures: gs.solve_failures,
            iteration_cap_hits: gs.iteration_cap_hits,
            infeasible_certificates: gs.infeasible_certificates,
            numerical_errors: gs.numerical_errors,
            infeasible_candidates: gs.infeasible_candidates,
            cycles: gs.cycles,
            cycle_failures: gs.cycle_failures,
            total_iterations: gs.total_iterations,
        },
        ticks,
        tick_latency_us: tick_lat,
        solve_latency_us: solve_lat,
        control_latency_us: ctrl_lat,
    };
    if let Some(td) = touchdown {
        let st = td.state;
        result.touchdown_time = td.time;
        result.touchdown_pos = td.gear_point.to_array();
        result.radial_miss = (td.gear_point - s.fc.pad).horizontal_norm();
        result.vertical_speed = -st.vel.z;
        result.horizontal_speed = st.vel.horizontal_norm();
        result.tilt_deg = st.att.tilt().to_degrees();
        result.rate_deg_s = st.omega.norm().to_degrees();
        result.prop_remaining = st.prop_mass;
    }
    evaluate(&mut result);

    if let Some(w) = telemetry {
        write_line(
            w,
            &json!({
                "type": "summary",
                "landed": result.landed,
                "success": result.success,
                "failed_criteria": result.failed_criteria,
                "touchdown_time": result.touchdown_time,
                "touchdown_pos": result.touchdown_pos,
                "radial_miss": result.radial_miss,
                "vertical_speed": result.vertical_speed,
                "horizontal_speed": result.horizontal_speed,
                "tilt_deg": result.tilt_deg,
                "rate_deg_s": result.rate_deg_s,
                "prop_remaining": result.prop_remaining,
                "final_mode": result.final_mode,
                "abort_reason": result.abort_reason,
                "guidance": result.guidance,
            }),
        );
    }
    result
}

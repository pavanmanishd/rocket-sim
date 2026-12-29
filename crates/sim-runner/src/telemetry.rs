//! JSON-lines flight telemetry. Every line is one object with a `type` tag:
//! `meta` (first line), `tick` (every control tick), `plan` (whenever guidance
//! adopts a new trajectory) and `summary` (last line). See the README for the
//! full schema.

use flight_computer::{FcOutput, Plan};
use physics_plant::Plant;
use serde::Serialize;

pub const SCHEMA_VERSION: u32 = 2;

pub fn mode_name(m: flight_computer::FlightMode) -> &'static str {
    use flight_computer::FlightMode::*;
    match m {
        PoweredDescent => "powered_descent",
        TerminalDescent => "terminal_descent",
        Landed => "landed",
        Abort => "abort",
    }
}

pub fn abort_name(r: flight_computer::AbortReason) -> &'static str {
    use flight_computer::AbortReason::*;
    match r {
        None => "none",
        NavigationLost => "navigation_lost",
        GuidanceFailure => "guidance_failure",
        AttitudeExcursion => "attitude_excursion",
        SupervisorEscalation => "supervisor_escalation",
    }
}

pub fn event_name(e: flight_computer::GuidanceEvent) -> &'static str {
    use flight_computer::GuidanceEvent::*;
    match e {
        Idle => "idle",
        Evaluated => "evaluated",
        Adopted => "adopted",
        Failed => "failed",
    }
}

pub const FAULT_NAMES: [&str; 8] = [
    "thrust_derated",
    "gimbal_stuck_x",
    "gimbal_stuck_y",
    "gnss_stale",
    "altimeter_stale",
    "imu_dropout",
    "nav_degraded",
    "guidance_fallback",
];

pub fn fault_names(bits: u16) -> Vec<&'static str> {
    FAULT_NAMES
        .iter()
        .enumerate()
        .filter(|(i, _)| bits & (1 << i) != 0)
        .map(|(_, n)| *n)
        .collect()
}

#[derive(Serialize)]
pub struct TruthRec {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub quat: [f64; 4],
    pub omega: [f64; 3],
    pub mass: f64,
    pub prop: f64,
    pub gear_alt: f64,
    /// Rigid CoM station above the gear plane, m.
    pub com_station: f64,
    pub aero_force: [f64; 3],
    pub aero_torque: [f64; 3],
    pub slosh: SloshRec,
}

#[derive(Serialize)]
pub struct SloshRec {
    /// Slosh-mass displacement and velocity from neutral, body x/y.
    pub disp: [f64; 2],
    pub vel: [f64; 2],
    pub mass: f64,
    pub freq_hz: f64,
    /// Force of the slosh mass on the tank, body axes.
    pub force: [f64; 3],
}

#[derive(Serialize)]
pub struct EstRec {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub quat: [f64; 4],
    pub mass: f64,
    pub pos_sigma: f64,
    pub heading_sigma: f64,
    pub gyro_bias: [f64; 3],
}

#[derive(Serialize)]
pub struct CmdRec {
    pub throttle: f64,
    pub gimbal: [f64; 2],
    pub rcs: [f64; 3],
    pub thrust_vec: [f64; 3],
}

#[derive(Serialize)]
pub struct ActRec {
    pub thrust: f64,
    pub gimbal: [f64; 2],
    pub rcs: [f64; 3],
}

#[derive(Serialize)]
pub struct GuidanceRec {
    pub has_plan: bool,
    pub event: &'static str,
    pub t_go: f64,
    pub tf: f64,
    pub plan_fuel: f64,
    pub solves: u32,
    pub solve_failures: u32,
    pub infeasible_candidates: u32,
    pub cycles: u32,
    pub cycle_failures: u32,
    pub last_iterations: u32,
}

#[derive(Serialize)]
pub struct TickRec {
    #[serde(rename = "type")]
    pub kind: &'static str,
    pub t: f64,
    pub mode: &'static str,
    pub abort_reason: &'static str,
    pub truth: TruthRec,
    pub est: EstRec,
    pub cmd: CmdRec,
    pub act: ActRec,
    pub guidance: GuidanceRec,
    pub faults: u16,
    pub fault_names: Vec<&'static str>,
    pub eta: f64,
    pub wind: [f64; 3],
}

impl TickRec {
    pub fn new(plant: &Plant, out: &FcOutput) -> TickRec {
        let s = &plant.state;
        let d = &plant.diagnostics;
        let g = &out.guidance;
        TickRec {
            kind: "tick",
            t: plant.time,
            mode: mode_name(out.mode),
            abort_reason: abort_name(out.abort_reason),
            truth: TruthRec {
                pos: s.pos.to_array(),
                vel: s.vel.to_array(),
                quat: s.att.to_array(),
                omega: s.omega.to_array(),
                mass: plant.mass(),
                prop: s.prop_mass,
                gear_alt: plant.gear_altitude(),
                com_station: d.com_station,
                aero_force: d.aero_force.to_array(),
                aero_torque: d.aero_torque.to_array(),
                slosh: SloshRec {
                    disp: [s.slosh_pos.x, s.slosh_pos.y],
                    vel: [s.slosh_vel.x, s.slosh_vel.y],
                    mass: d.slosh_mass,
                    freq_hz: d.slosh_freq_hz,
                    force: d.slosh_force.to_array(),
                },
            },
            est: EstRec {
                pos: out.nav.pos.to_array(),
                vel: out.nav.vel.to_array(),
                quat: out.nav.att.to_array(),
                mass: out.nav.mass,
                pos_sigma: out.nav.pos_sigma,
                heading_sigma: out.nav.heading_sigma,
                gyro_bias: out.nav.gyro_bias.to_array(),
            },
            cmd: CmdRec {
                throttle: out.command.throttle,
                gimbal: out.command.gimbal,
                rcs: out.command.rcs_torque.to_array(),
                thrust_vec: out.thrust_cmd.to_array(),
            },
            act: ActRec {
                thrust: plant.engine.thrust,
                gimbal: plant.gimbal.angle,
                rcs: plant.rcs_torque.to_array(),
            },
            guidance: GuidanceRec {
                has_plan: g.has_plan,
                event: event_name(g.event),
                t_go: g.t_go,
                tf: g.plan_tf,
                plan_fuel: g.plan_fuel,
                solves: g.stats.solves,
                solve_failures: g.stats.solve_failures,
                infeasible_candidates: g.stats.infeasible_candidates,
                cycles: g.stats.cycles,
                cycle_failures: g.stats.cycle_failures,
                last_iterations: g.stats.last_iterations,
            },
            faults: out.faults,
            fault_names: fault_names(out.faults),
            eta: out.eta,
            wind: plant.wind.velocity(s.pos.z).to_array(),
        }
    }
}

#[derive(Serialize)]
pub struct PlanRec {
    #[serde(rename = "type")]
    pub kind: &'static str,
    pub t: f64,
    pub t0: f64,
    pub tf: f64,
    pub fuel: f64,
    pub pos: Vec<[f64; 3]>,
    pub vel: Vec<[f64; 3]>,
    pub thrust: Vec<f64>,
}

impl PlanRec {
    pub fn new(t: f64, p: &Plan) -> PlanRec {
        PlanRec {
            kind: "plan",
            t,
            t0: p.t0,
            tf: p.tf,
            fuel: p.fuel,
            pos: p.r.iter().map(|r| r.to_array()).collect(),
            vel: p.v.iter().map(|v| v.to_array()).collect(),
            thrust: p
                .sigma
                .iter()
                .zip(p.z.iter())
                .map(|(s, z)| s * math3d::exp(*z))
                .collect(),
        }
    }
}

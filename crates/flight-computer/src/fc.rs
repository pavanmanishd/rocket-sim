//! The 100 Hz flight loop: navigation, fault detection, mode logic, guidance
//! scheduling and thrust-vector control. `tick` performs no heap allocation
//! and at most one SOCP solve.

use crate::atmos::{air_density, DragModel};
use crate::config::FcConfig;
use crate::control::{attitude_control, limit_thrust_vector, ActuatorLimits};
use crate::ekf::{Ekf, NavInit};
use crate::fdir::{flags, GimbalMonitor, ThrustMonitor};
use crate::gfold::{GfoldParams, InitialState, Plan};
use crate::guidance::{Guidance, GuidanceEvent, GuidanceStats};
use math3d::{clamp, exp, Quat, Vec3, G0};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuMeas {
    pub accel: Vec3,
    pub gyro: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssMeas {
    pub pos: Vec3,
    pub vel: Vec3,
}

/// Everything the flight computer reads in one tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorFrame {
    pub imu: Option<ImuMeas>,
    pub altimeter: Option<f64>,
    pub gnss: Option<GnssMeas>,
    /// Magnetometer: unit field direction in body axes.
    pub magnetometer: Option<Vec3>,
    /// Gimbal resolver angles, rad.
    pub gimbal: [f64; 2],
    /// Landing-leg contact switches.
    pub contact: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FlightMode {
    /// G-FOLD guided powered descent to the terminal gate.
    PoweredDescent,
    /// Vertical constant-rate descent from the gate to touchdown.
    TerminalDescent,
    Landed,
    /// Safe mode: upright, null horizontal velocity, capped descent rate.
    Abort,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum AbortReason {
    None,
    NavigationLost,
    GuidanceFailure,
    AttitudeExcursion,
    SupervisorEscalation,
}

pub(crate) struct FcCheckpointParts<'a> {
    pub tick: u64,
    pub mode: FlightMode,
    pub abort_reason: AbortReason,
    pub ekf: &'a Ekf,
    pub mass: f64,
    pub thrust_model: f64,
    pub last_cmd: ActuatorCmd,
    pub last_gyro: Vec3,
    pub thrust_mon: &'a ThrustMonitor,
    pub gimbal_mon: &'a GimbalMonitor,
    pub guidance: &'a Guidance,
    pub since_gnss: f64,
    pub since_alt: f64,
    pub imu_ok: bool,
    pub last_cycle_start: f64,
    pub replan_request: bool,
    pub replan_wide: bool,
    pub thrust_dir: Vec3,
    pub stuck_thrust_cap: f64,
    pub blend_start: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ActuatorCmd {
    pub throttle: f64,
    pub gimbal: [f64; 2],
    pub rcs_torque: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavSolution {
    pub pos: Vec3,
    pub vel: Vec3,
    pub att: Quat,
    pub gyro_bias: Vec3,
    pub mass: f64,
    pub pos_sigma: f64,
    pub vel_sigma: f64,
    /// Heading (rotation about world vertical) standard deviation, rad.
    pub heading_sigma: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuidanceTelemetry {
    pub has_plan: bool,
    pub plan_t0: f64,
    pub plan_tf: f64,
    pub t_go: f64,
    pub plan_fuel: f64,
    pub cycle_active: bool,
    pub event: GuidanceEvent,
    pub stats: GuidanceStats,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FcOutput {
    pub time: f64,
    pub command: ActuatorCmd,
    pub mode: FlightMode,
    pub abort_reason: AbortReason,
    pub nav: NavSolution,
    pub guidance: GuidanceTelemetry,
    pub faults: u16,
    /// Estimated thrust efficiency (actual / modelled).
    pub eta: f64,
    /// Commanded thrust vector in world axes, N.
    pub thrust_cmd: Vec3,
    pub pointing_error: f64,
}

pub struct FlightComputer {
    cfg: FcConfig,
    tick: u64,
    mode: FlightMode,
    abort_reason: AbortReason,
    ekf: Ekf,
    mass: f64,
    /// Modelled thrust of a healthy engine for the issued throttle, N.
    thrust_model: f64,
    last_cmd: ActuatorCmd,
    last_gyro: Vec3,
    thrust_mon: ThrustMonitor,
    gimbal_mon: GimbalMonitor,
    guidance: Guidance,
    since_gnss: f64,
    since_alt: f64,
    imu_ok: bool,
    last_cycle_start: f64,
    replan_request: bool,
    /// Search the full time-of-flight range on the next cycle (after a
    /// derating or a failed cycle invalidates the current bracket).
    replan_wide: bool,
    /// Rate-limited thrust direction actually sent to the attitude loop.
    thrust_dir: Vec3,
    /// Thrust ceiling that keeps a stuck gimbal's disturbance torque within
    /// RCS authority, N.
    stuck_thrust_cap: f64,
    /// Time the current plan was adopted (start of the reference blend).
    blend_start: f64,
}

impl FlightComputer {
    /// `initial_throttle` is the engine setting at handover (the engine is
    /// already burning when the flight computer takes over).
    pub fn new(cfg: FcConfig, init: &NavInit, initial_throttle: f64) -> Self {
        let v = cfg.vehicle;
        let g = cfg.guidance;
        let params = GfoldParams {
            isp: v.isp,
            dry_mass: v.dry_mass,
            thrust_min: g.lower_margin * v.min_throttle * v.max_thrust,
            thrust_max: g.upper_margin * v.max_thrust,
            pointing_max: g.pointing_max,
            terminal_pointing_max: g.terminal_pointing_max,
            terminal_pointing_nodes: g.terminal_pointing_nodes,
            glide_slope: g.glide_slope,
            v_max: g.v_max,
            glide_apex: cfg.pad + Vec3::new(0.0, 0.0, v.com_station(v.initial_mass)),
            target_pos: cfg.pad
                + Vec3::new(0.0, 0.0, v.com_station(v.initial_mass) + g.gate_height),
            target_vel: Vec3::new(0.0, 0.0, -g.gate_speed),
            terminal_weight: g.terminal_weight,
            tilt_weight: g.tilt_weight,
            terminal_tol: g.terminal_tol,
        };
        let f = cfg.fdir;
        let mut guidance = Guidance::new(params);
        if g.drag_feedforward {
            guidance.set_drag_model(Some(DragModel {
                cd_area: v.cd_area,
                ground_z: cfg.pad.z,
            }));
        }
        FlightComputer {
            cfg,
            tick: 0,
            mode: FlightMode::PoweredDescent,
            abort_reason: AbortReason::None,
            ekf: Ekf::new(cfg.ekf, init),
            mass: v.initial_mass,
            thrust_model: initial_throttle * v.max_thrust,
            last_cmd: ActuatorCmd {
                throttle: initial_throttle,
                ..ActuatorCmd::default()
            },
            last_gyro: Vec3::ZERO,
            thrust_mon: ThrustMonitor::new(f.eta_time_constant, f.eta_threshold, f.eta_persistence),
            gimbal_mon: GimbalMonitor::new(
                v.gimbal_max,
                v.gimbal_rate,
                v.gimbal_tau,
                f.gimbal_threshold,
                f.gimbal_persistence,
            ),
            guidance,
            since_gnss: 0.0,
            since_alt: 0.0,
            imu_ok: true,
            last_cycle_start: f64::NEG_INFINITY,
            replan_request: false,
            replan_wide: false,
            thrust_dir: init.att.rotate(Vec3::Z),
            stuck_thrust_cap: f64::INFINITY,
            blend_start: f64::NEG_INFINITY,
        }
    }

    pub fn mode(&self) -> FlightMode {
        self.mode
    }

    pub fn tick_count(&self) -> u64 {
        self.tick
    }

    /// Force safe abort mode (e.g. when a supervisor escalates after repeated
    /// restarts). No-op if already landed.
    pub fn force_abort(&mut self, reason: AbortReason) {
        if self.mode != FlightMode::Landed {
            self.mode = FlightMode::Abort;
            self.abort_reason = reason;
        }
    }

    /// Advance internal time and dead-reckon navigation across `missed`
    /// ticks while the flight computer was restarting or disconnected, so
    /// `tick * dt` stays aligned with plant time and the EKF covariance
    /// reflects the outage. Allocation-free.
    pub fn resync_missed_ticks(&mut self, missed: u64) {
        let dt = self.cfg.dt;
        let v = self.cfg.vehicle;
        let steps = missed.min(1_000);
        for _ in 0..steps {
            if self.tick > 0 {
                self.imu_ok = self.ekf.propagate(None, dt);
                let eta_flow = clamp(self.thrust_mon.eta, 0.2, 1.3);
                self.mass =
                    (self.mass - v.alpha() * eta_flow * self.thrust_model * dt).max(v.dry_mass);
                self.since_gnss += dt;
                self.since_alt += dt;
            }
            self.tick += 1;
        }
        if missed > steps {
            self.tick += missed - steps;
        }
    }

    pub(crate) fn checkpoint_parts(&self) -> FcCheckpointParts<'_> {
        FcCheckpointParts {
            tick: self.tick,
            mode: self.mode,
            abort_reason: self.abort_reason,
            ekf: &self.ekf,
            mass: self.mass,
            thrust_model: self.thrust_model,
            last_cmd: self.last_cmd,
            last_gyro: self.last_gyro,
            thrust_mon: &self.thrust_mon,
            gimbal_mon: &self.gimbal_mon,
            guidance: &self.guidance,
            since_gnss: self.since_gnss,
            since_alt: self.since_alt,
            imu_ok: self.imu_ok,
            last_cycle_start: self.last_cycle_start,
            replan_request: self.replan_request,
            replan_wide: self.replan_wide,
            thrust_dir: self.thrust_dir,
            stuck_thrust_cap: self.stuck_thrust_cap,
            blend_start: self.blend_start,
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn from_checkpoint_parts(
        cfg: FcConfig,
        tick: u64,
        mode: FlightMode,
        abort_reason: AbortReason,
        ekf: Ekf,
        mass: f64,
        thrust_model: f64,
        last_cmd: ActuatorCmd,
        last_gyro: Vec3,
        thrust_mon: ThrustMonitor,
        gimbal_mon: GimbalMonitor,
        guidance: Guidance,
        since_gnss: f64,
        since_alt: f64,
        imu_ok: bool,
        last_cycle_start: f64,
        replan_request: bool,
        replan_wide: bool,
        thrust_dir: Vec3,
        stuck_thrust_cap: f64,
        blend_start: f64,
    ) -> Self {
        FlightComputer {
            cfg,
            tick,
            mode,
            abort_reason,
            ekf,
            mass,
            thrust_model,
            last_cmd,
            last_gyro,
            thrust_mon,
            gimbal_mon,
            guidance,
            since_gnss,
            since_alt,
            imu_ok,
            last_cycle_start,
            replan_request,
            replan_wide,
            thrust_dir,
            stuck_thrust_cap,
            blend_start,
        }
    }

    pub fn plan(&self) -> Option<&Plan> {
        self.guidance.plan()
    }

    pub fn config(&self) -> &FcConfig {
        &self.cfg
    }

    fn pad_com(&self) -> Vec3 {
        // Touchdown CoM height for the current mass (the CoM rises as
        // propellant burns).
        self.cfg.pad + Vec3::new(0.0, 0.0, self.cfg.vehicle.com_station(self.mass))
    }

    /// Thrust efficiency used for capability bounds (never above nominal).
    fn eta_capability(&self) -> f64 {
        clamp(self.thrust_mon.eta, 0.3, 1.0)
    }

    /// Available (min, max) thrust given the estimated efficiency and any
    /// stuck-gimbal ceiling, N.
    fn thrust_range(&self) -> (f64, f64) {
        let v = self.cfg.vehicle;
        let full = self.eta_capability() * v.max_thrust;
        let t_min = v.min_throttle * full;
        (t_min, full.min(self.stuck_thrust_cap).max(t_min))
    }

    fn planner_params(&self) -> GfoldParams {
        let v = self.cfg.vehicle;
        let g = self.cfg.guidance;
        let eta = self.eta_capability();
        let (_, t_avail) = self.thrust_range();
        let mut p = GfoldParams {
            isp: v.isp,
            dry_mass: v.dry_mass,
            thrust_min: g.lower_margin * v.min_throttle * eta * v.max_thrust,
            thrust_max: (g.upper_margin * eta * v.max_thrust).min(t_avail),
            pointing_max: g.pointing_max,
            terminal_pointing_max: g.terminal_pointing_max,
            terminal_pointing_nodes: g.terminal_pointing_nodes,
            glide_slope: g.glide_slope,
            v_max: g.v_max,
            glide_apex: self.pad_com(),
            target_pos: self.pad_com() + Vec3::new(0.0, 0.0, g.gate_height),
            target_vel: Vec3::new(0.0, 0.0, -g.gate_speed),
            terminal_weight: g.terminal_weight,
            tilt_weight: g.tilt_weight,
            terminal_tol: g.terminal_tol,
        };
        if p.thrust_min >= p.thrust_max {
            p.thrust_min = 0.9 * p.thrust_max;
        }
        p
    }

    fn drag_body_z(&self) -> f64 {
        let v = self.ekf.vel;
        let rho = air_density(self.ekf.pos.z - self.cfg.pad.z);
        let drag_w = v * (-0.5 * rho * self.cfg.vehicle.cd_area * v.norm());
        self.ekf.att.rotate_inv(drag_w).z
    }

    pub fn tick(&mut self, input: &SensorFrame) -> FcOutput {
        let dt = self.cfg.dt;
        let t = self.tick as f64 * dt;
        let v = self.cfg.vehicle;
        let mut event = GuidanceEvent::Idle;

        // ---- navigation and estimation -----------------------------------
        if self.tick > 0 {
            let imu = input.imu.map(|m| (m.accel, m.gyro));
            self.imu_ok = self.ekf.propagate(imu, dt);
            if let Some(m) = input.imu {
                self.last_gyro = m.gyro;
                let drag_z = self.drag_body_z();
                if self.thrust_mon.update(
                    m.accel.z,
                    self.mass,
                    drag_z,
                    self.thrust_model,
                    input.gimbal,
                    0.2 * v.max_thrust,
                    dt,
                ) {
                    self.replan_request = true;
                    self.replan_wide = true;
                }
            }
            let eta_flow = clamp(self.thrust_mon.eta, 0.2, 1.3);
            self.mass = (self.mass - v.alpha() * eta_flow * self.thrust_model * dt).max(v.dry_mass);
        }
        if let Some(g) = input.gnss {
            self.ekf.update_gnss(g.pos, g.vel);
            self.since_gnss = 0.0;
        } else {
            self.since_gnss += dt;
        }
        if let Some(a) = input.altimeter {
            self.ekf.update_altimeter(a + self.cfg.pad.z);
            self.since_alt = 0.0;
        } else {
            self.since_alt += dt;
        }
        if let Some(m) = input.magnetometer {
            self.ekf.update_magnetometer(m);
        }

        let pos = self.ekf.pos;
        let vel = self.ekf.vel;
        let att = self.ekf.att;
        let omega = self.last_gyro - self.ekf.gyro_bias;
        let height = pos.z - self.pad_com().z;

        // ---- mode logic ----------------------------------------------------
        if input.contact {
            self.mode = FlightMode::Landed;
            self.guidance.cancel_cycle();
        }
        if matches!(
            self.mode,
            FlightMode::PoweredDescent | FlightMode::TerminalDescent
        ) {
            let a = self.cfg.abort;
            let nav_lost = (self.since_gnss > a.nav_loss_time && self.since_alt > a.nav_loss_time)
                || self.ekf.pos_sigma() > a.max_pos_sigma;
            if nav_lost {
                self.enter_abort(AbortReason::NavigationLost);
            } else if att.tilt() > a.max_tilt || omega.norm() > a.max_body_rate {
                self.enter_abort(AbortReason::AttitudeExcursion);
            }
        }

        if self.mode == FlightMode::PoweredDescent {
            let g = self.cfg.guidance;
            if self.replan_request && self.guidance.cycle_active() {
                self.guidance.cancel_cycle();
            }
            if !self.guidance.cycle_active() {
                let x0 = InitialState {
                    pos,
                    vel,
                    mass: self.mass,
                };
                let params = self.planner_params();
                let burn_max = (self.mass - v.dry_mass) / (v.alpha() * params.thrust_min);
                let hi_wide = g.cold_tf_hi.min(burn_max);
                match self.guidance.plan().map(|p| p.time_to_go(t)) {
                    None => {
                        let lo = g.cold_tf_lo.min(0.5 * hi_wide);
                        self.guidance
                            .start_cycle(t, x0, params, lo, hi_wide, g.cold_evals);
                        self.last_cycle_start = t;
                        self.replan_request = false;
                    }
                    Some(_) if self.replan_wide => {
                        self.guidance.start_cycle(
                            t,
                            x0,
                            params,
                            1.0,
                            hi_wide.max(2.0),
                            g.cold_evals,
                        );
                        self.last_cycle_start = t;
                        self.replan_request = false;
                        self.replan_wide = false;
                    }
                    Some(t_go) => {
                        let due = t - self.last_cycle_start >= g.replan_period - 1e-9;
                        if (due || self.replan_request) && t_go > g.min_t_go_replan {
                            let half = g.replan_bracket_min.max(g.replan_bracket_frac * t_go);
                            let lo = (t_go - half).max(1.0);
                            self.guidance.start_cycle(
                                t,
                                x0,
                                params,
                                lo,
                                t_go + half,
                                g.replan_evals,
                            );
                            self.last_cycle_start = t;
                            self.replan_request = false;
                        }
                    }
                }
            }
            event = self.guidance.step();
            if event == GuidanceEvent::Adopted {
                self.blend_start = t;
            }
            if event == GuidanceEvent::Failed {
                self.replan_wide = true;
            }

            match self.guidance.plan() {
                None => {
                    if t > self.cfg.abort.first_plan_deadline {
                        self.enter_abort(AbortReason::GuidanceFailure);
                    }
                }
                Some(plan) => {
                    let t_go = plan.time_to_go(t);
                    if height <= g.gate_height + 0.5 {
                        self.enter_terminal();
                    } else if t_go <= 0.0 {
                        if height <= g.gate_height + 10.0 {
                            self.enter_terminal();
                        } else if -t_go > self.cfg.abort.plan_expiry_grace {
                            self.enter_abort(AbortReason::GuidanceFailure);
                        }
                    }
                }
            }
        }

        // ---- thrust vector command ----------------------------------------
        let (t_min, t_max) = self.thrust_range();
        let c = self.cfg.control;
        let gvec = Vec3::new(0.0, 0.0, G0);
        let thrust_cmd = match self.mode {
            FlightMode::PoweredDescent => {
                let accel = match self.guidance.plan() {
                    Some(plan) => {
                        let (mut r_ref, mut v_ref, mut u_ref) = plan.reference(t);
                        // Blend from the replaced plan so replans do not step the
                        // throttle or attitude command.
                        let blend = self.cfg.guidance.blend_time;
                        if let Some(prev) = self.guidance.previous_plan() {
                            let x = (t - self.blend_start) / blend;
                            if blend > 0.0 && (0.0..1.0).contains(&x) {
                                let b = x * x * (3.0 - 2.0 * x);
                                let (r0, v0, u0) = prev.reference(t);
                                r_ref = r0.lerp(r_ref, b);
                                v_ref = v0.lerp(v_ref, b);
                                u_ref = u0.lerp(u_ref, b);
                            }
                        }
                        u_ref + (r_ref - pos) * c.k_pos + (v_ref - vel) * c.k_vel
                    }
                    None => gvec,
                };
                limit_thrust_vector(accel * self.mass, t_min, t_max, c.tilt_max_descent)
            }
            FlightMode::TerminalDescent => {
                let accel =
                    self.vertical_descent_accel(pos, vel, height, c.v_cap_terminal, c.k_pxy);
                limit_thrust_vector(accel * self.mass, t_min, t_max, c.tilt_max_terminal)
            }
            FlightMode::Abort => {
                let accel = self.vertical_descent_accel(pos, vel, height, c.v_cap_abort, 0.0);
                limit_thrust_vector(accel * self.mass, t_min, t_max, c.tilt_max_terminal)
            }
            FlightMode::Landed => Vec3::ZERO,
        };

        // ---- attitude / TVC ---------------------------------------------------
        let mut command = ActuatorCmd::default();
        let mut pointing_error = 0.0;
        if self.mode != FlightMode::Landed {
            let eta_map = clamp(self.thrust_mon.eta, 0.3, 1.3);
            command.throttle = clamp(
                thrust_cmd.norm() / (eta_map * v.max_thrust),
                v.min_throttle,
                1.0,
            );
            let thrust_now = (eta_map * self.thrust_model).max(1.0);
            let limits = ActuatorLimits {
                gimbal_arm: v.gimbal_arm(self.mass),
                gimbal_max: v.gimbal_max * 0.95,
                rcs_max: v.rcs_max,
            };
            // Slew the commanded direction at a bounded rate so replans and
            // estimate updates do not kick the attitude loop.
            let desired = thrust_cmd.normalized_or(Vec3::Z);
            let max_step = c.max_direction_rate * dt;
            let angle = math3d::acos(clamp(self.thrust_dir.dot(desired), -1.0, 1.0));
            self.thrust_dir = if angle <= max_step {
                desired
            } else {
                let q = Quat::from_two_vectors(self.thrust_dir, desired);
                let axis = q.vec().normalized_or(Vec3::X);
                Quat::from_axis_angle(axis, max_step)
                    .rotate(self.thrust_dir)
                    .normalized_or(Vec3::Z)
            };
            let ac = attitude_control(
                &c.attitude,
                &limits,
                att,
                omega,
                v.inertia(self.mass),
                self.thrust_dir,
                thrust_now,
                input.gimbal,
                self.gimbal_mon.stuck,
            );
            command.gimbal = ac.gimbal;
            command.rcs_torque = ac.rcs_torque;
            pointing_error = ac.pointing_error;
        }

        // ---- internal models for the next tick -------------------------------
        let target = if command.throttle > 0.0 {
            clamp(command.throttle, v.min_throttle, 1.0) * v.max_thrust
        } else {
            0.0
        };
        self.thrust_model += (target - self.thrust_model) * (1.0 - exp(-dt / v.engine_tau));
        let newly_stuck = self.gimbal_mon.update(input.gimbal, command.gimbal, dt);
        for (axis, &stuck) in newly_stuck.iter().enumerate() {
            if stuck {
                // Gimbal x makes torque about body y, gimbal y about body x.
                let rcs = if axis == 0 { v.rcs_max.y } else { v.rcs_max.x };
                let s = math3d::abs(math3d::sin(input.gimbal[axis]));
                let cap = 0.9 * rcs / (v.gimbal_arm(self.mass) * s.max(1e-9));
                // A ceiling below the minimum thrust cannot be honoured; then
                // keep full braking authority and let the RCS do what it can.
                if cap > v.min_throttle * self.eta_capability() * v.max_thrust * 1.05 {
                    self.stuck_thrust_cap = self.stuck_thrust_cap.min(cap);
                }
                self.replan_request = true;
                self.replan_wide = true;
            }
        }
        self.last_cmd = command;
        self.tick += 1;

        // ---- telemetry ---------------------------------------------------------
        let mut faults = 0u16;
        if self.thrust_mon.derated {
            faults |= flags::THRUST_DERATED;
        }
        if self.gimbal_mon.stuck[0] {
            faults |= flags::GIMBAL_STUCK_X;
        }
        if self.gimbal_mon.stuck[1] {
            faults |= flags::GIMBAL_STUCK_Y;
        }
        if self.since_gnss > self.cfg.fdir.stale_time {
            faults |= flags::GNSS_STALE;
        }
        if self.since_alt > self.cfg.fdir.stale_time {
            faults |= flags::ALTIMETER_STALE;
        }
        if !self.imu_ok {
            faults |= flags::IMU_DROPOUT;
        }
        if self.ekf.pos_sigma() > self.cfg.fdir.nav_degraded_sigma {
            faults |= flags::NAV_DEGRADED;
        }
        if self.guidance.stats.consecutive_failures > 0 {
            faults |= flags::GUIDANCE_FALLBACK;
        }
        let plan = self.guidance.plan();
        FcOutput {
            time: t,
            command,
            mode: self.mode,
            abort_reason: self.abort_reason,
            nav: NavSolution {
                pos,
                vel,
                att,
                gyro_bias: self.ekf.gyro_bias,
                mass: self.mass,
                pos_sigma: self.ekf.pos_sigma(),
                heading_sigma: self.ekf.heading_sigma(),
                vel_sigma: self.ekf.vel_sigma(),
            },
            guidance: GuidanceTelemetry {
                has_plan: plan.is_some(),
                plan_t0: plan.map_or(0.0, |p| p.t0),
                plan_tf: plan.map_or(0.0, |p| p.tf),
                t_go: plan.map_or(0.0, |p| p.time_to_go(t)),
                plan_fuel: plan.map_or(0.0, |p| p.fuel),
                cycle_active: self.guidance.cycle_active(),
                event,
                stats: self.guidance.stats,
            },
            faults,
            eta: self.thrust_mon.eta,
            thrust_cmd,
            pointing_error,
        }
    }

    fn enter_terminal(&mut self) {
        self.mode = FlightMode::TerminalDescent;
        self.guidance.cancel_cycle();
    }

    fn enter_abort(&mut self, reason: AbortReason) {
        if self.mode != FlightMode::Abort {
            self.mode = FlightMode::Abort;
            self.abort_reason = reason;
            self.guidance.cancel_cycle();
        }
    }

    /// Terminal / safe-mode descent law. Vertical: descend at
    /// `-(v_td + k_h h)`, capped at `v_cap`. Horizontal: track a velocity
    /// toward the pad, `v_h,ref = k_pxy e` saturated at
    /// `min(v_h_max, 0.25 + 0.15 h)` (with
    /// `k_pxy = 0`, simply null the horizontal velocity). While still more than
    /// `slow_radius` from the pad close to the ground, the descent slows so the
    /// vehicle translates before it touches down.
    fn vertical_descent_accel(
        &self,
        pos: Vec3,
        vel: Vec3,
        height: f64,
        v_cap: f64,
        k_pxy: f64,
    ) -> Vec3 {
        let c = self.cfg.control;
        let mut v_ref = -clamp(
            c.v_touchdown + c.k_h * height.max(0.0),
            c.v_touchdown,
            v_cap,
        );
        let e = self.cfg.pad - pos;
        let mut vh_ref = Vec3::new(k_pxy * e.x, k_pxy * e.y, 0.0);
        // Taper the translation speed near the ground so touchdown happens
        // well inside the horizontal-speed limit.
        let vh_cap = clamp(0.25 + 0.15 * height.max(0.0), 0.25, c.v_h_max);
        let n = vh_ref.norm();
        if n > vh_cap {
            vh_ref = vh_ref * (vh_cap / n);
        }
        if k_pxy > 0.0 && e.horizontal_norm() > c.slow_radius && height < c.slow_height {
            v_ref = v_ref.max(-c.v_slow);
        }
        Vec3::new(
            c.k_dxy * (vh_ref.x - vel.x),
            c.k_dxy * (vh_ref.y - vel.y),
            G0 + c.k_vz * (v_ref - vel.z),
        )
    }
}

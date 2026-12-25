//! Flight-computer configuration: the vehicle as the flight software knows it
//! (nominal values; the plant may differ), guidance, control, navigation and
//! abort settings.

use crate::control::AttitudeGains;
use crate::ekf::EkfConfig;
use math3d::{Vec3, G0};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleModel {
    pub dry_mass: f64,
    /// Nominal mass at guidance start, kg.
    pub initial_mass: f64,
    pub prop_capacity: f64,
    pub isp: f64,
    pub max_thrust: f64,
    pub min_throttle: f64,
    pub body_radius: f64,
    pub body_length: f64,
    pub tank_radius: f64,
    pub tank_length: f64,
    pub gimbal_arm: f64,
    pub gear_height: f64,
    pub cd_area: f64,
    pub gimbal_max: f64,
    pub gimbal_rate: f64,
    pub gimbal_tau: f64,
    pub engine_tau: f64,
    pub rcs_max: Vec3,
}

impl VehicleModel {
    pub fn alpha(&self) -> f64 {
        1.0 / (self.isp * G0)
    }

    /// Principal inertia for total mass `mass` (same cylinder model as the plant).
    pub fn inertia(&self, mass: f64) -> Vec3 {
        let m = self.dry_mass;
        let r2 = self.body_radius * self.body_radius;
        let ixx_dry = m * (3.0 * r2 + self.body_length * self.body_length) / 12.0;
        let izz_dry = 0.5 * m * r2;
        let mp = (mass - self.dry_mass).max(0.0);
        let lp = self.tank_length * (mp / self.prop_capacity).clamp(0.0, 1.0);
        let rt2 = self.tank_radius * self.tank_radius;
        let ixx_p = mp * (3.0 * rt2 + lp * lp) / 12.0;
        Vec3::new(ixx_dry + ixx_p, ixx_dry + ixx_p, izz_dry + 0.5 * mp * rt2)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuidanceConfig {
    /// Seconds between the starts of replanning cycles.
    pub replan_period: f64,
    /// SOCP solves for the first plan and for each replan.
    pub cold_evals: u32,
    pub replan_evals: u32,
    /// Time-of-flight bracket for the first plan, s.
    pub cold_tf_lo: f64,
    pub cold_tf_hi: f64,
    /// Half-width of the replan bracket: max(min, fraction * t_go).
    pub replan_bracket_min: f64,
    pub replan_bracket_frac: f64,
    /// Stop replanning when less time than this remains on the plan, s.
    pub min_t_go_replan: f64,
    /// Planner thrust bounds as fractions of the currently available range.
    pub upper_margin: f64,
    pub lower_margin: f64,
    pub pointing_max: f64,
    pub glide_slope: f64,
    pub v_max: f64,
    /// Terminal gate above the touchdown point and the speed through it.
    pub gate_height: f64,
    pub gate_speed: f64,
    pub terminal_weight: f64,
    pub tilt_weight: f64,
    pub terminal_tol: f64,
}

impl Default for GuidanceConfig {
    fn default() -> Self {
        GuidanceConfig {
            replan_period: 0.5,
            cold_evals: 12,
            replan_evals: 5,
            cold_tf_lo: 5.0,
            cold_tf_hi: 60.0,
            replan_bracket_min: 1.0,
            replan_bracket_frac: 0.15,
            min_t_go_replan: 3.0,
            upper_margin: 0.85,
            lower_margin: 1.1,
            pointing_max: 20f64.to_radians(),
            glide_slope: 45f64.to_radians(),
            v_max: 100.0,
            gate_height: 15.0,
            gate_speed: 4.0,
            terminal_weight: 10.0,
            tilt_weight: 1.0,
            terminal_tol: 0.05,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlConfig {
    /// Trajectory-tracking feedback on top of the G-FOLD acceleration.
    pub k_pos: f64,
    pub k_vel: f64,
    pub attitude: AttitudeGains,
    /// Slew-rate limit on the commanded thrust direction, rad/s.
    pub max_direction_rate: f64,
    /// Thrust tilt limits from vertical by phase, rad.
    pub tilt_max_descent: f64,
    pub tilt_max_terminal: f64,
    /// Terminal vertical-descent law: v_ref = -(v_touchdown + k_h h), capped.
    pub v_touchdown: f64,
    pub k_h: f64,
    pub v_cap_terminal: f64,
    pub v_cap_abort: f64,
    pub k_vz: f64,
    pub k_pxy: f64,
    pub k_dxy: f64,
}

impl Default for ControlConfig {
    fn default() -> Self {
        ControlConfig {
            k_pos: 0.15,
            k_vel: 0.6,
            attitude: AttitudeGains::default(),
            max_direction_rate: 10f64.to_radians(),
            tilt_max_descent: 25f64.to_radians(),
            tilt_max_terminal: 8f64.to_radians(),
            v_touchdown: 1.0,
            k_h: 0.2,
            v_cap_terminal: 6.0,
            v_cap_abort: 20.0,
            k_vz: 1.5,
            k_pxy: 0.15,
            k_dxy: 0.9,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AbortConfig {
    /// Abort if both GNSS and altimeter have been silent this long, s.
    pub nav_loss_time: f64,
    /// Abort if the position standard deviation exceeds this, m.
    pub max_pos_sigma: f64,
    pub max_tilt: f64,
    pub max_body_rate: f64,
    /// Abort if no plan exists this long after start, s.
    pub first_plan_deadline: f64,
    /// Abort if the active plan has been expired this long above the gate, s.
    pub plan_expiry_grace: f64,
}

impl Default for AbortConfig {
    fn default() -> Self {
        AbortConfig {
            nav_loss_time: 8.0,
            max_pos_sigma: 25.0,
            max_tilt: 35f64.to_radians(),
            max_body_rate: 1.0,
            first_plan_deadline: 2.0,
            plan_expiry_grace: 0.5,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FdirConfig {
    pub eta_time_constant: f64,
    pub eta_threshold: f64,
    pub eta_persistence: f64,
    pub gimbal_threshold: f64,
    pub gimbal_persistence: f64,
    /// A sensor counts as stale after this long without a valid sample, s.
    pub stale_time: f64,
    /// Navigation counts as degraded above this position sigma, m.
    pub nav_degraded_sigma: f64,
}

impl Default for FdirConfig {
    fn default() -> Self {
        FdirConfig {
            eta_time_constant: 0.3,
            eta_threshold: 0.92,
            eta_persistence: 0.4,
            gimbal_threshold: 0.4f64.to_radians(),
            gimbal_persistence: 0.15,
            stale_time: 1.0,
            nav_degraded_sigma: 5.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FcConfig {
    /// Control period, s.
    pub dt: f64,
    pub vehicle: VehicleModel,
    pub guidance: GuidanceConfig,
    pub control: ControlConfig,
    pub ekf: EkfConfig,
    pub fdir: FdirConfig,
    pub abort: AbortConfig,
    /// Landing pad centre on the ground plane (ENU).
    pub pad: Vec3,
}

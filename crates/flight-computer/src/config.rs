//! Flight-computer configuration: the vehicle as the flight software knows it
//! (nominal values; the plant may differ), guidance, control, navigation and
//! abort settings.

use crate::control::AttitudeGains;
use crate::ekf::EkfConfig;
use math3d::{Vec3, G0};

/// Vehicle knowledge. Axial positions are body stations measured up from
/// the landing-gear plane.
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
    pub dry_com_station: f64,
    pub tank_radius: f64,
    pub tank_bottom_station: f64,
    pub tank_length: f64,
    pub gimbal_station: f64,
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

    fn propellant(&self, mass: f64) -> (f64, f64, f64) {
        let mp = (mass - self.dry_mass).max(0.0);
        let h = self.tank_length * (mp / self.prop_capacity).clamp(0.0, 1.0);
        (mp, h, self.tank_bottom_station + 0.5 * h)
    }

    /// CoM station for total mass `mass` (propellant settled, slosh at rest).
    pub fn com_station(&self, mass: f64) -> f64 {
        let (mp, _, zp) = self.propellant(mass);
        (self.dry_mass * self.dry_com_station + mp * zp) / (self.dry_mass + mp)
    }

    /// Lever arm from the gimbal pivot up to the CoM, m.
    pub fn gimbal_arm(&self, mass: f64) -> f64 {
        self.com_station(mass) - self.gimbal_station
    }

    /// Principal inertia about the CoM for total mass `mass` (cylinder model
    /// with parallel-axis terms, slosh lumped with the propellant).
    pub fn inertia(&self, mass: f64) -> Vec3 {
        let md = self.dry_mass;
        let (mp, h, zp) = self.propellant(mass);
        let zc = self.com_station(mass);
        let r2 = self.body_radius * self.body_radius;
        let rt2 = self.tank_radius * self.tank_radius;
        let dd = self.dry_com_station - zc;
        let dp = zp - zc;
        let ixx = md * (3.0 * r2 + self.body_length * self.body_length) / 12.0
            + md * dd * dd
            + mp * (3.0 * rt2 + h * h) / 12.0
            + mp * dp * dp;
        Vec3::new(ixx, ixx, 0.5 * md * r2 + 0.5 * mp * rt2)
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
    pub terminal_pointing_max: f64,
    pub terminal_pointing_nodes: usize,
    pub glide_slope: f64,
    pub v_max: f64,
    /// Terminal gate above the touchdown point and the speed through it.
    pub gate_height: f64,
    pub gate_speed: f64,
    /// Blend from the previous plan to a newly adopted one over this time, s.
    pub blend_time: f64,
    /// Plan with drag evaluated along the previous plan.
    pub drag_feedforward: bool,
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
            terminal_pointing_max: 3f64.to_radians(),
            terminal_pointing_nodes: 5,
            glide_slope: 45f64.to_radians(),
            v_max: 100.0,
            gate_height: 15.0,
            gate_speed: 4.0,
            blend_time: 0.4,
            drag_feedforward: true,
            terminal_weight: 10.0,
            tilt_weight: 3.0,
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
    /// Horizontal speed limit toward the pad in terminal descent, m/s.
    pub v_h_max: f64,
    /// Below `slow_height` and farther than `slow_radius` from the pad, cap
    /// the descent rate at `v_slow`, m and m/s.
    pub slow_height: f64,
    pub slow_radius: f64,
    pub v_slow: f64,
}

impl Default for ControlConfig {
    fn default() -> Self {
        ControlConfig {
            k_pos: 0.15,
            k_vel: 0.6,
            attitude: AttitudeGains::default(),
            max_direction_rate: 15f64.to_radians(),
            tilt_max_descent: 25f64.to_radians(),
            tilt_max_terminal: 8f64.to_radians(),
            v_touchdown: 1.0,
            k_h: 0.2,
            v_cap_terminal: 6.0,
            v_cap_abort: 20.0,
            k_vz: 1.5,
            k_pxy: 0.5,
            k_dxy: 0.9,
            v_h_max: 1.2,
            slow_height: 6.0,
            slow_radius: 1.0,
            v_slow: 0.5,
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

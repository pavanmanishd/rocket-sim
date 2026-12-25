//! Thrust-vector and attitude control.
//!
//! The vehicle points its body +z axis along the commanded thrust vector. A
//! cascaded attitude loop (attitude error -> rate command -> angular
//! acceleration) produces a body torque demand, which is allocated to the
//! two-axis gimbal (pitch/yaw) through the thrust moment arm. Whatever the
//! gimbal is not delivering at its *measured* position (lag, saturation or a
//! stuck axis) plus all of the roll demand goes to the reaction-control system.

use math3d::{asin, atan2, clamp, cos, sin, Quat, Vec3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeGains {
    /// Attitude error to rate command, 1/s.
    pub k_att: f64,
    /// Rate error to angular acceleration, 1/s.
    pub k_rate: f64,
    /// Roll-rate damping, 1/s.
    pub k_roll: f64,
    /// Maximum commanded body rate, rad/s.
    pub max_rate_cmd: f64,
}

impl Default for AttitudeGains {
    fn default() -> Self {
        AttitudeGains {
            k_att: 2.0,
            k_rate: 6.0,
            k_roll: 2.0,
            max_rate_cmd: 0.5,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ActuatorLimits {
    pub gimbal_arm: f64,
    pub gimbal_max: f64,
    pub rcs_max: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeCommand {
    pub gimbal: [f64; 2],
    pub rcs_torque: Vec3,
    /// Angle between body +z and the desired thrust direction, rad.
    pub pointing_error: f64,
    pub torque_demand: Vec3,
}

/// Body torque produced by thrust `thrust` at gimbal angles `g`.
pub fn tvc_torque(g: [f64; 2], thrust: f64, arm: f64) -> Vec3 {
    Vec3::new(
        arm * thrust * sin(g[1]),
        -arm * thrust * sin(g[0]) * cos(g[1]),
        0.0,
    )
}

/// Gimbal angles that produce the pitch/yaw torque `tau` (inverse of
/// [`tvc_torque`]), clamped to the deflection limit.
pub fn allocate_gimbal(tau: Vec3, thrust: f64, arm: f64, max_angle: f64) -> [f64; 2] {
    let lt = (arm * thrust).max(1.0);
    let gy = clamp(asin(clamp(tau.x / lt, -1.0, 1.0)), -max_angle, max_angle);
    let gx = clamp(
        asin(clamp(-tau.y / (lt * cos(gy)), -1.0, 1.0)),
        -max_angle,
        max_angle,
    );
    [gx, gy]
}

/// Compute gimbal and RCS commands to align body +z with `thrust_dir_world`.
#[allow(clippy::too_many_arguments)]
pub fn attitude_control(
    gains: &AttitudeGains,
    limits: &ActuatorLimits,
    att: Quat,
    omega: Vec3,
    inertia: Vec3,
    thrust_dir_world: Vec3,
    thrust: f64,
    gimbal_meas: [f64; 2],
    stuck: [bool; 2],
) -> AttitudeCommand {
    // Rotation vector (body axes) taking body +z onto the desired direction.
    let d_b = att.rotate_inv(thrust_dir_world);
    let axis = Vec3::Z.cross(d_b);
    let s = axis.norm();
    let angle = atan2(s, d_b.z);
    let rotvec = if s > 1e-12 {
        axis * (angle / s)
    } else {
        Vec3::ZERO
    };

    let mut rate_cmd = rotvec * gains.k_att;
    let rn = Vec3::new(rate_cmd.x, rate_cmd.y, 0.0).norm();
    if rn > gains.max_rate_cmd {
        rate_cmd = rate_cmd * (gains.max_rate_cmd / rn);
    }
    let alpha_cmd = Vec3::new(
        gains.k_rate * (rate_cmd.x - omega.x),
        gains.k_rate * (rate_cmd.y - omega.y),
        -gains.k_roll * omega.z,
    );
    let tau = alpha_cmd.hadamard(inertia) + omega.cross(omega.hadamard(inertia));

    let mut gimbal = allocate_gimbal(tau, thrust, limits.gimbal_arm, limits.gimbal_max);
    for i in 0..2 {
        if stuck[i] {
            gimbal[i] = gimbal_meas[i];
        }
    }
    if stuck[0] && !stuck[1] {
        // Re-solve the free axis given the stuck one.
        let lt = (limits.gimbal_arm * thrust).max(1.0);
        gimbal[1] = clamp(
            asin(clamp(tau.x / lt, -1.0, 1.0)),
            -limits.gimbal_max,
            limits.gimbal_max,
        );
    } else if stuck[1] && !stuck[0] {
        let lt = (limits.gimbal_arm * thrust).max(1.0);
        gimbal[0] = clamp(
            asin(clamp(-tau.y / (lt * cos(gimbal_meas[1])), -1.0, 1.0)),
            -limits.gimbal_max,
            limits.gimbal_max,
        );
    }

    let delivered = tvc_torque(gimbal_meas, thrust, limits.gimbal_arm);
    let residual = tau - delivered;
    let rm = limits.rcs_max;
    let rcs_torque = Vec3::new(
        clamp(residual.x, -rm.x, rm.x),
        clamp(residual.y, -rm.y, rm.y),
        clamp(tau.z, -rm.z, rm.z),
    );
    AttitudeCommand {
        gimbal,
        rcs_torque,
        pointing_error: angle,
        torque_demand: tau,
    }
}

/// Limit a thrust vector to the tilt cone about +z and the magnitude bounds.
pub fn limit_thrust_vector(t: Vec3, t_min: f64, t_max: f64, max_tilt: f64) -> Vec3 {
    let mut v = t;
    if v.z < 1e-6 {
        v.z = 1e-6;
    }
    let h = v.horizontal_norm();
    let h_max = v.z * math3d::tan(max_tilt);
    if h > h_max {
        let k = h_max / h;
        v.x *= k;
        v.y *= k;
    }
    let n = v.norm();
    let target = clamp(n, t_min, t_max);
    v * (target / n)
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;

    fn limits() -> ActuatorLimits {
        ActuatorLimits {
            gimbal_arm: 3.0,
            gimbal_max: 8f64.to_radians(),
            rcs_max: Vec3::new(600.0, 600.0, 300.0),
        }
    }

    #[test]
    fn allocation_inverts_tvc_torque() {
        let g = [0.03, -0.05];
        let tau = tvc_torque(g, 25_000.0, 3.0);
        let back = allocate_gimbal(tau, 25_000.0, 3.0, 0.2);
        assert!((back[0] - g[0]).abs() < 1e-12 && (back[1] - g[1]).abs() < 1e-12);
        let sat = allocate_gimbal(Vec3::new(1e9, 0.0, 0.0), 25_000.0, 3.0, 0.1);
        assert_eq!(sat[1], 0.1);
    }

    #[test]
    fn thrust_vector_limits() {
        let v = limit_thrust_vector(Vec3::new(10.0, 0.0, 10.0), 5.0, 100.0, 20f64.to_radians());
        assert!((math3d::atan2(v.horizontal_norm(), v.z) - 20f64.to_radians()).abs() < 1e-12);
        let v = limit_thrust_vector(Vec3::new(0.0, 0.0, 1000.0), 5.0, 100.0, 0.3);
        assert!((v.norm() - 100.0).abs() < 1e-9);
        let v = limit_thrust_vector(Vec3::new(0.0, 0.0, -3.0), 5.0, 100.0, 0.3);
        assert!(v.z > 0.0 && (v.norm() - 5.0).abs() < 1e-9);
    }

    /// Closed-loop rigid-body check with a first-order gimbal servo: the
    /// controller must track a 10 degree step in commanded thrust direction.
    fn track(stuck_axis: Option<(usize, f64)>) -> (f64, f64, f64) {
        let lim = limits();
        let gains = AttitudeGains::default();
        let inertia = Vec3::new(8800.0, 8800.0, 800.0);
        let thrust = 25_000.0;
        let mut att = Quat::IDENTITY;
        let mut omega = Vec3::new(0.0, 0.0, 0.05);
        let mut gimbal = [0.0, 0.0];
        let mut stuck = [false; 2];
        if let Some((ax, ang)) = stuck_axis {
            gimbal[ax] = ang;
            stuck[ax] = true;
        }
        let target =
            Quat::from_axis_angle(Vec3::new(1.0, 0.4, 0.0), 10f64.to_radians()).rotate(Vec3::Z);
        let dt = 0.001;
        let mut cmd = attitude_control(
            &gains, &lim, att, omega, inertia, target, thrust, gimbal, stuck,
        );
        let mut max_g: f64 = 0.0;
        for k in 0..6000 {
            if k % 10 == 0 {
                cmd = attitude_control(
                    &gains, &lim, att, omega, inertia, target, thrust, gimbal, stuck,
                );
            }
            for i in 0..2 {
                if !stuck[i] {
                    let step = (cmd.gimbal[i] - gimbal[i]) * (1.0 - (-dt / 0.04f64).exp());
                    gimbal[i] += step.clamp(-25f64.to_radians() * dt, 25f64.to_radians() * dt);
                }
                max_g = max_g.max(gimbal[i].abs());
            }
            let tau = tvc_torque(gimbal, thrust, lim.gimbal_arm)
                + Vec3::new(
                    cmd.rcs_torque.x.clamp(-600.0, 600.0),
                    cmd.rcs_torque.y.clamp(-600.0, 600.0),
                    cmd.rcs_torque.z.clamp(-300.0, 300.0),
                );
            let h = omega.hadamard(inertia);
            let rhs = tau - omega.cross(h);
            omega += Vec3::new(rhs.x / inertia.x, rhs.y / inertia.y, rhs.z / inertia.z) * dt;
            att = (att * Quat::from_rotation_vector(omega * dt)).normalized();
        }
        let err = math3d::acos(att.rotate(Vec3::Z).dot(target).clamp(-1.0, 1.0));
        (err, omega.z.abs(), max_g)
    }

    #[test]
    fn tracks_thrust_direction_step() {
        let (err, roll_rate, max_g) = track(None);
        assert!(err < 2e-3, "pointing error {err}");
        assert!(roll_rate < 1e-3, "roll rate {roll_rate}");
        assert!(max_g <= 8f64.to_radians() + 1e-12);
    }

    #[test]
    fn compensates_small_stuck_gimbal_with_rcs() {
        // Stuck at 0.3 deg: 25 kN * 3 m * sin(0.3 deg) = 393 N m, inside RCS authority.
        let (err, _, _) = track(Some((0, 0.3f64.to_radians())));
        assert!(err < 0.01, "pointing error with stuck gimbal {err}");
    }
}

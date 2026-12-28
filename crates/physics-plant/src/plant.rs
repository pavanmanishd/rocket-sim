//! The stepped plant: actuators, faults, RK4 substeps and touchdown detection.

use crate::actuators::{EngineModel, GimbalActuator};
use crate::atmosphere::WindProfile;
use crate::dynamics::{derivative, evaluate, rk4_step, Eval, ForceInputs, RigidState};
use crate::vehicle::VehicleParams;
use math3d::{clamp, Vec3};

/// Commands from the flight computer, held for one control period.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ActuatorCommand {
    /// Throttle fraction of the healthy full thrust; 0 shuts the engine down.
    pub throttle: f64,
    /// Gimbal deflection commands, rad.
    pub gimbal: [f64; 2],
    /// Reaction-control torque command in body axes, N m.
    pub rcs_torque: Vec3,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ThrustDerate {
    pub onset: f64,
    /// Remaining fraction of thrust at every throttle setting.
    pub eta: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StuckGimbal {
    pub onset: f64,
    pub axis: usize,
}

/// Hardware faults injected into the plant. The flight computer is not told
/// about them; it has to detect them from its sensors.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlantFaults {
    pub derate: Option<ThrustDerate>,
    pub stuck_gimbal: Option<StuckGimbal>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TouchdownState {
    pub time: f64,
    pub state: RigidState,
    pub gear_point: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StepOutcome {
    Flying,
    Touchdown(TouchdownState),
}

/// Ideal IMU quantities averaged over the last control period
/// (delta-velocity / delta-angle style output).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuTruth {
    pub specific_force: Vec3,
    pub omega: Vec3,
}

/// Physics diagnostics at the end of the last step (for telemetry).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlantDiagnostics {
    /// Rigid CoM station above the gear plane, m.
    pub com_station: f64,
    pub aero_force: Vec3,
    pub aero_torque: Vec3,
    pub slosh_force: Vec3,
    pub slosh_mass: f64,
    /// Slosh natural frequency, Hz.
    pub slosh_freq_hz: f64,
}

impl PlantDiagnostics {
    fn from_eval(e: &Eval, slosh_mass: f64) -> Self {
        PlantDiagnostics {
            com_station: e.com_station,
            aero_force: e.aero_force,
            aero_torque: e.aero_torque,
            slosh_force: e.slosh_force,
            slosh_mass,
            slosh_freq_hz: e.slosh_omega / (2.0 * core::f64::consts::PI),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Plant {
    pub params: VehicleParams,
    pub state: RigidState,
    pub time: f64,
    pub engine: EngineModel,
    pub gimbal: GimbalActuator,
    pub rcs_torque: Vec3,
    pub wind: WindProfile,
    pub faults: PlantFaults,
    /// Integration substep, s.
    pub substep: f64,
    pub imu_truth: ImuTruth,
    pub diagnostics: PlantDiagnostics,
    pub touchdown: Option<TouchdownState>,
}

impl Plant {
    pub fn new(
        params: VehicleParams,
        state: RigidState,
        wind: WindProfile,
        faults: PlantFaults,
        substep: f64,
    ) -> Self {
        let engine = EngineModel::new(
            params.max_thrust,
            params.min_throttle,
            params.engine_time_constant,
        );
        let mut plant = Plant {
            params,
            state,
            time: 0.0,
            engine,
            gimbal: GimbalActuator::new(params.gimbal),
            rcs_torque: Vec3::ZERO,
            wind,
            faults,
            substep,
            imu_truth: ImuTruth::default(),
            diagnostics: PlantDiagnostics::default(),
            touchdown: None,
        };
        plant.refresh_instantaneous();
        plant
    }

    /// Recompute IMU truth and diagnostics from the current state and inputs.
    fn refresh_instantaneous(&mut self) {
        let e = evaluate(&self.params, &self.state, &self.force_inputs());
        self.imu_truth = ImuTruth {
            specific_force: e.specific_force,
            omega: self.state.omega,
        };
        let ms = self.params.mass_props(self.state.prop_mass).slosh.mass;
        self.diagnostics = PlantDiagnostics::from_eval(&e, ms);
    }

    /// Start with the engine already burning at `throttle` (powered descent is
    /// initiated before the simulation begins).
    pub fn with_engine_lit(mut self, throttle: f64) -> Self {
        self.engine.thrust =
            self.engine.effective_throttle(throttle) * self.engine.max_thrust * self.engine.eta;
        self.refresh_instantaneous();
        self
    }

    fn force_inputs(&self) -> ForceInputs {
        ForceInputs {
            thrust: self.engine.thrust,
            gimbal: self.gimbal.angle,
            rcs_torque: self.rcs_torque,
            wind: self.wind,
        }
    }

    pub fn mass(&self) -> f64 {
        self.state.mass(&self.params)
    }

    pub fn gear_altitude(&self) -> f64 {
        self.state.gear_point(&self.params).z
    }

    fn apply_faults(&mut self) {
        if let Some(d) = self.faults.derate {
            if self.time >= d.onset {
                self.engine.eta = d.eta;
            }
        }
        if let Some(s) = self.faults.stuck_gimbal {
            if self.time >= s.onset {
                self.gimbal.stuck[s.axis] = true;
            }
        }
    }

    /// Advance by `dt` (a whole number of substeps) holding `cmd`.
    pub fn step(&mut self, dt: f64, cmd: &ActuatorCommand) -> StepOutcome {
        if let Some(td) = self.touchdown {
            return StepOutcome::Touchdown(td);
        }
        let n = ((dt / self.substep).round() as usize).max(1);
        let h = dt / n as f64;
        let mut sum_f = Vec3::ZERO;
        let mut sum_w = Vec3::ZERO;
        let max_rcs = self.params.rcs_max_torque;
        for i in 0..n {
            self.apply_faults();
            self.engine
                .step(cmd.throttle, self.state.prop_mass > 0.0, h);
            self.gimbal.step(cmd.gimbal, h);
            self.rcs_torque = Vec3::new(
                clamp(cmd.rcs_torque.x, -max_rcs.x, max_rcs.x),
                clamp(cmd.rcs_torque.y, -max_rcs.y, max_rcs.y),
                clamp(cmd.rcs_torque.z, -max_rcs.z, max_rcs.z),
            );
            let inp = self.force_inputs();
            let params = self.params;
            let prev = self.state;
            let prev_gear = prev.gear_point(&params).z;
            let mut next = rk4_step(&prev, h, |s| derivative(&params, s, &inp));
            next.prop_mass = next.prop_mass.max(0.0);
            next.constrain_slosh(params.slosh_max_displacement);
            let next_gear = next.gear_point(&params).z;

            if prev_gear > 0.0 && next_gear <= 0.0 {
                let f = prev_gear / (prev_gear - next_gear);
                let state = RigidState {
                    pos: prev.pos.lerp(next.pos, f),
                    vel: prev.vel.lerp(next.vel, f),
                    att: prev.att.nlerp(next.att, f),
                    omega: prev.omega.lerp(next.omega, f),
                    prop_mass: prev.prop_mass + (next.prop_mass - prev.prop_mass) * f,
                    slosh_pos: prev.slosh_pos.lerp(next.slosh_pos, f),
                    slosh_vel: prev.slosh_vel.lerp(next.slosh_vel, f),
                };
                let td = TouchdownState {
                    time: self.time + f * h,
                    state,
                    gear_point: state.gear_point(&params),
                };
                self.state = state;
                self.time = td.time;
                self.touchdown = Some(td);
                let k = (i + 1) as f64;
                self.imu_truth = ImuTruth {
                    specific_force: sum_f / k,
                    omega: sum_w / k,
                };
                return StepOutcome::Touchdown(td);
            }

            self.state = next;
            self.time += h;
            let e = evaluate(&params, &self.state, &inp);
            sum_f += e.specific_force;
            sum_w += self.state.omega;
            if i + 1 == n {
                let ms = params.mass_props(self.state.prop_mass).slosh.mass;
                self.diagnostics = PlantDiagnostics::from_eval(&e, ms);
            }
        }
        self.imu_truth = ImuTruth {
            specific_force: sum_f / n as f64,
            omega: sum_w / n as f64,
        };
        StepOutcome::Flying
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use math3d::{Quat, G0};

    fn drop_plant(z: f64) -> Plant {
        let params = VehicleParams {
            cd_area: 0.0,
            ..VehicleParams::default()
        };
        let state = RigidState::new(
            Vec3::new(0.0, 0.0, z),
            Vec3::ZERO,
            Quat::IDENTITY,
            Vec3::ZERO,
            100.0,
        );
        Plant::new(
            params,
            state,
            WindProfile::CALM,
            PlantFaults::default(),
            0.001,
        )
    }

    #[test]
    fn touchdown_time_is_interpolated() {
        let z_cm = VehicleParams::default().mass_props(100.0).com_station;
        let mut p = drop_plant(z_cm + 20.0);
        let cmd = ActuatorCommand::default();
        let mut td = None;
        for _ in 0..1000 {
            if let StepOutcome::Touchdown(t) = p.step(0.01, &cmd) {
                td = Some(t);
                break;
            }
        }
        let td = td.expect("touchdown");
        let t_exact = (2.0 * 20.0 / G0).sqrt();
        assert!(
            (td.time - t_exact).abs() < 1e-5,
            "{} vs {}",
            td.time,
            t_exact
        );
        assert!(td.gear_point.z.abs() < 1e-6);
        assert!((td.state.vel.z + G0 * t_exact).abs() < 1e-3);
        // Further steps are inert.
        assert_eq!(p.step(0.01, &cmd), StepOutcome::Touchdown(td));
    }

    #[test]
    fn hover_thrust_holds_altitude_and_imu_reads_specific_force() {
        let mut p = drop_plant(500.0);
        let throttle = p.mass() * G0 / p.params.max_thrust;
        p = p.with_engine_lit(throttle);
        let cmd = ActuatorCommand {
            throttle,
            ..Default::default()
        };
        p.step(0.01, &cmd);
        assert!((p.imu_truth.specific_force.z - G0).abs() < 1e-3);
        assert!(p.state.vel.z.abs() < 1e-3);
    }

    #[test]
    fn derate_and_stuck_faults_activate_on_time() {
        let mut p = drop_plant(1000.0).with_engine_lit(0.5);
        p.faults = PlantFaults {
            derate: Some(ThrustDerate {
                onset: 0.5,
                eta: 0.7,
            }),
            stuck_gimbal: Some(StuckGimbal {
                onset: 0.3,
                axis: 0,
            }),
        };
        let cmd = ActuatorCommand {
            throttle: 0.5,
            gimbal: [0.02, 0.02],
            rcs_torque: Vec3::new(1e6, 0.0, 0.0),
        };
        for _ in 0..35 {
            p.step(0.01, &cmd);
        }
        assert!(p.gimbal.stuck[0] && p.engine.eta == 1.0);
        let held = p.gimbal.angle[0];
        for _ in 0..100 {
            p.step(0.01, &cmd);
        }
        assert_eq!(p.gimbal.angle[0], held);
        assert!((p.gimbal.angle[1] - 0.02).abs() < 1e-6);
        assert_eq!(p.engine.eta, 0.7);
        assert!((p.engine.thrust - 0.5 * 0.7 * p.params.max_thrust).abs() < 1.0);
        assert_eq!(p.rcs_torque.x, p.params.rcs_max_torque.x);
    }
}

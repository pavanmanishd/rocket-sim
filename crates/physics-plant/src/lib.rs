//! High-fidelity 6-DOF powered-descent plant.
//!
//! Frames
//! - World: ENU (x East, y North, z Up), origin at the landing pad centre on the
//!   ground plane. Gravity is `(0, 0, -g0)` (flat, non-rotating Earth).
//! - Body: +z along the vehicle long axis towards the nose, x/y lateral. With zero
//!   gimbal deflection the engine thrusts along body +z.
//! - Attitude quaternion `q` rotates body vectors into world (`v_w = q * v_b * q^-1`).
//!
//! Axial positions are body stations measured up from the landing-gear plane.
//! The state position is the rigid-body CoM, whose station moves as propellant
//! burns; touchdown is when the gear point (station 0) reaches world z = 0.

#![allow(clippy::needless_range_loop)]

pub mod actuators;
pub mod atmosphere;
pub mod dynamics;
pub mod plant;
pub mod rng;
pub mod sensors;
pub mod vehicle;

pub use actuators::{EngineModel, GimbalActuator, GimbalParams};
pub use atmosphere::{isa, Atmosphere, WindProfile};
pub use dynamics::{evaluate, rk4_step, Derivative, Eval, RigidState};
pub use plant::{
    ActuatorCommand, Plant, PlantDiagnostics, PlantFaults, StepOutcome, TouchdownState,
};
pub use rng::Rng;
pub use sensors::{DropoutWindow, GnssFix, ImuSample, SensorConfig, SensorReadings, SensorSuite};
pub use vehicle::{MassProps, SloshProps, VehicleParams};

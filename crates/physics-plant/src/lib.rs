//! High-fidelity 6-DOF powered-descent plant.
//!
//! Frames
//! - World: ENU (x East, y North, z Up), origin at the landing pad centre on the
//!   ground plane. Gravity is `(0, 0, -g0)` (flat, non-rotating Earth).
//! - Body: +z along the vehicle long axis towards the nose, x/y lateral. With zero
//!   gimbal deflection the engine thrusts along body +z.
//! - Attitude quaternion `q` rotates body vectors into world (`v_w = q * v_b * q^-1`).
//!
//! The state position is the centre of mass. The landing-gear plane sits
//! `gear_height` below the CoM along body -z; touchdown is when that point
//! reaches world z = 0.

#![allow(clippy::needless_range_loop)]

pub mod actuators;
pub mod atmosphere;
pub mod dynamics;
pub mod vehicle;

pub use actuators::{EngineModel, GimbalActuator, GimbalParams};
pub use atmosphere::{isa, Atmosphere, WindProfile};
pub use dynamics::{rk4_step, Derivative, RigidState};
pub use vehicle::VehicleParams;

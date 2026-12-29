//! Deterministic 100 Hz powered-descent flight software.
//!
//! The library is `#![no_std]` and allocation-free: every buffer, including
//! the SOCP solver workspace, has a fixed compile-time size, so
//! [`FlightComputer::tick`] never touches a heap.

#![cfg_attr(not(test), no_std)]
// Index loops read most clearly in the dense linear-algebra kernels.
#![allow(clippy::needless_range_loop)]

pub mod atmos;
pub mod checkpoint;
pub mod config;
pub mod control;
pub mod ekf;
pub mod fc;
pub mod fdir;
pub mod gfold;
pub mod guidance;
pub mod socp;

pub use checkpoint::{crc32, validate_checkpoint, CheckpointError, CHECKPOINT_SIZE};
pub use config::{AbortConfig, ControlConfig, FcConfig, FdirConfig, GuidanceConfig, VehicleModel};
pub use ekf::{EkfConfig, NavInit};
pub use fc::{
    AbortReason, ActuatorCmd, FcOutput, FlightComputer, FlightMode, GnssMeas, GuidanceTelemetry,
    ImuMeas, NavSolution, SensorFrame,
};
pub use gfold::Plan;
pub use guidance::{GuidanceEvent, GuidanceStats};

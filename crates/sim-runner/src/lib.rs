//! Closed-loop simulation harness pairing `physics-plant` with
//! `flight-computer`, plus telemetry and the Monte Carlo campaign runner.

pub mod closed_loop;
pub mod scenario;
pub mod telemetry;

pub use closed_loop::{run, Criteria, RunResult, CRITERIA};
pub use scenario::{FaultKind, Scenario};

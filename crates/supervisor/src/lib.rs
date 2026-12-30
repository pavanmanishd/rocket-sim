//! Out-of-process flight-computer node, binary link protocol, double-buffered
//! shared-memory checkpoint store, and Linux/POSIX watchdog supervisor.

pub mod checkpoint_store;
pub mod heartbeat;
pub mod init;
pub mod protocol;
pub mod sched;
pub mod watchdog;

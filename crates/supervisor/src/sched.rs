//! Real-time scheduling for the flight computer and its watchdog.

use std::io;

/// Move the calling thread to `SCHED_FIFO` at `priority` (1..=99).
///
/// A `SCHED_FIFO` thread runs before every normal thread on its core whatever
/// their nice values are, so background load cannot delay a control tick.
/// Needs `CAP_SYS_NICE` or a matching `RLIMIT_RTPRIO`.
pub fn set_fifo(priority: i32) -> io::Result<()> {
    // Zeroed because musl has extra reserved fields that glibc does not.
    let mut param: libc::sched_param = unsafe { std::mem::zeroed() };
    param.sched_priority = priority;
    // `sched_setscheduler` always fails with ENOSYS on musl.
    let rc = unsafe { libc::pthread_setschedparam(libc::pthread_self(), libc::SCHED_FIFO, &param) };
    if rc != 0 {
        return Err(io::Error::from_raw_os_error(rc));
    }
    Ok(())
}

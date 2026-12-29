//! Shared-memory atomic heartbeat page mapped via `mmap`.
//!
//! `fc-node` updates `last_tick` and `heartbeat_ns` on every tick in ~10 ns
//! without syscalls or allocations. `fc-supervisor` polls the same page to
//! detect hangs and inspect process state.

use std::fs::{File, OpenOptions};
use std::io;
use std::os::unix::io::AsRawFd;
use std::path::Path;
use std::ptr::NonNull;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

pub const HB_MAGIC: u64 = 0x5253_494D_4842_0001;

pub const STATE_INIT: u32 = 0;
pub const STATE_RUNNING: u32 = 1;
pub const STATE_STOPPING: u32 = 2;
pub const STATE_DEAD: u32 = 3;

#[repr(C, align(64))]
pub struct HeartbeatLayout {
    pub magic: AtomicU64,
    pub pid: AtomicU32,
    pub state: AtomicU32,
    pub last_tick: AtomicU64,
    pub heartbeat_ns: AtomicU64,
    pub restarts: AtomicU32,
    pub force_abort: AtomicU32,
    pub restored_seq: AtomicU64,
    pub fallback_count: AtomicU32,
    pub corrupt_frames_rx: AtomicU32,
}

/// Monotonic wall-clock timestamp in nanoseconds (`CLOCK_MONOTONIC`).
pub fn monotonic_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
    }
    (ts.tv_sec as u64)
        .saturating_mul(1_000_000_000)
        .saturating_add(ts.tv_nsec as u64)
}

pub struct SharedHeartbeat {
    ptr: NonNull<HeartbeatLayout>,
    _file: File,
}

// Safety: all fields in HeartbeatLayout are atomics.
unsafe impl Send for SharedHeartbeat {}
unsafe impl Sync for SharedHeartbeat {}

impl SharedHeartbeat {
    /// Create (and zero-initialize) a new shared heartbeat file.
    pub fn create(path: &Path) -> io::Result<Self> {
        let size = std::mem::size_of::<HeartbeatLayout>();
        let file = OpenOptions::new()
            .create(true)
            .read(true)
            .write(true)
            .truncate(true)
            .open(path)?;
        file.set_len(size as u64)?;
        let shm = Self::map_file(file)?;
        shm.inner().magic.store(HB_MAGIC, Ordering::Release);
        shm.inner().state.store(STATE_INIT, Ordering::Release);
        shm.inner()
            .heartbeat_ns
            .store(monotonic_ns(), Ordering::Release);
        Ok(shm)
    }

    /// Open an existing shared heartbeat file.
    pub fn open(path: &Path) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        Self::map_file(file)
    }

    fn map_file(file: File) -> io::Result<Self> {
        let size = std::mem::size_of::<HeartbeatLayout>();
        let raw = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                size,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                file.as_raw_fd(),
                0,
            )
        };
        if raw == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        let ptr = NonNull::new(raw.cast::<HeartbeatLayout>())
            .ok_or_else(|| io::Error::other("mmap returned null"))?;
        Ok(Self { ptr, _file: file })
    }

    pub fn inner(&self) -> &HeartbeatLayout {
        // Safety: mapped for the lifetime of Self and properly aligned.
        unsafe { self.ptr.as_ref() }
    }

    pub fn beat(&self, tick: u64) {
        let h = self.inner();
        h.last_tick.store(tick, Ordering::Relaxed);
        h.heartbeat_ns.store(monotonic_ns(), Ordering::Release);
    }

    pub fn last_beat_ns(&self) -> u64 {
        self.inner().heartbeat_ns.load(Ordering::Acquire)
    }

    pub fn last_tick(&self) -> u64 {
        self.inner().last_tick.load(Ordering::Relaxed)
    }

    pub fn pid(&self) -> u32 {
        self.inner().pid.load(Ordering::Acquire)
    }
}

impl Drop for SharedHeartbeat {
    fn drop(&mut self) {
        unsafe {
            libc::munmap(
                self.ptr.as_ptr().cast::<libc::c_void>(),
                std::mem::size_of::<HeartbeatLayout>(),
            );
        }
    }
}

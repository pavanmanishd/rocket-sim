//! Double-buffered atomic checkpoint store backed by two fixed files
//! (`ckpt_0.bin` and `ckpt_1.bin`), intended for `/dev/shm` or tmpfs.
//!
//! Each tick alternates slots and writes via `pwrite` from a fixed-size
//! stack/struct buffer, so the tick path makes zero heap allocations. Even if
//! the flight computer is killed mid-write, the alternate slot retains the
//! previous CRC-32-verified checkpoint.

use flight_computer::{
    validate_checkpoint, CheckpointError, FcConfig, FlightComputer, CHECKPOINT_SIZE,
};
use std::fs::{self, File, OpenOptions};
use std::io;
use std::os::unix::io::AsRawFd;
use std::path::{Path, PathBuf};

const SLOT_NAMES: [&str; 2] = ["ckpt_0.bin", "ckpt_1.bin"];

fn pwrite_all(fd: i32, data: &[u8]) -> io::Result<()> {
    let mut off = 0usize;
    while off < data.len() {
        let rc = unsafe {
            libc::pwrite(
                fd,
                data[off..].as_ptr().cast::<libc::c_void>(),
                data.len() - off,
                off as libc::off_t,
            )
        };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            return Err(err);
        }
        off += rc as usize;
    }
    Ok(())
}

/// Zero-allocation double-buffered checkpoint writer.
pub struct CheckpointWriter {
    files: [File; 2],
    buf: [u8; CHECKPOINT_SIZE],
    next_slot: usize,
    last_slot: usize,
    last_len: usize,
}

impl CheckpointWriter {
    /// Open or create both checkpoint slots in `dir`.
    pub fn open(dir: &Path, start_slot: usize) -> io::Result<Self> {
        fs::create_dir_all(dir)?;
        let f0 = OpenOptions::new()
            .create(true)
            .read(true)
            .write(true)
            .truncate(false)
            .open(dir.join(SLOT_NAMES[0]))?;
        let f1 = OpenOptions::new()
            .create(true)
            .read(true)
            .write(true)
            .truncate(false)
            .open(dir.join(SLOT_NAMES[1]))?;
        let slot = start_slot & 1;
        Ok(Self {
            files: [f0, f1],
            buf: [0u8; CHECKPOINT_SIZE],
            next_slot: slot,
            last_slot: slot ^ 1,
            last_len: 0,
        })
    }

    /// Serialize `fc` into the internal fixed buffer and write to the next
    /// alternating slot. Performs zero heap allocations.
    pub fn write_tick(&mut self, fc: &FlightComputer) -> io::Result<(usize, u64)> {
        let len = fc.save_checkpoint(&mut self.buf);
        let slot = self.next_slot;
        pwrite_all(self.files[slot].as_raw_fd(), &self.buf[..len])?;
        self.last_slot = slot;
        self.last_len = len;
        self.next_slot = slot ^ 1;
        Ok((slot, fc.tick_count()))
    }

    /// Flip bits in the most recently written slot (for fault-injection
    /// testing of checkpoint corruption fallback).
    pub fn corrupt_latest(&mut self) -> io::Result<()> {
        if self.last_len < 64 {
            return Ok(());
        }
        let mut corrupt = self.buf[self.last_len / 2];
        corrupt ^= 0xFF;
        let rc = unsafe {
            libc::pwrite(
                self.files[self.last_slot].as_raw_fd(),
                (&raw const corrupt).cast::<libc::c_void>(),
                1,
                (self.last_len / 2) as libc::off_t,
            )
        };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(())
    }
}

pub struct RestoredCheckpoint {
    pub fc: Box<FlightComputer>,
    pub seq: u64,
    pub slot: usize,
    /// True if the other slot was corrupt (so we fell back to this valid one).
    pub fallback_used: bool,
    pub corrupted_slots: u8,
}

#[derive(Debug)]
pub enum RestoreError {
    NoValidCheckpoint,
    Decode(CheckpointError),
    Io(io::Error),
}

impl std::fmt::Display for RestoreError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RestoreError::NoValidCheckpoint => write!(f, "no valid checkpoint found in store"),
            RestoreError::Decode(e) => write!(f, "checkpoint decode failed: {e:?}"),
            RestoreError::Io(e) => write!(f, "checkpoint I/O error: {e}"),
        }
    }
}

/// Read both slots in `dir`, validate CRC-32, and restore the highest valid
/// sequence number.
pub fn load_latest(dir: &Path, cfg: FcConfig) -> Result<RestoredCheckpoint, RestoreError> {
    let mut best: Option<(usize, u64, Vec<u8>)> = None;
    let mut corrupted_slots = 0u8;

    for (slot, name) in SLOT_NAMES.iter().enumerate() {
        let path: PathBuf = dir.join(name);
        let bytes = match fs::read(&path) {
            Ok(b) if !b.is_empty() => b,
            Ok(_) => continue,
            Err(e) if e.kind() == io::ErrorKind::NotFound => continue,
            Err(e) => return Err(RestoreError::Io(e)),
        };
        match validate_checkpoint(&bytes) {
            Ok(seq) => {
                if best.as_ref().is_none_or(|(_, s, _)| seq > *s) {
                    best = Some((slot, seq, bytes));
                }
            }
            Err(_) => {
                corrupted_slots += 1;
            }
        }
    }

    let Some((slot, seq, bytes)) = best else {
        return Err(RestoreError::NoValidCheckpoint);
    };
    let fc = FlightComputer::restore_checkpoint(cfg, &bytes).map_err(RestoreError::Decode)?;
    Ok(RestoredCheckpoint {
        fc: Box::new(fc),
        seq,
        slot,
        fallback_used: corrupted_slots > 0,
        corrupted_slots,
    })
}

/// Read the raw validated bytes of the newest valid slot (for state-loss checks).
pub fn read_latest_raw(dir: &Path) -> Option<(u64, Vec<u8>)> {
    let mut best: Option<(u64, Vec<u8>)> = None;
    for name in SLOT_NAMES {
        let Ok(bytes) = fs::read(dir.join(name)) else {
            continue;
        };
        if let Ok(seq) = validate_checkpoint(&bytes) {
            if best.as_ref().is_none_or(|(s, _)| seq > *s) {
                best = Some((seq, bytes));
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use flight_computer::{EkfConfig, GnssMeas, ImuMeas, NavInit, SensorFrame, VehicleModel};
    use math3d::{Quat, Vec3, G0};

    fn test_cfg() -> FcConfig {
        FcConfig {
            dt: 0.01,
            vehicle: VehicleModel {
                dry_mass: 1500.0,
                initial_mass: 2000.0,
                prop_capacity: 500.0,
                isp: 282.0,
                max_thrust: 60_000.0,
                min_throttle: 0.25,
                body_radius: 0.7,
                body_length: 8.0,
                tank_radius: 0.65,
                tank_length: 3.5,
                dry_com_station: 3.8,
                tank_bottom_station: 1.5,
                gimbal_station: 0.5,
                cd_area: 1.6,
                gimbal_max: 0.1745,
                gimbal_rate: 1.0,
                gimbal_tau: 0.03,
                engine_tau: 0.05,
                rcs_max: Vec3::new(1500.0, 1500.0, 400.0),
            },
            guidance: Default::default(),
            control: Default::default(),
            ekf: EkfConfig::default(),
            fdir: Default::default(),
            abort: Default::default(),
            pad: Vec3::ZERO,
        }
    }

    fn sensor() -> SensorFrame {
        SensorFrame {
            imu: Some(ImuMeas {
                accel: Vec3::new(0.0, 0.0, G0 * 1.2),
                gyro: Vec3::ZERO,
            }),
            altimeter: Some(400.0),
            gnss: Some(GnssMeas {
                pos: Vec3::new(0.0, 0.0, 400.0),
                vel: Vec3::new(0.0, 0.0, -20.0),
            }),
            magnetometer: Some(Vec3::new(0.0, 0.8, -0.6).normalized_or(Vec3::Y)),
            gimbal: [0.0, 0.0],
            contact: false,
        }
    }

    #[test]
    fn double_buffer_falls_back_on_corrupt_latest_slot() {
        let dir = std::env::temp_dir().join(format!("rsim-ckpt-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);

        let cfg = test_cfg();
        let init = NavInit {
            pos: Vec3::new(0.0, 0.0, 400.0),
            vel: Vec3::new(0.0, 0.0, -20.0),
            att: Quat::IDENTITY,
            pos_sigma: 1.0,
            vel_sigma: 0.2,
            att_sigma: 0.01,
            gyro_bias_sigma: 0.001,
        };
        let mut fc = FlightComputer::new(cfg, &init, 0.6);
        let mut writer = CheckpointWriter::open(&dir, 0).unwrap();

        for _ in 0..5 {
            fc.tick(&sensor());
            writer.write_tick(&fc).unwrap();
        }
        // Latest valid seq is 5; previous slot holds 4.
        let ok = load_latest(&dir, cfg).unwrap();
        assert_eq!(ok.seq, 5);
        assert!(!ok.fallback_used);

        // Corrupt the newest slot -> must fall back to seq 4.
        writer.corrupt_latest().unwrap();
        let fb = load_latest(&dir, cfg).unwrap();
        assert_eq!(fb.seq, 4);
        assert!(fb.fallback_used);
        assert_eq!(fb.corrupted_slots, 1);

        let _ = fs::remove_dir_all(&dir);
    }
}

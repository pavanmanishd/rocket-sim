//! Zero-allocation binary checkpointing for `FlightComputer`.
//!
//! Layout (all little-endian):
//! - `magic`: 4 bytes (`b"RFCK"`)
//! - `version`: `u16` (= 1)
//! - `reserved`: `u16` (= 0)
//! - `seq`: `u64` (completed tick count)
//! - `payload_len`: `u32`
//! - `payload`: `payload_len` bytes (full deterministic state of `FlightComputer`)
//! - `crc32`: `u32` (IEEE 802.3 CRC-32 over header + payload)

use crate::atmos::DragModel;
use crate::config::FcConfig;
use crate::ekf::{Ekf, NX};
use crate::fc::{AbortReason, ActuatorCmd, FlightComputer, FlightMode};
use crate::fdir::{GimbalMonitor, ThrustMonitor};
use crate::gfold::{GfoldParams, InitialState, Plan, N};
use crate::guidance::{GoldenState, Guidance, GuidanceStats};
use math3d::{Quat, Vec3};

pub const CHECKPOINT_MAGIC: [u8; 4] = *b"RFCK";
pub const CHECKPOINT_VERSION: u16 = 1;
pub const HEADER_SIZE: usize = 20;
pub const TRAILER_SIZE: usize = 4;

/// Fixed compile-time capacity large enough for a complete checkpoint frame.
pub const CHECKPOINT_SIZE: usize = 16 * 1024;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CheckpointError {
    TooShort,
    BadMagic,
    UnsupportedVersion(u16),
    BadLength,
    CrcMismatch { expected: u32, actual: u32 },
    InvalidEnum,
}

const CRC32_TABLE: [u32; 256] = {
    let mut table = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 {
                0xEDB8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
            k += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
};

/// Standard IEEE 802.3 CRC-32.
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    let mut i = 0;
    while i < bytes.len() {
        let idx = ((crc ^ bytes[i] as u32) & 0xFF) as usize;
        crc = CRC32_TABLE[idx] ^ (crc >> 8);
        i += 1;
    }
    !crc
}

pub(crate) struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> Writer<'a> {
    pub fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    pub fn pos(&self) -> usize {
        self.pos
    }

    pub fn write_bytes(&mut self, b: &[u8]) {
        let end = self.pos + b.len();
        self.buf[self.pos..end].copy_from_slice(b);
        self.pos = end;
    }

    pub fn write_u8(&mut self, v: u8) {
        self.buf[self.pos] = v;
        self.pos += 1;
    }

    pub fn write_bool(&mut self, v: bool) {
        self.write_u8(u8::from(v));
    }

    pub fn write_u16(&mut self, v: u16) {
        self.write_bytes(&v.to_le_bytes());
    }

    pub fn write_u32(&mut self, v: u32) {
        self.write_bytes(&v.to_le_bytes());
    }

    pub fn write_u64(&mut self, v: u64) {
        self.write_bytes(&v.to_le_bytes());
    }

    pub fn write_f64(&mut self, v: f64) {
        self.write_bytes(&v.to_le_bytes());
    }

    pub fn write_vec3(&mut self, v: Vec3) {
        self.write_f64(v.x);
        self.write_f64(v.y);
        self.write_f64(v.z);
    }

    pub fn write_quat(&mut self, q: Quat) {
        self.write_f64(q.w);
        self.write_f64(q.x);
        self.write_f64(q.y);
        self.write_f64(q.z);
    }
}

pub(crate) struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    pub fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    pub fn remaining(&self) -> usize {
        self.buf.len().saturating_sub(self.pos)
    }

    pub fn read_bytes(&mut self, n: usize) -> Result<&'a [u8], CheckpointError> {
        if self.remaining() < n {
            return Err(CheckpointError::TooShort);
        }
        let s = &self.buf[self.pos..self.pos + n];
        self.pos += n;
        Ok(s)
    }

    pub fn read_u8(&mut self) -> Result<u8, CheckpointError> {
        Ok(self.read_bytes(1)?[0])
    }

    pub fn read_bool(&mut self) -> Result<bool, CheckpointError> {
        match self.read_u8()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(CheckpointError::InvalidEnum),
        }
    }

    pub fn read_u32(&mut self) -> Result<u32, CheckpointError> {
        let b = self.read_bytes(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    pub fn read_u64(&mut self) -> Result<u64, CheckpointError> {
        let b = self.read_bytes(8)?;
        Ok(u64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }

    pub fn read_f64(&mut self) -> Result<f64, CheckpointError> {
        let b = self.read_bytes(8)?;
        Ok(f64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }

    pub fn read_vec3(&mut self) -> Result<Vec3, CheckpointError> {
        Ok(Vec3::new(
            self.read_f64()?,
            self.read_f64()?,
            self.read_f64()?,
        ))
    }

    pub fn read_quat(&mut self) -> Result<Quat, CheckpointError> {
        Ok(Quat {
            w: self.read_f64()?,
            x: self.read_f64()?,
            y: self.read_f64()?,
            z: self.read_f64()?,
        })
    }
}

fn write_plan(w: &mut Writer<'_>, p: &Plan) {
    w.write_f64(p.t0);
    w.write_f64(p.tf);
    w.write_f64(p.dt);
    for i in 0..=N {
        w.write_vec3(p.r[i]);
    }
    for i in 0..=N {
        w.write_vec3(p.v[i]);
    }
    for i in 0..=N {
        w.write_f64(p.z[i]);
    }
    for i in 0..N {
        w.write_vec3(p.u[i]);
    }
    for i in 0..N {
        w.write_f64(p.sigma[i]);
    }
    for i in 0..N {
        w.write_vec3(p.accel[i]);
    }
    w.write_f64(p.fuel);
    w.write_f64(p.terminal_error);
    w.write_f64(p.cost);
    w.write_u64(p.iterations as u64);
}

fn read_plan(r: &mut Reader<'_>) -> Result<Plan, CheckpointError> {
    let mut p = Plan::EMPTY;
    p.t0 = r.read_f64()?;
    p.tf = r.read_f64()?;
    p.dt = r.read_f64()?;
    for i in 0..=N {
        p.r[i] = r.read_vec3()?;
    }
    for i in 0..=N {
        p.v[i] = r.read_vec3()?;
    }
    for i in 0..=N {
        p.z[i] = r.read_f64()?;
    }
    for i in 0..N {
        p.u[i] = r.read_vec3()?;
    }
    for i in 0..N {
        p.sigma[i] = r.read_f64()?;
    }
    for i in 0..N {
        p.accel[i] = r.read_vec3()?;
    }
    p.fuel = r.read_f64()?;
    p.terminal_error = r.read_f64()?;
    p.cost = r.read_f64()?;
    p.iterations = r.read_u64()? as usize;
    Ok(p)
}

fn write_gfold_params(w: &mut Writer<'_>, p: &GfoldParams) {
    w.write_f64(p.isp);
    w.write_f64(p.dry_mass);
    w.write_f64(p.thrust_min);
    w.write_f64(p.thrust_max);
    w.write_f64(p.pointing_max);
    w.write_f64(p.terminal_pointing_max);
    w.write_u64(p.terminal_pointing_nodes as u64);
    w.write_f64(p.glide_slope);
    w.write_f64(p.v_max);
    w.write_vec3(p.glide_apex);
    w.write_vec3(p.target_pos);
    w.write_vec3(p.target_vel);
    w.write_f64(p.terminal_weight);
    w.write_f64(p.tilt_weight);
    w.write_f64(p.terminal_tol);
}

fn read_gfold_params(r: &mut Reader<'_>) -> Result<GfoldParams, CheckpointError> {
    Ok(GfoldParams {
        isp: r.read_f64()?,
        dry_mass: r.read_f64()?,
        thrust_min: r.read_f64()?,
        thrust_max: r.read_f64()?,
        pointing_max: r.read_f64()?,
        terminal_pointing_max: r.read_f64()?,
        terminal_pointing_nodes: r.read_u64()? as usize,
        glide_slope: r.read_f64()?,
        v_max: r.read_f64()?,
        glide_apex: r.read_vec3()?,
        target_pos: r.read_vec3()?,
        target_vel: r.read_vec3()?,
        terminal_weight: r.read_f64()?,
        tilt_weight: r.read_f64()?,
        terminal_tol: r.read_f64()?,
    })
}

fn write_ekf(w: &mut Writer<'_>, ekf: &Ekf) {
    w.write_vec3(ekf.pos);
    w.write_vec3(ekf.vel);
    w.write_quat(ekf.att);
    w.write_vec3(ekf.gyro_bias);
    for i in 0..NX {
        for j in 0..NX {
            w.write_f64(ekf.p[i][j]);
        }
    }
    match ekf.last_imu() {
        Some((a, g)) => {
            w.write_bool(true);
            w.write_vec3(a);
            w.write_vec3(g);
        }
        None => {
            w.write_bool(false);
            w.write_vec3(Vec3::ZERO);
            w.write_vec3(Vec3::ZERO);
        }
    }
    w.write_u32(ekf.rejected);
}

fn read_ekf(r: &mut Reader<'_>, cfg: crate::ekf::EkfConfig) -> Result<Ekf, CheckpointError> {
    let pos = r.read_vec3()?;
    let vel = r.read_vec3()?;
    let att = r.read_quat()?;
    let gyro_bias = r.read_vec3()?;
    let mut p = [[0.0; NX]; NX];
    for i in 0..NX {
        for j in 0..NX {
            p[i][j] = r.read_f64()?;
        }
    }
    let has_imu = r.read_bool()?;
    let a = r.read_vec3()?;
    let g = r.read_vec3()?;
    let last_imu = if has_imu { Some((a, g)) } else { None };
    let rejected = r.read_u32()?;
    Ok(Ekf::from_parts(
        cfg, pos, vel, att, gyro_bias, p, last_imu, rejected,
    ))
}

fn write_thrust_mon(w: &mut Writer<'_>, m: &ThrustMonitor) {
    w.write_f64(m.eta);
    w.write_f64(m.time_constant);
    w.write_f64(m.threshold);
    w.write_f64(m.persistence);
    w.write_f64(m.below_for());
    w.write_bool(m.derated);
}

fn read_thrust_mon(r: &mut Reader<'_>) -> Result<ThrustMonitor, CheckpointError> {
    let eta = r.read_f64()?;
    let time_constant = r.read_f64()?;
    let threshold = r.read_f64()?;
    let persistence = r.read_f64()?;
    let below_for = r.read_f64()?;
    let derated = r.read_bool()?;
    Ok(ThrustMonitor::from_parts(
        eta,
        time_constant,
        threshold,
        persistence,
        below_for,
        derated,
    ))
}

fn write_gimbal_mon(w: &mut Writer<'_>, m: &GimbalMonitor) {
    w.write_f64(m.model[0]);
    w.write_f64(m.model[1]);
    w.write_f64(m.max_angle);
    w.write_f64(m.max_rate);
    w.write_f64(m.time_constant);
    w.write_f64(m.threshold);
    w.write_f64(m.persistence);
    let rf = m.residual_for();
    w.write_f64(rf[0]);
    w.write_f64(rf[1]);
    w.write_bool(m.stuck[0]);
    w.write_bool(m.stuck[1]);
}

fn read_gimbal_mon(r: &mut Reader<'_>) -> Result<GimbalMonitor, CheckpointError> {
    let model = [r.read_f64()?, r.read_f64()?];
    let max_angle = r.read_f64()?;
    let max_rate = r.read_f64()?;
    let time_constant = r.read_f64()?;
    let threshold = r.read_f64()?;
    let persistence = r.read_f64()?;
    let residual_for = [r.read_f64()?, r.read_f64()?];
    let stuck = [r.read_bool()?, r.read_bool()?];
    Ok(GimbalMonitor::from_parts(
        model,
        max_angle,
        max_rate,
        time_constant,
        threshold,
        persistence,
        residual_for,
        stuck,
    ))
}

fn write_guidance(w: &mut Writer<'_>, g: &Guidance) {
    let snap = g.checkpoint_parts();
    write_plan(w, snap.active);
    w.write_bool(snap.has_plan);
    write_plan(w, snap.previous);
    w.write_bool(snap.has_previous);
    write_plan(w, snap.best);
    match snap.drag {
        Some(d) => {
            w.write_bool(true);
            w.write_f64(d.cd_area);
            w.write_f64(d.ground_z);
        }
        None => {
            w.write_bool(false);
            w.write_f64(0.0);
            w.write_f64(0.0);
        }
    }
    w.write_bool(snap.cycle_active);
    w.write_vec3(snap.snapshot.pos);
    w.write_vec3(snap.snapshot.vel);
    w.write_f64(snap.snapshot.mass);
    w.write_f64(snap.t_snap);
    write_gfold_params(w, snap.params);
    w.write_f64(snap.golden.lo);
    w.write_f64(snap.golden.hi);
    w.write_f64(snap.golden.c);
    w.write_f64(snap.golden.d);
    w.write_f64(snap.golden.fc);
    w.write_f64(snap.golden.fd);
    w.write_bool(snap.golden.have_c);
    w.write_bool(snap.golden.have_d);
    w.write_bool(snap.golden.pending_c);
    w.write_u32(snap.evals_left);
    w.write_bool(snap.best_found);
    let st = snap.stats;
    w.write_u32(st.solves);
    w.write_u32(st.solve_failures);
    w.write_u32(st.iteration_cap_hits);
    w.write_u32(st.infeasible_certificates);
    w.write_u32(st.numerical_errors);
    w.write_u32(st.infeasible_candidates);
    w.write_u32(st.cycles);
    w.write_u32(st.cycle_failures);
    w.write_u32(st.consecutive_failures);
    w.write_u32(st.last_iterations);
    w.write_u64(st.total_iterations);
}

fn read_guidance(r: &mut Reader<'_>) -> Result<Guidance, CheckpointError> {
    let active = read_plan(r)?;
    let has_plan = r.read_bool()?;
    let previous = read_plan(r)?;
    let has_previous = r.read_bool()?;
    let best = read_plan(r)?;
    let has_drag = r.read_bool()?;
    let cd_area = r.read_f64()?;
    let ground_z = r.read_f64()?;
    let drag = if has_drag {
        Some(DragModel { cd_area, ground_z })
    } else {
        None
    };
    let cycle_active = r.read_bool()?;
    let snapshot = InitialState {
        pos: r.read_vec3()?,
        vel: r.read_vec3()?,
        mass: r.read_f64()?,
    };
    let t_snap = r.read_f64()?;
    let params = read_gfold_params(r)?;
    let golden = GoldenState {
        lo: r.read_f64()?,
        hi: r.read_f64()?,
        c: r.read_f64()?,
        d: r.read_f64()?,
        fc: r.read_f64()?,
        fd: r.read_f64()?,
        have_c: r.read_bool()?,
        have_d: r.read_bool()?,
        pending_c: r.read_bool()?,
    };
    let evals_left = r.read_u32()?;
    let best_found = r.read_bool()?;
    let stats = GuidanceStats {
        solves: r.read_u32()?,
        solve_failures: r.read_u32()?,
        iteration_cap_hits: r.read_u32()?,
        infeasible_certificates: r.read_u32()?,
        numerical_errors: r.read_u32()?,
        infeasible_candidates: r.read_u32()?,
        cycles: r.read_u32()?,
        cycle_failures: r.read_u32()?,
        consecutive_failures: r.read_u32()?,
        last_iterations: r.read_u32()?,
        total_iterations: r.read_u64()?,
    };
    Ok(Guidance::from_checkpoint(
        active,
        has_plan,
        previous,
        has_previous,
        best,
        drag,
        cycle_active,
        snapshot,
        t_snap,
        params,
        golden,
        evals_left,
        best_found,
        stats,
    ))
}

fn mode_to_u8(m: FlightMode) -> u8 {
    m as u8
}

fn u8_to_mode(v: u8) -> Result<FlightMode, CheckpointError> {
    match v {
        0 => Ok(FlightMode::PoweredDescent),
        1 => Ok(FlightMode::TerminalDescent),
        2 => Ok(FlightMode::Landed),
        3 => Ok(FlightMode::Abort),
        _ => Err(CheckpointError::InvalidEnum),
    }
}

fn abort_to_u8(a: AbortReason) -> u8 {
    a as u8
}

fn u8_to_abort(v: u8) -> Result<AbortReason, CheckpointError> {
    match v {
        0 => Ok(AbortReason::None),
        1 => Ok(AbortReason::NavigationLost),
        2 => Ok(AbortReason::GuidanceFailure),
        3 => Ok(AbortReason::AttitudeExcursion),
        4 => Ok(AbortReason::SupervisorEscalation),
        _ => Err(CheckpointError::InvalidEnum),
    }
}

/// Inspect just the header and CRC of a raw checkpoint buffer, returning its
/// sequence number (completed tick count) if valid.
pub fn validate_checkpoint(buf: &[u8]) -> Result<u64, CheckpointError> {
    if buf.len() < HEADER_SIZE + TRAILER_SIZE {
        return Err(CheckpointError::TooShort);
    }
    if buf[0..4] != CHECKPOINT_MAGIC {
        return Err(CheckpointError::BadMagic);
    }
    let version = u16::from_le_bytes([buf[4], buf[5]]);
    if version != CHECKPOINT_VERSION {
        return Err(CheckpointError::UnsupportedVersion(version));
    }
    let seq = u64::from_le_bytes([
        buf[8], buf[9], buf[10], buf[11], buf[12], buf[13], buf[14], buf[15],
    ]);
    let payload_len = u32::from_le_bytes([buf[16], buf[17], buf[18], buf[19]]) as usize;
    let total = HEADER_SIZE + payload_len + TRAILER_SIZE;
    if buf.len() < total {
        return Err(CheckpointError::BadLength);
    }
    let expected = u32::from_le_bytes([
        buf[total - 4],
        buf[total - 3],
        buf[total - 2],
        buf[total - 1],
    ]);
    let actual = crc32(&buf[..total - 4]);
    if actual != expected {
        return Err(CheckpointError::CrcMismatch { expected, actual });
    }
    Ok(seq)
}

impl FlightComputer {
    /// Serialize the full flight-computer state into `buf` without heap
    /// allocation. Returns the exact number of bytes written.
    pub fn save_checkpoint(&self, buf: &mut [u8; CHECKPOINT_SIZE]) -> usize {
        let mut w = Writer::new(buf);
        w.write_bytes(&CHECKPOINT_MAGIC);
        w.write_u16(CHECKPOINT_VERSION);
        w.write_u16(0);
        w.write_u64(self.tick_count());
        // Placeholder for payload_len, patched below.
        let len_pos = w.pos();
        w.write_u32(0);

        let payload_start = w.pos();
        let p = self.checkpoint_parts();
        w.write_u64(p.tick);
        w.write_u8(mode_to_u8(p.mode));
        w.write_u8(abort_to_u8(p.abort_reason));
        write_ekf(&mut w, p.ekf);
        w.write_f64(p.mass);
        w.write_f64(p.thrust_model);
        w.write_f64(p.last_cmd.throttle);
        w.write_f64(p.last_cmd.gimbal[0]);
        w.write_f64(p.last_cmd.gimbal[1]);
        w.write_vec3(p.last_cmd.rcs_torque);
        w.write_vec3(p.last_gyro);
        write_thrust_mon(&mut w, p.thrust_mon);
        write_gimbal_mon(&mut w, p.gimbal_mon);
        write_guidance(&mut w, p.guidance);
        w.write_f64(p.since_gnss);
        w.write_f64(p.since_alt);
        w.write_bool(p.imu_ok);
        w.write_f64(p.last_cycle_start);
        w.write_bool(p.replan_request);
        w.write_bool(p.replan_wide);
        w.write_vec3(p.thrust_dir);
        w.write_f64(p.stuck_thrust_cap);
        w.write_f64(p.blend_start);

        let payload_end = w.pos();
        let payload_len = (payload_end - payload_start) as u32;
        buf[len_pos..len_pos + 4].copy_from_slice(&payload_len.to_le_bytes());

        let checksum = crc32(&buf[..payload_end]);
        buf[payload_end..payload_end + 4].copy_from_slice(&checksum.to_le_bytes());
        payload_end + 4
    }

    /// Restore a `FlightComputer` from a validated checkpoint buffer.
    pub fn restore_checkpoint(cfg: FcConfig, buf: &[u8]) -> Result<Self, CheckpointError> {
        let _seq = validate_checkpoint(buf)?;
        let payload_len = u32::from_le_bytes([buf[16], buf[17], buf[18], buf[19]]) as usize;
        let mut r = Reader::new(&buf[HEADER_SIZE..HEADER_SIZE + payload_len]);

        let tick = r.read_u64()?;
        let mode = u8_to_mode(r.read_u8()?)?;
        let abort_reason = u8_to_abort(r.read_u8()?)?;
        let ekf = read_ekf(&mut r, cfg.ekf)?;
        let mass = r.read_f64()?;
        let thrust_model = r.read_f64()?;
        let last_cmd = ActuatorCmd {
            throttle: r.read_f64()?,
            gimbal: [r.read_f64()?, r.read_f64()?],
            rcs_torque: r.read_vec3()?,
        };
        let last_gyro = r.read_vec3()?;
        let thrust_mon = read_thrust_mon(&mut r)?;
        let gimbal_mon = read_gimbal_mon(&mut r)?;
        let guidance = read_guidance(&mut r)?;
        let since_gnss = r.read_f64()?;
        let since_alt = r.read_f64()?;
        let imu_ok = r.read_bool()?;
        let last_cycle_start = r.read_f64()?;
        let replan_request = r.read_bool()?;
        let replan_wide = r.read_bool()?;
        let thrust_dir = r.read_vec3()?;
        let stuck_thrust_cap = r.read_f64()?;
        let blend_start = r.read_f64()?;

        if r.remaining() != 0 {
            return Err(CheckpointError::BadLength);
        }

        Ok(FlightComputer::from_checkpoint_parts(
            cfg,
            tick,
            mode,
            abort_reason,
            ekf,
            mass,
            thrust_model,
            last_cmd,
            last_gyro,
            thrust_mon,
            gimbal_mon,
            guidance,
            since_gnss,
            since_alt,
            imu_ok,
            last_cycle_start,
            replan_request,
            replan_wide,
            thrust_dir,
            stuck_thrust_cap,
            blend_start,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ekf::NavInit;
    use crate::fc::{GnssMeas, ImuMeas, SensorFrame};
    use math3d::G0;

    fn test_config() -> FcConfig {
        FcConfig {
            dt: 0.01,
            vehicle: crate::config::VehicleModel {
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
            guidance: crate::config::GuidanceConfig::default(),
            control: crate::config::ControlConfig::default(),
            ekf: crate::ekf::EkfConfig::default(),
            fdir: crate::config::FdirConfig::default(),
            abort: crate::config::AbortConfig::default(),
            pad: Vec3::ZERO,
        }
    }

    fn sample_sensor(t: f64) -> SensorFrame {
        SensorFrame {
            imu: Some(ImuMeas {
                accel: Vec3::new(0.1, -0.05, G0 * 1.4),
                gyro: Vec3::new(0.01, -0.01, 0.002),
            }),
            altimeter: Some((500.0 - 20.0 * t).max(10.0)),
            gnss: Some(GnssMeas {
                pos: Vec3::new(
                    20.0 - 0.5 * t,
                    -10.0 + 0.2 * t,
                    (500.0 - 20.0 * t).max(10.0),
                ),
                vel: Vec3::new(-0.5, 0.2, -20.0),
            }),
            magnetometer: Some(Vec3::new(0.0, 0.8, -0.6).normalized_or(Vec3::Y)),
            gimbal: [0.01, -0.005],
            contact: false,
        }
    }

    #[test]
    fn checkpoint_round_trip_is_bit_identical() {
        let cfg = test_config();
        let init = NavInit {
            pos: Vec3::new(20.0, -10.0, 500.0),
            vel: Vec3::new(-0.5, 0.2, -20.0),
            att: Quat::IDENTITY,
            pos_sigma: 1.0,
            vel_sigma: 0.2,
            att_sigma: 0.01,
            gyro_bias_sigma: 0.001,
        };
        let mut fc_orig = FlightComputer::new(cfg, &init, 0.6);
        for k in 0..35 {
            fc_orig.tick(&sample_sensor(k as f64 * cfg.dt));
        }

        let mut buf = [0u8; CHECKPOINT_SIZE];
        let len = fc_orig.save_checkpoint(&mut buf);
        assert!(len > HEADER_SIZE + TRAILER_SIZE && len <= CHECKPOINT_SIZE);
        assert_eq!(validate_checkpoint(&buf[..len]).unwrap(), 35);

        let mut fc_restored = FlightComputer::restore_checkpoint(cfg, &buf[..len]).unwrap();

        // Advance both for 20 more ticks and assert bit-identical outputs.
        for k in 35..55 {
            let s = sample_sensor(k as f64 * cfg.dt);
            let out_a = fc_orig.tick(&s);
            let out_b = fc_restored.tick(&s);
            assert_eq!(out_a, out_b, "mismatch at tick {k}");
        }
    }

    #[test]
    fn checkpoint_rejects_corruption_and_bad_headers() {
        let cfg = test_config();
        let init = NavInit {
            pos: Vec3::new(0.0, 0.0, 500.0),
            vel: Vec3::new(0.0, 0.0, -20.0),
            att: Quat::IDENTITY,
            pos_sigma: 1.0,
            vel_sigma: 0.2,
            att_sigma: 0.01,
            gyro_bias_sigma: 0.001,
        };
        let mut fc = FlightComputer::new(cfg, &init, 0.6);
        fc.tick(&sample_sensor(0.0));
        let mut buf = [0u8; CHECKPOINT_SIZE];
        let len = fc.save_checkpoint(&mut buf);

        // Single bit flip in payload
        let mut flipped = buf;
        flipped[len / 2] ^= 0x04;
        assert!(matches!(
            FlightComputer::restore_checkpoint(cfg, &flipped[..len]),
            Err(CheckpointError::CrcMismatch { .. })
        ));

        // Bad magic
        let mut bad_magic = buf;
        bad_magic[0] = b'X';
        assert_eq!(
            validate_checkpoint(&bad_magic[..len]),
            Err(CheckpointError::BadMagic)
        );

        // Bad version
        let mut bad_ver = buf;
        bad_ver[4] = 99;
        assert_eq!(
            validate_checkpoint(&bad_ver[..len]),
            Err(CheckpointError::UnsupportedVersion(99))
        );

        // Truncated
        assert_eq!(
            validate_checkpoint(&buf[..len - 1]),
            Err(CheckpointError::BadLength)
        );
    }
}

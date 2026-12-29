//! Versioned fixed-size binary link protocol with IEEE 802.3 CRC-32.
//!
//! All multi-byte fields are little-endian. Every frame begins with
//! `magic = b"RFSP"` and `version = 1` and ends with a 4-byte CRC-32 over all
//! preceding bytes.

use flight_computer::{
    crc32, AbortReason, ActuatorCmd, FcOutput, FlightMode, GnssMeas, GuidanceEvent, GuidanceStats,
    GuidanceTelemetry, ImuMeas, NavSolution, SensorFrame,
};
use math3d::{Quat, Vec3};

pub const FRAME_MAGIC: [u8; 4] = *b"RFSP";
pub const FRAME_VERSION: u16 = 1;

pub const KIND_SENSOR: u8 = 1;
pub const KIND_ACTUATOR: u8 = 2;
pub const KIND_SHUTDOWN: u8 = 3;

pub const SENSOR_FRAME_SIZE: usize = 176;
pub const ACTUATOR_FRAME_SIZE: usize = 328;
pub const SHUTDOWN_FRAME_SIZE: usize = 28;

pub mod sensor_flags {
    pub const HAS_IMU: u16 = 1 << 0;
    pub const HAS_ALT: u16 = 1 << 1;
    pub const HAS_GNSS: u16 = 1 << 2;
    pub const HAS_MAG: u16 = 1 << 3;
    pub const CONTACT: u16 = 1 << 4;
    pub const FORCE_ABORT: u16 = 1 << 8;
    pub const INJECT_PANIC: u16 = 1 << 9;
    pub const INJECT_HANG: u16 = 1 << 10;
    pub const INJECT_CORRUPT_CKPT: u16 = 1 << 11;
}

pub mod actuator_flags {
    pub const RESTORED: u32 = 1 << 0;
    pub const CKPT_FALLBACK: u32 = 1 << 1;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodecError {
    BadLength { expected: usize, actual: usize },
    BadMagic,
    UnsupportedVersion(u16),
    UnexpectedKind(u8),
    CrcMismatch { expected: u32, actual: u32 },
    InvalidEnum,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorPacket {
    pub seq: u64,
    pub timestamp_ns: u64,
    pub control_flags: u16,
    pub frame: SensorFrame,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ActuatorPacket {
    pub seq: u64,
    pub timestamp_ns: u64,
    pub fc_tick: u64,
    pub restored_seq: u64,
    pub flags: u32,
    pub output: FcOutput,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ShutdownPacket {
    pub seq: u64,
    pub timestamp_ns: u64,
}

fn put_u16(b: &mut [u8], o: &mut usize, v: u16) {
    b[*o..*o + 2].copy_from_slice(&v.to_le_bytes());
    *o += 2;
}
fn put_u32(b: &mut [u8], o: &mut usize, v: u32) {
    b[*o..*o + 4].copy_from_slice(&v.to_le_bytes());
    *o += 4;
}
fn put_u64(b: &mut [u8], o: &mut usize, v: u64) {
    b[*o..*o + 8].copy_from_slice(&v.to_le_bytes());
    *o += 8;
}
fn put_f64(b: &mut [u8], o: &mut usize, v: f64) {
    b[*o..*o + 8].copy_from_slice(&v.to_le_bytes());
    *o += 8;
}
fn put_vec3(b: &mut [u8], o: &mut usize, v: Vec3) {
    put_f64(b, o, v.x);
    put_f64(b, o, v.y);
    put_f64(b, o, v.z);
}
fn put_quat(b: &mut [u8], o: &mut usize, q: Quat) {
    put_f64(b, o, q.w);
    put_f64(b, o, q.x);
    put_f64(b, o, q.y);
    put_f64(b, o, q.z);
}

fn get_u16(b: &[u8], o: &mut usize) -> u16 {
    let v = u16::from_le_bytes([b[*o], b[*o + 1]]);
    *o += 2;
    v
}
fn get_u32(b: &[u8], o: &mut usize) -> u32 {
    let v = u32::from_le_bytes([b[*o], b[*o + 1], b[*o + 2], b[*o + 3]]);
    *o += 4;
    v
}
fn get_u64(b: &[u8], o: &mut usize) -> u64 {
    let v = u64::from_le_bytes([
        b[*o],
        b[*o + 1],
        b[*o + 2],
        b[*o + 3],
        b[*o + 4],
        b[*o + 5],
        b[*o + 6],
        b[*o + 7],
    ]);
    *o += 8;
    v
}
fn get_f64(b: &[u8], o: &mut usize) -> f64 {
    f64::from_bits(get_u64(b, o))
}
fn get_vec3(b: &[u8], o: &mut usize) -> Vec3 {
    Vec3::new(get_f64(b, o), get_f64(b, o), get_f64(b, o))
}
fn get_quat(b: &[u8], o: &mut usize) -> Quat {
    Quat {
        w: get_f64(b, o),
        x: get_f64(b, o),
        y: get_f64(b, o),
        z: get_f64(b, o),
    }
}

fn verify_envelope(buf: &[u8], expected_len: usize, expected_kind: u8) -> Result<(), CodecError> {
    if buf.len() != expected_len {
        return Err(CodecError::BadLength {
            expected: expected_len,
            actual: buf.len(),
        });
    }
    if buf[0..4] != FRAME_MAGIC {
        return Err(CodecError::BadMagic);
    }
    let ver = u16::from_le_bytes([buf[4], buf[5]]);
    if ver != FRAME_VERSION {
        return Err(CodecError::UnsupportedVersion(ver));
    }
    if buf[6] != expected_kind {
        return Err(CodecError::UnexpectedKind(buf[6]));
    }
    let expected = u32::from_le_bytes([
        buf[expected_len - 4],
        buf[expected_len - 3],
        buf[expected_len - 2],
        buf[expected_len - 1],
    ]);
    let actual = crc32(&buf[..expected_len - 4]);
    if actual != expected {
        return Err(CodecError::CrcMismatch { expected, actual });
    }
    Ok(())
}

/// Peek the frame kind after checking magic and version (does not check CRC).
pub fn peek_kind(buf: &[u8]) -> Result<u8, CodecError> {
    if buf.len() < 8 {
        return Err(CodecError::BadLength {
            expected: 8,
            actual: buf.len(),
        });
    }
    if buf[0..4] != FRAME_MAGIC {
        return Err(CodecError::BadMagic);
    }
    let ver = u16::from_le_bytes([buf[4], buf[5]]);
    if ver != FRAME_VERSION {
        return Err(CodecError::UnsupportedVersion(ver));
    }
    Ok(buf[6])
}

pub fn encode_sensor(pkt: &SensorPacket, out: &mut [u8; SENSOR_FRAME_SIZE]) {
    let mut o = 0usize;
    out[0..4].copy_from_slice(&FRAME_MAGIC);
    o += 4;
    put_u16(out, &mut o, FRAME_VERSION);
    out[o] = KIND_SENSOR;
    out[o + 1] = 0;
    o += 2;
    put_u64(out, &mut o, pkt.seq);
    put_u64(out, &mut o, pkt.timestamp_ns);

    let mut flags = pkt.control_flags & 0xFF00;
    if pkt.frame.imu.is_some() {
        flags |= sensor_flags::HAS_IMU;
    }
    if pkt.frame.altimeter.is_some() {
        flags |= sensor_flags::HAS_ALT;
    }
    if pkt.frame.gnss.is_some() {
        flags |= sensor_flags::HAS_GNSS;
    }
    if pkt.frame.magnetometer.is_some() {
        flags |= sensor_flags::HAS_MAG;
    }
    if pkt.frame.contact {
        flags |= sensor_flags::CONTACT;
    }
    put_u16(out, &mut o, flags);
    put_u16(out, &mut o, 0);

    let imu = pkt.frame.imu.unwrap_or(ImuMeas {
        accel: Vec3::ZERO,
        gyro: Vec3::ZERO,
    });
    put_vec3(out, &mut o, imu.accel);
    put_vec3(out, &mut o, imu.gyro);
    put_f64(out, &mut o, pkt.frame.altimeter.unwrap_or(0.0));
    let gnss = pkt.frame.gnss.unwrap_or(GnssMeas {
        pos: Vec3::ZERO,
        vel: Vec3::ZERO,
    });
    put_vec3(out, &mut o, gnss.pos);
    put_vec3(out, &mut o, gnss.vel);
    put_vec3(out, &mut o, pkt.frame.magnetometer.unwrap_or(Vec3::ZERO));
    put_f64(out, &mut o, pkt.frame.gimbal[0]);
    put_f64(out, &mut o, pkt.frame.gimbal[1]);

    debug_assert_eq!(o, SENSOR_FRAME_SIZE - 4);
    let c = crc32(&out[..o]);
    put_u32(out, &mut o, c);
    debug_assert_eq!(o, SENSOR_FRAME_SIZE);
}

pub fn decode_sensor(buf: &[u8]) -> Result<SensorPacket, CodecError> {
    verify_envelope(buf, SENSOR_FRAME_SIZE, KIND_SENSOR)?;
    let mut o = 8usize;
    let seq = get_u64(buf, &mut o);
    let timestamp_ns = get_u64(buf, &mut o);
    let flags = get_u16(buf, &mut o);
    let _pad = get_u16(buf, &mut o);

    let accel = get_vec3(buf, &mut o);
    let gyro = get_vec3(buf, &mut o);
    let alt = get_f64(buf, &mut o);
    let gnss_pos = get_vec3(buf, &mut o);
    let gnss_vel = get_vec3(buf, &mut o);
    let mag = get_vec3(buf, &mut o);
    let gimbal = [get_f64(buf, &mut o), get_f64(buf, &mut o)];

    Ok(SensorPacket {
        seq,
        timestamp_ns,
        control_flags: flags & 0xFF00,
        frame: SensorFrame {
            imu: (flags & sensor_flags::HAS_IMU != 0).then_some(ImuMeas { accel, gyro }),
            altimeter: (flags & sensor_flags::HAS_ALT != 0).then_some(alt),
            gnss: (flags & sensor_flags::HAS_GNSS != 0).then_some(GnssMeas {
                pos: gnss_pos,
                vel: gnss_vel,
            }),
            magnetometer: (flags & sensor_flags::HAS_MAG != 0).then_some(mag),
            gimbal,
            contact: flags & sensor_flags::CONTACT != 0,
        },
    })
}

fn event_to_u8(e: GuidanceEvent) -> u8 {
    match e {
        GuidanceEvent::Idle => 0,
        GuidanceEvent::Evaluated => 1,
        GuidanceEvent::Adopted => 2,
        GuidanceEvent::Failed => 3,
    }
}

fn u8_to_event(v: u8) -> Result<GuidanceEvent, CodecError> {
    match v {
        0 => Ok(GuidanceEvent::Idle),
        1 => Ok(GuidanceEvent::Evaluated),
        2 => Ok(GuidanceEvent::Adopted),
        3 => Ok(GuidanceEvent::Failed),
        _ => Err(CodecError::InvalidEnum),
    }
}

fn u8_to_mode(v: u8) -> Result<FlightMode, CodecError> {
    match v {
        0 => Ok(FlightMode::PoweredDescent),
        1 => Ok(FlightMode::TerminalDescent),
        2 => Ok(FlightMode::Landed),
        3 => Ok(FlightMode::Abort),
        _ => Err(CodecError::InvalidEnum),
    }
}

fn u8_to_abort(v: u8) -> Result<AbortReason, CodecError> {
    match v {
        0 => Ok(AbortReason::None),
        1 => Ok(AbortReason::NavigationLost),
        2 => Ok(AbortReason::GuidanceFailure),
        3 => Ok(AbortReason::AttitudeExcursion),
        4 => Ok(AbortReason::SupervisorEscalation),
        _ => Err(CodecError::InvalidEnum),
    }
}

pub fn encode_actuator(pkt: &ActuatorPacket, out: &mut [u8; ACTUATOR_FRAME_SIZE]) {
    let mut o = 0usize;
    out[0..4].copy_from_slice(&FRAME_MAGIC);
    o += 4;
    put_u16(out, &mut o, FRAME_VERSION);
    out[o] = KIND_ACTUATOR;
    out[o + 1] = 0;
    o += 2;
    put_u64(out, &mut o, pkt.seq);
    put_u64(out, &mut o, pkt.timestamp_ns);

    let r = &pkt.output;
    put_f64(out, &mut o, r.command.throttle);
    put_f64(out, &mut o, r.command.gimbal[0]);
    put_f64(out, &mut o, r.command.gimbal[1]);
    put_vec3(out, &mut o, r.command.rcs_torque);

    out[o] = r.mode as u8;
    out[o + 1] = r.abort_reason as u8;
    o += 2;
    put_u16(out, &mut o, r.faults);
    put_u32(out, &mut o, pkt.flags);

    put_u64(out, &mut o, pkt.fc_tick);
    put_u64(out, &mut o, pkt.restored_seq);

    put_f64(out, &mut o, r.eta);
    put_vec3(out, &mut o, r.thrust_cmd);
    put_f64(out, &mut o, r.pointing_error);

    put_vec3(out, &mut o, r.nav.pos);
    put_vec3(out, &mut o, r.nav.vel);
    put_quat(out, &mut o, r.nav.att);
    put_vec3(out, &mut o, r.nav.gyro_bias);
    put_f64(out, &mut o, r.nav.mass);
    put_f64(out, &mut o, r.nav.pos_sigma);
    put_f64(out, &mut o, r.nav.vel_sigma);
    put_f64(out, &mut o, r.nav.heading_sigma);

    out[o] = u8::from(r.guidance.has_plan);
    out[o + 1] = event_to_u8(r.guidance.event);
    out[o + 2] = 0;
    out[o + 3] = 0;
    o += 4;
    put_u32(out, &mut o, r.guidance.stats.solves);
    put_u32(out, &mut o, r.guidance.stats.solve_failures);
    put_u32(out, &mut o, r.guidance.stats.infeasible_candidates);
    put_u32(out, &mut o, r.guidance.stats.cycles);
    put_u32(out, &mut o, r.guidance.stats.cycle_failures);
    put_u32(out, &mut o, r.guidance.stats.last_iterations);
    put_f64(out, &mut o, r.guidance.t_go);
    put_f64(out, &mut o, r.guidance.plan_tf);
    put_f64(out, &mut o, r.guidance.plan_fuel);

    debug_assert_eq!(o, ACTUATOR_FRAME_SIZE - 4);
    let c = crc32(&out[..o]);
    put_u32(out, &mut o, c);
    debug_assert_eq!(o, ACTUATOR_FRAME_SIZE);
}

pub fn decode_actuator(buf: &[u8]) -> Result<ActuatorPacket, CodecError> {
    verify_envelope(buf, ACTUATOR_FRAME_SIZE, KIND_ACTUATOR)?;
    let mut o = 8usize;
    let seq = get_u64(buf, &mut o);
    let timestamp_ns = get_u64(buf, &mut o);

    let command = ActuatorCmd {
        throttle: get_f64(buf, &mut o),
        gimbal: [get_f64(buf, &mut o), get_f64(buf, &mut o)],
        rcs_torque: get_vec3(buf, &mut o),
    };
    let mode = u8_to_mode(buf[o])?;
    let abort_reason = u8_to_abort(buf[o + 1])?;
    o += 2;
    let faults = get_u16(buf, &mut o);
    let flags = get_u32(buf, &mut o);

    let fc_tick = get_u64(buf, &mut o);
    let restored_seq = get_u64(buf, &mut o);

    let eta = get_f64(buf, &mut o);
    let thrust_cmd = get_vec3(buf, &mut o);
    let pointing_error = get_f64(buf, &mut o);

    let nav = NavSolution {
        pos: get_vec3(buf, &mut o),
        vel: get_vec3(buf, &mut o),
        att: get_quat(buf, &mut o),
        gyro_bias: get_vec3(buf, &mut o),
        mass: get_f64(buf, &mut o),
        pos_sigma: get_f64(buf, &mut o),
        vel_sigma: get_f64(buf, &mut o),
        heading_sigma: get_f64(buf, &mut o),
    };

    let has_plan = match buf[o] {
        0 => false,
        1 => true,
        _ => return Err(CodecError::InvalidEnum),
    };
    let event = u8_to_event(buf[o + 1])?;
    o += 4;
    let stats = GuidanceStats {
        solves: get_u32(buf, &mut o),
        solve_failures: get_u32(buf, &mut o),
        infeasible_candidates: get_u32(buf, &mut o),
        cycles: get_u32(buf, &mut o),
        cycle_failures: get_u32(buf, &mut o),
        last_iterations: get_u32(buf, &mut o),
        ..GuidanceStats::default()
    };
    let t_go = get_f64(buf, &mut o);
    let plan_tf = get_f64(buf, &mut o);
    let plan_fuel = get_f64(buf, &mut o);

    let time = seq as f64 * 0.01;
    let output = FcOutput {
        time,
        command,
        mode,
        abort_reason,
        nav,
        guidance: GuidanceTelemetry {
            has_plan,
            plan_t0: 0.0,
            plan_tf,
            t_go,
            plan_fuel,
            cycle_active: false,
            event,
            stats,
        },
        faults,
        eta,
        thrust_cmd,
        pointing_error,
    };

    Ok(ActuatorPacket {
        seq,
        timestamp_ns,
        fc_tick,
        restored_seq,
        flags,
        output,
    })
}

pub fn encode_shutdown(pkt: &ShutdownPacket, out: &mut [u8; SHUTDOWN_FRAME_SIZE]) {
    let mut o = 0usize;
    out[0..4].copy_from_slice(&FRAME_MAGIC);
    o += 4;
    put_u16(out, &mut o, FRAME_VERSION);
    out[o] = KIND_SHUTDOWN;
    out[o + 1] = 0;
    o += 2;
    put_u64(out, &mut o, pkt.seq);
    put_u64(out, &mut o, pkt.timestamp_ns);
    debug_assert_eq!(o, SHUTDOWN_FRAME_SIZE - 4);
    let c = crc32(&out[..o]);
    put_u32(out, &mut o, c);
}

pub fn decode_shutdown(buf: &[u8]) -> Result<ShutdownPacket, CodecError> {
    verify_envelope(buf, SHUTDOWN_FRAME_SIZE, KIND_SHUTDOWN)?;
    let mut o = 8usize;
    let seq = get_u64(buf, &mut o);
    let timestamp_ns = get_u64(buf, &mut o);
    Ok(ShutdownPacket { seq, timestamp_ns })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sensor_frame_round_trip_and_crc_rejection() {
        let pkt = SensorPacket {
            seq: 42,
            timestamp_ns: 1_234_567_890,
            control_flags: sensor_flags::FORCE_ABORT,
            frame: SensorFrame {
                imu: Some(ImuMeas {
                    accel: Vec3::new(0.1, -0.2, 12.3),
                    gyro: Vec3::new(0.01, 0.02, -0.03),
                }),
                altimeter: Some(412.5),
                gnss: Some(GnssMeas {
                    pos: Vec3::new(10.0, -5.0, 415.0),
                    vel: Vec3::new(-1.0, 0.5, -18.0),
                }),
                magnetometer: Some(Vec3::new(0.0, 0.8, -0.6)),
                gimbal: [0.02, -0.01],
                contact: true,
            },
        };
        let mut buf = [0u8; SENSOR_FRAME_SIZE];
        encode_sensor(&pkt, &mut buf);
        assert_eq!(decode_sensor(&buf).unwrap(), pkt);

        // Flip every 17th byte and confirm CRC rejects.
        for i in (0..SENSOR_FRAME_SIZE).step_by(17) {
            let mut bad = buf;
            bad[i] ^= 0x01;
            assert!(decode_sensor(&bad).is_err(), "byte {i} flip not rejected");
        }
    }

    #[test]
    fn actuator_and_shutdown_round_trip() {
        let pkt = ActuatorPacket {
            seq: 100,
            timestamp_ns: 9_876_543_210,
            fc_tick: 101,
            restored_seq: 99,
            flags: actuator_flags::RESTORED | actuator_flags::CKPT_FALLBACK,
            output: FcOutput {
                time: 1.0,
                command: ActuatorCmd {
                    throttle: 0.72,
                    gimbal: [0.03, -0.04],
                    rcs_torque: Vec3::new(10.0, -20.0, 5.0),
                },
                mode: FlightMode::TerminalDescent,
                abort_reason: AbortReason::None,
                nav: NavSolution {
                    pos: Vec3::new(1.0, 2.0, 12.0),
                    vel: Vec3::new(0.1, -0.1, -2.5),
                    att: Quat::IDENTITY,
                    gyro_bias: Vec3::new(1e-4, -1e-4, 2e-4),
                    mass: 1620.0,
                    pos_sigma: 0.3,
                    vel_sigma: 0.05,
                    heading_sigma: 0.002,
                },
                guidance: GuidanceTelemetry {
                    has_plan: true,
                    plan_t0: 0.0,
                    plan_tf: 24.5,
                    t_go: 4.2,
                    plan_fuel: 240.0,
                    cycle_active: false,
                    event: GuidanceEvent::Adopted,
                    stats: GuidanceStats {
                        solves: 120,
                        solve_failures: 1,
                        infeasible_candidates: 3,
                        cycles: 12,
                        cycle_failures: 0,
                        last_iterations: 16,
                        ..GuidanceStats::default()
                    },
                },
                faults: 0x0015,
                eta: 0.98,
                thrust_cmd: Vec3::new(100.0, -50.0, 42_000.0),
                pointing_error: 0.008,
            },
        };
        let mut buf = [0u8; ACTUATOR_FRAME_SIZE];
        encode_actuator(&pkt, &mut buf);
        assert_eq!(decode_actuator(&buf).unwrap(), pkt);

        let mut bad = buf;
        bad[100] ^= 0x80;
        assert!(matches!(
            decode_actuator(&bad),
            Err(CodecError::CrcMismatch { .. })
        ));

        let sd = ShutdownPacket {
            seq: 555,
            timestamp_ns: 12345,
        };
        let mut sbuf = [0u8; SHUTDOWN_FRAME_SIZE];
        encode_shutdown(&sd, &mut sbuf);
        assert_eq!(decode_shutdown(&sbuf).unwrap(), sd);
    }
}

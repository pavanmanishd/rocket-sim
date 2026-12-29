//! Loading and validating sim-runner output, and reducing it to the compact
//! columnar document the page renders.

use serde::Serialize;
use serde_json::Value;
use std::fs;
use std::path::Path;

pub const MODES: [&str; 4] = ["powered_descent", "terminal_descent", "landed", "abort"];

#[derive(Debug, Default, Serialize)]
pub struct Series {
    pub t: Vec<f64>,
    pub px: Vec<f64>,
    pub py: Vec<f64>,
    pub pz: Vec<f64>,
    pub ex: Vec<f64>,
    pub ey: Vec<f64>,
    pub ez: Vec<f64>,
    pub qw: Vec<f64>,
    pub qx: Vec<f64>,
    pub qy: Vec<f64>,
    pub qz: Vec<f64>,
    pub vz: Vec<f64>,
    pub vh: Vec<f64>,
    pub alt: Vec<f64>,
    pub throttle: Vec<f64>,
    pub thrust: Vec<f64>,
    pub gx_cmd: Vec<f64>,
    pub gy_cmd: Vec<f64>,
    pub gx: Vec<f64>,
    pub gy: Vec<f64>,
    pub prop: Vec<f64>,
    pub eta: Vec<f64>,
    pub t_go: Vec<f64>,
    pub mode: Vec<u8>,
    pub faults: Vec<u16>,
    /// Slosh-mass displacement, body x/y, cm.
    pub slosh_x: Vec<f64>,
    pub slosh_y: Vec<f64>,
    /// Actual RCS torque, body axes, N m.
    pub rcs_x: Vec<f64>,
    pub rcs_y: Vec<f64>,
    pub rcs_z: Vec<f64>,
    /// EKF heading standard deviation, deg.
    pub heading_sigma: Vec<f64>,
    /// Aerodynamic torque magnitude about the CoM, N m.
    pub aero_torque: Vec<f64>,
    /// Rigid CoM station above the gear plane, m.
    pub com: Vec<f64>,
}

#[derive(Debug, Serialize)]
pub struct PlanTrack {
    pub t: f64,
    pub tf: f64,
    pub pos: Vec<[f64; 3]>,
}

#[derive(Debug, Serialize)]
pub struct TimelineEvent {
    pub t: f64,
    pub kind: String,
    pub label: String,
}

#[derive(Debug, Serialize)]
pub struct Dispersion {
    pub source: String,
    pub runs: u64,
    pub summary: Value,
    pub criteria: Value,
    /// [x, y, success (0/1), fault class index]
    pub points: Vec<[f64; 4]>,
    pub fault_classes: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct Document {
    pub source: String,
    pub meta: Value,
    pub summary: Value,
    pub modes: Vec<&'static str>,
    pub fault_names: Vec<String>,
    pub series: Series,
    pub plans: Vec<PlanTrack>,
    pub events: Vec<TimelineEvent>,
    pub dispersion: Option<Dispersion>,
}

fn round(x: f64, scale: f64) -> f64 {
    (x * scale).round() / scale
}

fn num(v: &Value, path: &str, line: usize) -> Result<f64, String> {
    v.pointer(path)
        .and_then(Value::as_f64)
        .ok_or_else(|| format!("line {line}: missing or non-numeric {path}"))
}

fn vec3(v: &Value, path: &str, line: usize) -> Result<[f64; 3], String> {
    let a = v
        .pointer(path)
        .and_then(Value::as_array)
        .filter(|a| a.len() == 3)
        .ok_or_else(|| format!("line {line}: {path} must be a 3-vector"))?;
    let mut out = [0.0; 3];
    for (o, x) in out.iter_mut().zip(a) {
        *o = x
            .as_f64()
            .ok_or_else(|| format!("line {line}: {path} has a non-number"))?;
    }
    Ok(out)
}

/// Parse and validate a flight telemetry JSON-lines file.
pub fn load_flight(path: &Path) -> Result<Document, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    parse_flight(&text, &path.display().to_string())
}

pub fn parse_flight(text: &str, source: &str) -> Result<Document, String> {
    let mut meta = None;
    let mut summary = Value::Null;
    let mut s = Series::default();
    let mut plans = Vec::new();
    let mut events = Vec::new();
    let mut fault_names: Vec<String> = Vec::new();
    for (i, raw) in text.lines().enumerate() {
        let line = i + 1;
        if raw.trim().is_empty() {
            continue;
        }
        let v: Value =
            serde_json::from_str(raw).map_err(|e| format!("line {line}: invalid JSON: {e}"))?;
        match v.get("type").and_then(Value::as_str) {
            Some("meta") => {
                if line != 1 {
                    return Err(format!("line {line}: meta record must be the first line"));
                }
                let version = v.get("schema_version").and_then(Value::as_u64);
                if version != Some(2) {
                    return Err(format!(
                        "unsupported schema_version {version:?} (expected 2)"
                    ));
                }
                meta = Some(v);
            }
            Some("tick") => {
                if meta.is_none() {
                    return Err("first line must be the meta record".into());
                }
                let t = num(&v, "/t", line)?;
                if let Some(&prev) = s.t.last() {
                    if t <= prev {
                        return Err(format!("line {line}: time {t} not after {prev}"));
                    }
                }
                let p = vec3(&v, "/truth/pos", line)?;
                let e = vec3(&v, "/est/pos", line)?;
                let vel = vec3(&v, "/truth/vel", line)?;
                let q = v
                    .pointer("/truth/quat")
                    .and_then(Value::as_array)
                    .filter(|a| a.len() == 4)
                    .ok_or_else(|| format!("line {line}: /truth/quat must have 4 components"))?;
                let q: Vec<f64> = q.iter().map(|x| x.as_f64().unwrap_or(f64::NAN)).collect();
                let qn = q.iter().map(|x| x * x).sum::<f64>().sqrt();
                if (qn - 1.0).abs() > 1e-6 {
                    return Err(format!("line {line}: attitude quaternion norm {qn}"));
                }
                let mode_name = v.get("mode").and_then(Value::as_str).unwrap_or("");
                let mode = MODES
                    .iter()
                    .position(|m| *m == mode_name)
                    .ok_or_else(|| format!("line {line}: unknown mode '{mode_name}'"))?;
                let faults = v
                    .get("faults")
                    .and_then(Value::as_u64)
                    .ok_or_else(|| format!("line {line}: missing faults"))?
                    as u16;
                if let Some(names) = v.get("fault_names").and_then(Value::as_array) {
                    for n in names.iter().filter_map(Value::as_str) {
                        if !fault_names.iter().any(|f| f == n) {
                            fault_names.push(n.to_string());
                        }
                    }
                }
                let gcmd = v.pointer("/cmd/gimbal").and_then(Value::as_array);
                let gact = v.pointer("/act/gimbal").and_then(Value::as_array);
                let g = |a: Option<&Vec<Value>>, k: usize| -> Result<f64, String> {
                    a.and_then(|a| a.get(k))
                        .and_then(Value::as_f64)
                        .ok_or_else(|| format!("line {line}: gimbal angles missing"))
                };
                s.t.push(round(t, 1e4));
                s.px.push(round(p[0], 1e3));
                s.py.push(round(p[1], 1e3));
                s.pz.push(round(p[2], 1e3));
                s.ex.push(round(e[0], 1e3));
                s.ey.push(round(e[1], 1e3));
                s.ez.push(round(e[2], 1e3));
                s.qw.push(round(q[0], 1e6));
                s.qx.push(round(q[1], 1e6));
                s.qy.push(round(q[2], 1e6));
                s.qz.push(round(q[3], 1e6));
                s.vz.push(round(vel[2], 1e3));
                s.vh.push(round((vel[0] * vel[0] + vel[1] * vel[1]).sqrt(), 1e3));
                s.alt.push(round(num(&v, "/truth/gear_alt", line)?, 1e3));
                s.throttle.push(round(num(&v, "/cmd/throttle", line)?, 1e4));
                s.thrust.push(round(num(&v, "/act/thrust", line)?, 1.0));
                s.gx_cmd.push(round(g(gcmd, 0)?.to_degrees(), 1e4));
                s.gy_cmd.push(round(g(gcmd, 1)?.to_degrees(), 1e4));
                s.gx.push(round(g(gact, 0)?.to_degrees(), 1e4));
                s.gy.push(round(g(gact, 1)?.to_degrees(), 1e4));
                s.prop.push(round(num(&v, "/truth/prop", line)?, 1e2));
                s.eta.push(round(num(&v, "/eta", line)?, 1e4));
                s.t_go.push(round(num(&v, "/guidance/t_go", line)?, 1e3));
                s.mode.push(mode as u8);
                s.faults.push(faults);
                let arr = |path: &str, k: usize| -> Result<f64, String> {
                    v.pointer(path)
                        .and_then(Value::as_array)
                        .and_then(|a| a.get(k))
                        .and_then(Value::as_f64)
                        .ok_or_else(|| format!("line {line}: missing {path}[{k}]"))
                };
                s.slosh_x
                    .push(round(100.0 * arr("/truth/slosh/disp", 0)?, 1e3));
                s.slosh_y
                    .push(round(100.0 * arr("/truth/slosh/disp", 1)?, 1e3));
                s.rcs_x.push(round(arr("/act/rcs", 0)?, 10.0));
                s.rcs_y.push(round(arr("/act/rcs", 1)?, 10.0));
                s.rcs_z.push(round(arr("/act/rcs", 2)?, 10.0));
                s.heading_sigma.push(round(
                    num(&v, "/est/heading_sigma", line)?.to_degrees(),
                    1e4,
                ));
                let at = |k| arr("/truth/aero_torque", k);
                let tau = (at(0)?.powi(2) + at(1)?.powi(2) + at(2)?.powi(2)).sqrt();
                s.aero_torque.push(round(tau, 1.0));
                s.com.push(round(num(&v, "/truth/com_station", line)?, 1e4));
            }
            Some("plan") => {
                let pos = v
                    .get("pos")
                    .and_then(Value::as_array)
                    .ok_or_else(|| format!("line {line}: plan without pos"))?;
                let pts: Vec<[f64; 3]> = pos
                    .iter()
                    .filter_map(|p| {
                        let a = p.as_array()?;
                        Some([
                            round(a.first()?.as_f64()?, 1e2),
                            round(a.get(1)?.as_f64()?, 1e2),
                            round(a.get(2)?.as_f64()?, 1e2),
                        ])
                    })
                    .collect();
                if pts.len() != pos.len() || pts.is_empty() {
                    return Err(format!("line {line}: malformed plan positions"));
                }
                plans.push(PlanTrack {
                    t: num(&v, "/t", line)?,
                    tf: num(&v, "/tf", line)?,
                    pos: pts,
                });
            }
            Some("event") => {
                let t = num(&v, "/t", line)?;
                let kind = v
                    .get("kind")
                    .and_then(Value::as_str)
                    .unwrap_or("event")
                    .to_string();
                let label = v
                    .get("label")
                    .and_then(Value::as_str)
                    .unwrap_or(&kind)
                    .to_string();
                events.push(TimelineEvent {
                    t: round(t, 1e4),
                    kind,
                    label,
                });
            }
            Some("summary") => summary = v,
            Some(other) => return Err(format!("line {line}: unknown record type '{other}'")),
            None => return Err(format!("line {line}: record without a type")),
        }
    }
    let meta = meta.ok_or("empty telemetry: no meta record")?;
    if s.t.len() < 2 {
        return Err("telemetry has fewer than two tick records".into());
    }
    // Canonical fault order from the sim-runner schema, then any extras.
    let mut names: Vec<String> = [
        "thrust_derated",
        "gimbal_stuck_x",
        "gimbal_stuck_y",
        "gnss_stale",
        "altimeter_stale",
        "imu_dropout",
        "nav_degraded",
        "guidance_fallback",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect();
    for f in fault_names {
        if !names.contains(&f) {
            names.push(f);
        }
    }
    Ok(Document {
        source: source.to_string(),
        meta,
        summary,
        modes: MODES.to_vec(),
        fault_names: names,
        series: s,
        plans,
        events,
        dispersion: None,
    })
}

/// Parse and validate a sim-runner `monte_carlo.json` report.
pub fn load_dispersion(path: &Path) -> Result<Dispersion, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    parse_dispersion(&text, &path.display().to_string())
}

pub fn parse_dispersion(text: &str, source: &str) -> Result<Dispersion, String> {
    let v: Value =
        serde_json::from_str(text).map_err(|e| format!("{source}: invalid JSON: {e}"))?;
    let summary = v
        .get("summary")
        .cloned()
        .ok_or("dispersion: missing summary")?;
    let runs = v
        .get("runs")
        .and_then(Value::as_array)
        .ok_or("dispersion: missing runs array")?;
    for key in ["ellipse95", "miss", "success_rate"] {
        if summary.get(key).is_none() {
            return Err(format!("dispersion: summary lacks {key}"));
        }
    }
    let classes = ["none", "thrust_derate", "stuck_gimbal", "sensor_dropout"];
    let mut points = Vec::new();
    for (i, r) in runs.iter().enumerate() {
        if r.get("landed").and_then(Value::as_bool) != Some(true) {
            continue;
        }
        let p = r
            .get("touchdown_pos")
            .and_then(Value::as_array)
            .ok_or_else(|| format!("dispersion run {i}: missing touchdown_pos"))?;
        let x = p.first().and_then(Value::as_f64);
        let y = p.get(1).and_then(Value::as_f64);
        let (Some(x), Some(y)) = (x, y) else {
            return Err(format!("dispersion run {i}: non-numeric touchdown_pos"));
        };
        let ok = r.get("success").and_then(Value::as_bool).unwrap_or(false);
        let fault = r.get("fault").and_then(Value::as_str).unwrap_or("none");
        let fi = classes.iter().position(|c| *c == fault).unwrap_or(0);
        points.push([round(x, 1e3), round(y, 1e3), ok as u8 as f64, fi as f64]);
    }
    Ok(Dispersion {
        source: source.to_string(),
        runs: runs.len() as u64,
        summary,
        criteria: v.get("criteria").cloned().unwrap_or(Value::Null),
        points,
        fault_classes: classes.iter().map(|s| s.to_string()).collect(),
    })
}

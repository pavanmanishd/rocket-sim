//! Replay viewer for sim-runner flight telemetry and Monte Carlo dispersion
//! results. The binary validates the inputs, builds a single self-contained
//! HTML page (no network assets) and serves it on localhost.

pub mod data;
pub mod page;
pub mod serve;

use std::path::Path;

/// Load, validate and render. Returns the page and a one-line description.
pub fn build(flight: &Path, dispersion: Option<&Path>) -> Result<(String, String), String> {
    let mut doc = data::load_flight(flight)?;
    if let Some(d) = dispersion {
        doc.dispersion = Some(data::load_dispersion(d)?);
    }
    let html = page::render(&doc)?;
    for id in page::REQUIRED_IDS {
        if !html.contains(&format!("id=\"{id}\"")) {
            return Err(format!("rendered page lacks element #{id}"));
        }
    }
    let s = &doc.series;
    let n = s.t.len();
    let mut desc = format!(
        "{} ticks over {:.2} s, {} plans, final mode {}, start altitude {:.1} m",
        n,
        s.t[n - 1] - s.t[0],
        doc.plans.len(),
        doc.modes[s.mode[n - 1] as usize],
        s.pz[0]
    );
    if let Some(d) = &doc.dispersion {
        desc.push_str(&format!(
            "; dispersion: {} runs, {} touchdown points",
            d.runs,
            d.points.len()
        ));
    }
    Ok((html, desc))
}

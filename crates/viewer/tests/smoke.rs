//! End-to-end: real sim-runner output loads, validates and renders.

use sim_runner::monte_carlo::{campaign, McConfig};
use sim_runner::{run, FaultKind, Scenario};
use viewer::{data, page};

#[test]
fn renders_recorded_flight_and_dispersion() {
    let mut log = Vec::new();
    run(
        &Scenario::nominal_with_fault(5, FaultKind::ThrustDerate),
        Some(&mut log),
    );
    let text = String::from_utf8(log).unwrap();
    let mut doc = data::parse_flight(&text, "flight.jsonl").expect("flight log parses");
    assert!(doc.series.t.len() > 1000);
    assert!(!doc.plans.is_empty());
    assert_eq!(
        doc.modes[*doc.series.mode.last().unwrap() as usize],
        "landed"
    );
    assert!(
        doc.series.faults.iter().any(|f| f & 1 != 0),
        "derate flag visible in series"
    );
    assert!(
        doc.series.slosh_x.iter().any(|x| x.abs() > 0.01),
        "slosh visible in series"
    );
    assert_eq!(doc.series.rcs_y.len(), doc.series.t.len());

    let report = campaign(McConfig {
        runs: 4,
        seed: 3,
        threads: 2,
    });
    let json = serde_json::to_string(&report).unwrap();
    let disp = data::parse_dispersion(&json, "monte_carlo.json").expect("report parses");
    assert_eq!(disp.runs, 4);
    assert_eq!(disp.points.len(), report.summary.landed);
    doc.dispersion = Some(disp);

    let html = page::render(&doc).unwrap();
    for id in page::REQUIRED_IDS {
        assert!(html.contains(&format!("id=\"{id}\"")), "missing #{id}");
    }
    assert!(!html.contains("__DATA__") && !html.contains("/*__SCRIPT__*/"));
    // Payload cannot close the script element early.
    let script = &html[html.find("const DATA =").unwrap()..];
    let payload_end = script.find("\n").unwrap();
    assert!(!script[..payload_end].contains("</"));
}

#[test]
fn rejects_malformed_logs() {
    let meta = r#"{"type":"meta","schema_version":2,"pad":[0,0,0],"vehicle":{}}"#;
    assert!(data::parse_flight("", "x").is_err());
    assert!(
        data::parse_flight(r#"{"type":"meta","schema_version":1}"#, "x")
            .unwrap_err()
            .contains("schema_version")
    );
    let tick = |t: f64| {
        format!(
            r#"{{"type":"tick","t":{t},"mode":"powered_descent","truth":{{"pos":[0,0,10],"vel":[0,0,-1],"quat":[1,0,0,0],"prop":1,"gear_alt":6,"com_station":3.6,"aero_torque":[0,0,0],"slosh":{{"disp":[0,0]}}}},"est":{{"pos":[0,0,10],"heading_sigma":0.01}},"cmd":{{"throttle":0.5,"gimbal":[0,0]}},"act":{{"thrust":1,"gimbal":[0,0],"rcs":[0,0,0]}},"guidance":{{"t_go":1}},"faults":0,"eta":1}}"#
        )
    };
    let ok = format!("{meta}\n{}\n{}\n", tick(0.0), tick(0.01));
    assert!(data::parse_flight(&ok, "x").is_ok());
    let backwards = format!("{meta}\n{}\n{}\n", tick(0.01), tick(0.0));
    assert!(data::parse_flight(&backwards, "x")
        .unwrap_err()
        .contains("not after"));
    let bad_quat = ok.replacen("[1,0,0,0]", "[2,0,0,0]", 1);
    assert!(data::parse_flight(&bad_quat, "x")
        .unwrap_err()
        .contains("quaternion"));
    assert!(data::parse_dispersion("{}", "x").is_err());
}

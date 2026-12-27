//! `viewer FLIGHT.jsonl [--dispersion monte_carlo.json] [--port N] [--export page.html] [--check]`

use std::path::PathBuf;
use std::process::ExitCode;

const USAGE: &str = "usage: viewer FLIGHT.jsonl [--dispersion MONTE_CARLO.json] [--port N] [--export PAGE.html] [--check]

  --dispersion  Monte Carlo report from `sim-runner monte-carlo` (touchdown cloud, ellipse, CEP)
  --port        local port to serve on (default 8787)
  --export      write the self-contained page to a file
  --check       validate inputs, build the page and exit without serving";

struct Opts {
    flight: PathBuf,
    dispersion: Option<PathBuf>,
    port: u16,
    export: Option<PathBuf>,
    check: bool,
}

fn parse() -> Result<Opts, String> {
    let mut flight = None;
    let mut dispersion = None;
    let mut port = 8787;
    let mut export = None;
    let mut check = false;
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        match a.as_str() {
            "--dispersion" => {
                dispersion = Some(PathBuf::from(it.next().ok_or("--dispersion needs a path")?))
            }
            "--port" => {
                let v = it.next().ok_or("--port needs a number")?;
                port = v.parse().map_err(|_| format!("invalid port {v}"))?;
            }
            "--export" => export = Some(PathBuf::from(it.next().ok_or("--export needs a path")?)),
            "--check" | "--smoke" => check = true,
            "-h" | "--help" => return Err(USAGE.into()),
            s if s.starts_with("--") => return Err(format!("unknown option {s}\n{USAGE}")),
            s => {
                if flight.replace(PathBuf::from(s)).is_some() {
                    return Err(format!("only one flight log can be given\n{USAGE}"));
                }
            }
        }
    }
    Ok(Opts {
        flight: flight.ok_or(USAGE)?,
        dispersion,
        port,
        export,
        check,
    })
}

fn run() -> Result<(), String> {
    let o = parse()?;
    let (html, desc) = viewer::build(&o.flight, o.dispersion.as_deref())?;
    println!("viewer: {} -> {desc}", o.flight.display());
    if let Some(path) = &o.export {
        std::fs::write(path, &html).map_err(|e| format!("write {}: {e}", path.display()))?;
        println!("viewer: wrote {} ({} bytes)", path.display(), html.len());
    }
    if o.check {
        println!("viewer: check passed (page {} bytes)", html.len());
        return Ok(());
    }
    viewer::serve::serve(html, o.port)
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

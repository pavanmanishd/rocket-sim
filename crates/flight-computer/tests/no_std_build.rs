//! Builds the flight computer into a `#![no_std]` cdylib for
//! wasm32-unknown-unknown. The check crate supplies its own panic handler, so
//! the link fails if any crate in the flight-computer graph depends on std.

use std::path::Path;
use std::process::Command;

#[test]
fn flight_computer_links_without_std() {
    let manifest = Path::new(env!("CARGO_MANIFEST_DIR")).join("nostd-check/Cargo.toml");
    let target_dir = Path::new(env!("CARGO_TARGET_TMPDIR")).join("nostd-check");
    let cargo = std::env::var("CARGO").unwrap_or_else(|_| "cargo".into());
    let out = Command::new(cargo)
        .args([
            "build",
            "--offline",
            "--release",
            "--target",
            "wasm32-unknown-unknown",
            "--manifest-path",
        ])
        .arg(&manifest)
        .arg("--target-dir")
        .arg(&target_dir)
        .env_remove("RUSTFLAGS")
        .output()
        .expect("run cargo");
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        out.status.success(),
        "no_std build failed (is the wasm32-unknown-unknown target installed?):\n{stderr}"
    );
    let wasm = target_dir.join("wasm32-unknown-unknown/release/flight_computer_nostd_check.wasm");
    assert!(wasm.exists(), "missing {}", wasm.display());
}

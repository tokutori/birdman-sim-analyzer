//! End-to-end smoke tests for the analyzer. They run without TORICA data:
//! the comparison test feeds the binary a synthetic stand-in log (same
//! columns, invented values) in a temporary directory outside the repo, and
//! checks that the full pipeline produces the chart, the metrics table and
//! the per-flight CSVs.

use std::path::PathBuf;
use std::process::Command;

fn binary() -> Command {
    Command::new(env!("CARGO_BIN_EXE_birdman-sim-analyzer"))
}

fn temp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "birdman-sim-analyzer-{name}-{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

/// Writes a synthetic flight log with the same columns as TORICA's
/// formatted log. Values are invented: a dip after exit, a steady glide
/// near 9.8 m/s, water contact at about 58 s.
fn write_synthetic_log(data_dir: &std::path::Path) {
    let log_dir = data_dir
        .join("25th_Analysis")
        .join("getWindVector")
        .join("src");
    std::fs::create_dir_all(&log_dir).expect("create log dir");
    let mut text = String::from(
        "FlightTime,true_alt,data_air_sdp_airspeed_ms,data_main_gps_latitude_deg,data_main_gps_longitude_deg\n",
    );
    let mut lat = 35.0_f64;
    for step in 0..=1044 {
        let t = step as f64 * 58.0 / 1044.0;
        let altitude = if t < 3.7 {
            13.0
        } else {
            let aligned = t - 3.7;
            let dip = -5.5 * (-aligned / 1.8).exp() * (1.0 - (-aligned / 6.0).exp()).max(0.0);
            (11.9 + dip - 0.245 * aligned).max(0.0)
        };
        let airspeed = if t < 3.7 {
            7.6
        } else {
            9.8 - 2.2 * (-(t - 3.7) / 2.5).exp()
        };
        lat += 9.0 * (58.0 / 1044.0) / 111_000.0;
        text.push_str(&format!(
            "{t:.3},{altitude:.3},{airspeed:.3},{lat:.7},135.0\n"
        ));
        if altitude <= 0.0 && t > 3.7 {
            break;
        }
    }
    std::fs::write(log_dir.join("2025FlightLog.csv"), text).expect("write synthetic log");
}

#[test]
fn comparison_runs_end_to_end() {
    let data_dir = temp_dir("data");
    let out_dir = temp_dir("out");
    write_synthetic_log(&data_dir);
    let output = binary()
        .arg("--data-dir")
        .arg(&data_dir)
        .arg("--out-dir")
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "comparison failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("Flight time"),
        "metrics table missing: {stdout}"
    );
    for name in [
        "flight-log-comparison-auto.png",
        "metrics.md",
        "sim-auto-best-glide.csv",
        "sim-auto-trim.csv",
    ] {
        let path = out_dir.join(name);
        assert!(path.exists(), "missing output {name}");
        assert!(
            std::fs::metadata(&path).expect("stat output").len() > 0,
            "empty output {name}"
        );
    }
    let sim_csv = std::fs::read_to_string(out_dir.join("sim-auto-best-glide.csv"))
        .expect("read simulated CSV");
    assert!(sim_csv.lines().count() > 1000, "simulated flight too short");
}

#[test]
fn hands_off_and_cg_only_runs_are_fixed_as_advertised() {
    let data_dir = temp_dir("data-x");
    let out_dir = temp_dir("out-x");
    write_synthetic_log(&data_dir);
    let output = binary()
        .arg("--data-dir")
        .arg(&data_dir)
        .arg("--out-dir")
        .arg(&out_dir)
        .arg("--hands-off")
        .arg("--cg-only")
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "extended comparison failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let metrics = std::fs::read_to_string(out_dir.join("metrics.md")).expect("read metrics");
    assert!(
        metrics.contains("Hands-off and CG-only runs"),
        "transient section missing: {metrics}"
    );
    let chart = out_dir.join("ryukai-control-modes.png");
    assert!(chart.exists(), "missing control-mode chart");
    assert!(
        std::fs::metadata(&chart).expect("stat chart").len() > 0,
        "empty control-mode chart"
    );
    // Hands-off: the pilot position and both incidences never move.
    for (name, pilot) in [
        ("sim-hands-off-best-glide.csv", "-0.0529"),
        ("sim-hands-off-trim.csv", "-0.0113"),
    ] {
        let csv = std::fs::read_to_string(out_dir.join(name)).expect("read hands-off CSV");
        for line in csv.lines().skip(1) {
            let fields: Vec<&str> = line.split(',').collect();
            assert_eq!(fields[6], pilot, "{name}: pilot moved in {line}");
            assert_eq!(fields[7], "0.00", "{name}: elevator moved in {line}");
            assert_eq!(fields[8], "0.00", "{name}: rudder moved in {line}");
        }
    }
    // CG-only: the tail stays fixed while the pilot position moves.
    let csv = std::fs::read_to_string(out_dir.join("sim-cg-only.csv")).expect("read cg-only CSV");
    let mut pilot_values = std::collections::HashSet::new();
    for line in csv.lines().skip(1) {
        let fields: Vec<&str> = line.split(',').collect();
        pilot_values.insert(fields[6].to_string());
        assert_eq!(fields[7], "0.00", "cg-only: elevator moved in {line}");
        assert_eq!(fields[8], "0.00", "cg-only: rudder moved in {line}");
    }
    assert!(
        pilot_values.len() > 10,
        "cg-only: pilot position never moved"
    );
}

#[test]
fn second_test_runs_end_to_end() {
    // The second-test mode consumes a generic aligned log (the form the
    // Ray extraction script produces) and must produce the simulated
    // CSVs, the marked metrics section and the overlay chart.
    let out_dir = temp_dir("out-ray");
    let log_path = out_dir.join("aligned.csv");
    let mut text = String::from("t_s,altitude_m,airspeed_mps,distance_m\n");
    for step in 0..=800 {
        let t = step as f64 * 0.05;
        let dip = -5.0 * (-t / 1.8).exp() * (1.0 - (-t / 6.0).exp()).max(0.0);
        let altitude = (12.57 + dip - 0.17 * t).max(0.0);
        let airspeed = 8.3 - 1.2 * (-t / 2.5).exp();
        text.push_str(&format!(
            "{t:.2},{altitude:.3},{airspeed:.3},{:.1}\n",
            8.3 * t
        ));
    }
    std::fs::write(&log_path, text).expect("write aligned log");
    let output = binary()
        .arg("--log-file")
        .arg(&log_path)
        .arg("--out-dir")
        .arg(&out_dir)
        .arg("--also-target-speed")
        .arg("9.25")
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "second test failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let metrics = std::fs::read_to_string(out_dir.join("metrics.md")).expect("read metrics");
    assert!(
        metrics.contains("Second test: 24th-generation Ray flight"),
        "second-test section missing: {metrics}"
    );
    for name in [
        "sim-cg-only-logfile.csv",
        "sim-cg-only-logfile-alt.csv",
        "ray-comparison.png",
    ] {
        let path = out_dir.join(name);
        assert!(path.exists(), "missing output {name}");
        assert!(
            std::fs::metadata(&path).expect("stat output").len() > 0,
            "empty output {name}"
        );
    }
}

#[test]
fn probe_reports_document_trim_values() {
    // The probe solves trims through the physics crate's generic solver on
    // the analyzer's reconstruction of the bundled aircraft. The 10.6 m/s
    // solution must reproduce the game document's verified trim
    // (alpha 0.008289 rad, pilot position -0.011293 m).
    let output = binary().arg("--probe").output().expect("probe runs");
    assert!(output.status.success(), "probe failed: {output:?}");
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("trim @ 10.60 m/s: alpha +0.0083 rad"),
        "unexpected trim output: {stdout}"
    );
    assert!(
        stdout.contains("pilot -0.0113 m"),
        "unexpected trim output: {stdout}"
    );
}

#[test]
fn comparison_fails_cleanly_without_data() {
    // With an empty data dir the tool must stop with the fetch guidance,
    // not panic.
    let dir = temp_dir("empty");
    let output = binary()
        .arg("--data-dir")
        .arg(&dir)
        .output()
        .expect("binary runs");
    assert!(!output.status.success());
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains("fetch-torica-data"),
        "missing fetch guidance: {stderr}"
    );
}

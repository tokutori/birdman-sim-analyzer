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
fn log_file_mode_runs_end_to_end_without_flight_specific_text() {
    // The log-file mode consumes a generic aligned log and must
    // produce the simulated CSVs, the marked metrics section and
    // the overlay chart, without attaching any specific flight's
    // history or a causal verdict to it.
    let out_dir = temp_dir("out-logfile");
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
        "log-file mode failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let metrics = std::fs::read_to_string(out_dir.join("metrics.md")).expect("read metrics");
    assert!(
        metrics.contains("Log-file comparison"),
        "log-file section missing: {metrics}"
    );
    assert!(
        !metrics.contains("Ray") && !metrics.contains("systematic"),
        "flight-specific or causal text leaked into generic section: {metrics}"
    );
    assert!(
        metrics.contains("Provenance:"),
        "provenance missing: {metrics}"
    );
    for name in [
        "sim-cg-only-logfile.csv",
        "sim-cg-only-logfile-alt.csv",
        "logfile-comparison.png",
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

#[test]
fn custom_exit_with_headwind_runs() {
    // A CG-only flight from a specified exit state in a uniform
    // headwind: airspeed 8.0 m/s, altitude 11.0 m, pitch -5 deg,
    // headwind 2 m/s (initial ground speed 6 m/s). No measured data.
    let out_dir = temp_dir("out-custom");
    let output = binary()
        .arg("--custom-exit")
        .arg("--exit-speed")
        .arg("8.0")
        .arg("--exit-altitude")
        .arg("11.0")
        .arg("--exit-pitch-deg")
        .arg("-5")
        .arg("--headwind")
        .arg("2")
        .arg("--out-dir")
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "custom exit failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("initial ground speed 6.00 m/s"),
        "ground speed missing: {stdout}"
    );
    assert!(
        stdout.contains("distance: displacement"),
        "distance missing: {stdout}"
    );
    let csv =
        std::fs::read_to_string(out_dir.join("sim-cg-only-custom.csv")).expect("read custom CSV");
    let mut lines = csv.lines();
    let header = lines.next().expect("header");
    assert!(
        header.ends_with(
            "pilot_velocity_mps,track_length_m,projected_distance_m,alpha_hat_deg,e_alpha_deg"
        ),
        "header: {header}"
    );
    // First sample: the exit state itself (airspeed 8.0, altitude 11.0,
    // pitch -5 deg, alpha -5 deg with horizontal velocity).
    let first: Vec<f64> = lines
        .next()
        .expect("first sample")
        .split(',')
        .map(|field| field.parse().expect("numeric field"))
        .collect();
    assert!((first[1] - 11.0).abs() < 0.01, "altitude: {first:?}");
    assert!((first[2] - 8.0).abs() < 0.01, "airspeed: {first:?}");
    assert!((first[3] + 5.0).abs() < 0.01, "pitch: {first:?}");
    assert!((first[9] + 5.0).abs() < 0.01, "alpha: {first:?}");
    assert!(first[10] > 0.0, "drag: {first:?}");
    assert!(first[11] > 0.0, "induced drag: {first:?}");
    assert!(first[12] > 0.0, "profile drag: {first:?}");
    assert!(csv.lines().count() > 1000, "custom flight too short");
}

#[test]
fn custom_exit_legacy_pi_variant_runs() {
    // The preserved pre-improvement PI controller, selectable for
    // same-model comparison: from the Ryukai exit state (the custom-exit
    // defaults) in CG-only mode it reproduces the original figures
    // (387.4 m, cruise airspeed std-dev 0.355 m/s), where the default
    // state-feedback law reaches 491.2 m.
    let out_dir = temp_dir("out-legacy-pi");
    let output = binary()
        .arg("--custom-exit")
        .arg("--controller")
        .arg("legacy-pi")
        .arg("--out-dir")
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "legacy-pi custom exit failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("controller legacy-pi"),
        "controller variant missing: {stdout}"
    );
    assert!(
        stdout.contains("distance: displacement 387.4 m"),
        "legacy-pi distance not reproduced: {stdout}"
    );
}

#[test]
fn custom_exit_sf_v1_revision_reproduces_initial_law() {
    // The initial state-feedback revision (linear flare from 1.85 m,
    // no wind correction), selectable by name for same-model
    // comparison: under the custom exit condition it reproduces the
    // original 360.7 m, where the current revision reaches 369.2 m.
    let out_dir = temp_dir("out-sf-v1");
    let output = binary()
        .arg("--custom-exit")
        .arg("--exit-speed")
        .arg("8.0")
        .arg("--exit-altitude")
        .arg("11.0")
        .arg("--exit-pitch-deg")
        .arg("-5")
        .arg("--headwind")
        .arg("2")
        .arg("--controller")
        .arg("sf-v1-initial")
        .arg("--out-dir")
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "sf-v1 custom exit failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("controller sf-v1-initial"),
        "controller revision missing: {stdout}"
    );
    assert!(
        stdout.contains("distance: displacement 360.7 m"),
        "sf-v1 distance not reproduced: {stdout}"
    );
}

#[test]
fn custom_exit_sf_v4_revision_runs() {
    // The current state-feedback revision (exponential-flare sink
    // command with sink-rate damping, guard release and launch
    // overshoot suppression): under the custom exit condition it
    // reaches 369.2 m, against 366.3 m for sf-v3.
    let out_dir = temp_dir("out-sf-v4");
    let output = binary()
        .arg("--custom-exit")
        .arg("--exit-speed")
        .arg("8.0")
        .arg("--exit-altitude")
        .arg("11.0")
        .arg("--exit-pitch-deg")
        .arg("-5")
        .arg("--headwind")
        .arg("2")
        .arg("--controller")
        .arg("sf-v4-exponential-flare")
        .arg("--out-dir")
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "sf-v4 custom exit failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("controller sf-v4-exponential-flare"),
        "controller revision missing: {stdout}"
    );
    assert!(
        stdout.contains("distance: displacement 369.2 m"),
        "sf-v4 distance not reproduced: {stdout}"
    );
}

#[test]
fn custom_exit_hands_off_runs_fixed_at_exit_trim() {
    // Hands-off under the custom exit condition: no control at all,
    // with the pilot position fixed at the exit-speed trim the
    // controlled revisions start from (same initial state, so the
    // comparison differs only by the absence of control).
    let out_dir = temp_dir("out-hands-off-custom");
    let output = binary()
        .arg("--custom-exit")
        .arg("--hands-off")
        .arg("--exit-speed")
        .arg("8.0")
        .arg("--exit-altitude")
        .arg("11.0")
        .arg("--exit-pitch-deg")
        .arg("-5")
        .arg("--headwind")
        .arg("2")
        .arg("--out-dir")
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "hands-off custom exit failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("hands-off (pilot and tail fixed at exit trim)"),
        "hands-off label missing: {stdout}"
    );
    let csv = std::fs::read_to_string(out_dir.join("sim-hands-off-custom.csv"))
        .expect("read hands-off custom CSV");
    let header: Vec<&str> = csv.lines().next().expect("header").split(',').collect();
    let pilot_col = header
        .iter()
        .position(|name| *name == "pilot_position_m")
        .expect("pilot_position_m column");
    let positions: Vec<&str> = csv
        .lines()
        .skip(1)
        .filter_map(|line| line.split(',').nth(pilot_col))
        .collect();
    assert!(positions.len() > 1000, "hands-off flight too short");
    assert!(
        positions.iter().all(|position| *position == positions[0]),
        "pilot position moved under hands-off: {:?}",
        &positions[..positions.len().min(5)]
    );
}

#[test]
fn custom_exit_sf_v5_revision_runs() {
    // The transient-smoothing revision: flare sink command capped
    // at the entry sink rate (no entry dive) and a 0.3 s launch
    // speed ramp (no launch overshoot). Under the custom exit
    // condition it reaches 369.1 m, 0.1 m behind sf-v4 — the
    // smoothing trades a little distance for clean transients.
    let out_dir = temp_dir("out-sf-v5");
    let output = binary()
        .arg("--custom-exit")
        .arg("--exit-speed")
        .arg("8.0")
        .arg("--exit-altitude")
        .arg("11.0")
        .arg("--exit-pitch-deg")
        .arg("-5")
        .arg("--headwind")
        .arg("2")
        .arg("--controller")
        .arg("sf-v5-transient-smoothing")
        .arg("--out-dir")
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "sf-v5 custom exit failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("controller sf-v5-transient-smoothing"),
        "controller revision missing: {stdout}"
    );
    assert!(
        stdout.contains("distance: displacement 369.1 m"),
        "sf-v5 distance not reproduced: {stdout}"
    );
}

#[test]
fn custom_exit_elevator_only_division_runs() {
    // Elevator-only division: pilot fixed at the exit trim, the
    // whole sf-v5 law allocated to the elevator at the tuned
    // equivalent gain 0.90 rad/m. Custom exit 372.6 m — ahead of
    // the CG-only sf-v5 (369.1 m) under this condition.
    let out_dir = temp_dir("out-elevator-only");
    let output = binary()
        .arg("--custom-exit")
        .arg("--exit-speed")
        .arg("8.0")
        .arg("--exit-altitude")
        .arg("11.0")
        .arg("--exit-pitch-deg")
        .arg("-5")
        .arg("--headwind")
        .arg("2")
        .arg("--controller")
        .arg("elevator-only")
        .arg("--out-dir")
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "elevator-only custom exit failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("distance: displacement 372.6 m"),
        "elevator-only distance not reproduced: {stdout}"
    );
    assert!(
        stdout.contains("elevator-only, controller elevator-only"),
        "division label missing from custom-exit log: {stdout}"
    );
    let csv = std::fs::read_to_string(out_dir.join("sim-elevator-only-custom.csv"))
        .expect("read elevator-only CSV");
    let header: Vec<&str> = csv.lines().next().expect("header").split(',').collect();
    let pilot_col = header
        .iter()
        .position(|name| *name == "pilot_position_m")
        .expect("pilot_position_m column");
    let positions: Vec<&str> = csv
        .lines()
        .skip(1)
        .filter_map(|line| line.split(',').nth(pilot_col))
        .collect();
    assert!(
        positions.iter().all(|position| *position == positions[0]),
        "pilot position moved under elevator-only"
    );
}

#[test]
fn custom_exit_combined_division_runs() {
    // Combined division: trim feedforward and proportional speed
    // term on the CG, 15% of the damping terms on the elevator.
    // Custom exit 368.9 m, just behind CG-only sf-v5 (369.1 m).
    let out_dir = temp_dir("out-combined");
    let output = binary()
        .arg("--custom-exit")
        .arg("--exit-speed")
        .arg("8.0")
        .arg("--exit-altitude")
        .arg("11.0")
        .arg("--exit-pitch-deg")
        .arg("-5")
        .arg("--headwind")
        .arg("2")
        .arg("--controller")
        .arg("cg-plus-elevator")
        .arg("--out-dir")
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "combined custom exit failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("distance: displacement 369.0 m"),
        "combined distance not reproduced: {stdout}"
    );
    assert!(
        stdout.contains("CG+elevator combined, controller cg-plus-elevator"),
        "division label missing from custom-exit log: {stdout}"
    );
}

#[test]
fn custom_exit_realworld_ideal_reproduces_elevator_only() {
    // The ideal-observation real-world preset is a pass-through:
    // it must reproduce the established elevator-only distance
    // exactly, proving the constraint layers are inert when off.
    let out_dir = temp_dir("out-realworld-ideal");
    let output = binary()
        .args([
            "--custom-exit",
            "--exit-speed",
            "8.0",
            "--exit-altitude",
            "11.0",
            "--exit-pitch-deg",
            "-5",
            "--headwind",
            "2",
            "--controller",
            "elevator-only",
            "--realworld",
            "ideal",
            "--out-dir",
        ])
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "realworld ideal failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("distance: displacement 372.6 m"),
        "ideal preset did not reproduce elevator-only: {stdout}"
    );
}

#[test]
fn custom_exit_realworld_stage2_runs() {
    // Stage 2 (servo + trim drag + fixed-point sensor
    // installation + observation errors + estimator with
    // vertical-wind alpha correction + sampling/delay),
    // deterministic seed 1: 332.7 m. (344.4 m before the
    // 2026-12-13 sensor fixes: the headwind estimate now
    // differences the current pitot against the delayed
    // GNSS component instead of delaying the difference,
    // the IMU point force carries the moving-CG transport
    // terms, and trim-drag reconstruction preserves the
    // pilot demand / stop latch; see
    // docs/realworld-model.md.)
    let out_dir = temp_dir("out-realworld-stage2");
    let output = binary()
        .args([
            "--custom-exit",
            "--exit-speed",
            "8.0",
            "--exit-altitude",
            "11.0",
            "--exit-pitch-deg",
            "-5",
            "--headwind",
            "2",
            "--controller",
            "elevator-only",
            "--realworld",
            "stage2",
            "--out-dir",
        ])
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "realworld stage2 failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("distance: displacement 332.7 m"),
        "stage2 distance not reproduced: {stdout}"
    );
}

#[test]
fn monte_carlo_realworld_runs() {
    // Small Monte Carlo (stage-3 draws) smoke run: statistics and
    // the per-run CSV are produced.
    let out_dir = temp_dir("out-monte-carlo");
    let output = binary()
        .args([
            "--custom-exit",
            "--exit-speed",
            "8.0",
            "--exit-altitude",
            "11.0",
            "--exit-pitch-deg",
            "-5",
            "--headwind",
            "2",
            "--controller",
            "elevator-only",
            "--monte-carlo",
            "3",
            "--out-dir",
        ])
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "monte carlo failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("monte carlo: 3 runs"),
        "monte carlo summary missing: {stdout}"
    );
    assert!(
        out_dir.join("monte-carlo-elevator-only.csv").exists(),
        "monte carlo CSV missing"
    );
}

#[test]
fn cli_rejects_silent_misparses() {
    // Missing values, unparsable numbers and mode-mismatched options
    // must error instead of silently falling back to defaults.
    for args in [
        vec!["--custom-exit", "--exit-speed"],
        vec!["--custom-exit", "--exit-speed", "fast"],
        vec!["--custom-exit", "--headwind", "nan"],
        vec!["--data-dir"],
        vec!["--log-file"],
        vec!["--probe", "--cg-only"],
        vec!["--monte-carlo", "3"],
        vec!["--custom-exit", "--hands-off", "--controller", "legacy-pi"],
        vec!["--custom-exit", "--cg-only"],
        vec!["--headwind", "2"],
        // Division controllers outside --custom-exit: the comparison
        // and log-file modes fly fixed Auto/CgOnly modes whose runner
        // discards the elevator channel, so these must error instead
        // of silently flying hands-off under the division label.
        vec!["--controller", "elevator-only"],
        vec!["--controller", "cg-plus-elevator", "--cg-only"],
        vec!["--log-file", "x.csv", "--controller", "elevator-only"],
    ] {
        let output = binary().args(&args).output().expect("binary runs");
        assert!(
            !output.status.success(),
            "args {args:?} unexpectedly succeeded: {}",
            String::from_utf8_lossy(&output.stdout)
        );
    }
}

#[test]
fn monte_carlo_inherits_base_tuning_and_lhs_runs() {
    // --rw-* tuning and --rw-seed must reach the Monte Carlo draws
    // (they were silently ignored), and the Latin-hypercube option
    // must run.
    let out_dir = temp_dir("out-monte-carlo-lhs");
    let output = binary()
        .args([
            "--custom-exit",
            "--exit-speed",
            "8.0",
            "--exit-altitude",
            "11.0",
            "--exit-pitch-deg",
            "-5",
            "--headwind",
            "2",
            "--controller",
            "elevator-only",
            "--realworld",
            "stage3",
            "--rw-gain-scale",
            "0.8",
            "--rw-seed",
            "42",
            "--monte-carlo",
            "3",
            "--monte-carlo-lhs",
            "--out-dir",
        ])
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "monte carlo lhs failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("latin hypercube") && stdout.contains("base gain_scale 0.80"),
        "monte carlo did not inherit base tuning: {stdout}"
    );
    assert!(
        stdout.contains("seed_base 42"),
        "monte carlo did not inherit seed: {stdout}"
    );
}

#[test]
fn error_sensitivity_runs() {
    // One-at-a-time +/-1/2 sigma error sensitivity against the
    // design-exact benchmark; the table and CSV are produced.
    let out_dir = temp_dir("out-error-sensitivity");
    let output = binary()
        .args([
            "--custom-exit",
            "--exit-speed",
            "8.0",
            "--exit-altitude",
            "11.0",
            "--exit-pitch-deg",
            "-5",
            "--headwind",
            "2",
            "--controller",
            "elevator-only",
            "--error-sensitivity",
            "--out-dir",
        ])
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "error sensitivity failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("benchmark (design-exact)")
            && stdout.contains("tail_incidence")
            && stdout.contains("profile_drag"),
        "error sensitivity table missing: {stdout}"
    );
    assert!(
        out_dir.join("error-sensitivity-elevator-only.csv").exists(),
        "error sensitivity CSV missing"
    );
}

#[test]
fn custom_exit_new_controller_family_runs() {
    // The 2026-12-12 controller family, custom exit condition:
    // cascade elevator autopilot (ideal 348.2 m; stage2 with its
    // default vertical-fusion estimator 345.7 m, with a far
    // better Monte Carlo tail than the allocated law), ideal-tuned ceiling baseline (373.9 m), human-
    // constrained CG (276.3 m) and fully separated combined
    // (365.7 m; guard reads direct alpha under ideal observation).
    for (controller, extra, expected) in [
        (
            "elevator-autopilot",
            vec![],
            "distance: displacement 348.2 m",
        ),
        (
            "elevator-autopilot",
            vec!["--realworld", "stage2"],
            "distance: displacement 345.7 m",
        ),
        (
            "elevator-ideal-tuned",
            vec![],
            "distance: displacement 373.9 m",
        ),
        ("cg-human", vec![], "distance: displacement 276.3 m"),
        ("cg-human-tuned", vec![], "distance: displacement 296.7 m"),
        (
            "combined-separated",
            vec![],
            "distance: displacement 365.7 m",
        ),
    ] {
        let out_dir = temp_dir(&format!("out-{controller}-{}", extra.len()));
        let output = binary()
            .args([
                "--custom-exit",
                "--exit-speed",
                "8.0",
                "--exit-altitude",
                "11.0",
                "--exit-pitch-deg",
                "-5",
                "--headwind",
                "2",
                "--controller",
                controller,
            ])
            .args(&extra)
            .arg("--out-dir")
            .arg(&out_dir)
            .output()
            .expect("binary runs");
        assert!(
            output.status.success(),
            "{controller} {extra:?} failed: {}",
            String::from_utf8_lossy(&output.stderr)
        );
        let stdout = String::from_utf8_lossy(&output.stdout);
        assert!(
            stdout.contains(expected),
            "{controller} {extra:?}: expected {expected} in {stdout}"
        );
    }
}

#[test]
fn division_mask_constrains_any_law() {
    // Division = actuator mask + observation spec only: the
    // cascade autopilot under the CG-only mask cannot move the
    // elevator, so it flies the hands-off trajectory (its CG
    // demand is the fixed pilot position), and the sf-v5 law
    // under the combined mask is the former auto mode.
    let out_dir = temp_dir("out-mask-orthogonal");
    let output = binary()
        .args([
            "--custom-exit",
            "--exit-speed",
            "8.0",
            "--exit-altitude",
            "11.0",
            "--exit-pitch-deg",
            "-5",
            "--headwind",
            "2",
            "--division",
            "cg-only",
            "--controller",
            "elevator-autopilot",
            "--out-dir",
        ])
        .arg(&out_dir)
        .output()
        .expect("binary runs");
    assert!(
        output.status.success(),
        "masked autopilot failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("distance: displacement 294.2 m"),
        "autopilot under CG-only mask should equal hands-off: {stdout}"
    );
    let csv = std::fs::read_to_string(out_dir.join("sim-elevator-autopilot-custom.csv"))
        .expect("read masked autopilot CSV");
    for line in csv.lines().skip(1) {
        let fields: Vec<&str> = line.split(',').collect();
        assert_eq!(fields[7], "0.00", "elevator moved under CG-only mask");
        assert_eq!(fields[8], "0.00", "rudder moved under CG-only mask");
    }
}

//! Result reporting: provenance recording, per-flight CSV
//! writing and the Markdown tables/sections of `metrics.md`.
//! This module formats computed values; the factual summary
//! sentences that read those values back live in
//! [`crate::interpretation`], and causal interpretation is
//! deliberately not generated anywhere (see
//! [`crate::interpretation`]).

use std::error::Error;

use crate::analysis::damped_oscillation::{DampedOscillationFit, MIN_DETECTED_AMPLITUDE_MPS};
use crate::analysis::metrics::{
    FlightMetrics, HorizontalDistance, OscillationEstimate, TransientAnalysis,
};
use crate::sim::{ExitState, FlightRun};

/// Physics dependency pin recorded with every result so a number
/// can be traced to the model that produced it. Read from
/// Cargo.lock at compile time so the record cannot drift from
/// the dependency actually built.
pub(crate) fn physics_pin() -> (String, String) {
    let lock = include_str!("../Cargo.lock");
    let mut in_physics = false;
    let (mut version, mut rev) = (String::new(), String::new());
    for line in lock.lines() {
        if line == "[[package]]" {
            in_physics = false;
        } else if line == "name = \"birdman-sim-physics\"" {
            in_physics = true;
        } else if in_physics {
            if let Some(value) = line.strip_prefix("version = \"") {
                version = value.trim_end_matches('"').to_string();
            } else if let Some((_, value)) = line.split_once("#") {
                rev = value.trim_end_matches('"').to_string();
            }
        }
    }
    (rev, version)
}

/// FNV-1a 64-bit hash of a file's bytes, hex. Identifies the exact
/// measured-data input without copying TORICA data into this repo.
pub(crate) fn file_hash(path: &std::path::Path) -> String {
    match std::fs::read(path) {
        Ok(bytes) => {
            let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
            for byte in &bytes {
                hash ^= u64::from(*byte);
                hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
            }
            format!("fnv1a64:{hash:016x} ({} bytes)", bytes.len())
        }
        Err(_) => "unavailable".to_string(),
    }
}

/// Analyzer commit of the checkout this binary was built
/// from (the manifest directory, not the caller's working
/// directory — running from another repo must not record
/// that repo's HEAD), with `-dirty` appended when the tree
/// has uncommitted changes, or "unknown" outside a git
/// checkout.
pub(crate) fn analyzer_commit() -> String {
    let manifest_dir = env!("CARGO_MANIFEST_DIR");
    let head = std::process::Command::new("git")
        .args(["-C", manifest_dir, "rev-parse", "HEAD"])
        .output();
    let commit = match head {
        Ok(output) if output.status.success() => {
            String::from_utf8_lossy(&output.stdout).trim().to_string()
        }
        _ => return "unknown".to_string(),
    };
    let dirty = std::process::Command::new("git")
        .args(["-C", manifest_dir, "status", "--porcelain"])
        .output()
        .is_ok_and(|output| output.status.success() && !output.stdout.is_empty());
    if dirty {
        format!("{commit}-dirty")
    } else {
        commit
    }
}

/// Experiment provenance block recorded with generated results:
/// analyzer commit, physics pin and model version, measured-data
/// identity, CLI arguments and seed. Interpretation is kept out;
/// this is identification only.
pub(crate) fn provenance(input: Option<&std::path::Path>, seed: Option<String>) -> String {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (physics_rev, physics_crate_version) = physics_pin();
    let mut text = format!(
        "Provenance: analyzer commit {}; physics rev {} (crate {}, PHYSICS_MODEL_VERSION {}); CLI args: {}",
        analyzer_commit(),
        physics_rev,
        physics_crate_version,
        birdman_sim_physics::PHYSICS_MODEL_VERSION,
        if args.is_empty() {
            "(none)".to_string()
        } else {
            args.join(" ")
        },
    );
    if let Some(path) = input {
        text.push_str(&format!(
            "; measured input {} {}",
            path.display(),
            file_hash(path)
        ));
    }
    if let Some(seed) = seed {
        text.push_str(&format!("; {seed}"));
    }
    text
}

pub(crate) const LOG_SECTION_START: &str = "<!-- log-file-section:start -->";
pub(crate) const LOG_SECTION_END: &str = "<!-- log-file-section:end -->";
/// Markers of the pre-generic section; recognized so re-runs
/// replace it instead of leaving a stale flight-specific block.
pub(crate) const LEGACY_RAY_SECTION_START: &str = "<!-- ray-second-test:start -->";
pub(crate) const LEGACY_RAY_SECTION_END: &str = "<!-- ray-second-test:end -->";

/// Replaces the marked log-file section inside `existing`, or appends it.
pub(crate) fn merge_marked_section(existing: &str, section: &str) -> String {
    let bounds = existing
        .find(LOG_SECTION_START)
        .zip(existing.find(LOG_SECTION_END))
        .map(|(start, end)| (start, end + LOG_SECTION_END.len()))
        .or_else(|| {
            existing
                .find(LEGACY_RAY_SECTION_START)
                .zip(existing.find(LEGACY_RAY_SECTION_END))
                .map(|(start, end)| (start, end + LEGACY_RAY_SECTION_END.len()))
        });
    if let Some((start, end)) = bounds {
        let mut merged = String::from(&existing[..start]);
        merged.push_str(section);
        merged.push_str(&existing[end..]);
        merged
    } else if existing.is_empty() {
        format!("# Flight-log comparison metrics (t = 0 at platform exit)\n\n{section}")
    } else {
        format!("{}\n{section}", existing.trim_end())
    }
}

/// Distance cell under one definition; "n/a" when the source does
/// not carry that definition (never substituted by another one).
pub(crate) fn distance_cell(
    distance: Option<HorizontalDistance>,
    pick: fn(&HorizontalDistance) -> Option<f64>,
) -> String {
    distance
        .and_then(|d| pick(&d))
        .map_or("n/a".into(), |d| format!("{d:.2} m"))
}

/// One damped-fit table cell, reported alongside the phugoid
/// detector rows on the same window: the fitted value when
/// the amplitude clears the shared detection floor, otherwise
/// the same non-detection wording the detector uses (never a
/// spurious period from a negligible amplitude).
fn damped_cell(row: &TransientRow, pick: impl Fn(&DampedOscillationFit) -> String) -> String {
    match row.transient.damped_fit {
        Some(fit) if fit.amplitude_mps >= MIN_DETECTED_AMPLITUDE_MPS => pick(&fit),
        Some(_) => "below threshold".to_string(),
        None => "insufficient data".to_string(),
    }
}

/// The generic log-file section of metrics.md: computed values and
/// their differences only. Causal interpretation is deliberately
/// not generated here: with different pilot input history, initial
/// angular velocity, wind, sensor response and airframe, an output
/// difference does not identify a model error on its own.
pub(crate) fn log_section(
    rows: &[TransientRow],
    exit: ExitState,
    input_description: &str,
    log_file: &std::path::Path,
) -> String {
    let fmt = |value: f64, unit: &str| {
        if value.is_nan() {
            "n/a".to_string()
        } else {
            format!("{value:.2} {unit}")
        }
    };
    let opt = |value: Option<f64>, unit: &str| value.map_or("n/a".into(), |v| fmt(v, unit));
    let mut section = String::new();
    section.push_str(LOG_SECTION_START);
    section.push_str(&format!(
        "\n## Log-file comparison: measured log vs CG-only simulation\n\n\
         Exit state: airspeed {:.2} m/s, altitude {:.2} m, pitch {:+.1} deg \
         (velocity horizontal). Measured log input: {input_description}.\n\n\
         {}\n\n",
        exit.airspeed_mps,
        exit.altitude_m,
        exit.pitch_rad.to_degrees(),
        provenance(Some(log_file), None),
    ));
    section.push_str("| Metric |");
    for row in rows {
        section.push_str(&format!(" {} |", row.label));
    }
    section.push_str("\n|---|");
    for _ in rows {
        section.push_str("---|");
    }
    section.push('\n');
    let line = |name: &str, pick: &dyn Fn(&TransientRow) -> String, section: &mut String| {
        let mut row = format!("| {name} |");
        for item in rows {
            row.push_str(&format!(" {} |", pick(item)));
        }
        row.push('\n');
        section.push_str(&row);
    };
    line(
        "Flight time",
        &|r| fmt(r.metrics.flight_time_s, "s"),
        &mut section,
    );
    line(
        "Distance, displacement",
        &|r| distance_cell(r.metrics.distance, |d| d.displacement_m),
        &mut section,
    );
    line(
        "Distance, track length",
        &|r| distance_cell(r.metrics.distance, |d| d.track_length_m),
        &mut section,
    );
    line(
        "Distance, projected",
        &|r| distance_cell(r.metrics.distance, |d| d.projected_m),
        &mut section,
    );
    line(
        "Exit altitude",
        &|r| fmt(r.metrics.exit_altitude_m, "m"),
        &mut section,
    );
    line(
        "Transient altitude loss (first 8 s)",
        &|r| fmt(r.metrics.dip_depth_m, "m"),
        &mut section,
    );
    line(
        "Dip minimum at",
        &|r| fmt(r.metrics.dip_time_s, "s"),
        &mut section,
    );
    line(
        "Recovery (+1.0 m above dip min)",
        &|r| {
            r.metrics
                .recovery_time_s
                .map_or("none".into(), |t| fmt(t, "s"))
        },
        &mut section,
    );
    line(
        "Altitude at 7.3 s",
        &|r| opt(r.transient.altitude_at_7_3_m, "m"),
        &mut section,
    );
    line(
        "Gain above dip min by 7.3 s",
        &|r| opt(r.transient.gain_above_min_by_7_3_m, "m"),
        &mut section,
    );
    line(
        "Phugoid period (5-30 s)",
        &|r| match r.transient.phugoid {
            OscillationEstimate::Detected { period_s, .. } => opt(period_s, "s"),
            other => other.label().into(),
        },
        &mut section,
    );
    line(
        "Phugoid amplitude (5-30 s)",
        &|r| match r.transient.phugoid {
            OscillationEstimate::Detected { amplitude_mps, .. } => fmt(amplitude_mps, "m/s"),
            other => other.label().into(),
        },
        &mut section,
    );
    line(
        "Damped-fit period (5-30 s)",
        &|r| damped_cell(r, |fit| fmt(fit.period_s, "s")),
        &mut section,
    );
    line(
        "Damped-fit amplitude (5-30 s)",
        &|r| damped_cell(r, |fit| fmt(fit.amplitude_mps, "m/s")),
        &mut section,
    );
    line(
        "Damped-fit decay lambda (5-30 s)",
        &|r| damped_cell(r, |fit| format!("{:.3} 1/s", fit.decay_per_s)),
        &mut section,
    );
    line(
        "Steady speed 10-30 s",
        &|r| opt(r.metrics.steady_speed_mps, "m/s"),
        &mut section,
    );
    line(
        "Steady sink 10-30 s",
        &|r| opt(r.metrics.steady_sink_mps, "m/s"),
        &mut section,
    );
    line(
        "Steady energy-height decay 10-30 s",
        &|r| opt(r.metrics.steady_energy_decay_mps, "m/s"),
        &mut section,
    );
    line(
        "Float duration < 1.5 m",
        &|r| fmt(r.metrics.float_duration_s, "s"),
        &mut section,
    );
    line(
        "Float sink",
        &|r| opt(r.metrics.float_sink_mps, "m/s"),
        &mut section,
    );
    line(
        "Float energy-height decay",
        &|r| opt(r.metrics.float_energy_decay_mps, "m/s"),
        &mut section,
    );
    section.push_str(&crate::interpretation::dip_difference_note(
        rows[0].metrics.dip_depth_m,
        rows[1].metrics.dip_depth_m,
    ));
    section.push_str(LOG_SECTION_END);
    section.push('\n');
    section
}

pub(crate) fn write_sim_csv(path: &std::path::Path, run: &FlightRun) -> Result<(), Box<dyn Error>> {
    let mut text = String::from(
        "t_s,altitude_m,airspeed_mps,pitch_deg,sink_mps,distance_m,pilot_position_m,elevator_deg,rudder_deg,alpha_deg,drag_n,induced_drag_n,profile_drag_n,pitch_rate_deg_s,pilot_velocity_mps,track_length_m,projected_distance_m,alpha_hat_deg,e_alpha_deg\n",
    );
    for sample in &run.samples {
        text.push_str(&format!(
            "{:.2},{:.3},{:.3},{:.2},{:.3},{:.1},{:.4},{:.2},{:.2},{:.3},{:.2},{:.2},{:.2},{:.4},{:.4},{:.1},{:.1},{:.3},{:.3}\n",
            sample.t_s,
            sample.altitude_m,
            sample.airspeed_mps,
            sample.pitch_deg,
            sample.sink_mps,
            sample.distance_m,
            sample.pilot_position_m,
            sample.elevator_deg,
            sample.rudder_deg,
            sample.alpha_deg,
            sample.drag_n,
            sample.induced_drag_n,
            sample.profile_drag_n,
            sample.pitch_rate_deg_s,
            sample.pilot_velocity_mps,
            sample.track_length_m,
            sample.projected_distance_m,
            sample.alpha_hat_deg,
            sample.e_alpha_deg,
        ));
    }
    std::fs::write(path, text)?;
    Ok(())
}

pub(crate) fn metrics_table(rows: &[(&str, FlightMetrics)]) -> String {
    let fmt = |value: f64, unit: &str| {
        if value.is_nan() {
            "n/a".to_string()
        } else {
            format!("{value:.2} {unit}")
        }
    };
    let mut table = String::from(
        "# Flight-log comparison metrics (t = 0 at platform exit)\n\n\
         Definitions: see `src/analysis/metrics.rs`. Altitude references differ \
         by series (measured: onboard estimate; simulated: composite CG). \
         Distance is reported under three independent definitions \
         (displacement, cumulative track length, projection on the initial \
         flight direction); compare only like with like.\n\n\
         | Metric |",
    );
    for (label, _) in rows {
        table.push_str(&format!(" {label} |"));
    }
    table.push_str("\n|---|---|---|---|\n");
    let line = |name: &str, pick: &dyn Fn(&FlightMetrics) -> String, table: &mut String| {
        let mut row = format!("| {name} |");
        for (_, metrics) in rows {
            row.push_str(&format!(" {} |", pick(metrics)));
        }
        row.push('\n');
        table.push_str(&row);
    };
    line("Flight time", &|m| fmt(m.flight_time_s, "s"), &mut table);
    line(
        "Distance, displacement",
        &|m| distance_cell(m.distance, |d| d.displacement_m),
        &mut table,
    );
    line(
        "Distance, track length",
        &|m| distance_cell(m.distance, |d| d.track_length_m),
        &mut table,
    );
    line(
        "Distance, projected",
        &|m| distance_cell(m.distance, |d| d.projected_m),
        &mut table,
    );
    line(
        "Exit altitude",
        &|m| fmt(m.exit_altitude_m, "m"),
        &mut table,
    );
    line(
        "Transient altitude loss (first 8 s)",
        &|m| fmt(m.dip_depth_m, "m"),
        &mut table,
    );
    line("Dip minimum at", &|m| fmt(m.dip_time_s, "s"), &mut table);
    line(
        "Recovery (+1.0 m above dip min)",
        &|m| m.recovery_time_s.map_or("n/a".into(), |t| fmt(t, "s")),
        &mut table,
    );
    line(
        "Steady speed 10-30 s",
        &|m| m.steady_speed_mps.map_or("n/a".into(), |v| fmt(v, "m/s")),
        &mut table,
    );
    line(
        "Steady sink 10-30 s",
        &|m| m.steady_sink_mps.map_or("n/a".into(), |v| fmt(v, "m/s")),
        &mut table,
    );
    line(
        "Steady energy-height decay 10-30 s",
        &|m| {
            m.steady_energy_decay_mps
                .map_or("n/a".into(), |v| fmt(v, "m/s"))
        },
        &mut table,
    );
    line(
        "Float duration < 1.5 m",
        &|m| fmt(m.float_duration_s, "s"),
        &mut table,
    );
    line(
        "Float sink",
        &|m| m.float_sink_mps.map_or("n/a".into(), |v| fmt(v, "m/s")),
        &mut table,
    );
    line(
        "Float energy-height decay",
        &|m| {
            m.float_energy_decay_mps
                .map_or("n/a".into(), |v| fmt(v, "m/s"))
        },
        &mut table,
    );
    table
}

/// One series of the hands-off / CG-only transient comparison.
pub(crate) struct TransientRow<'a> {
    pub(crate) label: &'a str,
    pub(crate) metrics: FlightMetrics,
    pub(crate) transient: TransientAnalysis,
}

/// Appended metrics section: the dip-and-recovery and phugoid comparison
/// across the measured flight, the auto-controlled runs and the extra
/// configurations (hands-off fixings, CG-only control), ending with a
/// factual summary generated from the computed values. Causal
/// interpretation is not generated (see the summary note).
pub(crate) fn transient_section(rows: &[TransientRow]) -> String {
    let fmt = |value: f64, unit: &str| {
        if value.is_nan() {
            "n/a".to_string()
        } else {
            format!("{value:.2} {unit}")
        }
    };
    let opt =
        |value: Option<f64>, unit: &str| value.map_or("none detected".into(), |v| fmt(v, unit));
    let mut section = String::from(
        "\n## Hands-off and CG-only runs: is the missing dip-and-recovery controller suppression?\n\n\
         Same exit state and definitions as above. The hands-off runs fix the pilot \
         position and the tail incidence at the trim solution of the named speed \
         (trim incidence is neutral: the static polar is defined at zero incidence) \
         and make no control update after t = 0. The CG-only run keeps the auto \
         controller's CG state-feedback law and distance speed schedule but fixes \
         the tail at the trim \
         incidence and the rudder at neutral, mirroring the real aircraft's \
         weight-shift-only pitch control. Phugoid figures come from the detrended \
         airspeed in [5, 30] s (see `src/analysis/metrics.rs`).\n\n",
    );
    section.push_str("| Metric |");
    for row in rows {
        section.push_str(&format!(" {} |", row.label));
    }
    section.push_str("\n|---|");
    for _ in rows {
        section.push_str("---|");
    }
    section.push('\n');
    let line = |name: &str, pick: &dyn Fn(&TransientRow) -> String, section: &mut String| {
        let mut row = format!("| {name} |");
        for item in rows {
            row.push_str(&format!(" {} |", pick(item)));
        }
        row.push('\n');
        section.push_str(&row);
    };
    line(
        "Flight time",
        &|r| fmt(r.metrics.flight_time_s, "s"),
        &mut section,
    );
    line(
        "Distance, displacement",
        &|r| distance_cell(r.metrics.distance, |d| d.displacement_m),
        &mut section,
    );
    line(
        "Distance, track length",
        &|r| distance_cell(r.metrics.distance, |d| d.track_length_m),
        &mut section,
    );
    line(
        "Distance, projected",
        &|r| distance_cell(r.metrics.distance, |d| d.projected_m),
        &mut section,
    );
    line(
        "Transient altitude loss (first 8 s)",
        &|r| fmt(r.metrics.dip_depth_m, "m"),
        &mut section,
    );
    line(
        "Dip minimum at",
        &|r| fmt(r.metrics.dip_time_s, "s"),
        &mut section,
    );
    line(
        "Recovery (+1.0 m above dip min)",
        &|r| {
            r.metrics
                .recovery_time_s
                .map_or("none".into(), |t| fmt(t, "s"))
        },
        &mut section,
    );
    line(
        "Altitude at 7.3 s",
        &|r| opt(r.transient.altitude_at_7_3_m, "m"),
        &mut section,
    );
    line(
        "Gain above dip min by 7.3 s",
        &|r| opt(r.transient.gain_above_min_by_7_3_m, "m"),
        &mut section,
    );
    line(
        "Phugoid period (5-30 s)",
        &|r| match r.transient.phugoid {
            OscillationEstimate::Detected { period_s, .. } => opt(period_s, "s"),
            other => other.label().into(),
        },
        &mut section,
    );
    line(
        "Phugoid amplitude (5-30 s)",
        &|r| match r.transient.phugoid {
            OscillationEstimate::Detected { amplitude_mps, .. } => fmt(amplitude_mps, "m/s"),
            other => other.label().into(),
        },
        &mut section,
    );
    line(
        "Damped-fit period (5-30 s)",
        &|r| damped_cell(r, |fit| fmt(fit.period_s, "s")),
        &mut section,
    );
    line(
        "Damped-fit amplitude (5-30 s)",
        &|r| damped_cell(r, |fit| fmt(fit.amplitude_mps, "m/s")),
        &mut section,
    );
    line(
        "Damped-fit decay lambda (5-30 s)",
        &|r| damped_cell(r, |fit| format!("{:.3} 1/s", fit.decay_per_s)),
        &mut section,
    );
    line(
        "Steady speed 10-30 s",
        &|r| opt(r.metrics.steady_speed_mps, "m/s"),
        &mut section,
    );
    line(
        "Steady sink 10-30 s",
        &|r| opt(r.metrics.steady_sink_mps, "m/s"),
        &mut section,
    );
    line(
        "Steady energy-height decay 10-30 s",
        &|r| opt(r.metrics.steady_energy_decay_mps, "m/s"),
        &mut section,
    );

    section.push_str(&crate::interpretation::transient_summary(rows));
    section
}

//! Loading of TORICA's measured flight log.
//!
//! Data policy: the measured data stays in TORICA's own repositories. This
//! module reads the log from a local cache directory OUTSIDE the analyzer
//! repository (see `scripts/fetch-torica-data.sh`); nothing from the log is
//! copied into the analyzer tree.
//!
//! Pitch channels are deliberately not loaded: `bno_pitch` is
//! sign-inverted relative to `data_air_bno_pitch` (correlation
//! -0.984, verified 2026-12-14), so neither may be read as
//! nose-up positive until the sensor frames are settled. The
//! log-derived headwind estimate (~1.06 m/s) is likewise withheld
//! as evidence for the same reason.

use std::error::Error;
use std::path::{Path, PathBuf};

use crate::analysis::metrics::{HorizontalDistance, TrackAccumulator};

/// Log time of platform exit (s), identified from the ultrasonic altitude,
/// the airspeed integral and the onboard flight-phase transition (see the
/// comparison notes). All aligned series use this as t = 0.
pub const PLATFORM_EXIT_LOG_TIME_S: f64 = 3.7;

/// One aligned measured sample.
#[derive(Clone, Copy, Debug)]
pub struct MeasuredSample {
    /// Time since platform exit (s).
    pub t_s: f64,
    /// Onboard estimated altitude above the lake (m).
    pub altitude_m: f64,
    /// SDP differential-pressure airspeed (m/s).
    pub airspeed_mps: f64,
    /// Horizontal distance from the exit point under the three
    /// independent definitions; `None` until the first GPS fix at
    /// or after the exit (or when the source carries no distance).
    pub distance: Option<HorizontalDistance>,
}

/// Input-quality accounting for one measured log. Rows that cannot
/// be used are counted, never silently dropped; structural problems
/// (time reversal, duplicate timestamps, too few samples) are
/// errors instead.
#[derive(Clone, Copy, Debug, Default)]
pub struct InputReport {
    /// Samples kept for analysis.
    pub valid_samples: usize,
    /// Rows at/after platform exit skipped as unparsable or
    /// non-finite in a required field.
    pub skipped_rows: usize,
    /// Largest gap between consecutive kept samples (s).
    pub max_gap_s: f64,
    /// Time span of the kept samples (s).
    pub duration_s: f64,
}

/// A measured log plus its input-quality report.
#[derive(Clone, Debug)]
pub struct MeasuredLog {
    pub samples: Vec<MeasuredSample>,
    pub report: InputReport,
}

impl MeasuredLog {
    /// One-line input-quality summary for reports.
    pub fn describe(&self) -> String {
        format!(
            "{} valid samples, {} skipped rows, max gap {:.2} s, span {:.2} s",
            self.report.valid_samples,
            self.report.skipped_rows,
            self.report.max_gap_s,
            self.report.duration_s
        )
    }
}

/// Validates monotonic time and builds the report. Duplicate or
/// reversed timestamps are errors: silently reordering measured
/// data would invent a flight that did not happen.
fn validate(
    samples: &[MeasuredSample],
    skipped_rows: usize,
) -> Result<InputReport, Box<dyn Error>> {
    if samples.len() < 2 {
        return Err(format!(
            "measured log has {} valid sample(s); at least 2 are required",
            samples.len()
        )
        .into());
    }
    let mut max_gap_s = 0.0_f64;
    for pair in samples.windows(2) {
        let gap = pair[1].t_s - pair[0].t_s;
        if gap == 0.0 {
            return Err(format!(
                "measured log has a duplicate timestamp at t = {} s",
                pair[0].t_s
            )
            .into());
        }
        if gap < 0.0 {
            return Err(format!(
                "measured log time runs backwards at t = {} s -> {} s",
                pair[0].t_s, pair[1].t_s
            )
            .into());
        }
        max_gap_s = max_gap_s.max(gap);
    }
    Ok(InputReport {
        valid_samples: samples.len(),
        skipped_rows,
        max_gap_s,
        duration_s: samples[samples.len() - 1].t_s - samples[0].t_s,
    })
}

/// Finite field value; NaN and infinities parse as f64 in Rust but
/// are not measurements.
fn finite_field(fields: &[&str], index: usize) -> Option<f64> {
    fields
        .get(index)
        .and_then(|value| value.trim().parse::<f64>().ok())
        .filter(|value| value.is_finite())
}

/// Locates the flight-log CSV inside a TORICA data directory laid out as
/// `<data_dir>/25th_Analysis/getWindVector/src/2025FlightLog.csv`.
pub fn flight_log_path(data_dir: &Path) -> PathBuf {
    data_dir
        .join("25th_Analysis")
        .join("getWindVector")
        .join("src")
        .join("2025FlightLog.csv")
}

/// Loads the measured flight and aligns it to platform exit.
pub fn load_measured(data_dir: &Path) -> Result<MeasuredLog, Box<dyn Error>> {
    let path = flight_log_path(data_dir);
    let text = std::fs::read_to_string(&path).map_err(|error| {
        format!(
            "cannot read measured flight log {}: {error}. Fetch TORICA's data first \
             (scripts/fetch-torica-data.sh) or point --data-dir / TORICA_DATA_DIR at \
             the cache directory.",
            path.display()
        )
    })?;
    parse_measured(&text)
}

/// Loads a generic aligned measured log: a CSV with header
/// `t_s,altitude_m,airspeed_mps,distance_m`, already aligned so that
/// t = 0 is platform exit. This is the form produced by the extraction
/// scripts for logs that do not arrive in TORICA's formatted export
/// layout (e.g. `scripts/extract-ray-log.py` for the 24th-generation
/// Ray flight). The distance column may be absent, or empty per row.
pub fn load_measured_csv(path: &Path) -> Result<MeasuredLog, Box<dyn Error>> {
    let text = std::fs::read_to_string(path).map_err(|error| {
        format!(
            "cannot read aligned measured log {}: {error}",
            path.display()
        )
    })?;
    parse_measured_csv(&text)
}

/// Parses the generic aligned measured log (see [`load_measured_csv`]).
pub fn parse_measured_csv(text: &str) -> Result<MeasuredLog, Box<dyn Error>> {
    let mut lines = text.lines();
    let header_line = lines.next().ok_or("aligned measured log is empty")?;
    let headers: Vec<String> = header_line
        .trim_start_matches('\u{feff}')
        .split(',')
        .map(|name| name.trim().to_string())
        .collect();
    let column = |name: &str| -> Option<usize> { headers.iter().position(|header| header == name) };
    let required = |name: &str| -> Result<usize, Box<dyn Error>> {
        column(name).ok_or_else(|| format!("aligned measured log lacks column {name}").into())
    };
    let (time_i, alt_i, speed_i) = (
        required("t_s")?,
        required("altitude_m")?,
        required("airspeed_mps")?,
    );
    let distance_i = column("distance_m");
    let mut samples = Vec::new();
    let mut skipped_rows = 0_usize;
    for line in lines {
        if line.trim().is_empty() {
            continue;
        }
        let fields: Vec<&str> = line.split(',').collect();
        let (Some(t_s), Some(altitude_m), Some(airspeed_mps)) = (
            finite_field(&fields, time_i),
            finite_field(&fields, alt_i),
            finite_field(&fields, speed_i),
        ) else {
            skipped_rows += 1;
            continue;
        };
        samples.push(MeasuredSample {
            t_s,
            altitude_m,
            airspeed_mps,
            // The aligned CSV's distance column is a cumulative
            // track length (see scripts/extract-ray-log.py);
            // displacement and projection are unknown, not zero.
            distance: distance_i
                .and_then(|index| finite_field(&fields, index))
                .map(HorizontalDistance::track_only),
        });
    }
    let report = validate(&samples, skipped_rows)?;
    Ok(MeasuredLog { samples, report })
}

/// Parses the formatted flight log (the wind-analysis input CSV of
/// `25th_Analysis`) and returns the segment from platform exit onward.
pub fn parse_measured(text: &str) -> Result<MeasuredLog, Box<dyn Error>> {
    let mut lines = text.lines();
    let header_line = lines.next().ok_or("measured log is empty")?;
    let headers: Vec<String> = header_line
        .trim_start_matches('\u{feff}')
        .split(',')
        .map(|name| name.trim().to_string())
        .collect();
    let column = |name: &str| -> Result<usize, Box<dyn Error>> {
        headers
            .iter()
            .position(|header| header == name)
            .ok_or_else(|| format!("measured log lacks column {name}").into())
    };
    let (time_i, alt_i, speed_i, lat_i, lon_i) = (
        column("FlightTime")?,
        column("true_alt")?,
        column("data_air_sdp_airspeed_ms")?,
        column("data_main_gps_latitude_deg")?,
        column("data_main_gps_longitude_deg")?,
    );
    let mut samples = Vec::new();
    let mut skipped_rows = 0_usize;
    let mut gps_origin: Option<(f64, f64)> = None;
    let mut track = TrackAccumulator::default();
    for line in lines {
        if line.trim().is_empty() {
            continue;
        }
        let fields: Vec<&str> = line.split(',').collect();
        // Rows before platform exit are not part of the flight and
        // are not counted as skipped; unparsable time cannot be
        // placed, so it is counted.
        let Some(time) = finite_field(&fields, time_i) else {
            skipped_rows += 1;
            continue;
        };
        let t_s = time - PLATFORM_EXIT_LOG_TIME_S;
        if t_s < 0.0 {
            continue;
        }
        let (Some(altitude), Some(airspeed)) =
            (finite_field(&fields, alt_i), finite_field(&fields, speed_i))
        else {
            skipped_rows += 1;
            continue;
        };
        let gps = finite_field(&fields, lat_i).zip(finite_field(&fields, lon_i));
        let distance = gps.map(|(lat, lon)| {
            let (lat0, lon0) = *gps_origin.get_or_insert((lat, lon));
            // Equirectangular local tangent approximation; the flight
            // covers a few hundred metres, so the error is negligible.
            let north = (lat - lat0).to_radians() * 6_371_000.0;
            let east = (lon - lon0).to_radians() * 6_371_000.0 * lat0.to_radians().cos();
            track.push(north, east)
        });
        samples.push(MeasuredSample {
            t_s,
            altitude_m: altitude,
            airspeed_mps: airspeed,
            distance,
        });
    }
    let report = validate(&samples, skipped_rows)
        .map_err(|error| format!("measured log at/after platform exit: {error}"))?;
    Ok(MeasuredLog { samples, report })
}

#[cfg(test)]
mod csv_tests {
    use super::*;

    #[test]
    fn aligned_csv_parses_with_optional_distance() {
        let text = "t_s,altitude_m,airspeed_mps,distance_m\n\
                    0.0,12.57,7.13,0.0\n\
                    0.5,12.10,8.20,\n\
                    1.0,11.00,9.00,9.4\n";
        let log = parse_measured_csv(text).expect("parse");
        assert_eq!(log.samples.len(), 3);
        assert_eq!(log.report.valid_samples, 3);
        assert_eq!(log.report.skipped_rows, 0);
        assert_eq!(
            log.samples[0].distance.and_then(|d| d.track_length_m),
            Some(0.0)
        );
        assert_eq!(log.samples[1].distance, None);
        assert_eq!(
            log.samples[2].distance.and_then(|d| d.track_length_m),
            Some(9.4)
        );
        // Displacement is unknown from a track-only column.
        assert_eq!(log.samples[2].distance.and_then(|d| d.displacement_m), None);
    }

    #[test]
    fn aligned_csv_requires_the_core_columns() {
        let text = "t_s,altitude_m\n0.0,12.57\n";
        assert!(parse_measured_csv(text).is_err());
    }

    #[test]
    fn aligned_csv_counts_non_finite_and_unparsable_rows() {
        let text = "t_s,altitude_m,airspeed_mps\n\
                    0.0,12.0,7.0\n\
                    0.5,NaN,8.0\n\
                    1.0,11.0,inf\n\
                    1.5,oops,9.0\n\
                    2.0,10.0,9.5\n";
        let log = parse_measured_csv(text).expect("parse");
        assert_eq!(log.report.valid_samples, 2);
        assert_eq!(log.report.skipped_rows, 3);
        assert_eq!(log.report.max_gap_s, 2.0);
    }

    #[test]
    fn aligned_csv_rejects_duplicate_and_reversed_time() {
        let duplicate = "t_s,altitude_m,airspeed_mps\n0.0,12.0,7.0\n0.0,11.0,8.0\n";
        assert!(parse_measured_csv(duplicate).is_err());
        let reversed = "t_s,altitude_m,airspeed_mps\n1.0,12.0,7.0\n0.5,11.0,8.0\n";
        assert!(parse_measured_csv(reversed).is_err());
    }

    #[test]
    fn aligned_csv_rejects_a_single_sample() {
        let text = "t_s,altitude_m,airspeed_mps\n0.0,12.0,7.0\n";
        assert!(parse_measured_csv(text).is_err());
    }
}

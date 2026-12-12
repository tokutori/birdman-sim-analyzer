//! Loading of TORICA's measured flight log.
//!
//! Data policy: the measured data stays in TORICA's own repositories. This
//! module reads the log from a local cache directory OUTSIDE the analyzer
//! repository (see `scripts/fetch-torica-data.sh`); nothing from the log is
//! copied into the analyzer tree.

use std::error::Error;
use std::path::{Path, PathBuf};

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
    /// GPS track distance from the exit point (m); `None` until the first
    /// GPS fix at or after the exit.
    pub distance_m: Option<f64>,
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
pub fn load_measured(data_dir: &Path) -> Result<Vec<MeasuredSample>, Box<dyn Error>> {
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
pub fn load_measured_csv(path: &Path) -> Result<Vec<MeasuredSample>, Box<dyn Error>> {
    let text = std::fs::read_to_string(path).map_err(|error| {
        format!(
            "cannot read aligned measured log {}: {error}",
            path.display()
        )
    })?;
    parse_measured_csv(&text)
}

/// Parses the generic aligned measured log (see [`load_measured_csv`]).
pub fn parse_measured_csv(text: &str) -> Result<Vec<MeasuredSample>, Box<dyn Error>> {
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
    let field = |fields: &[&str], index: usize| -> Option<f64> {
        fields
            .get(index)
            .and_then(|value| value.trim().parse().ok())
    };

    let mut samples = Vec::new();
    for line in lines {
        if line.trim().is_empty() {
            continue;
        }
        let fields: Vec<&str> = line.split(',').collect();
        let (Some(t_s), Some(altitude_m), Some(airspeed_mps)) = (
            field(&fields, time_i),
            field(&fields, alt_i),
            field(&fields, speed_i),
        ) else {
            continue;
        };
        samples.push(MeasuredSample {
            t_s,
            altitude_m,
            airspeed_mps,
            distance_m: distance_i.and_then(|index| field(&fields, index)),
        });
    }
    if samples.is_empty() {
        return Err("aligned measured log has no samples".into());
    }
    Ok(samples)
}

/// Parses the formatted flight log (the wind-analysis input CSV of
/// `25th_Analysis`) and returns the segment from platform exit onward.
pub fn parse_measured(text: &str) -> Result<Vec<MeasuredSample>, Box<dyn Error>> {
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
    let field = |fields: &[&str], index: usize| -> Option<f64> {
        fields
            .get(index)
            .and_then(|value| value.trim().parse().ok())
    };

    let mut samples = Vec::new();
    let mut origin: Option<(f64, f64)> = None;
    let mut distance = 0.0_f64;
    let mut previous: Option<(f64, f64)> = None;
    for line in lines {
        if line.trim().is_empty() {
            continue;
        }
        let fields: Vec<&str> = line.split(',').collect();
        let (Some(time), Some(altitude), Some(airspeed)) = (
            field(&fields, time_i),
            field(&fields, alt_i),
            field(&fields, speed_i),
        ) else {
            continue;
        };
        let t_s = time - PLATFORM_EXIT_LOG_TIME_S;
        if t_s < 0.0 {
            continue;
        }
        let gps = field(&fields, lat_i).zip(field(&fields, lon_i));
        let sample_distance = match (gps, origin) {
            (Some((lat, lon)), None) => {
                origin = Some((lat, lon));
                previous = Some((lat, lon));
                Some(0.0)
            }
            (Some((lat, lon)), Some((lat0, lon0))) => {
                let (prev_lat, prev_lon) = previous.expect("origin implies previous fix");
                // Equirectangular local tangent approximation; the flight
                // covers a few hundred metres, so the error is negligible.
                let north = (lat - prev_lat).to_radians() * 6_371_000.0;
                let east = (lon - prev_lon).to_radians() * 6_371_000.0 * lat0.to_radians().cos();
                distance += north.hypot(east);
                previous = Some((lat, lon));
                let _ = lon0;
                Some(distance)
            }
            _ => None,
        };
        samples.push(MeasuredSample {
            t_s,
            altitude_m: altitude,
            airspeed_mps: airspeed,
            distance_m: sample_distance,
        });
    }
    if samples.is_empty() {
        return Err("measured log has no samples at or after platform exit".into());
    }
    Ok(samples)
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
        let samples = parse_measured_csv(text).expect("parse");
        assert_eq!(samples.len(), 3);
        assert_eq!(samples[0].distance_m, Some(0.0));
        assert_eq!(samples[1].distance_m, None);
        assert_eq!(samples[2].distance_m, Some(9.4));
    }

    #[test]
    fn aligned_csv_requires_the_core_columns() {
        let text = "t_s,altitude_m\n0.0,12.57\n";
        assert!(parse_measured_csv(text).is_err());
    }
}

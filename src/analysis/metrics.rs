//! Shared comparison metrics, computed with identical definitions for the
//! measured flight and for simulated flights.
//!
//! Definitions (t = 0 at platform exit for every series):
//! - flight time: last sample time; distance: final track distance.
//! - initial dip: minimum altitude within the first 8 s; the depth is the
//!   drop from the exit altitude. A series whose minimum sits at the window
//!   end has no dip event, only a monotone descent into the glide.
//!   Recovery time is the first time after the minimum at which the
//!   altitude has risen at least 1.0 m above the minimum, when it exists.
//! - steady segment: samples in [10, 30] s; speed is the mean airspeed and
//!   sink is the negative least-squares slope of altitude over the window.
//! - ground-effect float: the contiguous tail segment with altitude below
//!   1.5 m; duration is its time span and sink is the altitude drop over it
//!   divided by the duration. The altitude references differ by series
//!   (measured: onboard estimate at the airdata station; simulated:
//!   composite CG), so float values are compared as behaviour, not as
//!   identical geometric quantities.

/// One point of a comparable flight series.
#[derive(Clone, Copy, Debug)]
pub struct SeriesPoint {
    /// Time since platform exit (s).
    pub t_s: f64,
    /// Altitude above the water plane (m).
    pub altitude_m: f64,
    /// Air-relative speed (m/s).
    pub airspeed_mps: f64,
    /// Track distance from the exit point (m), when available.
    pub distance_m: Option<f64>,
}

/// Metrics of one flight under the shared definitions.
#[derive(Clone, Copy, Debug, Default)]
pub struct FlightMetrics {
    /// Total flight time from exit (s).
    pub flight_time_s: f64,
    /// Final track distance (m), when the series carries distance.
    pub distance_m: Option<f64>,
    /// Exit altitude (m).
    pub exit_altitude_m: f64,
    /// Altitude loss from the exit altitude to the minimum of the first
    /// 8 s (m).
    pub dip_depth_m: f64,
    /// Time of that minimum (s).
    pub dip_time_s: f64,
    /// Time at which the altitude has recovered 1.0 m above the dip
    /// minimum (s), when a recovery event exists.
    pub recovery_time_s: Option<f64>,
    /// Mean airspeed over the steady window (m/s).
    pub steady_speed_mps: f64,
    /// Mean sink over the steady window (m/s, positive = descending).
    pub steady_sink_mps: f64,
    /// Duration of the sub-1.5 m float segment (s).
    pub float_duration_s: f64,
    /// Mean sink over the float segment (m/s, positive = descending).
    pub float_sink_mps: f64,
}

/// Transient analysis of one series: the recovery by 7.3 s after exit and
/// the phugoid-band airspeed oscillation in the 5–30 s window.
///
/// The measured flight dips to its minimum about 3.25 s after exit and has
/// recovered to 9.0 m by about 7.3 s; its airspeed carries a phugoid-like
/// variation of period about 4.9 s and amplitude 0.1–0.2 m/s. These
/// definitions let a simulated series answer, with the same method,
/// whether it shows the same dip-and-recovery event and oscillation.
#[derive(Clone, Copy, Debug, Default)]
pub struct TransientAnalysis {
    /// Altitude at t = 7.3 s (m), linearly interpolated between samples.
    pub altitude_at_7_3_m: f64,
    /// Altitude at t = 7.3 s above the first-8 s minimum (m). A value of
    /// at least 1.0 m is the same recovery event the shared metrics use.
    pub gain_above_min_by_7_3_m: f64,
    /// Mean period of the detrended airspeed oscillation in [5, 30] s
    /// (s), when at least two maxima (or two minima) are visible.
    pub phugoid_period_s: Option<f64>,
    /// Mean half peak-to-trough amplitude of the detrended airspeed
    /// oscillation in [5, 30] s (m/s), when a max-min pair exists.
    pub phugoid_amplitude_mps: Option<f64>,
}

/// Computes the transient analysis for one series.
pub fn analyze_transient(series: &[SeriesPoint]) -> TransientAnalysis {
    assert!(!series.is_empty(), "transient analysis needs samples");
    let mut minimum = series[0].altitude_m;
    for point in series.iter().filter(|point| point.t_s <= 8.0) {
        minimum = minimum.min(point.altitude_m);
    }
    let altitude_at_7_3_m = interpolate_altitude(series, 7.3);
    let (phugoid_period_s, phugoid_amplitude_mps) = phugoid(series);
    TransientAnalysis {
        altitude_at_7_3_m,
        gain_above_min_by_7_3_m: altitude_at_7_3_m - minimum,
        phugoid_period_s,
        phugoid_amplitude_mps,
    }
}

/// Linear interpolation of altitude at one time; clamps outside the range.
fn interpolate_altitude(series: &[SeriesPoint], t_s: f64) -> f64 {
    if t_s <= series[0].t_s {
        return series[0].altitude_m;
    }
    for pair in series.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if a.t_s <= t_s && t_s <= b.t_s {
            if b.t_s == a.t_s {
                return b.altitude_m;
            }
            let fraction = (t_s - a.t_s) / (b.t_s - a.t_s);
            return a.altitude_m + fraction * (b.altitude_m - a.altitude_m);
        }
    }
    series[series.len() - 1].altitude_m
}

/// Detects the phugoid-band oscillation of the airspeed in [5, 30] s:
/// removes a linear trend (the glide is still settling early in the
/// window), smooths with a 1.0 s moving average, prunes extrema whose
/// full swing is below 0.08 m/s (the measured log's sensor noise survives
/// the smoothing at about that scale, while the phugoid swing is
/// 0.2-0.4 m/s), then reads the period from the spacing of successive
/// maxima (falling back to minima) and the amplitude from
/// max-to-next-min half swings.
fn phugoid(series: &[SeriesPoint]) -> (Option<f64>, Option<f64>) {
    let window: Vec<&SeriesPoint> = series
        .iter()
        .filter(|point| (5.0..=30.0).contains(&point.t_s))
        .collect();
    if window.len() < 16 {
        return (None, None);
    }
    let n = window.len() as f64;
    let mean_t = window.iter().map(|point| point.t_s).sum::<f64>() / n;
    let mean_v = window.iter().map(|point| point.airspeed_mps).sum::<f64>() / n;
    let mut numerator = 0.0;
    let mut denominator = 0.0;
    for point in &window {
        numerator += (point.t_s - mean_t) * (point.airspeed_mps - mean_v);
        denominator += (point.t_s - mean_t).powi(2);
    }
    let slope = numerator / denominator;
    let detrended: Vec<(f64, f64)> = window
        .iter()
        .map(|point| {
            (
                point.t_s,
                point.airspeed_mps - (mean_v + slope * (point.t_s - mean_t)),
            )
        })
        .collect();

    // Centered moving average over about 1.0 s.
    let spacings: Vec<f64> = detrended
        .windows(2)
        .map(|pair| pair[1].0 - pair[0].0)
        .collect();
    let mut sorted = spacings.clone();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let dt = sorted[sorted.len() / 2];
    let half = ((0.5 / dt).round() as usize).max(1);
    let smoothed: Vec<(f64, f64)> = detrended
        .iter()
        .enumerate()
        .map(|(index, &(t, _))| {
            let lo = index.saturating_sub(half);
            let hi = (index + half + 1).min(detrended.len());
            let mean =
                detrended[lo..hi].iter().map(|point| point.1).sum::<f64>() / (hi - lo) as f64;
            (t, mean)
        })
        .collect();

    // Alternating extrema of the smoothed series, merged so kinds
    // strictly alternate (keeping the more extreme of a run).
    let mut extrema: Vec<(f64, f64, bool)> = Vec::new();
    for index in 1..smoothed.len() - 1 {
        let (t, value) = smoothed[index];
        let is_max = if value > smoothed[index - 1].1 && value >= smoothed[index + 1].1 {
            true
        } else if value < smoothed[index - 1].1 && value <= smoothed[index + 1].1 {
            false
        } else {
            continue;
        };
        match extrema.last_mut() {
            Some(last) if last.2 == is_max => {
                if (is_max && value > last.1) || (!is_max && value < last.1) {
                    *last = (t, value, is_max);
                }
            }
            _ => extrema.push((t, value, is_max)),
        }
    }
    // Prominence pruning: repeatedly remove the adjacent max-min pair
    // with the smallest full swing while that swing is below the noise
    // floor, so sensor noise cannot pose as the oscillation.
    const MIN_SWING_MPS: f64 = 0.08;
    while extrema.len() >= 2 {
        let mut smallest: Option<(usize, f64)> = None;
        for index in 0..extrema.len() - 1 {
            let swing = (extrema[index].1 - extrema[index + 1].1).abs();
            if smallest.is_none_or(|(_, best)| swing < best) {
                smallest = Some((index, swing));
            }
        }
        let (index, swing) = smallest.expect("at least one pair");
        if swing >= MIN_SWING_MPS {
            break;
        }
        extrema.drain(index..=index + 1);
    }
    let maxima: Vec<(f64, f64)> = extrema
        .iter()
        .filter(|point| point.2)
        .map(|point| (point.0, point.1))
        .collect();
    let minima: Vec<(f64, f64)> = extrema
        .iter()
        .filter(|point| !point.2)
        .map(|point| (point.0, point.1))
        .collect();
    let spacing_period = |extrema: &[(f64, f64)]| -> Option<f64> {
        if extrema.len() < 2 {
            return None;
        }
        let spacings: Vec<f64> = extrema
            .windows(2)
            .map(|pair| pair[1].0 - pair[0].0)
            .collect();
        Some(spacings.iter().sum::<f64>() / spacings.len() as f64)
    };
    let period = spacing_period(&maxima).or_else(|| spacing_period(&minima));
    let amplitude = {
        let mut swings = Vec::new();
        for &(max_t, max_v) in &maxima {
            if let Some(&(_, min_v)) = minima.iter().find(|&&(min_t, _)| min_t > max_t) {
                swings.push((max_v - min_v) / 2.0);
            }
        }
        if swings.is_empty() {
            None
        } else {
            Some(swings.iter().sum::<f64>() / swings.len() as f64)
        }
    };
    (period, amplitude)
}

/// Computes the shared metrics for one series.
pub fn compute_metrics(series: &[SeriesPoint]) -> FlightMetrics {
    assert!(!series.is_empty(), "metrics need at least one sample");
    let exit_altitude_m = series[0].altitude_m;
    let flight_time_s = series[series.len() - 1].t_s;
    let distance_m = series.iter().rev().find_map(|point| point.distance_m);

    // Initial dip within the first 8 s, and a recovery event defined as
    // regaining 1.0 m above the minimum.
    let mut minimum = series[0];
    for point in series.iter().filter(|point| point.t_s <= 8.0) {
        if point.altitude_m < minimum.altitude_m {
            minimum = *point;
        }
    }
    let recovery_time_s = series
        .iter()
        .filter(|point| point.t_s > minimum.t_s && point.altitude_m >= minimum.altitude_m + 1.0)
        .map(|point| point.t_s)
        .next();

    // Steady window [10, 30] s: mean speed and regression sink.
    let window: Vec<&SeriesPoint> = series
        .iter()
        .filter(|point| (10.0..=30.0).contains(&point.t_s))
        .collect();
    let (steady_speed_mps, steady_sink_mps) = if window.len() >= 2 {
        let mean_speed =
            window.iter().map(|point| point.airspeed_mps).sum::<f64>() / window.len() as f64;
        let mean_t = window.iter().map(|point| point.t_s).sum::<f64>() / window.len() as f64;
        let mean_h = window.iter().map(|point| point.altitude_m).sum::<f64>() / window.len() as f64;
        let mut numerator = 0.0;
        let mut denominator = 0.0;
        for point in &window {
            numerator += (point.t_s - mean_t) * (point.altitude_m - mean_h);
            denominator += (point.t_s - mean_t).powi(2);
        }
        (mean_speed, -numerator / denominator)
    } else {
        (f64::NAN, f64::NAN)
    };

    // Ground-effect float: the contiguous tail segment below 1.5 m. Walk
    // back from the final sample while the altitude stays below 1.5 m.
    let mut start = series.len() - 1;
    if series[start].altitude_m < 1.5 {
        while start > 0 && series[start - 1].altitude_m < 1.5 {
            start -= 1;
        }
    } else {
        start = series.len();
    }
    let (float_duration_s, float_sink_mps) = if start < series.len() {
        let first = series[start];
        let last = series[series.len() - 1];
        let duration = last.t_s - first.t_s;
        if duration > 0.0 {
            (duration, (first.altitude_m - last.altitude_m) / duration)
        } else {
            (0.0, f64::NAN)
        }
    } else {
        (0.0, f64::NAN)
    };

    FlightMetrics {
        flight_time_s,
        distance_m,
        exit_altitude_m,
        dip_depth_m: exit_altitude_m - minimum.altitude_m,
        dip_time_s: minimum.t_s,
        recovery_time_s,
        steady_speed_mps,
        steady_sink_mps,
        float_duration_s,
        float_sink_mps,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Synthetic glide: monotone altitude loss plus a pure phugoid sine
    /// (period 4.9 s, amplitude 0.15 m/s) on the airspeed. The detector
    /// must recover both numbers through the trend and the sampling.
    #[test]
    fn phugoid_detector_recovers_a_known_sine() {
        let series: Vec<SeriesPoint> = (0..=4000)
            .map(|tick| {
                let t = tick as f64 * 0.01;
                SeriesPoint {
                    t_s: t,
                    altitude_m: 11.9 - 0.25 * t,
                    airspeed_mps: 9.5 + 0.02 * t + 0.15 * (std::f64::consts::TAU * t / 4.9).sin(),
                    distance_m: Some(9.5 * t),
                }
            })
            .collect();
        let analysis = analyze_transient(&series);
        let period = analysis.phugoid_period_s.expect("period detected");
        let amplitude = analysis.phugoid_amplitude_mps.expect("amplitude detected");
        assert!((period - 4.9).abs() < 0.3, "period {period}");
        assert!((amplitude - 0.15).abs() < 0.03, "amplitude {amplitude}");
    }

    /// A series with a constant airspeed has no oscillation to report.
    #[test]
    fn phugoid_detector_reports_none_for_a_steady_series() {
        let series: Vec<SeriesPoint> = (0..=4000)
            .map(|tick| {
                let t = tick as f64 * 0.01;
                SeriesPoint {
                    t_s: t,
                    altitude_m: 11.9 - 0.25 * t,
                    airspeed_mps: 9.5,
                    distance_m: Some(9.5 * t),
                }
            })
            .collect();
        let analysis = analyze_transient(&series);
        assert!(analysis.phugoid_amplitude_mps.is_none());
    }
}

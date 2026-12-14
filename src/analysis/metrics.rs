//! Shared comparison metrics, computed with identical definitions for the
//! measured flight and for simulated flights.
//!
//! Definitions (t = 0 at platform exit for every series):
//! - flight time: last sample time. Horizontal distance is three
//!   independent quantities (see [`HorizontalDistance`]): end-to-end
//!   displacement, cumulative track length, and projection onto the
//!   initial flight direction. Comparisons must use the same one on
//!   both sides: track length is never smaller than displacement for
//!   the same path, so mixing them inflates the measured side.
//! - initial dip: minimum altitude within the first 8 s; the depth is the
//!   drop from the exit altitude. A series whose minimum sits at the window
//!   end has no dip event, only a monotone descent into the glide.
//!   Recovery time is the first time after the minimum at which the
//!   altitude has risen at least 1.0 m above the minimum, when it exists.
//! - steady segment: samples in [10, 30] s; speed is the mean airspeed and
//!   sink is the negative least-squares slope of altitude over the window.
//! - energy-height decay: the negative least-squares slope of
//!   H = h + V^2/(2g) over the same steady window, and the drop of H
//!   over the float segment divided by its duration. Sink alone
//!   conflates drag loss with speed-height exchange: a decelerating
//!   float holds altitude by spending kinetic energy, so sink
//!   understates the aerodynamic loss. The H decay separates the
//!   two (external review 2026-12-14, verified against the log).
//! - ground-effect float: the contiguous tail segment with altitude below
//!   1.5 m; duration is its time span and sink is the altitude drop over it
//!   divided by the duration. The altitude references differ by series
//!   (measured: onboard estimate at the airdata station; simulated:
//!   composite CG), so float values are compared as behaviour, not as
//!   identical geometric quantities.

use super::damped_oscillation::{DampedOscillationFit, fit_damped_oscillation};

/// Horizontal distance under three independent definitions.
///
/// A component is `None` when the source cannot supply it (for
/// example an aligned CSV carrying only a cumulative track column).
/// The definitions must not be substituted for one another.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HorizontalDistance {
    /// Straight-line horizontal distance from the origin (m).
    pub displacement_m: Option<f64>,
    /// Cumulative length of the horizontal path (m).
    pub track_length_m: Option<f64>,
    /// Displacement projected onto the initial flight direction (m);
    /// negative only if the path ends behind the origin along it.
    pub projected_m: Option<f64>,
}

impl HorizontalDistance {
    /// All three components known (simulated flights, GPS logs).
    pub fn complete(displacement_m: f64, track_length_m: f64, projected_m: f64) -> Self {
        Self {
            displacement_m: Some(displacement_m),
            track_length_m: Some(track_length_m),
            projected_m: Some(projected_m),
        }
    }

    /// Only a cumulative track length is known.
    pub fn track_only(track_length_m: f64) -> Self {
        Self {
            displacement_m: None,
            track_length_m: Some(track_length_m),
            projected_m: None,
        }
    }
}

/// Accumulates [`HorizontalDistance`] from horizontal positions in a
/// local tangent frame (north, east) in metres. The projection axis
/// is the direction from the origin to the first position at least
/// 10 m of track away (falling back to the final displacement
/// direction, then north), fixed once known so per-sample values
/// stay comparable; [`Self::final_distance`] recomputes the
/// projection with the settled axis.
#[derive(Clone, Debug, Default)]
pub struct TrackAccumulator {
    origin: Option<(f64, f64)>,
    previous: Option<(f64, f64)>,
    track_length_m: f64,
    heading: Option<(f64, f64)>,
    last: Option<(f64, f64)>,
}

impl TrackAccumulator {
    /// Feeds one horizontal position; returns the distance so far.
    pub fn push(&mut self, north_m: f64, east_m: f64) -> HorizontalDistance {
        let origin = *self.origin.get_or_insert((north_m, east_m));
        if let Some((prev_north, prev_east)) = self.previous {
            self.track_length_m += (north_m - prev_north).hypot(east_m - prev_east);
        }
        self.previous = Some((north_m, east_m));
        self.last = Some((north_m, east_m));
        if self.heading.is_none() && self.track_length_m >= 10.0 {
            let (dn, de) = (north_m - origin.0, east_m - origin.1);
            let norm = dn.hypot(de);
            if norm > 0.0 {
                self.heading = Some((dn / norm, de / norm));
            }
        }
        self.current()
    }

    /// Distance at the most recent position.
    pub fn current(&self) -> HorizontalDistance {
        let (Some(origin), Some(last)) = (self.origin, self.last) else {
            return HorizontalDistance::default();
        };
        let (dn, de) = (last.0 - origin.0, last.1 - origin.1);
        let heading = self.heading.unwrap_or_else(|| {
            let norm = dn.hypot(de);
            if norm > 0.0 {
                (dn / norm, de / norm)
            } else {
                (1.0, 0.0)
            }
        });
        HorizontalDistance::complete(
            dn.hypot(de),
            self.track_length_m,
            dn * heading.0 + de * heading.1,
        )
    }
}

/// One point of a comparable flight series.
#[derive(Clone, Copy, Debug)]
pub struct SeriesPoint {
    /// Time since platform exit (s).
    pub t_s: f64,
    /// Altitude above the water plane (m).
    pub altitude_m: f64,
    /// Air-relative speed (m/s).
    pub airspeed_mps: f64,
    /// Horizontal distance from the exit point, when available.
    pub distance: Option<HorizontalDistance>,
}

/// Metrics of one flight under the shared definitions.
#[derive(Clone, Copy, Debug, Default)]
pub struct FlightMetrics {
    /// Total flight time from exit (s).
    pub flight_time_s: f64,
    /// Final horizontal distance, when the series carries it.
    pub distance: Option<HorizontalDistance>,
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
    /// Mean airspeed over the steady window (m/s); `None` when the
    /// series does not cover the window (never a NaN sentinel).
    pub steady_speed_mps: Option<f64>,
    /// Mean sink over the steady window (m/s, positive = descending).
    pub steady_sink_mps: Option<f64>,
    /// Energy-height decay over the steady window (m/s, positive =
    /// losing total mechanical energy per unit weight).
    pub steady_energy_decay_mps: Option<f64>,
    /// Duration of the sub-1.5 m float segment (s).
    pub float_duration_s: f64,
    /// Mean sink over the float segment (m/s, positive = descending);
    /// `None` when there is no float segment of positive duration.
    pub float_sink_mps: Option<f64>,
    /// Energy-height decay over the float segment (m/s); `None`
    /// when there is no float segment of positive duration.
    pub float_energy_decay_mps: Option<f64>,
}

/// Outcome of the phugoid-band oscillation estimate. "Not detected"
/// is a distinct state from a zero amplitude: the oscillation may be
/// below the detector threshold, the window may be too short, or
/// the extrema may not form a period.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum OscillationEstimate {
    /// A max-min swing above the noise floor was found.
    Detected {
        /// Mean period (s), when two same-kind extrema exist.
        period_s: Option<f64>,
        /// Mean half peak-to-trough amplitude (m/s).
        amplitude_mps: f64,
    },
    /// No swing above the detector threshold in the window.
    #[default]
    BelowThreshold,
    /// The window carries too few samples to judge.
    InsufficientData,
    /// Extrema exist but form neither a period nor an amplitude.
    Indeterminate,
}

impl OscillationEstimate {
    /// Detected period, when present.
    pub fn period_s(&self) -> Option<f64> {
        match self {
            Self::Detected { period_s, .. } => *period_s,
            _ => None,
        }
    }

    /// Detected amplitude, when present. Never zero for a
    /// non-detection.
    pub fn amplitude_mps(&self) -> Option<f64> {
        match self {
            Self::Detected { amplitude_mps, .. } => Some(*amplitude_mps),
            _ => None,
        }
    }

    /// Short label for tables.
    pub fn label(&self) -> &'static str {
        match self {
            Self::Detected { .. } => "detected",
            Self::BelowThreshold => "below threshold",
            Self::InsufficientData => "insufficient data",
            Self::Indeterminate => "indeterminate",
        }
    }
}

/// Transient analysis of one series: the recovery by 7.3 s after exit
/// and the phugoid-band airspeed oscillation in the 5-30 s window.
#[derive(Clone, Copy, Debug, Default)]
pub struct TransientAnalysis {
    /// Altitude at t = 7.3 s (m), linearly interpolated between
    /// samples; `None` when the series ends before 7.3 s.
    pub altitude_at_7_3_m: Option<f64>,
    /// Recovery by 7.3 s: h(7.3) minus the minimum altitude over
    /// [0, 7.3] s only (never future samples), with the interpolated
    /// h(7.3) itself a minimum candidate, so a monotone descent
    /// reports exactly zero. `None` with `altitude_at_7_3_m`.
    pub gain_above_min_by_7_3_m: Option<f64>,
    /// Phugoid-band oscillation estimate in [5, 30] s.
    pub phugoid: OscillationEstimate,
    /// Damped-oscillation fit `V0 + a*tau +
    /// A exp(-lambda tau) cos(omega tau + phi)` over the same
    /// [5, 30] s airspeed window (tau from the window start),
    /// reported alongside `phugoid`: it additionally estimates
    /// the decay rate. `None` when the window cannot be
    /// fitted; a fitted amplitude below
    /// [`super::damped_oscillation::MIN_DETECTED_AMPLITUDE_MPS`]
    /// is not a detection.
    pub damped_fit: Option<DampedOscillationFit>,
}

/// Computes the transient analysis for one series.
pub fn analyze_transient(series: &[SeriesPoint]) -> TransientAnalysis {
    assert!(!series.is_empty(), "transient analysis needs samples");
    let altitude_at_7_3_m = interpolate_altitude(series, 7.3);
    let gain_above_min_by_7_3_m = altitude_at_7_3_m.map(|altitude| {
        let mut minimum = altitude;
        for point in series.iter().filter(|point| point.t_s <= 7.3) {
            minimum = minimum.min(point.altitude_m);
        }
        altitude - minimum
    });
    let damped_samples: Vec<(f64, f64)> = series
        .iter()
        .filter(|point| (5.0..=30.0).contains(&point.t_s))
        .map(|point| (point.t_s, point.airspeed_mps))
        .collect();
    TransientAnalysis {
        altitude_at_7_3_m,
        gain_above_min_by_7_3_m,
        phugoid: phugoid(series),
        damped_fit: fit_damped_oscillation(&damped_samples),
    }
}

/// Linear interpolation of altitude at one time; `None` when the
/// series ends before that time (no clamped future value).
fn interpolate_altitude(series: &[SeriesPoint], t_s: f64) -> Option<f64> {
    if t_s < series[0].t_s || t_s > series[series.len() - 1].t_s {
        return None;
    }
    if t_s == series[0].t_s {
        return Some(series[0].altitude_m);
    }
    for pair in series.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if a.t_s <= t_s && t_s <= b.t_s {
            if b.t_s == a.t_s {
                return Some(b.altitude_m);
            }
            let fraction = (t_s - a.t_s) / (b.t_s - a.t_s);
            return Some(a.altitude_m + fraction * (b.altitude_m - a.altitude_m));
        }
    }
    Some(series[series.len() - 1].altitude_m)
}

/// Detects the phugoid-band oscillation of the airspeed in [5, 30] s:
/// removes a linear trend (the glide is still settling early in the
/// window), smooths with a 1.0 s moving average, prunes extrema whose
/// full swing is below 0.08 m/s (the measured log's sensor noise survives
/// the smoothing at about that scale, while the phugoid swing is
/// 0.2-0.4 m/s), then reads the period from the spacing of successive
/// maxima (falling back to minima) and the amplitude from
/// max-to-next-min half swings.
fn phugoid(series: &[SeriesPoint]) -> OscillationEstimate {
    let window: Vec<&SeriesPoint> = series
        .iter()
        .filter(|point| (5.0..=30.0).contains(&point.t_s))
        .collect();
    if window.len() < 16 {
        return OscillationEstimate::InsufficientData;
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
    let mut swings = Vec::new();
    for &(max_t, max_v) in &maxima {
        if let Some(&(_, min_v)) = minima.iter().find(|&&(min_t, _)| min_t > max_t) {
            swings.push((max_v - min_v) / 2.0);
        }
    }
    if swings.is_empty() {
        // Extrema all pruned as noise, or a lone extremum: the
        // oscillation, if any, is below the detector threshold.
        return OscillationEstimate::BelowThreshold;
    }
    let amplitude = swings.iter().sum::<f64>() / swings.len() as f64;
    if period.is_none() && maxima.len() + minima.len() < 3 {
        return OscillationEstimate::Indeterminate;
    }
    OscillationEstimate::Detected {
        period_s: period,
        amplitude_mps: amplitude,
    }
}

/// Energy height H = h + V^2/(2g) (m).
fn energy_height_m(point: &SeriesPoint) -> f64 {
    point.altitude_m + point.airspeed_mps * point.airspeed_mps / (2.0 * 9.80665)
}

/// Negative least-squares slope of a derived quantity over points.
fn decay_rate(points: &[&SeriesPoint], value: fn(&SeriesPoint) -> f64) -> f64 {
    let mean_t = points.iter().map(|point| point.t_s).sum::<f64>() / points.len() as f64;
    let mean_v = points.iter().map(|point| value(point)).sum::<f64>() / points.len() as f64;
    let mut numerator = 0.0;
    let mut denominator = 0.0;
    for point in points {
        numerator += (point.t_s - mean_t) * (value(point) - mean_v);
        denominator += (point.t_s - mean_t).powi(2);
    }
    -numerator / denominator
}

/// Computes the shared metrics for one series.
pub fn compute_metrics(series: &[SeriesPoint]) -> FlightMetrics {
    assert!(!series.is_empty(), "metrics need at least one sample");
    let exit_altitude_m = series[0].altitude_m;
    let flight_time_s = series[series.len() - 1].t_s;
    let distance = series.iter().rev().find_map(|point| point.distance);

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
    let (steady_speed_mps, steady_sink_mps, steady_energy_decay_mps) = if window.len() >= 2 {
        let mean_speed =
            window.iter().map(|point| point.airspeed_mps).sum::<f64>() / window.len() as f64;
        (
            Some(mean_speed),
            Some(decay_rate(&window, |point| point.altitude_m)),
            Some(decay_rate(&window, energy_height_m)),
        )
    } else {
        (None, None, None)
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
    let (float_duration_s, float_sink_mps, float_energy_decay_mps) = if start < series.len() {
        let first = series[start];
        let last = series[series.len() - 1];
        let duration = last.t_s - first.t_s;
        if duration > 0.0 {
            (
                duration,
                Some((first.altitude_m - last.altitude_m) / duration),
                Some((energy_height_m(&first) - energy_height_m(&last)) / duration),
            )
        } else {
            (0.0, None, None)
        }
    } else {
        (0.0, None, None)
    };

    FlightMetrics {
        flight_time_s,
        distance,
        exit_altitude_m,
        dip_depth_m: exit_altitude_m - minimum.altitude_m,
        dip_time_s: minimum.t_s,
        recovery_time_s,
        steady_speed_mps,
        steady_sink_mps,
        steady_energy_decay_mps,
        float_duration_s,
        float_sink_mps,
        float_energy_decay_mps,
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
                    distance: Some(HorizontalDistance::track_only(9.5 * t)),
                }
            })
            .collect();
        let analysis = analyze_transient(&series);
        let period = analysis.phugoid.period_s().expect("period detected");
        let amplitude = analysis
            .phugoid
            .amplitude_mps()
            .expect("amplitude detected");
        assert!((period - 4.9).abs() < 0.3, "period {period}");
        assert!((amplitude - 0.15).abs() < 0.03, "amplitude {amplitude}");
    }

    /// The damped fit is reported alongside the extrema
    /// detector on the same window and recovers the decay of
    /// a known damped oscillation through analyze_transient.
    #[test]
    fn damped_fit_is_reported_alongside_the_phugoid_detector() {
        let series: Vec<SeriesPoint> = (0..=4000)
            .map(|tick| {
                let t = tick as f64 * 0.01;
                let tau = t - 5.0;
                SeriesPoint {
                    t_s: t,
                    altitude_m: 11.9 - 0.25 * t,
                    airspeed_mps: 9.5
                        + 0.35
                            * (-0.08 * tau).exp()
                            * (std::f64::consts::TAU * tau / 4.9 + 0.7).cos(),
                    distance: None,
                }
            })
            .collect();
        let analysis = analyze_transient(&series);
        assert!(analysis.phugoid.period_s().is_some());
        let fit = analysis.damped_fit.expect("damped fit");
        assert!((fit.period_s - 4.9).abs() < 0.1, "period {}", fit.period_s);
        assert!(
            (fit.amplitude_mps - 0.35).abs() < 0.04,
            "amplitude {}",
            fit.amplitude_mps
        );
        assert!(
            (fit.decay_per_s - 0.08).abs() < 0.02,
            "decay {}",
            fit.decay_per_s
        );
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
                    distance: Some(HorizontalDistance::track_only(9.5 * t)),
                }
            })
            .collect();
        let analysis = analyze_transient(&series);
        assert!(analysis.phugoid.amplitude_mps().is_none());
        assert_eq!(analysis.phugoid, OscillationEstimate::BelowThreshold);
    }

    /// A decelerating float: altitude nearly held while speed
    /// bleeds off. Sink reads small, but the energy-height decay
    /// must expose the kinetic-energy spend (the measured log's
    /// late segment: sink ratio 34% vs energy ratio 71%).
    #[test]
    fn decelerating_float_separates_sink_from_energy_decay() {
        // Steady window: constant speed, sink 0.25 m/s.
        // Float tail below 1.5 m: sink 0.09 m/s while decelerating
        // 9.66 -> 8.56 m/s over 13 s.
        let mut series: Vec<SeriesPoint> = (0..=300)
            .map(|i| {
                let t = i as f64 * 0.1;
                SeriesPoint {
                    t_s: t,
                    altitude_m: 11.9 - 0.25 * t,
                    airspeed_mps: 9.83,
                    distance: None,
                }
            })
            .collect();
        for i in 1..=130 {
            let tau = i as f64 * 0.1;
            series.push(SeriesPoint {
                t_s: 30.0 + tau,
                altitude_m: 1.4 - 0.09 * tau,
                airspeed_mps: 9.66 - (9.66 - 8.56) * tau / 13.0,
                distance: None,
            });
        }
        let metrics = compute_metrics(&series);
        let steady_sink = metrics.steady_sink_mps.expect("steady sink");
        let steady_energy = metrics.steady_energy_decay_mps.expect("steady energy");
        assert!((steady_sink - 0.25).abs() < 0.01, "{steady_sink}");
        assert!((steady_energy - 0.25).abs() < 0.01, "{steady_energy}");
        let float_sink = metrics.float_sink_mps.expect("float sink");
        let float_energy = metrics.float_energy_decay_mps.expect("float energy");
        assert!((float_sink - 0.09).abs() < 0.01, "{float_sink}");
        // KE spend: (9.66^2 - 8.56^2)/(2g)/13 = 0.078 m/s on top.
        assert!((float_energy - 0.168).abs() < 0.01, "{float_energy}");
        assert!(float_energy > 1.8 * float_sink);
    }

    fn point(t_s: f64, altitude_m: f64) -> SeriesPoint {
        SeriesPoint {
            t_s,
            altitude_m,
            airspeed_mps: 9.5,
            distance: None,
        }
    }

    /// A monotone descent never recovers: the gain by 7.3 s is
    /// exactly zero even though the descent continues past 7.3 s
    /// (the old definition referenced the first-8 s minimum and
    /// reported the future descent as recovery).
    #[test]
    fn monotone_descent_has_zero_recovery_gain() {
        let series: Vec<SeriesPoint> = (0..=100)
            .map(|i| point(i as f64 * 0.1, 10.0 - 0.5 * i as f64 * 0.1))
            .collect();
        let analysis = analyze_transient(&series);
        assert_eq!(analysis.gain_above_min_by_7_3_m, Some(0.0));
    }

    /// A series ending before 7.3 s has no altitude there.
    #[test]
    fn short_series_has_no_altitude_at_7_3() {
        let series = vec![point(0.0, 12.0), point(5.0, 9.0)];
        let analysis = analyze_transient(&series);
        assert_eq!(analysis.altitude_at_7_3_m, None);
        assert_eq!(analysis.gain_above_min_by_7_3_m, None);
    }

    /// Right-angle track: 100 m north then 100 m east. Track length
    /// 200 m, displacement 100*sqrt(2) m, projection on the initial
    /// (north) direction 100 m: three distinct numbers.
    #[test]
    fn right_angle_track_separates_distance_definitions() {
        let mut track = TrackAccumulator::default();
        track.push(0.0, 0.0);
        track.push(100.0, 0.0);
        let distance = track.push(100.0, 100.0);
        assert_eq!(distance.track_length_m, Some(200.0));
        let displacement = distance.displacement_m.expect("displacement");
        assert!((displacement - 141.4213562373095).abs() < 1e-9);
        assert_eq!(distance.projected_m, Some(100.0));
    }
}

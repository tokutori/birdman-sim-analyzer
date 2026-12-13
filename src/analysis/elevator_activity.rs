//! Elevator activity metrics: how much the elevator surface
//! actually moved during one flight. Distance alone rewards
//! laws that buy metres with constant fine surface motion
//! (chattering compensation, noise-following commands); these
//! metrics price that motion so a law can be judged on the
//! distance/activity trade-off.
//!
//! Definitions, over the recorded per-tick held elevator
//! incidence `delta` (deg) — the surface position after the
//! actuator model, not the raw command, so linkage play and
//! servo lag are already accounted for:
//! - total travel: `sum |delta[i+1] - delta[i]|` (deg). A
//!   smooth law on this aircraft totals roughly 10 deg over a
//!   flight; a chattering one totals hundreds.
//! - rate RMS: root-mean-square of `(delta[i+1]-delta[i])/dt`
//!   (deg/s) over intervals of positive duration.
//! - max |delta|: largest absolute incidence reached (deg).
//! - sign reversals: direction changes of the per-tick
//!   increment, ignoring increments at or below
//!   [`REVERSAL_EPS_DEG`] so numerical dust on a held surface
//!   does not count as motion.
//!
//! The composite score `distance - k * total_travel` is
//! reported for several `k` ([`COMPOSITE_K_M_PER_DEG`]) as a
//! sensitivity, not as a single verdict: at k = 0.1 m/deg a
//! smooth law's ~10 deg costs ~1 m, while 500 deg of
//! chattering costs 50 m.

/// Increment magnitude (deg) at or below which surface motion
/// is treated as no motion for reversal counting.
pub const REVERSAL_EPS_DEG: f64 = 1e-9;

/// Composite-score weights k (m of distance per deg of total
/// elevator travel) reported as a sensitivity sweep.
pub const COMPOSITE_K_M_PER_DEG: [f64; 4] = [0.01, 0.05, 0.1, 0.5];

/// Elevator activity of one flight (see module docs).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ElevatorActivity {
    /// Total surface travel, sum of |increment| (deg).
    pub total_travel_deg: f64,
    /// RMS surface rate (deg/s); 0 when no interval exists.
    pub rate_rms_deg_s: f64,
    /// Largest absolute incidence reached (deg).
    pub max_abs_deg: f64,
    /// Direction changes of the surface increment.
    pub sign_reversals: usize,
}

impl ElevatorActivity {
    /// Composite score `distance_m - k * total_travel_deg`.
    pub fn composite_m(&self, distance_m: f64, k_m_per_deg: f64) -> f64 {
        distance_m - k_m_per_deg * self.total_travel_deg
    }
}

/// Computes the activity from `(t_s, elevator_deg)` samples in
/// time order. An empty or single-sample series has zero
/// activity except for `max_abs_deg`.
pub fn elevator_activity(samples: impl IntoIterator<Item = (f64, f64)>) -> ElevatorActivity {
    let mut activity = ElevatorActivity::default();
    let mut previous: Option<(f64, f64)> = None;
    let mut rate_square_sum = 0.0;
    let mut rate_count = 0_usize;
    let mut last_direction = 0_i32;
    for (t_s, delta_deg) in samples {
        activity.max_abs_deg = activity.max_abs_deg.max(delta_deg.abs());
        if let Some((prev_t_s, prev_delta_deg)) = previous {
            let increment = delta_deg - prev_delta_deg;
            activity.total_travel_deg += increment.abs();
            let dt_s = t_s - prev_t_s;
            if dt_s > 0.0 {
                let rate = increment / dt_s;
                rate_square_sum += rate * rate;
                rate_count += 1;
            }
            if increment.abs() > REVERSAL_EPS_DEG {
                let direction = if increment > 0.0 { 1 } else { -1 };
                if last_direction != 0 && direction != last_direction {
                    activity.sign_reversals += 1;
                }
                last_direction = direction;
            }
        }
        previous = Some((t_s, delta_deg));
    }
    if rate_count > 0 {
        activity.rate_rms_deg_s = (rate_square_sum / rate_count as f64).sqrt();
    }
    activity
}

/// Cutoff (Hz) separating the phugoid band (period ~10 s,
/// ~0.1 Hz) from high-frequency content: command chattering,
/// noise-following and step compensation live above it, the
/// oscillation the damper exists to suppress lives below it.
pub const HIGH_FREQUENCY_CUTOFF_HZ: f64 = 0.5;

/// RMS of the high-frequency component (above `cutoff_hz`) of
/// a `(t_s, value)` series, by one-pole high-pass filtering:
/// `hf = x - lowpass(x)` with `tau = 1 / (2 pi cutoff)`. The
/// low-pass state starts at the first sample, so a constant
/// series has exactly zero high-frequency content and a slow
/// phugoid-band sine passes only attenuated by
/// `f / sqrt(f^2 + cutoff^2)`. Applied to pitch rate q and to
/// elevator incidence, it measures whether the control itself
/// excites high-frequency oscillation, separately from the
/// low-frequency motion it is meant to damp.
pub fn high_frequency_rms(samples: impl IntoIterator<Item = (f64, f64)>, cutoff_hz: f64) -> f64 {
    let tau_s = 1.0 / (std::f64::consts::TAU * cutoff_hz);
    let mut low_pass: Option<f64> = None;
    let mut previous_t_s: Option<f64> = None;
    let mut square_sum = 0.0;
    let mut count = 0_usize;
    for (t_s, value) in samples {
        let state = *low_pass.get_or_insert(value);
        let dt_s = previous_t_s.map_or(0.0, |prev| (t_s - prev).max(0.0));
        let alpha = dt_s / (tau_s + dt_s);
        let updated = state + alpha * (value - state);
        low_pass = Some(updated);
        previous_t_s = Some(t_s);
        let hf = value - updated;
        square_sum += hf * hf;
        count += 1;
    }
    if count == 0 {
        0.0
    } else {
        (square_sum / count as f64).sqrt()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A held surface has no activity; a single excursion out
    /// and back counts both legs, one reversal, and the peak.
    #[test]
    fn excursion_counts_both_legs_and_one_reversal() {
        let held = elevator_activity([(0.0, 0.5), (1.0, 0.5), (2.0, 0.5)]);
        assert_eq!(held.total_travel_deg, 0.0);
        assert_eq!(held.rate_rms_deg_s, 0.0);
        assert_eq!(held.max_abs_deg, 0.5);
        assert_eq!(held.sign_reversals, 0);

        let excursion = elevator_activity([(0.0, 0.0), (1.0, 2.0), (2.0, 2.0), (3.0, -1.0)]);
        assert_eq!(excursion.total_travel_deg, 5.0);
        assert_eq!(excursion.max_abs_deg, 2.0);
        assert_eq!(excursion.sign_reversals, 1);
        // Rates 2, 0, -3 deg/s: RMS sqrt((4+0+9)/3).
        assert!((excursion.rate_rms_deg_s - (13.0_f64 / 3.0).sqrt()).abs() < 1e-12);
    }

    /// Chattering across zero accumulates travel and a reversal
    /// per flip, which is exactly what the metric must price.
    #[test]
    fn chattering_accumulates_travel_and_reversals() {
        let samples: Vec<(f64, f64)> = (0..=100)
            .map(|i| (i as f64 * 0.01, if i % 2 == 0 { 0.0 } else { 0.5 }))
            .collect();
        let activity = elevator_activity(samples);
        assert!((activity.total_travel_deg - 50.0).abs() < 1e-9);
        assert_eq!(activity.sign_reversals, 99);
        assert!((activity.rate_rms_deg_s - 50.0).abs() < 1e-9);
        assert_eq!(activity.composite_m(300.0, 0.1), 295.0);
    }

    /// Empty and single-sample series are zero activity, never
    /// NaN.
    #[test]
    fn degenerate_series_are_zero() {
        assert_eq!(elevator_activity([]), ElevatorActivity::default());
        let single = elevator_activity([(0.0, -1.5)]);
        assert_eq!(single.max_abs_deg, 1.5);
        assert_eq!(single.total_travel_deg, 0.0);
        assert_eq!(single.rate_rms_deg_s, 0.0);
    }

    /// The high-frequency RMS separates bands: a constant and a
    /// phugoid-band (0.1 Hz) sine stay small, a 5 Hz sine of
    /// the same amplitude passes almost whole.
    #[test]
    fn high_frequency_rms_separates_bands() {
        let sine = |freq_hz: f64| -> Vec<(f64, f64)> {
            (0..=4000)
                .map(|i| {
                    let t = i as f64 * 0.01;
                    (t, (std::f64::consts::TAU * freq_hz * t).sin())
                })
                .collect()
        };
        assert_eq!(
            high_frequency_rms([(0.0, 1.0), (1.0, 1.0)], HIGH_FREQUENCY_CUTOFF_HZ),
            0.0
        );
        let phugoid = high_frequency_rms(sine(0.1), HIGH_FREQUENCY_CUTOFF_HZ);
        assert!(phugoid < 0.2, "phugoid-band hf rms {phugoid}");
        let fast = high_frequency_rms(sine(5.0), HIGH_FREQUENCY_CUTOFF_HZ);
        assert!(fast > 0.65, "5 Hz hf rms {fast}");
    }
}

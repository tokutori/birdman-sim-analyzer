//! Damped-oscillation parameter estimation for an airspeed
//! series: `V(t) = V0 + a*tau + A*exp(-lambda*tau)*cos(omega*tau + phi)`
//! with `tau = t - t_ref`.
//!
//! This complements the extrema-based phugoid detector in
//! [`super::metrics`]: the detector reads a period and an
//! amplitude from smoothed extrema, while this fit also
//! estimates the decay rate `lambda` (and therefore a damping
//! ratio comparable with the linearized modes) and the linear
//! trend the glide is settling along. Both are reported side
//! by side; neither replaces the other, and a disagreement
//! between them is itself information about how clean the
//! oscillation is.
//!
//! Method: separable nonlinear least squares. For fixed
//! `(lambda, omega)` the remaining parameters `(V0, a, C, S)`
//! of `V0 + a*tau + exp(-lambda*tau)*(C cos(omega*tau) +
//! S sin(omega*tau))` are linear and solved exactly by normal
//! equations; `(lambda, omega)` are found by a deterministic
//! grid search over the phugoid band followed by Nelder–Mead
//! refinement. `A = hypot(C, S)` is the amplitude at
//! `tau = 0` and `phi = atan2(-S, C)`.
//!
//! Search band: period 2–20 s, decay rate -0.3–1.5 1/s. A
//! slightly negative `lambda` (growing oscillation) is
//! allowed so a near-undamped fit is not biased against a
//! boundary; the fitted sign is reported as-is.

/// One fitted damped oscillation. Amplitudes and `v0_mps`
/// refer to `tau = 0`, i.e. `t = t_ref_s`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DampedOscillationFit {
    /// Reference time (s): the first fitted sample's time.
    pub t_ref_s: f64,
    /// Baseline speed at `tau = 0` (m/s).
    pub v0_mps: f64,
    /// Linear trend (m/s per s).
    pub trend_mps_per_s: f64,
    /// Oscillation amplitude at `tau = 0` (m/s), non-negative.
    pub amplitude_mps: f64,
    /// Phase `phi` in `A cos(omega*tau + phi)` (rad).
    pub phase_rad: f64,
    /// Angular frequency (rad/s).
    pub omega_rad_s: f64,
    /// Period `2 pi / omega` (s).
    pub period_s: f64,
    /// Decay rate `lambda` (1/s); negative means growing.
    pub decay_per_s: f64,
    /// Damping ratio `lambda / sqrt(lambda^2 + omega^2)`,
    /// comparable with the linearized modes' damping ratio.
    pub damping_ratio: f64,
    /// Root-mean-square residual of the fit (m/s).
    pub rmse_mps: f64,
    /// Number of samples fitted.
    pub samples: usize,
}

impl DampedOscillationFit {
    /// Model value at time `t_s` (same time base as the
    /// fitted samples).
    pub fn predict(&self, t_s: f64) -> f64 {
        let tau = t_s - self.t_ref_s;
        self.v0_mps
            + self.trend_mps_per_s * tau
            + self.amplitude_mps
                * (-self.decay_per_s * tau).exp()
                * (self.omega_rad_s * tau + self.phase_rad).cos()
    }
}

/// Amplitude below which a fit is reported as not detected
/// alongside the phugoid detector: half its 0.08 m/s minimum
/// full swing, so the two estimators use the same noise floor.
pub const MIN_DETECTED_AMPLITUDE_MPS: f64 = 0.04;

const MIN_PERIOD_S: f64 = 2.0;
const MAX_PERIOD_S: f64 = 20.0;
const MIN_DECAY_PER_S: f64 = -0.3;
const MAX_DECAY_PER_S: f64 = 1.5;
const MIN_SAMPLES: usize = 16;

/// Solves the linear sub-problem for fixed `(lambda, omega)`:
/// returns `(sse, [v0, trend, c, s])`, or `None` when the
/// normal equations are singular. Columns are scaled to unit
/// RMS before forming the normal equations (the trend column
/// reaches tau = 25 s against unit oscillation columns).
fn linear_solve(samples: &[(f64, f64)], lambda: f64, omega: f64) -> Option<(f64, [f64; 4])> {
    let basis = |tau: f64| {
        let envelope = (-lambda * tau).exp();
        [
            1.0,
            tau,
            envelope * (omega * tau).cos(),
            envelope * (omega * tau).sin(),
        ]
    };
    let mut scales = [0.0; 4];
    for &(tau, _) in samples {
        let row = basis(tau);
        for (scale, value) in scales.iter_mut().zip(row) {
            *scale += value * value;
        }
    }
    for scale in &mut scales {
        *scale = (*scale / samples.len() as f64).sqrt();
        if *scale == 0.0 || !scale.is_finite() {
            return None;
        }
    }
    // Normal equations of the scaled system.
    let mut normal = [[0.0; 5]; 4]; // augmented
    for &(tau, value) in samples {
        let row = basis(tau);
        let scaled = [
            row[0] / scales[0],
            row[1] / scales[1],
            row[2] / scales[2],
            row[3] / scales[3],
        ];
        for i in 0..4 {
            for j in 0..4 {
                normal[i][j] += scaled[i] * scaled[j];
            }
            normal[i][4] += scaled[i] * value;
        }
    }
    // Gaussian elimination with partial pivoting.
    for column in 0..4 {
        let pivot = (column..4)
            .max_by(|&a, &b| normal[a][column].abs().total_cmp(&normal[b][column].abs()))
            .expect("rows remain");
        if normal[pivot][column].abs() < 1e-12 {
            return None;
        }
        normal.swap(column, pivot);
        let pivot_row = normal[column];
        for row in normal.iter_mut().skip(column + 1) {
            let factor = row[column] / pivot_row[column];
            for (entry, pivot_entry) in row.iter_mut().zip(pivot_row).skip(column) {
                *entry -= factor * pivot_entry;
            }
        }
    }
    let mut scaled_solution = [0.0; 4];
    for i in (0..4).rev() {
        let mut sum = normal[i][4];
        for j in (i + 1)..4 {
            sum -= normal[i][j] * scaled_solution[j];
        }
        scaled_solution[i] = sum / normal[i][i];
    }
    let solution = [
        scaled_solution[0] / scales[0],
        scaled_solution[1] / scales[1],
        scaled_solution[2] / scales[2],
        scaled_solution[3] / scales[3],
    ];
    let mut sse = 0.0;
    for &(tau, value) in samples {
        let row = basis(tau);
        let predicted: f64 = row.iter().zip(solution).map(|(b, x)| b * x).sum();
        sse += (value - predicted).powi(2);
    }
    sse.is_finite().then_some((sse, solution))
}

/// SSE at `(ln omega, lambda)`, with a quadratic penalty
/// outside the search band so Nelder–Mead stays inside it.
fn objective(samples: &[(f64, f64)], point: [f64; 2]) -> f64 {
    let omega = point[0].exp();
    let lambda = point[1];
    let (omega_lo, omega_hi) = (
        std::f64::consts::TAU / MAX_PERIOD_S,
        std::f64::consts::TAU / MIN_PERIOD_S,
    );
    let mut penalty = 0.0;
    if omega < omega_lo {
        penalty += (omega_lo - omega).powi(2);
    }
    if omega > omega_hi {
        penalty += (omega - omega_hi).powi(2);
    }
    if lambda < MIN_DECAY_PER_S {
        penalty += (MIN_DECAY_PER_S - lambda).powi(2);
    }
    if lambda > MAX_DECAY_PER_S {
        penalty += (lambda - MAX_DECAY_PER_S).powi(2);
    }
    if penalty > 0.0 {
        return 1e6 + 1e6 * penalty;
    }
    linear_solve(samples, lambda, omega).map_or(f64::INFINITY, |(sse, _)| sse)
}

/// Nelder–Mead refinement in two dimensions from `start`.
fn nelder_mead(samples: &[(f64, f64)], start: [f64; 2]) -> [f64; 2] {
    let mut simplex = [
        start,
        [start[0] + 0.02, start[1]],
        [start[0], start[1] + 0.02],
    ];
    let mut values: Vec<f64> = simplex.iter().map(|&p| objective(samples, p)).collect();
    for _ in 0..400 {
        let mut order: Vec<usize> = (0..3).collect();
        order.sort_by(|&a, &b| values[a].total_cmp(&values[b]));
        let (best, middle, worst) = (order[0], order[1], order[2]);
        let spread = (0..2)
            .map(|i| (simplex[worst][i] - simplex[best][i]).abs())
            .fold(0.0, f64::max);
        if spread < 1e-10 {
            break;
        }
        let centroid = [
            0.5 * (simplex[best][0] + simplex[middle][0]),
            0.5 * (simplex[best][1] + simplex[middle][1]),
        ];
        let reflected = [
            centroid[0] + (centroid[0] - simplex[worst][0]),
            centroid[1] + (centroid[1] - simplex[worst][1]),
        ];
        let reflected_value = objective(samples, reflected);
        if reflected_value < values[best] {
            let expanded = [
                centroid[0] + 2.0 * (centroid[0] - simplex[worst][0]),
                centroid[1] + 2.0 * (centroid[1] - simplex[worst][1]),
            ];
            let expanded_value = objective(samples, expanded);
            if expanded_value < reflected_value {
                simplex[worst] = expanded;
                values[worst] = expanded_value;
            } else {
                simplex[worst] = reflected;
                values[worst] = reflected_value;
            }
        } else if reflected_value < values[middle] {
            simplex[worst] = reflected;
            values[worst] = reflected_value;
        } else {
            let contracted = [
                centroid[0] + 0.5 * (simplex[worst][0] - centroid[0]),
                centroid[1] + 0.5 * (simplex[worst][1] - centroid[1]),
            ];
            let contracted_value = objective(samples, contracted);
            if contracted_value < values[worst] {
                simplex[worst] = contracted;
                values[worst] = contracted_value;
            } else {
                for i in [middle, worst] {
                    simplex[i] = [
                        simplex[best][0] + 0.5 * (simplex[i][0] - simplex[best][0]),
                        simplex[best][1] + 0.5 * (simplex[i][1] - simplex[best][1]),
                    ];
                    values[i] = objective(samples, simplex[i]);
                }
            }
        }
    }
    let best = (0..3)
        .min_by(|&a, &b| values[a].total_cmp(&values[b]))
        .expect("simplex");
    simplex[best]
}

/// Fits the damped-oscillation model to `(t_s, airspeed_mps)`
/// samples. `t_ref` is the first sample's time, so the
/// amplitude and baseline refer to the start of the fitted
/// window. Returns `None` for too few samples, non-finite or
/// non-increasing times, or a singular fit. A fit is returned
/// even when its amplitude is negligible; detection judgement
/// against [`MIN_DETECTED_AMPLITUDE_MPS`] is the caller's, so
/// the raw estimate stays available for inspection.
pub fn fit_damped_oscillation(samples: &[(f64, f64)]) -> Option<DampedOscillationFit> {
    if samples.len() < MIN_SAMPLES {
        return None;
    }
    if samples
        .iter()
        .any(|&(t, v)| !t.is_finite() || !v.is_finite())
        || samples.windows(2).any(|pair| pair[1].0 <= pair[0].0)
    {
        return None;
    }
    let t_ref_s = samples[0].0;
    let shifted: Vec<(f64, f64)> = samples.iter().map(|&(t, v)| (t - t_ref_s, v)).collect();

    // Deterministic grid over the band: log period (fine
    // enough that the phase drift across the window between
    // neighbouring grid periods stays small) x decay rate.
    let mut best: Option<(f64, [f64; 2])> = None;
    let period_steps = 400;
    for i in 0..=period_steps {
        let period = (MIN_PERIOD_S.ln()
            + (MAX_PERIOD_S.ln() - MIN_PERIOD_S.ln()) * i as f64 / period_steps as f64)
            .exp();
        let omega = std::f64::consts::TAU / period;
        for lambda in [-0.05, 0.0, 0.02, 0.05, 0.1, 0.2, 0.4, 0.8] {
            if let Some((sse, _)) = linear_solve(&shifted, lambda, omega)
                && best.is_none_or(|(best_sse, _)| sse < best_sse)
            {
                best = Some((sse, [omega.ln(), lambda]));
            }
        }
    }
    let (_, start) = best?;
    let [ln_omega, lambda] = nelder_mead(&shifted, start);
    let omega = ln_omega.exp();
    let (_, [v0_mps, trend_mps_per_s, c, s]) = linear_solve(&shifted, lambda, omega)?;
    let mut fit = DampedOscillationFit {
        t_ref_s,
        v0_mps,
        trend_mps_per_s,
        amplitude_mps: c.hypot(s),
        phase_rad: (-s).atan2(c),
        omega_rad_s: omega,
        period_s: std::f64::consts::TAU / omega,
        decay_per_s: lambda,
        damping_ratio: lambda / (lambda * lambda + omega * omega).sqrt(),
        rmse_mps: 0.0,
        samples: shifted.len(),
    };
    fit.rmse_mps = (samples
        .iter()
        .map(|&(t, v)| (v - fit.predict(t)).powi(2))
        .sum::<f64>()
        / samples.len() as f64)
        .sqrt();
    Some(fit)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Synthetic known damped oscillation on the phugoid
    /// window, sampled like a simulated series.
    fn synthetic(
        v0: f64,
        trend: f64,
        amplitude: f64,
        decay: f64,
        period: f64,
        phase: f64,
    ) -> Vec<(f64, f64)> {
        (0..=2500)
            .map(|tick| {
                let t = 5.0 + tick as f64 * 0.01;
                let tau = t - 5.0;
                (
                    t,
                    v0 + trend * tau
                        + amplitude
                            * (-decay * tau).exp()
                            * (std::f64::consts::TAU * tau / period + phase).cos(),
                )
            })
            .collect()
    }

    /// The estimator recovers period, amplitude, decay rate,
    /// trend and phase of a known damped oscillation at the
    /// measured phugoid scale (period 4.9 s).
    #[test]
    fn recovers_a_known_damped_oscillation() {
        let samples = synthetic(9.5, 0.01, 0.35, 0.08, 4.9, 0.7);
        let fit = fit_damped_oscillation(&samples).expect("fit");
        assert!((fit.period_s - 4.9).abs() < 0.05, "period {}", fit.period_s);
        assert!(
            (fit.amplitude_mps - 0.35).abs() < 0.02,
            "amplitude {}",
            fit.amplitude_mps
        );
        assert!(
            (fit.decay_per_s - 0.08).abs() < 0.01,
            "decay {}",
            fit.decay_per_s
        );
        assert!((fit.v0_mps - 9.5).abs() < 0.02, "v0 {}", fit.v0_mps);
        assert!(
            (fit.trend_mps_per_s - 0.01).abs() < 0.005,
            "trend {}",
            fit.trend_mps_per_s
        );
        assert!(
            (fit.phase_rad - 0.7).abs() < 0.05,
            "phase {}",
            fit.phase_rad
        );
        assert!(fit.rmse_mps < 0.005, "rmse {}", fit.rmse_mps);
        assert_eq!(fit.t_ref_s, 5.0);
        // Damping ratio against the analytic value.
        let omega = std::f64::consts::TAU / 4.9;
        let zeta = 0.08 / (0.08_f64.powi(2) + omega * omega).sqrt();
        assert!((fit.damping_ratio - zeta).abs() < 0.01);
        // predict() reproduces the generating series.
        for &(t, v) in samples.iter().step_by(250) {
            assert!((fit.predict(t) - v).abs() < 0.01, "t {t}");
        }
    }

    /// The model's own phugoid scale (period 9.58 s, decay
    /// 0.104 1/s from the linearization) is recovered as well:
    /// the estimator does not presuppose the measured period.
    #[test]
    fn recovers_the_model_scale_oscillation() {
        let samples = synthetic(9.25, -0.02, 0.55, 0.104, 9.58, -1.2);
        let fit = fit_damped_oscillation(&samples).expect("fit");
        assert!((fit.period_s - 9.58).abs() < 0.1, "period {}", fit.period_s);
        assert!(
            (fit.amplitude_mps - 0.55).abs() < 0.03,
            "amplitude {}",
            fit.amplitude_mps
        );
        assert!(
            (fit.decay_per_s - 0.104).abs() < 0.015,
            "decay {}",
            fit.decay_per_s
        );
    }

    /// Deterministic pseudo-noise at the measured log's scale
    /// does not break the recovery.
    #[test]
    fn recovers_under_deterministic_noise() {
        let mut samples = synthetic(9.85, 0.0, 0.18, 0.05, 4.54, 0.3);
        for (index, sample) in samples.iter_mut().enumerate() {
            // Hash-like deterministic noise, about +-0.03 m/s.
            let hash = ((index as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 40) as f64;
            sample.1 += 0.03 * (hash / (1_u64 << 24) as f64 - 0.5) * 2.0;
        }
        let fit = fit_damped_oscillation(&samples).expect("fit");
        assert!(
            (fit.period_s - 4.54).abs() < 0.15,
            "period {}",
            fit.period_s
        );
        assert!(
            (fit.amplitude_mps - 0.18).abs() < 0.04,
            "amplitude {}",
            fit.amplitude_mps
        );
        assert!(
            (fit.decay_per_s - 0.05).abs() < 0.03,
            "decay {}",
            fit.decay_per_s
        );
    }

    /// A steady series fits a negligible amplitude (below the
    /// shared detection floor), not a spurious oscillation.
    #[test]
    fn steady_series_has_negligible_amplitude() {
        let samples: Vec<(f64, f64)> = (0..=2500)
            .map(|tick| {
                let t = 5.0 + tick as f64 * 0.01;
                (t, 9.5 + 0.01 * (t - 5.0))
            })
            .collect();
        let fit = fit_damped_oscillation(&samples).expect("fit");
        assert!(
            fit.amplitude_mps < MIN_DETECTED_AMPLITUDE_MPS,
            "amplitude {}",
            fit.amplitude_mps
        );
    }

    /// Too few samples, reversed time and non-finite values
    /// are rejected rather than fitted.
    #[test]
    fn rejects_unfittable_input() {
        assert!(fit_damped_oscillation(&[(0.0, 9.5), (1.0, 9.5)]).is_none());
        let mut reversed = synthetic(9.5, 0.0, 0.2, 0.05, 4.9, 0.0);
        reversed.swap(10, 11);
        assert!(fit_damped_oscillation(&reversed).is_none());
        let mut non_finite = synthetic(9.5, 0.0, 0.2, 0.05, 4.9, 0.0);
        non_finite[100].1 = f64::NAN;
        assert!(fit_damped_oscillation(&non_finite).is_none());
    }
}

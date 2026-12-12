//! Identification sensitivity of the phugoid period to the
//! stability derivatives.
//!
//! The linearized model's phugoid period at the 9.25 m/s trim
//! is about 9.58 s, against 4.54 s (Ryukai) and 4.44 s (Ray)
//! measured with the shared detector in
//! [`super::metrics`]. This module asks the inverse question:
//! how far would each derivative — alone, in physically
//! correlated groups, and in arbitrary combination — have to
//! move from its extracted value for the linearized phugoid
//! period to reach the measured one? Derivatives are scaled
//! multiplicatively (sign-preserving), the trim point,
//! geometry, mass and inertia are held fixed, and the state
//! matrix is reassembled through
//! [`Linearization::with_derivatives`]. Nothing here changes
//! the aircraft data; it bounds what derivative
//! mis-identification could explain.
//!
//! Screening bands: ±30% (scale 0.7–1.3) stands for a generous
//! identification error on an extracted derivative, and a
//! factor of two (0.5–2.0) for an extreme one. These are
//! screening conventions for this study, not measured
//! uncertainties; the required-scale columns state the exact
//! factor each derivative would need, so the judgement does
//! not rest on the bands alone.
//!
//! `Cm_delta_e` does not enter the open-loop state matrix
//! (tail incidence held at trim), so its sensitivity is
//! exactly zero by construction: no error in it can move the
//! bare-aircraft phugoid period. It would matter only through
//! a pilot or controller closing the loop.

use super::linearization::{Linearization, StabilityDerivatives, linearize};

/// Measured phugoid periods (s) from the shared detector:
/// Ryukai (TORICA 25th) and Ray (24th), `results/metrics.md`.
pub const MEASURED_PERIOD_RYUKAI_S: f64 = 4.54;
pub const MEASURED_PERIOD_RAY_S: f64 = 4.44;

/// One derivative under study.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Derivative {
    ClAlpha,
    CmAlpha,
    CmQ,
    ClQ,
    CmAlphaDot,
    CmDeltaE,
}

impl Derivative {
    pub const ALL: [Derivative; 6] = [
        Derivative::ClAlpha,
        Derivative::CmAlpha,
        Derivative::CmQ,
        Derivative::ClQ,
        Derivative::CmAlphaDot,
        Derivative::CmDeltaE,
    ];

    /// The five derivatives that enter the open-loop state
    /// matrix (all but `Cm_delta_e`).
    pub const EFFECTIVE: [Derivative; 5] = [
        Derivative::ClAlpha,
        Derivative::CmAlpha,
        Derivative::CmQ,
        Derivative::ClQ,
        Derivative::CmAlphaDot,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Derivative::ClAlpha => "CL_alpha",
            Derivative::CmAlpha => "Cm_alpha",
            Derivative::CmQ => "Cm_q",
            Derivative::ClQ => "CL_q",
            Derivative::CmAlphaDot => "Cm_alpha_dot",
            Derivative::CmDeltaE => "Cm_delta_e",
        }
    }

    pub fn value(self, derivatives: StabilityDerivatives) -> f64 {
        match self {
            Derivative::ClAlpha => derivatives.cl_alpha,
            Derivative::CmAlpha => derivatives.cm_alpha,
            Derivative::CmQ => derivatives.cm_q,
            Derivative::ClQ => derivatives.cl_q,
            Derivative::CmAlphaDot => derivatives.cm_alpha_dot,
            Derivative::CmDeltaE => derivatives.cm_delta_e,
        }
    }

    /// The derivative set with this derivative scaled by
    /// `scale` (sign-preserving), the rest at baseline.
    pub fn scaled(self, baseline: StabilityDerivatives, scale: f64) -> StabilityDerivatives {
        let mut derivatives = baseline;
        match self {
            Derivative::ClAlpha => derivatives.cl_alpha *= scale,
            Derivative::CmAlpha => derivatives.cm_alpha *= scale,
            Derivative::CmQ => derivatives.cm_q *= scale,
            Derivative::ClQ => derivatives.cl_q *= scale,
            Derivative::CmAlphaDot => derivatives.cm_alpha_dot *= scale,
            Derivative::CmDeltaE => derivatives.cm_delta_e *= scale,
        }
        derivatives
    }
}

/// Applies per-derivative scales (in [`Derivative::EFFECTIVE`]
/// order) to a baseline set; `Cm_delta_e` stays at baseline
/// because it cannot affect the open-loop modes.
fn scaled_set(baseline: StabilityDerivatives, scales: &[f64; 5]) -> StabilityDerivatives {
    let mut derivatives = baseline;
    for (derivative, scale) in Derivative::EFFECTIVE.iter().zip(scales) {
        derivatives = derivative.scaled(derivatives, *scale);
    }
    derivatives
}

/// Phugoid period (s) of the baseline trim reassembled with a
/// substituted derivative set; `None` when the long-period
/// pair does not exist (merged into real modes).
fn period_with(base: &Linearization, derivatives: StabilityDerivatives) -> Option<f64> {
    base.with_derivatives(derivatives).phugoid_period_s()
}

/// Required common scale for a one-parameter family
/// `derivatives(scale)` to bring the phugoid period to
/// `target_s`, searched over scale in [0.02, 50] on a log
/// grid and refined by bisection. When several crossings
/// exist the one closest to scale 1 (smallest identification
/// error) is returned; `None` when the period never reaches
/// the target in the searched range.
fn required_scale<F: Fn(f64) -> StabilityDerivatives>(
    base: &Linearization,
    family: F,
    target_s: f64,
) -> Option<f64> {
    let (lo, hi) = (0.02_f64.ln(), 50.0_f64.ln());
    let steps = 800;
    let mut previous: Option<(f64, f64)> = None; // (log scale, period - target)
    let mut crossings: Vec<f64> = Vec::new();
    for i in 0..=steps {
        let log_scale = lo + (hi - lo) * i as f64 / steps as f64;
        let residual = period_with(base, family(log_scale.exp())).map(|period| period - target_s);
        if let (Some((prev_log, prev_residual)), Some(residual)) = (previous, residual)
            && prev_residual * residual <= 0.0
            && prev_residual != residual
        {
            // Bisection on log scale between the bracketing grid points.
            let (mut a, mut b) = (prev_log, log_scale);
            let mut fa = prev_residual;
            for _ in 0..80 {
                let mid = 0.5 * (a + b);
                let Some(period) = period_with(base, family(mid.exp())) else {
                    break;
                };
                let fm = period - target_s;
                if fa * fm <= 0.0 {
                    b = mid;
                } else {
                    a = mid;
                    fa = fm;
                }
            }
            crossings.push((0.5 * (a + b)).exp());
        }
        previous = residual.map(|residual| (log_scale, residual));
    }
    crossings
        .into_iter()
        .min_by(|a, b| a.ln().abs().total_cmp(&b.ln().abs()))
}

/// Sensitivity of the phugoid period to one derivative.
#[derive(Clone, Copy, Debug)]
pub struct SingleSensitivity {
    pub derivative: Derivative,
    pub baseline_value: f64,
    /// d(ln period) / d(ln scale) at scale 1 (central
    /// difference, ±1%): the local elasticity.
    pub elasticity: f64,
    /// Phugoid period at scale 0.7 / 1.3 (±30% band edges).
    pub period_at_0_7: Option<f64>,
    pub period_at_1_3: Option<f64>,
    /// Phugoid period at scale 0.5 / 2.0 (factor-two edges).
    pub period_at_0_5: Option<f64>,
    pub period_at_2_0: Option<f64>,
    /// Shortest period found on the scale scan [0.02, 50]
    /// and the scale achieving it: for derivatives that
    /// cannot reach the measured period, this is how close
    /// they get even at absurd scales.
    pub scan_min_period_s: Option<f64>,
    pub scan_min_scale: Option<f64>,
    /// Scale that alone reaches the Ryukai / Ray period.
    pub required_scale_ryukai: Option<f64>,
    pub required_scale_ray: Option<f64>,
}

/// A physically correlated group scaled by one common factor.
#[derive(Clone, Copy, Debug)]
pub struct GroupSensitivity {
    pub name: &'static str,
    pub members: &'static str,
    pub period_at_0_7: Option<f64>,
    pub period_at_1_3: Option<f64>,
    pub period_at_0_5: Option<f64>,
    pub period_at_2_0: Option<f64>,
    pub required_scale_ryukai: Option<f64>,
    pub required_scale_ray: Option<f64>,
}

/// Minimum phugoid period reachable inside a scale box over
/// the five effective derivatives, with the achieving scales.
#[derive(Clone, Copy, Debug)]
pub struct BoxMinimum {
    pub bound: f64,
    pub min_period_s: Option<f64>,
    pub scales: [f64; 5],
}

/// Best pair: minimum period inside the factor-two box over
/// two derivatives, the rest at baseline.
#[derive(Clone, Copy, Debug)]
pub struct PairMinimum {
    pub pair: (Derivative, Derivative),
    pub min_period_s: Option<f64>,
    pub scales: (f64, f64),
}

/// The full sensitivity study at one trim speed.
#[derive(Clone, Debug)]
pub struct SensitivityStudy {
    pub speed_mps: f64,
    pub baseline_period_s: f64,
    pub singles: Vec<SingleSensitivity>,
    pub groups: Vec<GroupSensitivity>,
    pub box_minima: Vec<BoxMinimum>,
    /// Smallest uniform bound b (every effective derivative
    /// free in [1/b, b]) whose box minimum reaches the Ryukai
    /// period; `None` if even b = 10 cannot.
    pub smallest_uniform_bound_ryukai: Option<f64>,
    pub pair_minima: Vec<PairMinimum>,
}

fn single_sensitivity(base: &Linearization, derivative: Derivative) -> SingleSensitivity {
    let baseline = base.derivatives();
    let period_at = |scale: f64| period_with(base, derivative.scaled(baseline, scale));
    let elasticity = match (period_at(0.99), period_at(1.01)) {
        (Some(lo), Some(hi)) => (hi.ln() - lo.ln()) / (1.01_f64.ln() - 0.99_f64.ln()),
        _ => f64::NAN,
    };
    let (scan_min_period_s, scan_min_scale) = {
        let (lo, hi) = (0.02_f64.ln(), 50.0_f64.ln());
        let mut best: Option<(f64, f64)> = None;
        for i in 0..=800 {
            let scale = (lo + (hi - lo) * i as f64 / 800.0).exp();
            if let Some(period) = period_at(scale)
                && best.is_none_or(|(best_period, _)| period < best_period)
            {
                best = Some((period, scale));
            }
        }
        match best {
            Some((period, scale)) => (Some(period), Some(scale)),
            None => (None, None),
        }
    };
    SingleSensitivity {
        derivative,
        baseline_value: derivative.value(baseline),
        elasticity,
        period_at_0_7: period_at(0.7),
        period_at_1_3: period_at(1.3),
        period_at_0_5: period_at(0.5),
        period_at_2_0: period_at(2.0),
        scan_min_period_s,
        scan_min_scale,
        required_scale_ryukai: required_scale(
            base,
            |scale| derivative.scaled(baseline, scale),
            MEASURED_PERIOD_RYUKAI_S,
        ),
        required_scale_ray: required_scale(
            base,
            |scale| derivative.scaled(baseline, scale),
            MEASURED_PERIOD_RAY_S,
        ),
    }
}

fn group_sensitivity<F: Fn(f64) -> StabilityDerivatives>(
    base: &Linearization,
    name: &'static str,
    members: &'static str,
    family: F,
) -> GroupSensitivity {
    let period_at = |scale: f64| period_with(base, family(scale));
    GroupSensitivity {
        name,
        members,
        period_at_0_7: period_at(0.7),
        period_at_1_3: period_at(1.3),
        period_at_0_5: period_at(0.5),
        period_at_2_0: period_at(2.0),
        required_scale_ryukai: required_scale(base, &family, MEASURED_PERIOD_RYUKAI_S),
        required_scale_ray: required_scale(base, &family, MEASURED_PERIOD_RAY_S),
    }
}

/// Pattern-search minimization of the phugoid period over log
/// scales in `[ln lo, ln hi]^n`, from several starts (centre
/// and every corner). Deterministic; the objective is smooth
/// wherever the phugoid pair exists, and `None` (merged
/// modes) is treated as +infinity so the search stays in the
/// oscillatory region.
fn minimize_period<F: Fn(&[f64]) -> Option<f64>>(
    objective: F,
    dimensions: usize,
    lo: f64,
    hi: f64,
) -> (Option<f64>, Vec<f64>) {
    let (log_lo, log_hi) = (lo.ln(), hi.ln());
    let value = |log_scales: &[f64]| {
        let scales: Vec<f64> = log_scales.iter().map(|x| x.exp()).collect();
        objective(&scales).unwrap_or(f64::INFINITY)
    };
    let mut starts: Vec<Vec<f64>> = vec![vec![0.0; dimensions]];
    for mask in 0..(1_usize << dimensions) {
        starts.push(
            (0..dimensions)
                .map(|i| if mask & (1 << i) != 0 { log_hi } else { log_lo })
                .collect(),
        );
    }
    let mut best: (f64, Vec<f64>) = (f64::INFINITY, vec![0.0; dimensions]);
    for start in starts {
        let mut point: Vec<f64> = start.iter().map(|x| x.clamp(log_lo, log_hi)).collect();
        let mut point_value = value(&point);
        let mut step = 0.25 * (log_hi - log_lo);
        while step > 1e-5 {
            let mut improved = false;
            for i in 0..dimensions {
                for direction in [step, -step] {
                    let mut candidate = point.clone();
                    candidate[i] = (candidate[i] + direction).clamp(log_lo, log_hi);
                    let candidate_value = value(&candidate);
                    if candidate_value < point_value - 1e-12 {
                        point = candidate;
                        point_value = candidate_value;
                        improved = true;
                    }
                }
            }
            if !improved {
                step *= 0.5;
            }
        }
        if point_value < best.0 {
            best = (point_value, point);
        }
    }
    let scales: Vec<f64> = best.1.iter().map(|x| x.exp()).collect();
    (best.0.is_finite().then_some(best.0), scales)
}

fn box_minimum(base: &Linearization, bound: f64) -> BoxMinimum {
    let baseline = base.derivatives();
    let (min_period_s, scales) = minimize_period(
        |scales| {
            let array: [f64; 5] = scales.try_into().expect("five scales");
            period_with(base, scaled_set(baseline, &array))
        },
        5,
        1.0 / bound,
        bound,
    );
    BoxMinimum {
        bound,
        min_period_s,
        scales: scales.try_into().expect("five scales"),
    }
}

fn pair_minimum(base: &Linearization, pair: (Derivative, Derivative)) -> PairMinimum {
    let baseline = base.derivatives();
    let (min_period_s, scales) = minimize_period(
        |scales| {
            let derivatives = pair.1.scaled(pair.0.scaled(baseline, scales[0]), scales[1]);
            period_with(base, derivatives)
        },
        2,
        0.5,
        2.0,
    );
    PairMinimum {
        pair,
        min_period_s,
        scales: (scales[0], scales[1]),
    }
}

/// Runs the sensitivity study at `speed_mps`.
pub fn study(speed_mps: f64) -> SensitivityStudy {
    let base = linearize(speed_mps);
    let baseline = base.derivatives();
    let singles = Derivative::ALL
        .iter()
        .map(|&derivative| single_sensitivity(&base, derivative))
        .collect();
    // Correlated groups. The tail group is the strip-relation
    // family: CL_q, Cm_q, Cm_alpha_dot and Cm_delta_e are all
    // proportional to the tail lift slope (efficiency,
    // geometry), so one mis-estimated tail slope moves them
    // together. The static pair is a screening combination
    // only: CL_alpha and Cm_alpha come from the same polar,
    // but no single physical parameter scales both.
    let tail_group = |scale: f64| {
        let mut derivatives = baseline;
        derivatives.cl_q *= scale;
        derivatives.cm_q *= scale;
        derivatives.cm_alpha_dot *= scale;
        derivatives.cm_delta_e *= scale;
        derivatives
    };
    let static_pair = |scale: f64| {
        let mut derivatives = baseline;
        derivatives.cl_alpha *= scale;
        derivatives.cm_alpha *= scale;
        derivatives
    };
    let all_effective = |scale: f64| scaled_set(baseline, &[scale; 5]);
    let groups = vec![
        group_sensitivity(
            &base,
            "tail-slope group",
            "CL_q, Cm_q, Cm_alpha_dot, Cm_delta_e",
            tail_group,
        ),
        group_sensitivity(
            &base,
            "static pair (screening)",
            "CL_alpha, Cm_alpha",
            static_pair,
        ),
        group_sensitivity(
            &base,
            "all effective, common scale",
            "CL_alpha, Cm_alpha, Cm_q, CL_q, Cm_alpha_dot",
            all_effective,
        ),
    ];
    let box_minima = [1.3, 2.0, 3.0]
        .iter()
        .map(|&bound| box_minimum(&base, bound))
        .collect();
    // Smallest uniform bound reaching the Ryukai period:
    // bisection on the box minimum (non-increasing in bound).
    let smallest_uniform_bound_ryukai = {
        let reaches = |bound: f64| {
            box_minimum(&base, bound)
                .min_period_s
                .is_some_and(|period| period <= MEASURED_PERIOD_RYUKAI_S)
        };
        if !reaches(10.0) {
            None
        } else {
            let (mut lo, mut hi) = (1.0_f64, 10.0_f64);
            for _ in 0..24 {
                let mid = (lo * hi).sqrt();
                if reaches(mid) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            Some(hi)
        }
    };
    let mut pair_minima = Vec::new();
    for i in 0..Derivative::EFFECTIVE.len() {
        for j in (i + 1)..Derivative::EFFECTIVE.len() {
            pair_minima.push(pair_minimum(
                &base,
                (Derivative::EFFECTIVE[i], Derivative::EFFECTIVE[j]),
            ));
        }
    }
    pair_minima.sort_by(|a, b| {
        a.min_period_s
            .unwrap_or(f64::INFINITY)
            .total_cmp(&b.min_period_s.unwrap_or(f64::INFINITY))
    });
    SensitivityStudy {
        speed_mps,
        baseline_period_s: base.phugoid_period_s().unwrap_or(f64::NAN),
        singles,
        groups,
        box_minima,
        smallest_uniform_bound_ryukai,
        pair_minima,
    }
}

fn fmt_period(period: Option<f64>) -> String {
    period.map_or("none".to_string(), |period| format!("{period:.2}"))
}

fn fmt_scale(scale: Option<f64>) -> String {
    scale.map_or("unreachable".to_string(), |scale| format!("{scale:.3}"))
}

/// Human-readable (Markdown) sensitivity report.
pub fn report(speed_mps: f64) -> String {
    let study = study(speed_mps);
    let mut text = format!(
        "derivative sensitivity of the phugoid period at trim speed {:.2} m/s\n\
         baseline phugoid period {:.2} s; measured {:.2} s (Ryukai), {:.2} s (Ray)\n\
         derivatives scaled multiplicatively, trim point held fixed; \
         Cm_delta_e does not enter the open-loop state matrix\n\n\
         | derivative | baseline | elasticity dlnT/dlns | T at 0.7 | T at 1.3 | T at 0.5 | T at 2.0 | scan min T (scale) | scale for Ryukai | scale for Ray |\n\
         |---|---:|---:|---:|---:|---:|---:|---|---:|---:|\n",
        study.speed_mps, study.baseline_period_s, MEASURED_PERIOD_RYUKAI_S, MEASURED_PERIOD_RAY_S,
    );
    for single in &study.singles {
        text.push_str(&format!(
            "| {} | {:+.4} | {:+.3} | {} | {} | {} | {} | {} ({}) | {} | {} |\n",
            single.derivative.name(),
            single.baseline_value,
            single.elasticity,
            fmt_period(single.period_at_0_7),
            fmt_period(single.period_at_1_3),
            fmt_period(single.period_at_0_5),
            fmt_period(single.period_at_2_0),
            fmt_period(single.scan_min_period_s),
            fmt_scale(single.scan_min_scale),
            fmt_scale(single.required_scale_ryukai),
            fmt_scale(single.required_scale_ray),
        ));
    }
    text.push_str(
        "\ncorrelated groups (common scale):\n\n\
         | group | members | T at 0.7 | T at 1.3 | T at 0.5 | T at 2.0 | scale for Ryukai | scale for Ray |\n\
         |---|---|---:|---:|---:|---:|---:|---:|\n",
    );
    for group in &study.groups {
        text.push_str(&format!(
            "| {} | {} | {} | {} | {} | {} | {} | {} |\n",
            group.name,
            group.members,
            fmt_period(group.period_at_0_7),
            fmt_period(group.period_at_1_3),
            fmt_period(group.period_at_0_5),
            fmt_period(group.period_at_2_0),
            fmt_scale(group.required_scale_ryukai),
            fmt_scale(group.required_scale_ray),
        ));
    }
    text.push_str(
        "\nminimum period inside a uniform scale box over the five effective derivatives\n\
         (scales in CL_alpha, Cm_alpha, Cm_q, CL_q, Cm_alpha_dot order):\n\n",
    );
    for minimum in &study.box_minima {
        text.push_str(&format!(
            "- bound {:.1} (scales in [{:.3}, {:.1}]): min period {} s at scales [{:.3}, {:.3}, {:.3}, {:.3}, {:.3}]\n",
            minimum.bound,
            1.0 / minimum.bound,
            minimum.bound,
            fmt_period(minimum.min_period_s),
            minimum.scales[0],
            minimum.scales[1],
            minimum.scales[2],
            minimum.scales[3],
            minimum.scales[4],
        ));
    }
    text.push_str(&format!(
        "- smallest uniform bound reaching {:.2} s: {}\n",
        MEASURED_PERIOD_RYUKAI_S,
        study
            .smallest_uniform_bound_ryukai
            .map_or("none up to 10".to_string(), |bound| format!("{bound:.3}")),
    ));
    text.push_str(
        "\nbest pairs inside the factor-two box (rest at baseline), shortest period first:\n\n",
    );
    for pair in &study.pair_minima {
        text.push_str(&format!(
            "- {} x {:.3}, {} x {:.3}: min period {} s\n",
            pair.pair.0.name(),
            pair.scales.0,
            pair.pair.1.name(),
            pair.scales.1,
            fmt_period(pair.min_period_s),
        ));
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Cm_delta_e cannot move the open-loop phugoid: scaling
    /// it alone leaves the eigenvalues bit-identical.
    #[test]
    fn cm_delta_e_has_exactly_no_open_loop_effect() {
        let base = linearize(9.25);
        let scaled = base.with_derivatives(Derivative::CmDeltaE.scaled(base.derivatives(), 3.0));
        assert_eq!(base.eigenvalues, scaled.eigenvalues);
        assert_eq!(base.a_matrix, scaled.a_matrix);
    }

    /// Substituting the baseline derivative set reproduces the
    /// baseline linearization exactly (the sensitivity path
    /// cannot drift from the reported numbers).
    #[test]
    fn baseline_substitution_is_identity() {
        let base = linearize(9.25);
        let same = base.with_derivatives(base.derivatives());
        assert_eq!(base.eigenvalues, same.eigenvalues);
        assert_eq!(base.a_matrix, same.a_matrix);
        let period = base.phugoid_period_s().expect("phugoid");
        assert!((period - 9.58).abs() < 0.05, "period {period}");
    }

    /// The headline judgement, pinned as a regression test:
    /// no single derivative reaches the measured period
    /// within a factor of two, and the ±30% box over all five
    /// effective derivatives cannot either.
    #[test]
    fn measured_period_is_outside_single_and_box_screening_bands() {
        let base = linearize(9.25);
        for derivative in Derivative::ALL {
            let single = single_sensitivity(&base, derivative);
            for period in [
                single.period_at_0_7,
                single.period_at_1_3,
                single.period_at_0_5,
                single.period_at_2_0,
            ]
            .into_iter()
            .flatten()
            {
                assert!(
                    period > MEASURED_PERIOD_RYUKAI_S + 0.5,
                    "{} reaches {period} s inside the factor-two band",
                    derivative.name()
                );
            }
        }
        let box30 = box_minimum(&base, 1.3);
        let min_period = box30.min_period_s.expect("box minimum exists");
        assert!(
            min_period > MEASURED_PERIOD_RYUKAI_S + 0.5,
            "±30% box min period {min_period} s"
        );
    }
}

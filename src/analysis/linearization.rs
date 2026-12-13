//! Longitudinal linearization and stability-derivative
//! extraction at a trim point.
//!
//! `CL_alpha`, `Cm_alpha` (and `CD_alpha`) come from central
//! numerical differentiation of the whole-aircraft static
//! polar at the trim alpha. The rate derivatives the static
//! polar cannot contain — `CL_q`, `Cm_q`, `Cm_alpha_dot`,
//! `Cm_delta_e` — are extracted from the tail geometry by the
//! standard strip relations (tail lift slope from its aspect
//! ratio, downwash gradient from the wing lift slope), with
//! every assumption stated in the output. Sign conventions:
//! alpha/q positive nose-up, elevator incidence positive
//! nose-down (the physics tick's convention), derivatives per
//! radian, rate derivatives per nondimensional rate
//! `q_hat = q c / (2 V)`, `alpha_dot_hat = alpha_dot c / (2 V)`.
//!
//! The 4-state longitudinal model `[u, alpha, q, theta]` is
//! assembled from those derivatives and its eigenvalues
//! (short-period and phugoid modes) are computed from the
//! characteristic polynomial (Faddeev–LeVerrier) by
//! Durand–Kerner iteration. This is an analysis output only;
//! nothing here feeds control.

use crate::aircraft::data::POLAR_ROWS;
use crate::aircraft::{AIR_DENSITY_KG_M3, GRAVITY_MPS2, RewriteAircraft};

/// Tail geometry (bundled aircraft document): horizontal tail
/// area/span and its quarter-chord station aft of the datum.
const TAIL_AREA_M2: f64 = 1.813;
const TAIL_SPAN_M: f64 = 3.36;
const TAIL_ARM_M: f64 = 2.9;
/// Tail efficiency (document tail aerodynamics).
const TAIL_EFFICIENCY: f64 = 0.7;
/// Total mass (airframe 47 kg + pilot 57 kg) and pitch
/// inertia about the datum (document values).
const TOTAL_MASS_KG: f64 = 104.0;
/// Pilot mass (kg): the moving mass of the CG-shift
/// control channel.
const PILOT_MASS_KG: f64 = 57.0;
const IYY_KG_M2: f64 = 50.7894;

/// Interpolated polar coefficients at one alpha:
/// (CL, CD total, Cm).
fn polar_coefficients(alpha_rad: f64) -> (f64, f64, f64) {
    let rows = POLAR_ROWS;
    if alpha_rad <= rows[0].alpha_rad {
        let row = &rows[0];
        return (
            row.lift,
            row.induced_drag + row.profile_drag,
            row.pitch_moment,
        );
    }
    for pair in rows.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        if alpha_rad <= b.alpha_rad {
            let f = (alpha_rad - a.alpha_rad) / (b.alpha_rad - a.alpha_rad);
            let lerp = |x: f64, y: f64| x + f * (y - x);
            return (
                lerp(a.lift, b.lift),
                lerp(
                    a.induced_drag + a.profile_drag,
                    b.induced_drag + b.profile_drag,
                ),
                lerp(a.pitch_moment, b.pitch_moment),
            );
        }
    }
    let row = &rows[rows.len() - 1];
    (
        row.lift,
        row.induced_drag + row.profile_drag,
        row.pitch_moment,
    )
}

/// The stability derivatives entering the linearization, as one
/// value so a sensitivity study can substitute a perturbed set
/// and reassemble the state matrix at the same trim point
/// (trim state, geometry and mass held fixed: the question is
/// what derivative error alone does to the modes, not where a
/// different aircraft would trim). `CD_alpha` rides along
/// because the speed row needs it, although the sensitivity
/// study does not vary it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StabilityDerivatives {
    pub cl_alpha: f64,
    pub cd_alpha: f64,
    pub cm_alpha: f64,
    pub cl_q: f64,
    pub cm_q: f64,
    pub cm_alpha_dot: f64,
    pub cm_delta_e: f64,
}

/// Stability derivatives and longitudinal modes at one trim.
#[derive(Clone, Copy, Debug)]
pub struct Linearization {
    pub speed_mps: f64,
    pub trim_alpha_rad: f64,
    pub trim_pitch_rad: f64,
    pub cl: f64,
    pub cd: f64,
    pub cl_alpha: f64,
    pub cd_alpha: f64,
    pub cm_alpha: f64,
    pub cl_q: f64,
    pub cm_q: f64,
    pub cm_alpha_dot: f64,
    pub cm_delta_e: f64,
    /// Trim pitch-moment coefficient (the `Cm_u` term uses it).
    pub cm: f64,
    /// Reference area and mean chord the state matrix was
    /// assembled with; kept so [`Self::with_derivatives`] can
    /// reassemble at the identical trim point.
    pub area_m2: f64,
    pub chord_m: f64,
    /// State matrix for [u (m/s), alpha (rad), q (rad/s),
    /// theta (rad)].
    pub a_matrix: [[f64; 4]; 4],
    /// Eigenvalues as (real, imag) pairs, sorted by period
    /// (fastest oscillation first; real modes last).
    pub eigenvalues: [(f64, f64); 4],
}

impl Linearization {
    /// Oscillation period (s) of a complex eigenvalue pair.
    pub fn period_s(eigenvalue: (f64, f64)) -> Option<f64> {
        (eigenvalue.1.abs() > 1e-9).then(|| std::f64::consts::TAU / eigenvalue.1.abs())
    }

    /// The derivative set this linearization was assembled from.
    pub fn derivatives(&self) -> StabilityDerivatives {
        StabilityDerivatives {
            cl_alpha: self.cl_alpha,
            cd_alpha: self.cd_alpha,
            cm_alpha: self.cm_alpha,
            cl_q: self.cl_q,
            cm_q: self.cm_q,
            cm_alpha_dot: self.cm_alpha_dot,
            cm_delta_e: self.cm_delta_e,
        }
    }

    /// The same trim point reassembled with a substituted
    /// derivative set. Trim state, geometry, mass and inertia
    /// are unchanged; only the derivatives (and therefore the
    /// state matrix and eigenvalues) move. `Cm_delta_e` does
    /// not enter the open-loop state matrix at all (the tail
    /// incidence is held at trim), so substituting it alone
    /// returns identical eigenvalues — a fact the sensitivity
    /// study relies on rather than assumes.
    pub fn with_derivatives(&self, derivatives: StabilityDerivatives) -> Linearization {
        let a_matrix = assemble_state_matrix(
            self.speed_mps,
            self.trim_pitch_rad - self.trim_alpha_rad,
            self.cl,
            self.cd,
            self.cm,
            self.area_m2,
            self.chord_m,
            derivatives,
        );
        let mut eigenvalues = eigenvalues_4x4(&a_matrix);
        eigenvalues.sort_by(|a, b| {
            b.1.abs()
                .total_cmp(&a.1.abs())
                .then_with(|| b.0.total_cmp(&a.0))
        });
        Linearization {
            cl_alpha: derivatives.cl_alpha,
            cd_alpha: derivatives.cd_alpha,
            cm_alpha: derivatives.cm_alpha,
            cl_q: derivatives.cl_q,
            cm_q: derivatives.cm_q,
            cm_alpha_dot: derivatives.cm_alpha_dot,
            cm_delta_e: derivatives.cm_delta_e,
            a_matrix,
            eigenvalues,
            ..*self
        }
    }

    /// The phugoid (long-period) eigenvalue: the oscillatory
    /// pair with the smaller |imag|, as named in [`report`].
    /// `None` when fewer than two oscillatory pairs exist, so a
    /// lone short-period pair is never misread as the phugoid.
    pub fn phugoid_eigenvalue(&self) -> Option<(f64, f64)> {
        let mut oscillatory = self.eigenvalues.iter().filter(|e| e.1 > 1e-9);
        let first = oscillatory.next()?;
        let second = oscillatory.next()?;
        Some(if first.1 <= second.1 { *first } else { *second })
    }

    /// Phugoid period (s), when the phugoid pair exists.
    pub fn phugoid_period_s(&self) -> Option<f64> {
        self.phugoid_eigenvalue().and_then(Linearization::period_s)
    }

    /// Damping ratio of a complex eigenvalue.
    pub fn damping_ratio(eigenvalue: (f64, f64)) -> f64 {
        let magnitude = eigenvalue.0.hypot(eigenvalue.1);
        if magnitude > 0.0 {
            -eigenvalue.0 / magnitude
        } else {
            0.0
        }
    }

    /// The short-period eigenvalue: the oscillatory pair
    /// with the larger |imag|.
    pub fn short_period_eigenvalue(&self) -> Option<(f64, f64)> {
        let mut oscillatory = self.eigenvalues.iter().filter(|e| e.1 > 1e-9);
        let first = oscillatory.next()?;
        let second = oscillatory.next()?;
        Some(if first.1 >= second.1 { *first } else { *second })
    }

    /// Control anticipation parameter
    /// `CAP = omega_nsp^2 / (n / alpha)` with
    /// `n / alpha = qbar S CL_alpha / (m g)` in g/rad, the
    /// MIL-F-8785C short-period criterion quantity.
    pub fn cap(&self) -> Option<f64> {
        let eigenvalue = self.short_period_eigenvalue()?;
        let omega_nsp = eigenvalue.0.hypot(eigenvalue.1);
        let qbar = 0.5 * AIR_DENSITY_KG_M3 * self.speed_mps * self.speed_mps;
        let n_per_alpha = qbar * self.area_m2 * self.cl_alpha / (TOTAL_MASS_KG * GRAVITY_MPS2);
        (n_per_alpha > 0.0).then(|| omega_nsp * omega_nsp / n_per_alpha)
    }

    /// Pitch-attitude bandwidth and phase delay
    /// (MIL-F-8785C / ADS-33 definitions) for one control
    /// channel: `omega_bw` is the frequency where the
    /// phase of theta/command crosses -135 degrees, and
    /// `tau_p = (phase drop beyond -180 deg at 2 omega_180)
    /// / (57.3 * 2 omega_180)`. The command sign is taken
    /// nose-up positive (negative elevator incidence,
    /// aft pilot movement), so the DC phase is 0.
    /// Returns `(omega_bw, tau_p)` with `None` where a
    /// crossing does not occur below 100 rad/s.
    pub fn pitch_bandwidth(&self, channel: PitchChannel) -> (Option<f64>, Option<f64>) {
        let b = self.input_vector(channel);
        // Log sweep with phase unwrapping from DC.
        let points = 4000;
        let mut frequencies = Vec::with_capacity(points);
        let mut phases_deg = Vec::with_capacity(points);
        let mut previous_phase = 0.0_f64;
        for i in 0..points {
            let omega = 0.01 * (10000.0_f64).powf(i as f64 / (points - 1) as f64);
            let response = frequency_response(&self.a_matrix, &b, omega);
            // Nose-up command: negate theta.
            let mut phase = (-response.1).atan2(-response.0).to_degrees();
            while phase - previous_phase > 180.0 {
                phase -= 360.0;
            }
            while phase - previous_phase < -180.0 {
                phase += 360.0;
            }
            previous_phase = phase;
            frequencies.push(omega);
            phases_deg.push(phase);
        }
        let crossing = |target_deg: f64| -> Option<f64> {
            for i in 1..points {
                if phases_deg[i - 1] > target_deg && phases_deg[i] <= target_deg {
                    let fraction =
                        (phases_deg[i - 1] - target_deg) / (phases_deg[i - 1] - phases_deg[i]);
                    return Some(
                        frequencies[i - 1] * (frequencies[i] / frequencies[i - 1]).powf(fraction),
                    );
                }
            }
            None
        };
        let omega_bw = crossing(-135.0);
        let tau_p = crossing(-180.0).and_then(|omega_180| {
            let target = 2.0 * omega_180;
            if target > 100.0 {
                return None;
            }
            // Phase at 2 omega_180 by log interpolation.
            let mut phase_at = None;
            for i in 1..points {
                if frequencies[i] >= target {
                    let fraction = (target / frequencies[i - 1]).ln()
                        / (frequencies[i] / frequencies[i - 1]).ln();
                    phase_at =
                        Some(phases_deg[i - 1] + fraction * (phases_deg[i] - phases_deg[i - 1]));
                    break;
                }
            }
            phase_at.map(|phase| (-180.0 - phase).max(0.0) / (57.3 * 2.0 * omega_180))
        });
        (omega_bw, tau_p)
    }

    /// Input vector B for one pitch control channel, per
    /// radian of elevator incidence (positive nose-down) or
    /// per metre of pilot forward movement.
    fn input_vector(&self, channel: PitchChannel) -> [f64; 4] {
        let v = self.speed_mps;
        let qbar = 0.5 * AIR_DENSITY_KG_M3 * v * v;
        match channel {
            PitchChannel::Elevator => {
                // CL_delta_e from Cm_delta_e and the tail arm:
                // Cm_delta_e = -CL_delta_e * l_t / c.
                let cl_delta_e = -self.cm_delta_e * self.chord_m / TAIL_ARM_M;
                let b_alpha = -(qbar * self.area_m2 * cl_delta_e) / (TOTAL_MASS_KG * v);
                let moment_scale = qbar * self.area_m2 * self.chord_m / IYY_KG_M2;
                let cm_alpha_dot_dim = self.cm_alpha_dot * self.chord_m / (2.0 * v);
                [
                    0.0,
                    b_alpha,
                    moment_scale * (self.cm_delta_e + cm_alpha_dot_dim * b_alpha),
                    0.0,
                ]
            }
            PitchChannel::PilotCg => {
                // Pilot weight forward of the datum pitches
                // nose-down: moment per metre of pilot travel.
                [0.0, 0.0, -PILOT_MASS_KG * GRAVITY_MPS2 / IYY_KG_M2, 0.0]
            }
        }
    }
}

/// Pitch control channel for the bandwidth evaluation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PitchChannel {
    /// Elevator (whole-tail incidence).
    Elevator,
    /// Pilot centre-of-gravity shift.
    PilotCg,
}

/// Complex frequency response theta(i omega) / command for
/// the state space (A, B): solves `(i omega I - A) x = B`
/// by Gaussian elimination and returns x[3] as (re, im).
fn frequency_response(a: &[[f64; 4]; 4], b: &[f64; 4], omega: f64) -> (f64, f64) {
    type Complex = (f64, f64);
    let mut m: [[Complex; 5]; 4] = std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            if j < 4 {
                (-a[i][j], if i == j { omega } else { 0.0 })
            } else {
                (b[i], 0.0)
            }
        })
    });
    for column in 0..4 {
        let pivot = (column..4)
            .max_by(|&x, &y| {
                m[x][column]
                    .0
                    .hypot(m[x][column].1)
                    .total_cmp(&m[y][column].0.hypot(m[y][column].1))
            })
            .expect("pivot row");
        m.swap(column, pivot);
        let (pr, pi) = m[column][column];
        let denominator = pr * pr + pi * pi;
        for row in 0..4 {
            if row == column || denominator == 0.0 {
                continue;
            }
            let (fr, fi) = m[row][column];
            let factor = (
                (fr * pr + fi * pi) / denominator,
                (fi * pr - fr * pi) / denominator,
            );
            let pivot_row = m[column];
            for (target, &(mr, mi)) in m[row][column..].iter_mut().zip(&pivot_row[column..]) {
                target.0 -= factor.0 * mr - factor.1 * mi;
                target.1 -= factor.0 * mi + factor.1 * mr;
            }
        }
    }
    let (pr, pi) = m[3][3];
    let denominator = pr * pr + pi * pi;
    if denominator == 0.0 {
        return (0.0, 0.0);
    }
    let (br, bi) = m[3][4];
    (
        (br * pr + bi * pi) / denominator,
        (bi * pr - br * pi) / denominator,
    )
}

/// Linearizes the longitudinal dynamics at the steady-glide
/// trim for `speed_mps`.
pub fn linearize(speed_mps: f64) -> Linearization {
    let aircraft = RewriteAircraft::new();
    let trim = aircraft.trim_at(speed_mps);
    let alpha0 = trim.alpha_rad();
    let theta0 = trim.theta_rad();
    let reference = aircraft.polar().reference();
    let area_m2 = reference.area_square_meters();
    let span_m = reference.span_meters();
    let chord_m = reference.chord_meters();

    // Static derivatives by central numerical differentiation
    // of the polar (h small against the knot spacing, large
    // against interpolation round-off).
    let h = 0.005;
    let (cl_plus, cd_plus, cm_plus) = polar_coefficients(alpha0 + h);
    let (cl_minus, cd_minus, cm_minus) = polar_coefficients(alpha0 - h);
    let (cl, cd, cm) = polar_coefficients(alpha0);
    let cl_alpha = (cl_plus - cl_minus) / (2.0 * h);
    let cd_alpha = (cd_plus - cd_minus) / (2.0 * h);
    let cm_alpha = (cm_plus - cm_minus) / (2.0 * h);

    // Tail rate/control derivatives from strip relations.
    // Tail lift slope (finite wing, efficiency applied):
    let tail_ar = TAIL_SPAN_M * TAIL_SPAN_M / TAIL_AREA_M2;
    let tail_lift_slope = TAIL_EFFICIENCY * 2.0 * std::f64::consts::PI * tail_ar / (tail_ar + 2.0);
    let area_ratio = TAIL_AREA_M2 / area_m2;
    let arm_ratio = TAIL_ARM_M / chord_m;
    // Pitch rate q raises tail alpha by q*l_t/V; in
    // nondimensional q_hat = q c/(2V) that is 2*l_t/c * q_hat.
    let cl_q = 2.0 * tail_lift_slope * area_ratio * arm_ratio;
    let cm_q = -2.0 * tail_lift_slope * area_ratio * arm_ratio * arm_ratio;
    // Downwash lag: d(epsilon)/d(alpha) from the wing lift
    // slope, epsilon_dot delay l_t/V.
    let wing_ar = span_m * span_m / area_m2;
    let downwash_gradient = 2.0 * cl_alpha / (std::f64::consts::PI * wing_ar);
    let cm_alpha_dot =
        -2.0 * tail_lift_slope * area_ratio * arm_ratio * arm_ratio * downwash_gradient;
    // Whole-tail incidence: positive incidence pitches nose
    // down, so the moment derivative is negative with the
    // tail lift slope as the incidence effectiveness.
    let cm_delta_e = -tail_lift_slope * area_ratio * arm_ratio;

    let derivatives = StabilityDerivatives {
        cl_alpha,
        cd_alpha,
        cm_alpha,
        cl_q,
        cm_q,
        cm_alpha_dot,
        cm_delta_e,
    };
    let a_matrix = assemble_state_matrix(
        speed_mps,
        theta0 - alpha0,
        cl,
        cd,
        cm,
        area_m2,
        chord_m,
        derivatives,
    );
    let mut eigenvalues = eigenvalues_4x4(&a_matrix);
    // Fastest oscillation first, real modes last.
    eigenvalues.sort_by(|a, b| {
        b.1.abs()
            .total_cmp(&a.1.abs())
            .then_with(|| b.0.total_cmp(&a.0))
    });
    Linearization {
        speed_mps,
        trim_alpha_rad: alpha0,
        trim_pitch_rad: theta0,
        cl,
        cd,
        cl_alpha,
        cd_alpha,
        cm_alpha,
        cl_q,
        cm_q,
        cm_alpha_dot,
        cm_delta_e,
        cm,
        area_m2,
        chord_m,
        a_matrix,
        eigenvalues,
    }
}

/// Assembles the dimensional state matrix at one trim point
/// from a derivative set. Split out of [`linearize`] so the
/// sensitivity study reassembles the identical matrix with
/// substituted derivatives; the arithmetic is unchanged.
#[allow(clippy::too_many_arguments)]
fn assemble_state_matrix(
    speed_mps: f64,
    gamma0_rad: f64,
    cl: f64,
    cd: f64,
    cm: f64,
    area_m2: f64,
    chord_m: f64,
    derivatives: StabilityDerivatives,
) -> [[f64; 4]; 4] {
    // Dimensional state matrix. Equations (gamma = theta -
    // alpha, trim lift = weight):
    //   V_dot     = (-D - m g sin gamma) / m
    //   alpha_dot = q - (L - m g cos gamma) / (m V)
    //   q_dot     = qbar S c (Cm_alpha alpha + Cm_q q_hat
    //               + Cm_alpha_dot alpha_dot_hat + Cm_u u) / Iyy
    //   theta_dot = q
    let v = speed_mps;
    let qbar = 0.5 * AIR_DENSITY_KG_M3 * v * v;
    let gamma0 = gamma0_rad;
    let lift_n = qbar * area_m2 * cl;
    let drag_n = qbar * area_m2 * cd;
    // alpha_dot row first (q_dot substitutes it for the
    // Cm_alpha_dot term).
    let a_alpha_u = -(2.0 * lift_n / v) / (TOTAL_MASS_KG * v);
    // Gravity enters through gamma = theta - alpha in both
    // rows: d(-g sin gamma)/d alpha = +g cos gamma in the
    // speed row, d(g cos gamma / V)/d alpha = +g sin gamma / V
    // in the alpha row (the theta partials are the negatives).
    let a_alpha_alpha = -(qbar * area_m2 * derivatives.cl_alpha) / (TOTAL_MASS_KG * v)
        + GRAVITY_MPS2 * gamma0.sin() / v;
    let a_alpha_q =
        1.0 - (qbar * area_m2 * derivatives.cl_q * chord_m / (2.0 * v)) / (TOTAL_MASS_KG * v);
    let a_alpha_theta = -(GRAVITY_MPS2 * gamma0.sin()) / v;
    let moment_scale = qbar * area_m2 * chord_m / IYY_KG_M2;
    let cm_alpha_dot_dim = derivatives.cm_alpha_dot * chord_m / (2.0 * v);
    [
        [
            -(2.0 * drag_n / v) / TOTAL_MASS_KG,
            -(qbar * area_m2 * derivatives.cd_alpha) / TOTAL_MASS_KG + GRAVITY_MPS2 * gamma0.cos(),
            0.0,
            -GRAVITY_MPS2 * gamma0.cos(),
        ],
        [a_alpha_u, a_alpha_alpha, a_alpha_q, a_alpha_theta],
        [
            moment_scale * (2.0 * cm / v + cm_alpha_dot_dim * a_alpha_u),
            moment_scale * (derivatives.cm_alpha + cm_alpha_dot_dim * a_alpha_alpha),
            moment_scale * (derivatives.cm_q * chord_m / (2.0 * v) + cm_alpha_dot_dim * a_alpha_q),
            moment_scale * cm_alpha_dot_dim * a_alpha_theta,
        ],
        [0.0, 0.0, 1.0, 0.0],
    ]
}

/// Eigenvalues of a real 4x4 matrix via its characteristic
/// polynomial (Faddeev–LeVerrier) and Durand–Kerner roots.
fn eigenvalues_4x4(a: &[[f64; 4]; 4]) -> [(f64, f64); 4] {
    // Characteristic polynomial x^4 + c1 x^3 + c2 x^2 + c3 x + c4.
    let trace = |m: &[[f64; 4]; 4]| m[0][0] + m[1][1] + m[2][2] + m[3][3];
    let multiply = |x: &[[f64; 4]; 4], y: &[[f64; 4]; 4]| -> [[f64; 4]; 4] {
        std::array::from_fn(|i| std::array::from_fn(|j| (0..4).map(|k| x[i][k] * y[k][j]).sum()))
    };
    let identity = std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1.0 } else { 0.0 }));
    let mut coefficients = [0.0; 4];
    let mut mk = identity;
    for k in 1..=4 {
        mk = multiply(a, &mk);
        coefficients[k - 1] = -trace(&mk) / k as f64;
        for (i, row) in mk.iter_mut().enumerate() {
            row[i] += coefficients[k - 1];
        }
    }
    polynomial_roots(&coefficients)
}

/// Roots of x^4 + c1 x^3 + c2 x^2 + c3 x + c4 by
/// Durand–Kerner iteration in complex arithmetic.
fn polynomial_roots(c: &[f64; 4]) -> [(f64, f64); 4] {
    type Complex = (f64, f64);
    let add = |a: Complex, b: Complex| (a.0 + b.0, a.1 + b.1);
    let sub = |a: Complex, b: Complex| (a.0 - b.0, a.1 - b.1);
    let mul = |a: Complex, b: Complex| (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0);
    let div = |a: Complex, b: Complex| {
        let denominator = b.0 * b.0 + b.1 * b.1;
        (
            (a.0 * b.0 + a.1 * b.1) / denominator,
            (a.1 * b.0 - a.0 * b.1) / denominator,
        )
    };
    let evaluate = |z: Complex| {
        let mut result = (1.0, 0.0);
        for &coefficient in c {
            result = add(mul(result, z), (coefficient, 0.0));
        }
        result
    };
    // Distinct starting points on a spiral, scaled to the
    // coefficient magnitude (Cauchy bound).
    let radius = 1.0 + c.iter().map(|v| v.abs()).fold(0.0, f64::max);
    let mut roots: [Complex; 4] = std::array::from_fn(|i| {
        let angle = 0.7 + i as f64 * std::f64::consts::TAU / 4.0;
        (radius * angle.cos() * 0.5, radius * angle.sin() * 0.5)
    });
    for _ in 0..500 {
        let mut max_step = 0.0_f64;
        for i in 0..4 {
            let mut denominator = (1.0, 0.0);
            for j in 0..4 {
                if j != i {
                    denominator = mul(denominator, sub(roots[i], roots[j]));
                }
            }
            if denominator.0.hypot(denominator.1) < 1e-300 {
                continue;
            }
            let step = div(evaluate(roots[i]), denominator);
            roots[i] = sub(roots[i], step);
            max_step = max_step.max(step.0.hypot(step.1));
        }
        if max_step < 1e-13 {
            break;
        }
    }
    roots
}

/// Human-readable linearization report.
pub fn report(speed_mps: f64) -> String {
    let lin = linearize(speed_mps);
    let mut text = format!(
        "linearization at trim speed {:.2} m/s: alpha {:.3} deg, pitch {:.3} deg, CL {:.4}, CD {:.5}\n\
         stability derivatives (per rad; rate derivatives per q_hat = q c/(2V)):\n  \
         CL_alpha {:+.4}  CD_alpha {:+.4}  Cm_alpha {:+.4}\n  \
         CL_q {:+.4}  Cm_q {:+.4}  Cm_alpha_dot {:+.4}  Cm_delta_e {:+.4}\n\
         (CL_alpha/Cm_alpha/CD_alpha: central difference of the static polar, h = 0.005 rad;\n  \
         CL_q/Cm_q/Cm_alpha_dot/Cm_delta_e: tail strip relations, tail slope with efficiency 0.7,\n  \
         downwash gradient from wing lift slope; delta_e positive nose-down)\n\
         A matrix [u, alpha, q, theta]:\n  [{:+.4} {:+.4} {:+.4} {:+.4}]\n           [{:+.4} {:+.4} {:+.4} {:+.4}]\n  [{:+.4} {:+.4} {:+.4} {:+.4}]\n           [{:+.4} {:+.4} {:+.4} {:+.4}]\n\
         longitudinal modes [u, alpha, q, theta]:\n",
        lin.speed_mps,
        lin.trim_alpha_rad.to_degrees(),
        lin.trim_pitch_rad.to_degrees(),
        lin.cl,
        lin.cd,
        lin.cl_alpha,
        lin.cd_alpha,
        lin.cm_alpha,
        lin.cl_q,
        lin.cm_q,
        lin.cm_alpha_dot,
        lin.cm_delta_e,
        lin.a_matrix[0][0],
        lin.a_matrix[0][1],
        lin.a_matrix[0][2],
        lin.a_matrix[0][3],
        lin.a_matrix[1][0],
        lin.a_matrix[1][1],
        lin.a_matrix[1][2],
        lin.a_matrix[1][3],
        lin.a_matrix[2][0],
        lin.a_matrix[2][1],
        lin.a_matrix[2][2],
        lin.a_matrix[2][3],
        lin.a_matrix[3][0],
        lin.a_matrix[3][1],
        lin.a_matrix[3][2],
        lin.a_matrix[3][3],
    );
    let mut named = 0;
    for eigenvalue in lin.eigenvalues {
        if eigenvalue.1 > 1e-9 {
            named += 1;
            let name = if named == 1 {
                "short-period"
            } else {
                "phugoid (long-period)"
            };
            text.push_str(&format!(
                "  {name}: lambda {:+.4} {:+.4}i 1/s, period {:.2} s, damping ratio {:.3}\n",
                eigenvalue.0,
                eigenvalue.1,
                Linearization::period_s(eigenvalue).unwrap_or(f64::NAN),
                Linearization::damping_ratio(eigenvalue),
            ));
        } else if eigenvalue.1.abs() <= 1e-9 {
            text.push_str(&format!(
                "  real mode: lambda {:+.4} 1/s (time constant {:.2} s)\n",
                eigenvalue.0,
                if eigenvalue.0 != 0.0 {
                    -1.0 / eigenvalue.0
                } else {
                    f64::INFINITY
                },
            ));
        }
    }
    text.push_str(&flying_qualities_report(&lin));
    text
}

/// MIL-F-8785C flying-qualities evaluation of the
/// linearization: phugoid damping level, short-period
/// damping/CAP level (Category B, the cruise class closest
/// to this aircraft), and pitch bandwidth / phase delay
/// for the elevator and pilot-CG channels. The criteria
/// are borrowed as evaluation yardsticks; this aircraft is
/// not in the specification's classes, so the levels are
/// comparative, not certification findings. Bandwidth and
/// phase delay are the quantities that price human
/// pitch-loop PIO tendency (ADS-33 definitions).
fn flying_qualities_report(lin: &Linearization) -> String {
    let mut text = String::from("flying qualities (MIL-F-8785C yardsticks, borrowed criteria):\n");
    if let Some(phugoid) = lin.phugoid_eigenvalue() {
        let zeta = Linearization::damping_ratio(phugoid);
        let omega_n = phugoid.0.hypot(phugoid.1);
        let level = if zeta >= 0.04 {
            "Level 1 (zeta >= 0.04)"
        } else if zeta >= 0.0 {
            "Level 2 (zeta >= 0)"
        } else if phugoid.0 > 0.0 && std::f64::consts::LN_2 / phugoid.0 >= 55.0 {
            "Level 3 (doubling time >= 55 s)"
        } else {
            "below Level 3"
        };
        text.push_str(&format!(
            "  phugoid: omega_n {omega_n:.3} rad/s, zeta {zeta:.3} -> {level}\n"
        ));
    }
    if let (Some(short_period), Some(cap)) = (lin.short_period_eigenvalue(), lin.cap()) {
        let zeta = Linearization::damping_ratio(short_period);
        let omega_n = short_period.0.hypot(short_period.1);
        let level = if (0.30..=2.0).contains(&zeta) && (0.085..=3.6).contains(&cap) {
            "Level 1 (Category B)"
        } else if (0.20..=2.0).contains(&zeta) && (0.038..=10.0).contains(&cap) {
            "Level 2 (Category B)"
        } else if zeta >= 0.15 && (0.038..=10.0).contains(&cap) {
            "Level 3 (Category B)"
        } else {
            "below Level 3 (Category B)"
        };
        text.push_str(&format!(
            "  short-period: omega_n {omega_n:.3} rad/s, zeta {zeta:.3}, CAP {cap:.3} 1/(s^2 g/rad) -> {level}\n"
        ));
    }
    for (name, channel) in [
        ("elevator", PitchChannel::Elevator),
        ("pilot-CG", PitchChannel::PilotCg),
    ] {
        let (omega_bw, tau_p) = lin.pitch_bandwidth(channel);
        text.push_str(&format!(
            "  pitch bandwidth ({name}): omega_BW {} rad/s, phase delay tau_p {} s\n",
            omega_bw.map_or("none <100".to_string(), |w| format!("{w:.2}")),
            tau_p.map_or("n/a".to_string(), |t| format!("{t:.3}")),
        ));
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eigenvalues_of_diagonal_matrix() {
        let a = [
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, -2.0, 0.0, 0.0],
            [0.0, 0.0, 0.5, 0.0],
            [0.0, 0.0, 0.0, -0.25],
        ];
        let mut roots: Vec<f64> = eigenvalues_4x4(&a).iter().map(|r| r.0).collect();
        roots.sort_by(f64::total_cmp);
        for (root, expected) in roots.iter().zip([-2.0, -1.0, -0.25, 0.5]) {
            assert!((root - expected).abs() < 1e-8, "{root} vs {expected}");
        }
    }

    #[test]
    fn trim_derivatives_have_physical_signs() {
        let lin = linearize(9.25);
        assert!(lin.cl_alpha > 4.0 && lin.cl_alpha < 8.0, "{}", lin.cl_alpha);
        assert!(lin.cm_alpha < 0.0, "statically stable: {}", lin.cm_alpha);
        assert!(lin.cm_q < 0.0 && lin.cl_q > 0.0);
        assert!(lin.cm_alpha_dot < 0.0);
        assert!(lin.cm_delta_e < 0.0, "positive incidence nose-down");
        // Two oscillatory modes: short period faster than
        // phugoid, phugoid period of order sqrt(2) pi V / g.
        let periods: Vec<f64> = lin
            .eigenvalues
            .iter()
            .filter(|e| e.1 > 1e-9)
            .filter_map(|e| Linearization::period_s(*e))
            .collect();
        assert_eq!(periods.len(), 2, "eigenvalues {:?}", lin.eigenvalues);
        assert!(periods[0] < periods[1]);
        // The model's phugoid is far slower than the classic
        // sqrt(2) pi V / g estimate (4.2 s): the hands-off
        // simulation shows the same 10-11 s oscillation
        // (results/metrics.md), against 4.5 s measured — a
        // known model discrepancy, reproduced here rather
        // than hidden. With the gravity terms in the alpha
        // column included it is damped (lambda about
        // -0.104 +/- 0.656i, period about 9.6 s), not
        // slightly unstable as a gravity-free alpha column
        // suggested.
        assert!(
            (7.0..13.0).contains(&periods[1]),
            "phugoid {} s",
            periods[1]
        );
        let phugoid = lin
            .eigenvalues
            .iter()
            .filter(|e| e.1 > 1e-9)
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .expect("phugoid pair");
        assert!(phugoid.0 < 0.0, "phugoid damped: {phugoid:?}");
    }
}

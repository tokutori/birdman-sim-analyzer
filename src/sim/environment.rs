//! Environment layer: wind shear, gusts, and the deterministic
//! random generator every stochastic layer draws from.

/// Deterministic xorshift64* generator with Box-Muller gaussians.
/// Seeds make every stochastic run reproducible.
pub struct Rng {
    state: u64,
    spare_gaussian: Option<f64>,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self {
            state: seed.max(1),
            spare_gaussian: None,
        }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    /// Uniform in [0, 1).
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Uniform in [low, high).
    pub fn range(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.uniform()
    }

    /// Truncated standard normal sample, clipped to +/-3 sigma so
    /// a 4-5 sigma outlier cannot break the physics or trim solve
    /// in an error draw.
    pub fn truncated_gaussian(&mut self) -> f64 {
        self.gaussian().clamp(-3.0, 3.0)
    }

    /// Standard normal sample.
    pub fn gaussian(&mut self) -> f64 {
        if let Some(spare) = self.spare_gaussian.take() {
            return spare;
        }
        loop {
            let u = self.range(-1.0, 1.0);
            let v = self.range(-1.0, 1.0);
            let s = u * u + v * v;
            if s >= 1.0 || s == 0.0 {
                continue;
            }
            let scale = (-2.0 * s.ln() / s).sqrt();
            self.spare_gaussian = Some(v * scale);
            return u * scale;
        }
    }
}

/// Environment uncertainty: wind shear and gusts.
#[derive(Clone, Copy, Debug, Default)]
pub struct EnvironmentParams {
    /// Headwind fraction remaining at the water surface relative to
    /// the reference (exit-altitude) headwind, reached linearly
    /// with height. 1.0 = no shear; 0.55 is the stage-3 value.
    pub shear_surface_fraction: f64,
    /// Reference height (m) at which the full headwind applies.
    pub shear_reference_height_m: f64,
    /// Horizontal gust standard deviation (m/s), Ornstein-Uhlenbeck
    /// with a 2 s time constant.
    pub gust_sigma_mps: f64,
    /// Vertical gust standard deviation (m/s), OU with 1.5 s.
    pub vertical_gust_sigma_mps: f64,
    /// Dryden turbulence (MIL-F-8785C low-altitude form):
    /// the mean wind speed at 20 ft, W20 (m/s), that sets
    /// the intensity (light 15 kt = 7.7 m/s, moderate
    /// 30 kt, severe 45 kt). 0 = Dryden off, the OU gust
    /// sigmas above apply instead. When positive, the
    /// longitudinal Dryden shaping filters for u_g, w_g and
    /// the equivalent pitch-rate gust q_g replace the OU
    /// process; altitude-dependent scale lengths and
    /// intensities are recomputed every tick.
    pub dryden_w20_mps: f64,
}

impl EnvironmentParams {
    pub const STAGE3: Self = Self {
        shear_surface_fraction: 0.55,
        shear_reference_height_m: 11.0,
        gust_sigma_mps: 0.4,
        vertical_gust_sigma_mps: 0.25,
        dryden_w20_mps: 0.0,
    };

    pub fn is_calm(&self) -> bool {
        self.shear_surface_fraction >= 1.0
            && self.gust_sigma_mps == 0.0
            && self.vertical_gust_sigma_mps == 0.0
            && self.dryden_w20_mps == 0.0
    }

    /// Shear factor at a CG altitude: headwind multiplier.
    pub fn shear_factor(&self, altitude_m: f64) -> f64 {
        if self.shear_surface_fraction >= 1.0 {
            return 1.0;
        }
        let fraction = (altitude_m / self.shear_reference_height_m).clamp(0.0, 1.0);
        self.shear_surface_fraction + (1.0 - self.shear_surface_fraction) * fraction
    }
}

/// MIL-F-8785C low-altitude (below 1000 ft) Dryden
/// parameters at altitude `altitude_m` for intensity W20:
/// (L_u, L_w, sigma_u, sigma_w) in metres and m/s.
///
/// The specification's formulae are in feet:
/// `L_w = h`, `L_u = h / (0.177 + 0.000823 h)^1.2`,
/// `sigma_w = 0.1 W20`,
/// `sigma_u = sigma_w / (0.177 + 0.000823 h)^0.4`.
/// Altitude is clamped to at least 2 m so the w_g shaping
/// filter time constant `L_w / V` stays resolvable at the
/// 100 Hz tick near the water; the clamp only bites in the
/// last metres of the flare, where the specification's
/// scale length itself tends to zero.
pub fn dryden_parameters(altitude_m: f64, w20_mps: f64) -> (f64, f64, f64, f64) {
    const FT_PER_M: f64 = 3.280_839_895;
    let h_ft = (altitude_m.max(2.0)) * FT_PER_M;
    let factor = 0.177 + 0.000_823 * h_ft;
    let l_w_m = h_ft / FT_PER_M;
    let l_u_m = h_ft / factor.powf(1.2) / FT_PER_M;
    let sigma_w = 0.1 * w20_mps;
    let sigma_u = sigma_w / factor.powf(0.4);
    (l_u_m, l_w_m, sigma_u, sigma_w)
}

/// Gust process state: the OU process of the stage-3
/// environment, or the longitudinal Dryden shaping filters
/// when `dryden_w20_mps > 0`.
///
/// Dryden realization (white-noise driven, Euler at the
/// physics tick; every time constant is above 0.2 s at the
/// flight altitudes here, so the discretization error is
/// small against the intensity uncertainty):
///
/// - u_g: first-order filter, time constant `L_u / V`,
///   variance `sigma_u^2` — the shaping filter
///   `sigma_u sqrt(2 L_u / (pi V)) / (1 + L_u s / V)`.
/// - w_g: second-order filter
///   `sigma_w sqrt(L_w / (pi V)) (1 + sqrt(3) L_w s / V)
///   / (1 + L_w s / V)^2`, realized in normalized states
///   (unit variance for every frozen time constant, exact
///   discretization of the first lag) so a varying
///   altitude/airspeed cannot amplify the stored state:
///   the direct double-lag form scales its output by
///   `sqrt(tau_w)`, and a climb that grows `tau_w`
///   instantaneously amplifies whatever the filter holds
///   (measured: w_g rms 2.3x sigma_w and 12 m/s excursions
///   along a climbing trajectory, a positive-feedback
///   energy source no frozen-parameter variance test sees).
/// - q_g, the equivalent pitch-rate gust:
///   `(s / V) / (1 + 4 b s / (pi V))` applied to w_g
///   (span `b` averaging), realized as
///   `q_g = (w_g - lowpass(w_g)) / (V tau_q)`. Positive
///   q_g is nose-up: a downward gust (w_g down positive)
///   raises the angle of attack, so `q_g` follows the
///   filtered derivative of w_g. The runner applies it as
///   the wind field's `d(wind_down)/d(north)` gradient,
///   which is the same quantity in spatial form.
#[derive(Clone, Copy, Debug, Default)]
pub struct GustState {
    /// Headwind gust (m/s, positive = more headwind). In
    /// Dryden terms this is -u_g with u_g forward positive.
    pub headwind_mps: f64,
    /// Vertical gust (m/s, down positive): w_g.
    pub vertical_mps: f64,
    /// Equivalent pitch-rate gust q_g (rad/s, nose-up
    /// positive); zero for the OU process.
    pub pitch_rate_rad_s: f64,
    /// Dryden w_g double-lag states.
    dryden_w: [f64; 2],
    /// Dryden q_g low-pass state (filtered w_g).
    dryden_q_lowpass_mps: f64,
}

impl GustState {
    /// Steps the gust process. `airspeed_mps`, `altitude_m`
    /// and `span_m` feed the Dryden scale lengths and the
    /// q_g span-averaging lag; the OU process ignores them.
    pub fn step(
        &mut self,
        params: &EnvironmentParams,
        dt_s: f64,
        airspeed_mps: f64,
        altitude_m: f64,
        span_m: f64,
        rng: &mut Rng,
    ) {
        if params.dryden_w20_mps > 0.0 {
            self.step_dryden(
                params.dryden_w20_mps,
                dt_s,
                airspeed_mps,
                altitude_m,
                span_m,
                rng,
            );
            return;
        }
        let step_ou = |value: f64, sigma: f64, tau_s: f64, rng: &mut Rng| {
            if sigma == 0.0 {
                return 0.0;
            }
            let decay = (-dt_s / tau_s).exp();
            value * decay + sigma * (1.0 - decay * decay).sqrt() * rng.gaussian()
        };
        self.headwind_mps = step_ou(self.headwind_mps, params.gust_sigma_mps, 2.0, rng);
        self.vertical_mps = step_ou(self.vertical_mps, params.vertical_gust_sigma_mps, 1.5, rng);
        self.pitch_rate_rad_s = 0.0;
    }

    fn step_dryden(
        &mut self,
        w20_mps: f64,
        dt_s: f64,
        airspeed_mps: f64,
        altitude_m: f64,
        span_m: f64,
        rng: &mut Rng,
    ) {
        let v = airspeed_mps.max(3.0);
        let (l_u, l_w, sigma_u, sigma_w) = dryden_parameters(altitude_m, w20_mps);
        // u_g: exact-discretization first-order filter.
        let tau_u = l_u / v;
        let decay_u = (-dt_s / tau_u).exp();
        self.headwind_mps = self.headwind_mps * decay_u
            + sigma_u * (1.0 - decay_u * decay_u).sqrt() * rng.gaussian();
        // w_g: normalized-state realization of
        // (1 + sqrt(3) tau s) / (1 + tau s)^2. z1 is a unit-
        // variance first lag (exact discretization, so its
        // variance is 1 for any tau sequence), z2 lags z1,
        // and y = sqrt(3/2) z1 + (1 - sqrt(3))/sqrt(2) z2
        // has unit variance and the Dryden spectrum shape
        // for every frozen tau (Lyapunov: Var z1 = 1,
        // Cov(z1, z2) = Var z2 = 1/2). The output is a fixed
        // combination of dimensionless states, so a varying
        // tau_w relaxes the variance instead of amplifying
        // the stored state (see the type docs).
        let tau_w = (l_w / v).max(0.05);
        let [z1, z2] = self.dryden_w;
        let decay_w = (-dt_s / tau_w).exp();
        let z1 = z1 * decay_w + (1.0 - decay_w * decay_w).sqrt() * rng.gaussian();
        let z2 = z2 + (z1 - z2) * (1.0 - decay_w);
        self.dryden_w = [z1, z2];
        let y = (3.0_f64 / 2.0).sqrt() * z1 + (1.0 - 3.0_f64.sqrt()) / 2.0_f64.sqrt() * z2;
        self.vertical_mps = sigma_w * y;
        // q_g: span-averaged derivative of w_g.
        let tau_q = 4.0 * span_m / (std::f64::consts::PI * v);
        let decay_q = (-dt_s / tau_q).exp();
        self.dryden_q_lowpass_mps =
            self.dryden_q_lowpass_mps * decay_q + self.vertical_mps * (1.0 - decay_q);
        self.pitch_rate_rad_s = (self.vertical_mps - self.dryden_q_lowpass_mps) / (v * tau_q);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dryden_low_altitude_parameters_follow_mil_f_8785c() {
        // At h = 100 ft (30.48 m), W20 = 30 kt = 15.43 m/s
        // (moderate): factor = 0.177 + 0.0823 = 0.2593,
        // L_w = 100 ft, L_u = 100 / 0.2593^1.2 = 505 ft,
        // sigma_w = 0.1 W20, sigma_u = sigma_w / 0.2593^0.4.
        let (l_u, l_w, sigma_u, sigma_w) = dryden_parameters(30.48, 15.43);
        assert!((l_w - 30.48).abs() < 0.01, "L_w {l_w}");
        assert!((l_u - 154.0).abs() < 3.0, "L_u {l_u} m (505 ft)");
        assert!((sigma_w - 1.543).abs() < 0.001);
        assert!((sigma_u - 2.64).abs() < 0.05, "sigma_u {sigma_u}");
        // Scale lengths shrink toward the surface.
        let (l_u_low, l_w_low, _, _) = dryden_parameters(5.0, 15.43);
        assert!(l_w_low < l_w && l_u_low < l_u);
    }

    #[test]
    fn dryden_process_variances_match_intensity() {
        // Long run at fixed altitude/airspeed: sample
        // variances of u_g and w_g approach sigma_u^2 and
        // sigma_w^2, and q_g is a live zero-mean process.
        let params = EnvironmentParams {
            dryden_w20_mps: 7.72, // light, 15 kt
            ..EnvironmentParams::default()
        };
        let (_, _, sigma_u, sigma_w) = dryden_parameters(11.9, 7.72);
        let mut gust = GustState::default();
        let mut rng = Rng::new(42);
        let (mut sum_u2, mut sum_w2, mut sum_q, mut sum_q2, mut n) = (0.0, 0.0, 0.0, 0.0, 0_u64);
        for i in 0..2_000_000 {
            gust.step(&params, 0.01, 9.25, 11.9, 24.907, &mut rng);
            if i > 100_000 {
                sum_u2 += gust.headwind_mps.powi(2);
                sum_w2 += gust.vertical_mps.powi(2);
                sum_q += gust.pitch_rate_rad_s;
                sum_q2 += gust.pitch_rate_rad_s.powi(2);
                n += 1;
            }
        }
        let var_u = sum_u2 / n as f64;
        let var_w = sum_w2 / n as f64;
        assert!(
            (var_u.sqrt() / sigma_u - 1.0).abs() < 0.15,
            "u rms {} vs sigma_u {sigma_u}",
            var_u.sqrt()
        );
        assert!(
            (var_w.sqrt() / sigma_w - 1.0).abs() < 0.15,
            "w rms {} vs sigma_w {sigma_w}",
            var_w.sqrt()
        );
        let q_rms = (sum_q2 / n as f64).sqrt();
        assert!(q_rms > 0.001 && q_rms < 0.2, "q_g rms {q_rms} rad/s");
        assert!((sum_q / n as f64).abs() < 0.2 * q_rms, "q_g zero mean");
    }

    #[test]
    fn dryden_w_variance_survives_varying_altitude_and_speed() {
        // The flight does not hold altitude or speed: tau_w
        // sweeps as the aircraft climbs, descends and
        // accelerates. The w_g output variance must stay at
        // sigma_w^2 through the sweep; the former direct
        // double-lag realization amplified its stored state
        // by sqrt(tau_w) on every climb (rms 2.3x sigma_w,
        // 12 m/s excursions along a climbing trajectory).
        let params = EnvironmentParams {
            dryden_w20_mps: 3.86, // half-light, 7.5 kt
            ..EnvironmentParams::default()
        };
        let (_, _, _, sigma_w) = dryden_parameters(11.9, 3.86);
        let mut gust = GustState::default();
        let mut rng = Rng::new(7);
        let (mut sum_w2, mut max_abs_w, mut n) = (0.0, 0.0_f64, 0_u64);
        for i in 0..2_000_000 {
            let t = i as f64 * 0.01;
            // Slow altitude/speed sweep across the flight
            // envelope and beyond (climb to 60 m, dive back).
            let altitude_m = 30.0 + 28.0 * (t * 0.05).sin();
            let airspeed_mps = 11.0 + 5.0 * (t * 0.037).cos();
            gust.step(&params, 0.01, airspeed_mps, altitude_m, 24.907, &mut rng);
            if i > 100_000 {
                sum_w2 += gust.vertical_mps.powi(2);
                max_abs_w = max_abs_w.max(gust.vertical_mps.abs());
                n += 1;
            }
        }
        let w_rms = (sum_w2 / n as f64).sqrt();
        assert!(
            (w_rms / sigma_w - 1.0).abs() < 0.15,
            "w rms {w_rms} vs sigma_w {sigma_w} under varying tau"
        );
        assert!(
            max_abs_w < 6.0 * sigma_w,
            "w excursion {max_abs_w} m/s at sigma_w {sigma_w}"
        );
    }
}

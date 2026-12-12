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
}

impl EnvironmentParams {
    pub const STAGE3: Self = Self {
        shear_surface_fraction: 0.55,
        shear_reference_height_m: 11.0,
        gust_sigma_mps: 0.4,
        vertical_gust_sigma_mps: 0.25,
    };

    pub fn is_calm(&self) -> bool {
        self.shear_surface_fraction >= 1.0
            && self.gust_sigma_mps == 0.0
            && self.vertical_gust_sigma_mps == 0.0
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

/// Ornstein-Uhlenbeck gust process state.
#[derive(Clone, Copy, Debug, Default)]
pub struct GustState {
    pub headwind_mps: f64,
    pub vertical_mps: f64,
}

impl GustState {
    pub fn step(&mut self, params: &EnvironmentParams, dt_s: f64, rng: &mut Rng) {
        let step_ou = |value: f64, sigma: f64, tau_s: f64, rng: &mut Rng| {
            if sigma == 0.0 {
                return 0.0;
            }
            let decay = (-dt_s / tau_s).exp();
            value * decay + sigma * (1.0 - decay * decay).sqrt() * rng.gaussian()
        };
        self.headwind_mps = step_ou(self.headwind_mps, params.gust_sigma_mps, 2.0, rng);
        self.vertical_mps = step_ou(self.vertical_mps, params.vertical_gust_sigma_mps, 1.5, rng);
    }
}

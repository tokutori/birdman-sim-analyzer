//! Real-world constraint layers for the automatic-control divisions,
//! implemented entirely on the analyzer side (the physics crate is
//! unchanged). The simulation loop is split into four layers so the
//! observation and estimation layers can be swapped without touching
//! the controller:
//!
//! 1. **Aircraft / actuator** ([`ServoModel`], [`TrimDrag`]): servo
//!    first-order lag, rate limit, angle limit and backlash on the
//!    elevator/rudder incidence requests, plus the elevator trim
//!    drag (profile-drag growth with deflection) that the physics
//!    hybrid tail proxy does not contain (it carries the tail
//!    zero-lift drag and the lift-induced part only).
//! 2. **Observation model** ([`ObservationModel`]): IMU gyro/attitude
//!    bias and vibration noise, pitot airspeed zero drift, noise and
//!    response lag, rangefinder altitude noise, spikes, dropouts and
//!    the pitch slant-range error `h / cos(theta)`, and headwind
//!    estimation from GNSS ground speed with its update delay. The
//!    ideal-observation preset returns the true state unchanged.
//! 3. **State estimator** ([`Estimator`]): complementary-filter grade
//!    fusion producing the `q, theta, V, h, h_dot` estimate and the
//!    headwind estimate the controller consumes. In the ideal preset
//!    it is a pass-through.
//! 4. **Controller**: the existing state-feedback law, optionally in
//!    its alpha-free form (see `Gains::alpha_free`), updated at a
//!    sampled period with a lumped command delay.
//!
//! Presets: [`RealWorldConfig::ideal`] reproduces the existing
//! divisions exactly, [`RealWorldConfig::stage1`] adds the actuator
//! layer only (ideal observation), [`RealWorldConfig::stage2`] adds
//! observation errors, the estimator, sampling/delay and the
//! alpha-free law, and [`RealWorldConfig::stage3`] adds the
//! environment (wind shear and gusts) on top of stage 2 for
//! robustness evaluation. Monte Carlo draws randomize the biases
//! and aircraft variations around the stage-3 preset.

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

#[allow(unused_imports)]
pub use crate::sim::actuator::{ServoModel, ServoParams, TrimDrag};
#[allow(unused_imports)]
pub use crate::sim::estimator::{Estimate, Estimator};
#[allow(unused_imports)]
pub use crate::sim::sensor::{Measurements, ObservationModel, ObservationParams, TrueState};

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

/// Aircraft uncertainty variations, applied in the analyzer's
/// aircraft construction.
#[derive(Clone, Copy, Debug)]
pub struct AircraftVariations {
    /// Pilot mass offset (kg) from the document 57 kg.
    pub pilot_mass_delta_kg: f64,
    /// Airframe centre-of-mass longitudinal offset (m).
    pub cg_offset_m: f64,
    /// Induced-drag column scale: the ground-effect strength
    /// uncertainty proxy (scaling the polar reference span is
    /// rejected by the hybrid model validation, so the induced
    /// column the ground-effect factor multiplies is scaled).
    pub induced_drag_scale: f64,
}

impl Default for AircraftVariations {
    fn default() -> Self {
        Self {
            pilot_mass_delta_kg: 0.0,
            cg_offset_m: 0.0,
            induced_drag_scale: 1.0,
        }
    }
}

/// One error channel for the one-at-a-time sensitivity analysis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RwChannel {
    Imu,
    Airspeed,
    Altitude,
    Wind,
    Delay,
    AlphaFree,
}

impl RwChannel {
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "imu" => Some(Self::Imu),
            "airspeed" => Some(Self::Airspeed),
            "altitude" => Some(Self::Altitude),
            "wind" => Some(Self::Wind),
            "delay" => Some(Self::Delay),
            "alpha-free" => Some(Self::AlphaFree),
            _ => None,
        }
    }
}

/// Complete real-world constraint configuration for one run.
#[derive(Clone, Copy, Debug)]
pub struct RealWorldConfig {
    /// Servo layer active (stage 1 and up).
    pub servo: bool,
    /// Elevator trim-drag coefficient `k_tail`; 0 disables.
    pub trim_drag_k_tail: f64,
    /// Apply the trim-drag impulse machinery even at `k_tail = 0`
    /// (control run bounding the state-reconstruction distortion).
    pub force_trim_drag_machinery: bool,
    pub observation: ObservationParams,
    /// Estimator active; otherwise measurements pass through.
    pub estimator: bool,
    /// Alpha-free controller law (stage 2 and up).
    pub alpha_free: bool,
    /// Controller update period (s); 0 = every physics tick.
    pub sample_period_s: f64,
    /// Lumped command delay (s): sensing, computation, communication.
    pub command_delay_s: f64,
    pub environment: EnvironmentParams,
    pub variations: AircraftVariations,
    pub seed: u64,
    /// Scale on the damping gains (speed derivative, pitch rate,
    /// sink damping) and the elevator equivalent gain. The ideal
    /// gains were tuned for zero-lag truth; with estimator, servo
    /// and sampling delay in the loop the flare pitch loop
    /// oscillates, so the stage-2 preset retunes them down.
    pub gain_scale: f64,
    /// Flare commanded-speed override (m/s); 0 keeps the schedule.
    /// Raising it trades distance for stall margin under sensor
    /// error and gusts.
    pub flare_speed_override_mps: f64,
    /// Keep the angle-of-attack guard release of sf-v4/v5. The
    /// real-world presets can disable it to hold stall margin.
    pub alpha_guard_release: bool,
}

impl RealWorldConfig {
    /// Ideal observation, no actuator constraints: reproduces the
    /// existing divisions exactly.
    pub fn ideal() -> Self {
        Self {
            servo: false,
            trim_drag_k_tail: 0.0,
            force_trim_drag_machinery: false,
            observation: ObservationParams::default(),
            estimator: false,
            alpha_free: false,
            sample_period_s: 0.0,
            command_delay_s: 0.0,
            environment: EnvironmentParams {
                shear_surface_fraction: 1.0,
                ..EnvironmentParams::default()
            },
            variations: AircraftVariations::default(),
            seed: 1,
            gain_scale: 1.0,
            flare_speed_override_mps: 0.0,
            alpha_guard_release: true,
        }
    }

    /// Stage 1: actuator layer only (servo + trim drag), ideal
    /// observation.
    pub fn stage1() -> Self {
        Self {
            servo: true,
            trim_drag_k_tail: TrimDrag::DEFAULT.k_tail,
            ..Self::ideal()
        }
    }

    /// Stage 2: stage 1 plus observation errors, estimator,
    /// 50 Hz sampling, 60 ms lumped delay and the alpha-free law.
    pub fn stage2() -> Self {
        Self {
            observation: ObservationParams::REAL,
            estimator: true,
            alpha_free: true,
            sample_period_s: 0.02,
            command_delay_s: 0.06,
            ..Self::stage1()
        }
    }

    /// Stage 3: stage 2 plus wind shear and gusts (deterministic
    /// seed; the Monte Carlo draw randomizes around this).
    pub fn stage3() -> Self {
        Self {
            environment: EnvironmentParams::STAGE3,
            ..Self::stage2()
        }
    }

    pub fn preset(name: &str) -> Option<Self> {
        match name {
            "ideal" => Some(Self::ideal()),
            "stage1" => Some(Self::stage1()),
            "stage2" => Some(Self::stage2()),
            "stage3" => Some(Self::stage3()),
            _ => None,
        }
    }

    /// Stage-2 configuration with only one error channel enabled
    /// (actuator layer kept, so the comparison base is stage 1),
    /// for the sensitivity analysis.
    pub fn only_channel(channel: RwChannel) -> Self {
        let mut config = Self::stage1();
        let real = ObservationParams::REAL;
        match channel {
            RwChannel::Imu => {
                config.observation.gyro_bias_rad_s = real.gyro_bias_rad_s;
                config.observation.gyro_noise_rad_s = real.gyro_noise_rad_s;
                config.observation.theta_bias_rad = real.theta_bias_rad;
                config.observation.theta_noise_rad = real.theta_noise_rad;
                config.estimator = true;
            }
            RwChannel::Airspeed => {
                config.observation.airspeed_bias_mps = real.airspeed_bias_mps;
                config.observation.airspeed_noise_mps = real.airspeed_noise_mps;
                config.observation.airspeed_lag_tau_s = real.airspeed_lag_tau_s;
                config.estimator = true;
            }
            RwChannel::Altitude => {
                config.observation.altitude_bias_m = real.altitude_bias_m;
                config.observation.altitude_noise_m = real.altitude_noise_m;
                config.observation.altitude_spike_prob = real.altitude_spike_prob;
                config.observation.altitude_spike_m = real.altitude_spike_m;
                config.observation.altitude_dropout_prob = real.altitude_dropout_prob;
                config.observation.slant_error = real.slant_error;
                config.estimator = true;
            }
            RwChannel::Wind => {
                config.observation.gnss_delay_s = real.gnss_delay_s;
                config.observation.wind_lag_tau_s = real.wind_lag_tau_s;
                config.observation.wind_noise_mps = real.wind_noise_mps;
                config.observation.wind_initial_error_mps = real.wind_initial_error_mps;
                config.estimator = true;
            }
            RwChannel::Delay => {
                config.sample_period_s = 0.02;
                config.command_delay_s = 0.06;
            }
            RwChannel::AlphaFree => {
                config.alpha_free = true;
            }
        }
        config
    }

    /// One Monte Carlo draw around the stage-3 preset: randomized
    /// sensor biases, aircraft variations and environment strength.
    /// Ranges: pilot mass ±3 kg, CG ±0.02 m, induced-drag scale ±10%, altitude bias ±0.15 m, gyro bias ±0.003 rad/s,
    /// attitude bias ±0.008 rad, pitot drift ±0.2 m/s, initial wind
    /// error ±0.3 m/s, gust strength 0.5-1.5x, shear surface
    /// fraction 0.4-0.7.
    pub fn monte_carlo_draw(seed: u64) -> Self {
        let mut rng = Rng::new(seed ^ 0x9E37_79B9_7F4A_7C15);
        let mut config = Self::stage3();
        config.seed = seed;
        config.variations.pilot_mass_delta_kg = rng.range(-3.0, 3.0);
        config.variations.cg_offset_m = rng.range(-0.02, 0.02);
        config.variations.induced_drag_scale = rng.range(0.90, 1.10);
        config.observation.altitude_bias_m = rng.range(-0.15, 0.15);
        config.observation.gyro_bias_rad_s = rng.range(-0.003, 0.003);
        config.observation.theta_bias_rad = rng.range(-0.008, 0.008);
        config.observation.airspeed_bias_mps = rng.range(-0.2, 0.2);
        config.observation.wind_initial_error_mps = rng.range(-0.3, 0.3);
        let gust_scale = rng.range(0.5, 1.5);
        config.environment.gust_sigma_mps *= gust_scale;
        config.environment.vertical_gust_sigma_mps *= gust_scale;
        config.environment.shear_surface_fraction = rng.range(0.4, 0.7);
        config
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

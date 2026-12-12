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
    /// Profile-drag column scale. Manufacturing reality is
    /// asymmetric — skin wrinkles, tape, interference add drag far
    /// more often than the as-built aircraft beats the design
    /// polar — so the error draw centres this at 1.05, not 1.0.
    pub profile_drag_scale: f64,
    /// Lift column scale (CL uncertainty, the stall-margin proxy:
    /// sigma 0.03 is the CL equivalent of a 0.3-0.5 deg stall-angle
    /// spread at this polar's lift slope).
    pub lift_scale: f64,
    /// Horizontal-tail rigging offset (rad): the physical surface
    /// angle minus the servo zero. Applied plant-side to every
    /// elevator incidence; the controller's trim table is nominal,
    /// so a rigging error shows up as a trim-speed shift the law
    /// must absorb. Sigma 0.007 rad is about 0.4 deg.
    pub tail_incidence_offset_rad: f64,
}

impl Default for AircraftVariations {
    fn default() -> Self {
        Self {
            pilot_mass_delta_kg: 0.0,
            cg_offset_m: 0.0,
            induced_drag_scale: 1.0,
            profile_drag_scale: 1.0,
            lift_scale: 1.0,
            tail_incidence_offset_rad: 0.0,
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
    /// Linkage backlash scale on the servo dead band (1.0 =
    /// nominal 0.5 deg). Drawn lognormally in the error model:
    /// backlash cannot be negative.
    pub backlash_scale: f64,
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
            backlash_scale: 1.0,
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

    /// The design-exact benchmark form of a base config: every
    /// error item at its nominal value (variations default, sensor
    /// biases zero, no rigging offset), with the base's layers,
    /// tuning and environment kept. Sensitivity runs and Monte
    /// Carlo draws perturb from here, so the benchmark distance is
    /// the zero-error reference the losses are priced against.
    pub fn nominal_errors(mut self) -> Self {
        self.variations = AircraftVariations::default();
        self.observation.altitude_bias_m = 0.0;
        self.observation.gyro_bias_rad_s = 0.0;
        self.observation.theta_bias_rad = 0.0;
        self.observation.airspeed_bias_mps = 0.0;
        self.observation.wind_initial_error_mps = 0.0;
        self.backlash_scale = 1.0;
        self
    }

    /// One Monte Carlo draw around a base config: the base's
    /// layers and tuning (gain scale, flare speed, guard release,
    /// trim-drag coefficient, seed handling by the caller) are
    /// inherited, and only the error items in [`ERROR_ITEMS`] are
    /// randomized, from truncated-normal deviates `zs` (one per
    /// item, clipped to +/-3 sigma). Sensor-bias items are drawn
    /// only when the base observation is non-ideal, environment
    /// items only when the base environment is non-calm, and the
    /// delay item only when the base delay is non-zero, so a
    /// stage-1 base does not silently acquire stage-2/3 errors.
    pub fn draw_around(base: Self, seed: u64, zs: &[f64]) -> Self {
        let mut config = base.nominal_errors();
        config.seed = seed;
        for (item, &z) in ERROR_ITEMS.iter().zip(zs) {
            item.apply(&mut config, &base, z.clamp(-3.0, 3.0));
        }
        config
    }
}

/// One design/manufacturing/measurement error item: a named
/// quantity driven by a standardized deviate `z` (truncated
/// normal, +/-3 sigma). Symmetric tolerances and biases are
/// `nominal + sigma * z`; quantities that cannot go negative or
/// degrade asymmetrically use a shifted/lognormal form, noted per
/// item. Sigmas are the representative human-powered-glider
/// values from the error-model review.
pub struct ErrorItem {
    pub name: &'static str,
    /// 1-sigma size in the item's own unit, for reporting.
    pub sigma_label: &'static str,
    apply: fn(&mut RealWorldConfig, &RealWorldConfig, f64),
}

impl ErrorItem {
    /// Sets this item to its `z`-sigma value on a nominal-errors
    /// config (the one-at-a-time sensitivity step).
    pub fn apply(&self, config: &mut RealWorldConfig, base: &RealWorldConfig, z: f64) {
        (self.apply)(config, base, z);
    }
}

fn observation_active(base: &RealWorldConfig) -> bool {
    base.observation != ObservationParams::default()
}

/// The error items, in reporting order. Aircraft items always
/// apply; sensor/environment/delay items respect the base config
/// (see [`RealWorldConfig::draw_around`]).
pub const ERROR_ITEMS: &[ErrorItem] = &[
    ErrorItem {
        name: "pilot_mass",
        sigma_label: "1.75 kg",
        apply: |c, _, z| c.variations.pilot_mass_delta_kg = 1.75 * z,
    },
    ErrorItem {
        name: "cg_offset",
        sigma_label: "0.0125 m",
        apply: |c, _, z| c.variations.cg_offset_m = 0.0125 * z,
    },
    ErrorItem {
        name: "tail_incidence",
        sigma_label: "0.4 deg",
        apply: |c, _, z| c.variations.tail_incidence_offset_rad = 0.007 * z,
    },
    ErrorItem {
        // Asymmetric: centred at +5% drag, not at the design
        // value, so z = -1 is the design-exact aircraft.
        name: "profile_drag",
        sigma_label: "5% (mean +5%)",
        apply: |c, _, z| c.variations.profile_drag_scale = 1.05 + 0.05 * z,
    },
    ErrorItem {
        name: "induced_drag",
        sigma_label: "5%",
        apply: |c, _, z| c.variations.induced_drag_scale = 1.0 + 0.05 * z,
    },
    ErrorItem {
        name: "lift_scale",
        sigma_label: "3% CL",
        apply: |c, _, z| c.variations.lift_scale = 1.0 + 0.03 * z,
    },
    ErrorItem {
        name: "altitude_bias",
        sigma_label: "0.075 m",
        apply: |c, base, z| {
            if observation_active(base) {
                c.observation.altitude_bias_m = 0.075 * z;
            }
        },
    },
    ErrorItem {
        name: "pitot_bias",
        sigma_label: "0.15 m/s",
        apply: |c, base, z| {
            if observation_active(base) {
                c.observation.airspeed_bias_mps = 0.15 * z;
            }
        },
    },
    ErrorItem {
        name: "theta_bias",
        sigma_label: "0.4 deg",
        apply: |c, base, z| {
            if observation_active(base) {
                c.observation.theta_bias_rad = 0.007 * z;
            }
        },
    },
    ErrorItem {
        name: "gyro_bias",
        sigma_label: "0.0017 rad/s",
        apply: |c, base, z| {
            if observation_active(base) {
                c.observation.gyro_bias_rad_s = 0.0017 * z;
            }
        },
    },
    ErrorItem {
        name: "wind_initial_error",
        sigma_label: "0.25 m/s",
        apply: |c, base, z| {
            if observation_active(base) {
                c.observation.wind_initial_error_mps = 0.25 * z;
            }
        },
    },
    ErrorItem {
        // Noise strength cannot be negative: lognormal scale on
        // every observation noise sigma.
        name: "noise_scale",
        sigma_label: "x exp(0.3 z)",
        apply: |c, base, z| {
            if observation_active(base) {
                let scale = (0.3 * z).exp();
                c.observation.gyro_noise_rad_s = base.observation.gyro_noise_rad_s * scale;
                c.observation.theta_noise_rad = base.observation.theta_noise_rad * scale;
                c.observation.airspeed_noise_mps = base.observation.airspeed_noise_mps * scale;
                c.observation.altitude_noise_m = base.observation.altitude_noise_m * scale;
                c.observation.wind_noise_mps = base.observation.wind_noise_mps * scale;
            }
        },
    },
    ErrorItem {
        // Lumped delay cannot be negative: lognormal scale.
        name: "command_delay",
        sigma_label: "x exp(0.3 z)",
        apply: |c, base, z| {
            if base.command_delay_s > 0.0 {
                c.command_delay_s = base.command_delay_s * (0.3 * z).exp();
            }
        },
    },
    ErrorItem {
        // Backlash cannot be negative: lognormal scale.
        name: "backlash",
        sigma_label: "x exp(0.35 z)",
        apply: |c, _, z| c.backlash_scale = (0.35 * z).exp(),
    },
    ErrorItem {
        name: "gust_scale",
        sigma_label: "x exp(0.35 z)",
        apply: |c, base, z| {
            let scale = (0.35 * z).exp();
            c.environment.gust_sigma_mps = base.environment.gust_sigma_mps * scale;
            c.environment.vertical_gust_sigma_mps =
                base.environment.vertical_gust_sigma_mps * scale;
        },
    },
    ErrorItem {
        name: "shear_fraction",
        sigma_label: "0.075",
        apply: |c, base, z| {
            if base.environment.shear_surface_fraction < 1.0 {
                c.environment.shear_surface_fraction =
                    (base.environment.shear_surface_fraction + 0.075 * z).clamp(0.35, 0.80);
            }
        },
    },
];

/// Inverse standard-normal CDF (Acklam's rational approximation,
/// |error| < 1.2e-9 in z), for Latin-hypercube strata.
#[allow(clippy::excessive_precision)]
pub fn normsinv(p: f64) -> f64 {
    const A: [f64; 6] = [
        -3.969_683_028_665_376e1,
        2.209_460_984_245_205e2,
        -2.759_285_104_469_687e2,
        1.383_577_518_672_690e2,
        -3.066_479_806_614_716e1,
        2.506_628_277_459_239,
    ];
    const B: [f64; 5] = [
        -5.447_609_879_822_406e1,
        1.615_858_368_580_409e2,
        -1.556_989_798_598_866e2,
        6.680_131_188_771_972e1,
        -1.328_068_155_288_572e1,
    ];
    const C: [f64; 6] = [
        -7.784_894_002_430_293e-3,
        -3.223_964_580_411_365e-1,
        -2.400_758_277_161_838,
        -2.549_732_539_343_734,
        4.374_664_141_464_968,
        2.938_163_982_698_783,
    ];
    const D: [f64; 4] = [
        7.784_695_709_041_462e-3,
        3.224_671_290_700_398e-1,
        2.445_134_137_142_996,
        3.754_408_661_907_416,
    ];
    let p = p.clamp(1e-12, 1.0 - 1e-12);
    let p_low = 0.02425;
    if p < p_low {
        let q = (-2.0 * p.ln()).sqrt();
        (((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5])
            / ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1.0)
    } else if p <= 1.0 - p_low {
        let q = p - 0.5;
        let r = q * q;
        (((((A[0] * r + A[1]) * r + A[2]) * r + A[3]) * r + A[4]) * r + A[5]) * q
            / (((((B[0] * r + B[1]) * r + B[2]) * r + B[3]) * r + B[4]) * r + 1.0)
    } else {
        let q = (-2.0 * (1.0 - p).ln()).sqrt();
        -(((((C[0] * q + C[1]) * q + C[2]) * q + C[3]) * q + C[4]) * q + C[5])
            / ((((D[0] * q + D[1]) * q + D[2]) * q + D[3]) * q + 1.0)
    }
}

/// Standardized deviates for `runs` Monte Carlo draws over
/// [`ERROR_ITEMS`]: plain truncated-normal sampling, or Latin
/// hypercube (each item's probability strata permuted across runs,
/// so 50-200 runs cover the distribution tails evenly). Returns
/// one z-vector per run.
pub fn error_draws(runs: usize, seed: u64, latin_hypercube: bool) -> Vec<Vec<f64>> {
    let dims = ERROR_ITEMS.len();
    let mut rng = Rng::new(seed ^ 0x9E37_79B9_7F4A_7C15);
    if !latin_hypercube {
        return (0..runs)
            .map(|_| (0..dims).map(|_| rng.truncated_gaussian()).collect())
            .collect();
    }
    // One permuted strata column per item, transposed into runs.
    let columns: Vec<Vec<f64>> = (0..dims)
        .map(|_| {
            let mut strata: Vec<usize> = (0..runs).collect();
            for i in (1..runs).rev() {
                let j = (rng.uniform() * (i + 1) as f64) as usize;
                strata.swap(i, j.min(i));
            }
            strata
                .iter()
                .map(|&stratum| {
                    let u = (stratum as f64 + rng.uniform()) / runs as f64;
                    normsinv(u).clamp(-3.0, 3.0)
                })
                .collect()
        })
        .collect();
    (0..runs)
        .map(|run| columns.iter().map(|column| column[run]).collect())
        .collect()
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

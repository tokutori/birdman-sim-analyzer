//! Real-world constraint configuration: the plant, actuator,
//! sensor and environment conditions of one run — and nothing
//! about the controller. Gain scales, flare-speed overrides,
//! guard-release switches and the alpha-free form are controller
//! presets (factory, in `main`); the estimator and sampling
//! period are controller internals (see `control::estimator`).
//! What remains here is what the division principle allows the
//! scenario to constrain besides the mask and the observation
//! spec: servo/trim-drag actuation, sensor error parameters,
//! lumped command delay, wind environment, aircraft variations
//! and the noise seed.
//!
//! Presets: [`RealWorldConfig::ideal`] reproduces the established
//! divisions exactly, [`RealWorldConfig::stage1`] adds the
//! actuator layer only, [`RealWorldConfig::stage2`] adds sensor
//! errors and command delay (paired by the factory with the
//! realistic-sensors observation spec and the controller's
//! estimator preset), and [`RealWorldConfig::stage3`] adds the
//! environment (wind shear and gusts) for robustness evaluation.
//! Monte Carlo draws randomize the biases and aircraft
//! variations around the stage-3 preset.

use crate::sim::actuator::TrimDrag;
use crate::sim::environment::{EnvironmentParams, Rng};
use crate::sim::fault::FaultSpec;
use crate::sim::sensor::{ObservationParams, SensorInstallation};

/// Aircraft uncertainty variations, applied in the analyzer's
/// aircraft construction.
#[derive(Clone, Copy, Debug, PartialEq)]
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
    /// Lift column scale below the stall break (lift-slope /
    /// CL uncertainty). The stall knot and beyond are scaled
    /// by `clmax_scale` instead, so slope and maximum lift
    /// vary independently.
    pub lift_scale: f64,
    /// Maximum-lift scale: lift at the stall knot and beyond.
    /// Separate from `lift_scale` — formerly one scale moved
    /// the whole polar, confounding slope, CLmax and stall
    /// margin in a single draw.
    pub clmax_scale: f64,
    /// Stall-break alpha offset (rad): shifts the stall knot
    /// and every post-stall row in alpha, independently of
    /// the lift magnitudes.
    pub stall_alpha_offset_rad: f64,
    /// Horizontal-tail rigging offset (rad): the physical surface
    /// angle minus the servo zero. Applied plant-side to every
    /// elevator incidence; the controller's trim table is nominal,
    /// so a rigging error shows up as a trim-speed shift the law
    /// must absorb. Sigma 0.007 rad is about 0.4 deg.
    pub tail_incidence_offset_rad: f64,
    /// Horizontal-tail effectiveness scale (stress axis, set
    /// via `--stress tail-effectiveness=`; 1.0 nominal). Scales
    /// the applied elevator incidence deviation plant-side
    /// (the Cm_delta_e proxy) and the hybrid tail efficiency;
    /// the controller's trim table stays nominal, so this
    /// prices control-effectiveness mis-estimation against
    /// laws that lean on tail authority.
    pub tail_effectiveness_scale: f64,
    /// Pitch inertia (Iyy) scale (stress axis, set via
    /// `--stress pitch-inertia-scale=`; 1.0 nominal).
    pub pitch_inertia_scale: f64,
    /// Airframe mass offset (kg) from the document 47 kg.
    /// Separate from the pilot mass: the as-built structure
    /// is heavier or lighter than designed while the pilot
    /// is the design pilot.
    pub airframe_mass_delta_kg: f64,
    /// Roll / yaw inertia (Ixx / Izz) scales. Longitudinal
    /// flight barely prices them, but the inertia tensor
    /// mismatch is one physical quantity; the survival
    /// axes scale all three together.
    pub roll_inertia_scale: f64,
    pub yaw_inertia_scale: f64,
    /// Pitch-moment coefficient (Cm) scale of the polar:
    /// static-stability mis-estimation. Below 1 the
    /// as-built aircraft is less stable than the design
    /// polar the controller's trim table came from.
    pub pitch_moment_scale: f64,
}

impl Default for AircraftVariations {
    fn default() -> Self {
        Self {
            pilot_mass_delta_kg: 0.0,
            cg_offset_m: 0.0,
            induced_drag_scale: 1.0,
            profile_drag_scale: 1.0,
            lift_scale: 1.0,
            clmax_scale: 1.0,
            stall_alpha_offset_rad: 0.0,
            tail_incidence_offset_rad: 0.0,
            tail_effectiveness_scale: 1.0,
            pitch_inertia_scale: 1.0,
            airframe_mass_delta_kg: 0.0,
            roll_inertia_scale: 1.0,
            yaw_inertia_scale: 1.0,
            pitch_moment_scale: 1.0,
        }
    }
}

impl AircraftVariations {
    /// Composes a deterministic as-built offset on top of a
    /// drawn variation set: mass/CG/incidence/stall-alpha
    /// deltas add, coefficient and inertia scales multiply.
    /// The neutral offset ([`AircraftVariations::default`])
    /// leaves the drawn set unchanged. Used by the survival
    /// division's airframe-parameter axes, where the
    /// controller is built from the design values and only
    /// the plant carries the mismatch.
    pub fn apply_offset(&mut self, offset: &Self) {
        self.pilot_mass_delta_kg += offset.pilot_mass_delta_kg;
        self.airframe_mass_delta_kg += offset.airframe_mass_delta_kg;
        self.cg_offset_m += offset.cg_offset_m;
        self.induced_drag_scale *= offset.induced_drag_scale;
        self.profile_drag_scale *= offset.profile_drag_scale;
        self.lift_scale *= offset.lift_scale;
        self.clmax_scale *= offset.clmax_scale;
        self.stall_alpha_offset_rad += offset.stall_alpha_offset_rad;
        self.tail_incidence_offset_rad += offset.tail_incidence_offset_rad;
        self.tail_effectiveness_scale *= offset.tail_effectiveness_scale;
        self.pitch_inertia_scale *= offset.pitch_inertia_scale;
        self.roll_inertia_scale *= offset.roll_inertia_scale;
        self.yaw_inertia_scale *= offset.yaw_inertia_scale;
        self.pitch_moment_scale *= offset.pitch_moment_scale;
    }
}

/// One error channel for the one-at-a-time sensitivity
/// analysis, plus the two comparison bases the channels are
/// priced against. The comparison fixes everything except the
/// named channel — control period (50 Hz), estimator, control
/// law, alpha source, plant — so a channel's loss is that
/// channel's alone:
///
/// - Sensor channels and `Delay` are priced against
///   `Nominal`: stage-1 plant, realistic sensors with every
///   error parameter at its nominal (zero) value, the law's
///   estimator at 50 Hz, alpha estimated from trajectory.
///   (The former form priced them against stage 1 under ideal
///   observation at 100 Hz with direct alpha — and, through
///   a wiring defect, with no alpha guard at all — so the
///   published channel losses mixed in sampling, estimation
///   and guard loss.)
/// - `AlphaFree` (estimated alpha) is priced against
///   `AlphaDirect`: both under ideal observation of every
///   other quantity at the same 50 Hz sampled update, so
///   only the alpha source differs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RwChannel {
    /// Comparison base for the sensor/delay channels.
    Nominal,
    Imu,
    Airspeed,
    Altitude,
    Wind,
    Delay,
    /// Comparison base for `AlphaFree`.
    AlphaDirect,
    AlphaFree,
}

impl RwChannel {
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "nominal" | "base" => Some(Self::Nominal),
            "imu" => Some(Self::Imu),
            "airspeed" => Some(Self::Airspeed),
            "altitude" => Some(Self::Altitude),
            "wind" => Some(Self::Wind),
            "delay" => Some(Self::Delay),
            "alpha-direct" => Some(Self::AlphaDirect),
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
    /// Sensor error parameters (ideal when all zero). Only read
    /// when the division's observation spec is realistic sensors.
    pub observation: ObservationParams,
    /// Fixed sensor mounting points (pitot/IMU/rangefinder/
    /// GNSS). Part of the plant conditions: where the sensors
    /// physically sit, not how the controller uses them.
    pub installation: SensorInstallation,
    /// Lumped command delay (s): sensing, computation,
    /// communication. An interface property, applied by the
    /// runner's delay queue to whatever command the controller
    /// issues.
    pub command_delay_s: f64,
    pub environment: EnvironmentParams,
    pub variations: AircraftVariations,
    pub seed: u64,
    /// Linkage backlash scale on the servo dead band (1.0 =
    /// nominal 0.5 deg). Drawn lognormally in the error model:
    /// backlash cannot be negative.
    pub backlash_scale: f64,
    /// Elevator servo lag time constant (s); nominal 0.06.
    /// Stress axis `--stress servo-tau-s=`.
    pub elevator_servo_tau_s: f64,
    /// Elevator servo angle limit (rad); nominal 0.19.
    /// Stress axis `--stress elevator-limit-deg=`.
    pub elevator_angle_limit_rad: f64,
    /// Fault injection for the 250 m survival division
    /// (see `crate::sim::fault`): orthogonal to the division
    /// and to the error model. `FaultSpec::NONE` reproduces
    /// every established result; Monte Carlo draws preserve
    /// it, so a fault cell prices the same fault against the
    /// same error draws for every controller.
    pub fault: FaultSpec,
    /// Deterministic CG offset (m) added on top of the drawn
    /// `cg_offset` error item in Monte Carlo draws (stress
    /// axis `--stress cg-offset-m=`); 0 nominal. Kept outside
    /// `variations` so `nominal_errors` does not reset it.
    pub stress_cg_offset_m: f64,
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
            installation: SensorInstallation::default(),
            command_delay_s: 0.0,
            environment: EnvironmentParams {
                shear_surface_fraction: 1.0,
                ..EnvironmentParams::default()
            },
            variations: AircraftVariations::default(),
            seed: 1,
            backlash_scale: 1.0,
            elevator_servo_tau_s: 0.06,
            elevator_angle_limit_rad: 0.19,
            stress_cg_offset_m: 0.0,
            fault: FaultSpec::NONE,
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

    /// Stage 2: stage 1 plus sensor errors and 60 ms lumped
    /// command delay. The factory pairs it with the
    /// realistic-sensors observation spec and the controller's
    /// estimator/sampled-update preset (50 Hz, alpha estimated from trajectory).
    pub fn stage2() -> Self {
        Self {
            observation: ObservationParams::REAL,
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
            RwChannel::Nominal => {
                // Stage-1 plant, nominal (zero-error) sensors:
                // the fixed comparison base.
            }
            RwChannel::Imu => {
                // The whole IMU: gyro, attitude and the
                // accelerometer the vertical-fusion estimator
                // integrates. (The accelerometer formerly stayed
                // ideal in this channel, understating it for
                // laws using vertical fusion.)
                config.observation.gyro_bias_rad_s = real.gyro_bias_rad_s;
                config.observation.gyro_noise_rad_s = real.gyro_noise_rad_s;
                config.observation.theta_bias_rad = real.theta_bias_rad;
                config.observation.theta_noise_rad = real.theta_noise_rad;
                config.observation.accel_bias_mps2 = real.accel_bias_mps2;
                config.observation.accel_noise_mps2 = real.accel_noise_mps2;
            }
            RwChannel::Airspeed => {
                config.observation.airspeed_bias_mps = real.airspeed_bias_mps;
                config.observation.airspeed_noise_mps = real.airspeed_noise_mps;
                config.observation.airspeed_lag_tau_s = real.airspeed_lag_tau_s;
            }
            RwChannel::Altitude => {
                config.observation.altitude_bias_m = real.altitude_bias_m;
                config.observation.altitude_noise_m = real.altitude_noise_m;
                config.observation.altitude_spike_prob = real.altitude_spike_prob;
                config.observation.altitude_spike_m = real.altitude_spike_m;
                config.observation.altitude_dropout_prob = real.altitude_dropout_prob;
                config.observation.slant_error = real.slant_error;
            }
            RwChannel::Wind => {
                config.observation.gnss_delay_s = real.gnss_delay_s;
                config.observation.wind_lag_tau_s = real.wind_lag_tau_s;
                config.observation.wind_noise_mps = real.wind_noise_mps;
                config.observation.wind_initial_error_mps = real.wind_initial_error_mps;
            }
            RwChannel::Delay => {
                // Only the lumped delay differs from the
                // nominal base; period, estimator, law and
                // alpha source are the base's.
                config.command_delay_s = 0.06;
            }
            RwChannel::AlphaDirect | RwChannel::AlphaFree => {
                // Alpha-source comparison under ideal
                // observation; the plant config is stage 1
                // unchanged and the scenario pairs the alpha
                // source (see main).
            }
        }
        config
    }

    /// The design-exact benchmark form of a base config: every
    /// error item at its nominal value (variations default, sensor
    /// biases zero, no rigging offset), with the base's layers
    /// and environment kept. Sensitivity runs and Monte
    /// Carlo draws perturb from here, so the benchmark distance is
    /// the zero-error reference the losses are priced against.
    pub fn nominal_errors(mut self) -> Self {
        self.variations = AircraftVariations::default();
        self.observation.altitude_bias_m = 0.0;
        self.observation.gyro_bias_rad_s = 0.0;
        self.observation.theta_bias_rad = 0.0;
        self.observation.airspeed_bias_mps = 0.0;
        self.observation.wind_initial_error_mps = 0.0;
        self.observation.accel_bias_mps2 = 0.0;
        // backlash_scale is a scenario condition (nominal 1.0,
        // or 0 for the no-play comparison), not an error item
        // to reset here; the draw scales it lognormally.
        self
    }

    /// One Monte Carlo draw around a base config: the base's
    /// layers (trim-drag coefficient, seed handling by the
    /// caller) are inherited, and only the error items in
    /// [`ERROR_ITEMS`] are
    /// randomized, from truncated-normal deviates `zs` (one per
    /// item, clipped to +/-3 sigma). Sensor-bias items are drawn
    /// only when the base observation is non-ideal, environment
    /// items only when the base environment is non-calm, and the
    /// delay item only when the base delay is non-zero, so a
    /// stage-1 base does not silently acquire stage-2/3 errors.
    /// Every error item is widened by
    /// `sigma_scale` (stress axis `--stress sigma-scale=`):
    /// deviates are scaled before applying and the truncation
    /// widens with them, so 1.5 / 2.0 price the whole error
    /// model at 1.5x / 2x its representative sigmas. The
    /// deterministic stress axes carried on the base (tail
    /// effectiveness, pitch inertia, CG offset, servo and
    /// sensor degradation) are inherited unchanged.
    pub fn draw_around_scaled(base: Self, seed: u64, zs: &[f64], sigma_scale: f64) -> Self {
        let mut config = base.nominal_errors();
        config.seed = seed;
        config.variations.tail_effectiveness_scale = base.variations.tail_effectiveness_scale;
        config.variations.pitch_inertia_scale = base.variations.pitch_inertia_scale;
        for (item, &z) in ERROR_ITEMS.iter().zip(zs) {
            item.apply(
                &mut config,
                &base,
                (z * sigma_scale).clamp(-3.0 * sigma_scale, 3.0 * sigma_scale),
            );
        }
        config.variations.cg_offset_m += base.stress_cg_offset_m;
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
/// (see [`RealWorldConfig::draw_around_scaled`]).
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
        sigma_label: "3% CL (pre-stall)",
        apply: |c, _, z| c.variations.lift_scale = 1.0 + 0.03 * z,
    },
    ErrorItem {
        name: "clmax_scale",
        sigma_label: "3% CLmax",
        apply: |c, _, z| c.variations.clmax_scale = 1.0 + 0.03 * z,
    },
    ErrorItem {
        // 0.5 deg stall-break spread, independent of CLmax.
        name: "stall_alpha",
        sigma_label: "0.5 deg",
        apply: |c, _, z| c.variations.stall_alpha_offset_rad = 0.008_727 * z,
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
                // The IMU accelerometer noise scales with the
                // rest of the IMU (formerly exempt, so the
                // vertical-fusion path saw unscaled noise).
                c.observation.accel_noise_mps2 = base.observation.accel_noise_mps2 * scale;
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
        // A base with no play (--backlash-scale 0) stays
        // play-free in the draws, so the with/without-play
        // Monte Carlo comparison is not re-randomized away.
        apply: |c, base, z| {
            c.backlash_scale = base.backlash_scale * (0.35 * z).exp();
        },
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
        name: "accel_bias",
        sigma_label: "0.03 m/s2",
        apply: |c, base, z| {
            if observation_active(base) {
                c.observation.accel_bias_mps2 = 0.03 * z;
            }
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

/// Disjoint Monte Carlo seed sets. Controller tuning and
/// sweep decisions were made on the training set (the
/// historical seed base 1000); validation is for model/
/// estimator choices after tuning; test is touched only for
/// final representative-law evaluation, so its numbers are
/// not selection-biased. The bases are far apart and run
/// seeds are `base + run_index`, so sets of up to 10,000 runs
/// cannot overlap.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SeedSet {
    #[default]
    Training,
    Validation,
    Test,
}

impl SeedSet {
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "training" => Some(Self::Training),
            "validation" => Some(Self::Validation),
            "test" => Some(Self::Test),
            _ => None,
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Training => "training",
            Self::Validation => "validation",
            Self::Test => "test",
        }
    }

    pub const fn seed_base(self) -> u64 {
        match self {
            Self::Training => 1_000,
            Self::Validation => 100_000,
            Self::Test => 200_000,
        }
    }
}

/// Wilson score interval (95%) for a binomial proportion
/// `successes / total`: the interval reported alongside
/// stall-break exceedance counts, whose small numerators
/// make the plain proportion misleading.
pub fn wilson_interval_95(successes: usize, total: usize) -> (f64, f64) {
    if total == 0 {
        return (0.0, 1.0);
    }
    let z = 1.959_963_984_540_054;
    let n = total as f64;
    let p = successes as f64 / n;
    let denominator = 1.0 + z * z / n;
    let centre = (p + z * z / (2.0 * n)) / denominator;
    let half_width = z * ((p * (1.0 - p) + z * z / (4.0 * n)) / n).sqrt() / denominator;
    (
        (centre - half_width).clamp(0.0, 1.0),
        (centre + half_width).clamp(0.0, 1.0),
    )
}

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seed_sets_are_disjoint() {
        let bases = [
            SeedSet::Training.seed_base(),
            SeedSet::Validation.seed_base(),
            SeedSet::Test.seed_base(),
        ];
        for pair in bases.windows(2) {
            assert!(pair[1] - pair[0] >= 10_000);
        }
        assert_eq!(SeedSet::parse("test"), Some(SeedSet::Test));
        assert_eq!(SeedSet::parse("holdout"), None);
    }

    #[test]
    fn stress_axes_survive_the_draw_and_sigma_scale_widens() {
        let mut base = RealWorldConfig::stage3();
        base.variations.tail_effectiveness_scale = 0.6;
        base.variations.pitch_inertia_scale = 1.3;
        base.stress_cg_offset_m = 0.04;
        base.elevator_servo_tau_s = 0.16;
        let zs = vec![1.0; ERROR_ITEMS.len()];
        let drawn = RealWorldConfig::draw_around_scaled(base, 7, &zs, 1.0);
        assert_eq!(drawn.variations.tail_effectiveness_scale, 0.6);
        assert_eq!(drawn.variations.pitch_inertia_scale, 1.3);
        assert_eq!(drawn.elevator_servo_tau_s, 0.16);
        // cg item at z=1 is 0.0125 m, plus the 0.04 m stress.
        assert!((drawn.variations.cg_offset_m - 0.0525).abs() < 1e-12);
        let wide = RealWorldConfig::draw_around_scaled(base, 7, &zs, 2.0);
        assert!((wide.variations.cg_offset_m - 0.065).abs() < 1e-12);
        // Neutral stress reproduces the established draw.
        let plain = RealWorldConfig::draw_around_scaled(RealWorldConfig::stage3(), 7, &zs, 1.0);
        assert_eq!(plain.variations.tail_effectiveness_scale, 1.0);
        assert!((plain.variations.cg_offset_m - 0.0125).abs() < 1e-12);
    }

    #[test]
    fn wilson_interval_bounds_small_counts() {
        // 1/60: proportion 1.7%, interval roughly [0.3%, 8.9%].
        let (low, high) = wilson_interval_95(1, 60);
        assert!(low > 0.0 && low < 0.01, "low {low}");
        assert!(high > 0.07 && high < 0.11, "high {high}");
        // 0/60 still admits up to about 6%.
        let (low, high) = wilson_interval_95(0, 60);
        assert_eq!(low, 0.0);
        assert!(high > 0.04 && high < 0.08, "high {high}");
    }
}

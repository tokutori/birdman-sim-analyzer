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

/// Servo actuator parameters for one incidence channel.
#[derive(Clone, Copy, Debug)]
pub struct ServoParams {
    /// First-order lag time constant (s). A hobby servo of the
    /// 60 deg / 0.15 s class, loaded by the linkage, is represented
    /// by tau = 0.06 s.
    pub tau_s: f64,
    /// Rate limit (rad/s of incidence). The physics tick already
    /// slew-limits incidence at 1.0 rad/s (the document actuator
    /// limit), so a servo rate of 2.5 rad/s is not the binding
    /// constraint; it is kept explicit so slower servos can be
    /// evaluated by lowering it below the physics limit.
    pub rate_limit_rad_s: f64,
    /// Angle limit (rad), inside the structural stop.
    pub angle_limit_rad: f64,
    /// Linkage backlash half-width (rad): the surface does not move
    /// until the command crosses the dead band around the held
    /// position. 0.5 deg = 0.0087 rad.
    pub backlash_rad: f64,
}

impl ServoParams {
    pub const ELEVATOR: Self = Self {
        tau_s: 0.06,
        rate_limit_rad_s: 2.5,
        angle_limit_rad: 0.19,
        backlash_rad: 0.0087,
    };
    pub const RUDDER: Self = Self {
        tau_s: 0.06,
        rate_limit_rad_s: 2.5,
        angle_limit_rad: 0.06,
        backlash_rad: 0.0087,
    };
}

/// One servo channel: command -> applied incidence through backlash,
/// first-order lag and rate/angle limits, stepped at the physics
/// tick rate.
#[derive(Clone, Copy, Debug)]
pub struct ServoModel {
    params: ServoParams,
    applied_rad: f64,
}

impl ServoModel {
    pub fn new(params: ServoParams) -> Self {
        Self {
            params,
            applied_rad: 0.0,
        }
    }

    pub fn step(&mut self, command_rad: f64, dt_s: f64) -> f64 {
        let command = command_rad.clamp(-self.params.angle_limit_rad, self.params.angle_limit_rad);
        // Backlash: motion only starts once the command leaves the
        // dead band around the held position, and then tracks the
        // command offset by the band edge.
        let target = if command > self.applied_rad + self.params.backlash_rad {
            command - self.params.backlash_rad
        } else if command < self.applied_rad - self.params.backlash_rad {
            command + self.params.backlash_rad
        } else {
            self.applied_rad
        };
        let alpha = if self.params.tau_s > 0.0 {
            dt_s / (self.params.tau_s + dt_s)
        } else {
            1.0
        };
        let mut next = self.applied_rad + alpha * (target - self.applied_rad);
        let max_step = self.params.rate_limit_rad_s * dt_s;
        next = self.applied_rad + (next - self.applied_rad).clamp(-max_step, max_step);
        self.applied_rad = next.clamp(-self.params.angle_limit_rad, self.params.angle_limit_rad);
        self.applied_rad
    }
}

/// Elevator trim drag: profile-drag growth with deflection,
/// `delta_cd_tail = k_tail * delta_e^2` on the tail area.
///
/// Basis: the physics hybrid tail proxy already carries the tail
/// zero-lift drag (`cd0 = 0.00430` in the document data) and the
/// lift-induced part `CL^2 / (pi AR e)` as actual-minus-reference
/// increments, so deflection already costs induced drag there. What
/// is missing is the profile-drag growth of a deflected plain
/// surface (hinge gap and separation): `k_tail = 0.6` gives
/// `delta_cd_tail = 0.006` at 0.1 rad and 0.024 at the 0.2 rad
/// stop, i.e. about 1.4x and 5.6x the zero-lift value, in line with
/// plain-flap section data at these deflections. Referenced to the
/// wing area the coefficient is
/// `0.6 * S_tail / S_wing = 0.6 * 1.813 / 18.891 = 0.0576`, so at
/// cruise (q S = 1210 N) a 0.1 rad deflection costs about 0.70 N of
/// the roughly 24 N total drag. Sensitivity is evaluated at
/// `k_tail` = 0.3 / 0.6 / 1.2.
///
/// The physics tick accepts no external force, so the analyzer
/// applies this drag as a velocity impulse between ticks (see
/// `simulate`): the state is reconstructed with the datum velocity
/// reduced along the air-relative velocity by `delta_D / m * dt`.
/// Reconstruction resets the tick's pilot-stop latch and internal
/// controller history; in external mode the history is inert, and
/// the latch reset is bounded by a control run with the impulse
/// machinery active at `k_tail = 0`.
#[derive(Clone, Copy, Debug)]
pub struct TrimDrag {
    /// Profile-drag growth coefficient on the tail area.
    pub k_tail: f64,
    /// Horizontal tail area (m²).
    pub tail_area_m2: f64,
}

impl TrimDrag {
    pub const DEFAULT: Self = Self {
        k_tail: 0.6,
        tail_area_m2: 1.813,
    };

    /// Extra drag force (N) at dynamic pressure `q_pa` and elevator
    /// incidence `delta_rad`.
    pub fn force_n(&self, q_pa: f64, delta_rad: f64) -> f64 {
        q_pa * self.tail_area_m2 * self.k_tail * delta_rad * delta_rad
    }
}

/// Observation-error parameters. All-zero (with `slant_error` false)
/// is the ideal observation: true values pass through unchanged.
/// Bias fields hold the actual bias of one run; the Monte Carlo
/// draw randomizes them.
#[derive(Clone, Copy, Debug, Default)]
pub struct ObservationParams {
    /// Gyro bias (rad/s). 0.002 rad/s is about 0.11 deg/s.
    pub gyro_bias_rad_s: f64,
    /// Gyro vibration noise, 1 sigma (rad/s).
    pub gyro_noise_rad_s: f64,
    /// Attitude (theta) bias (rad). 0.005 rad is about 0.3 deg.
    pub theta_bias_rad: f64,
    /// Attitude noise, 1 sigma (rad).
    pub theta_noise_rad: f64,
    /// Pitot zero drift (m/s). At 7-11 m/s the dynamic pressure is
    /// only about 30-75 Pa, so a fixed pressure offset is a large
    /// speed offset.
    pub airspeed_bias_mps: f64,
    /// Airspeed noise, 1 sigma (m/s).
    pub airspeed_noise_mps: f64,
    /// Pitot response lag time constant (s).
    pub airspeed_lag_tau_s: f64,
    /// Rangefinder altitude bias (m).
    pub altitude_bias_m: f64,
    /// Altitude noise, 1 sigma (m); doubled below 2.5 m CG
    /// altitude, where the flare needs it most and water-surface
    /// returns degrade.
    pub altitude_noise_m: f64,
    /// Per-tick probability of an altitude spike.
    pub altitude_spike_prob: f64,
    /// Altitude spike magnitude, 1 sigma (m).
    pub altitude_spike_m: f64,
    /// Per-tick probability of an altitude dropout (held value).
    pub altitude_dropout_prob: f64,
    /// Slant-range error: the sensor measures `h / cos(theta)`
    /// along the body axis and the estimator does not correct it.
    pub slant_error: bool,
    /// GNSS ground-speed delay (s) in the headwind estimate.
    pub gnss_delay_s: f64,
    /// Headwind estimate lag time constant (s).
    pub wind_lag_tau_s: f64,
    /// Headwind estimate noise, 1 sigma (m/s).
    pub wind_noise_mps: f64,
    /// Error of the pre-launch headwind measurement the estimate
    /// starts from (m/s).
    pub wind_initial_error_mps: f64,
}

impl ObservationParams {
    /// Representative real-sensor values (deterministic stage-2 run;
    /// the Monte Carlo draw randomizes the biases around these).
    pub const REAL: Self = Self {
        gyro_bias_rad_s: 0.002,
        gyro_noise_rad_s: 0.005,
        theta_bias_rad: 0.005,
        theta_noise_rad: 0.002,
        airspeed_bias_mps: 0.15,
        airspeed_noise_mps: 0.08,
        airspeed_lag_tau_s: 0.25,
        altitude_bias_m: 0.05,
        altitude_noise_m: 0.03,
        altitude_spike_prob: 0.005,
        altitude_spike_m: 0.30,
        altitude_dropout_prob: 0.02,
        slant_error: true,
        gnss_delay_s: 0.3,
        wind_lag_tau_s: 1.0,
        wind_noise_mps: 0.10,
        wind_initial_error_mps: 0.2,
    };

    fn is_ideal(&self) -> bool {
        *self == Self::default()
    }
}

impl PartialEq for ObservationParams {
    fn eq(&self, other: &Self) -> bool {
        self.gyro_bias_rad_s == other.gyro_bias_rad_s
            && self.gyro_noise_rad_s == other.gyro_noise_rad_s
            && self.theta_bias_rad == other.theta_bias_rad
            && self.theta_noise_rad == other.theta_noise_rad
            && self.airspeed_bias_mps == other.airspeed_bias_mps
            && self.airspeed_noise_mps == other.airspeed_noise_mps
            && self.airspeed_lag_tau_s == other.airspeed_lag_tau_s
            && self.altitude_bias_m == other.altitude_bias_m
            && self.altitude_noise_m == other.altitude_noise_m
            && self.altitude_spike_prob == other.altitude_spike_prob
            && self.altitude_spike_m == other.altitude_spike_m
            && self.altitude_dropout_prob == other.altitude_dropout_prob
            && self.slant_error == other.slant_error
            && self.gnss_delay_s == other.gnss_delay_s
            && self.wind_lag_tau_s == other.wind_lag_tau_s
            && self.wind_noise_mps == other.wind_noise_mps
            && self.wind_initial_error_mps == other.wind_initial_error_mps
    }
}

/// True state handed to the observation model each tick.
#[derive(Clone, Copy, Debug)]
pub struct TrueState {
    pub airspeed_mps: f64,
    pub altitude_m: f64,
    pub pitch_rad: f64,
    pub pitch_rate_rad_s: f64,
    pub sink_mps: f64,
    /// True headwind at the CG (m/s, positive = headwind).
    pub headwind_mps: f64,
}

/// Raw measurements produced by the observation model.
#[derive(Clone, Copy, Debug)]
pub struct Measurements {
    pub pitch_rate_rad_s: f64,
    pub pitch_rad: f64,
    pub airspeed_mps: f64,
    pub altitude_m: f64,
    /// Headwind from airspeed minus delayed GNSS ground speed.
    pub headwind_mps: f64,
}

/// Stateful observation model (lags, dropout hold, GNSS delay line).
pub struct ObservationModel {
    params: ObservationParams,
    lagged_airspeed_mps: Option<f64>,
    held_altitude_m: Option<f64>,
    /// Delay line of (true headwind) samples for the GNSS channel.
    wind_delay_line: Vec<f64>,
    wind_estimate_mps: Option<f64>,
}

impl ObservationModel {
    pub fn new(params: ObservationParams) -> Self {
        Self {
            params,
            lagged_airspeed_mps: None,
            held_altitude_m: None,
            wind_delay_line: Vec::new(),
            wind_estimate_mps: None,
        }
    }

    pub fn measure(&mut self, truth: &TrueState, dt_s: f64, rng: &mut Rng) -> Measurements {
        let p = self.params;
        if p.is_ideal() {
            return Measurements {
                pitch_rate_rad_s: truth.pitch_rate_rad_s,
                pitch_rad: truth.pitch_rad,
                airspeed_mps: truth.airspeed_mps,
                altitude_m: truth.altitude_m,
                headwind_mps: truth.headwind_mps,
            };
        }
        let pitch_rate =
            truth.pitch_rate_rad_s + p.gyro_bias_rad_s + p.gyro_noise_rad_s * rng.gaussian();
        let pitch = truth.pitch_rad + p.theta_bias_rad + p.theta_noise_rad * rng.gaussian();

        // Pitot: first-order response lag, then zero drift and noise.
        let lagged = self.lagged_airspeed_mps.get_or_insert(truth.airspeed_mps);
        if p.airspeed_lag_tau_s > 0.0 {
            *lagged += dt_s / (p.airspeed_lag_tau_s + dt_s) * (truth.airspeed_mps - *lagged);
        } else {
            *lagged = truth.airspeed_mps;
        }
        let airspeed = *lagged + p.airspeed_bias_mps + p.airspeed_noise_mps * rng.gaussian();

        // Rangefinder: slant range along the body axis, bias, noise
        // (doubled in the flare band), spikes and dropout hold.
        let slant = if p.slant_error {
            truth.altitude_m / truth.pitch_rad.cos().max(0.5)
        } else {
            truth.altitude_m
        };
        let noise_scale = if truth.altitude_m < 2.5 { 2.0 } else { 1.0 };
        let mut altitude =
            slant + p.altitude_bias_m + noise_scale * p.altitude_noise_m * rng.gaussian();
        if rng.uniform() < p.altitude_spike_prob {
            altitude += p.altitude_spike_m * rng.gaussian();
        }
        if rng.uniform() < p.altitude_dropout_prob
            && let Some(held) = self.held_altitude_m
        {
            altitude = held;
        }
        self.held_altitude_m = Some(altitude);

        // Headwind: true wind through the GNSS delay line, then the
        // estimate lag; starts from the pre-launch measurement.
        self.wind_delay_line.push(truth.headwind_mps);
        let delay_ticks = (p.gnss_delay_s / dt_s).round() as usize;
        let delayed = if self.wind_delay_line.len() > delay_ticks {
            self.wind_delay_line[self.wind_delay_line.len() - 1 - delay_ticks]
        } else {
            self.wind_delay_line[0]
        };
        let estimate = self
            .wind_estimate_mps
            .get_or_insert(truth.headwind_mps + p.wind_initial_error_mps);
        if p.wind_lag_tau_s > 0.0 {
            *estimate += dt_s / (p.wind_lag_tau_s + dt_s) * (delayed - *estimate);
        } else {
            *estimate = delayed;
        }
        let headwind = *estimate + p.wind_noise_mps * rng.gaussian();

        Measurements {
            pitch_rate_rad_s: pitch_rate,
            pitch_rad: pitch,
            airspeed_mps: airspeed,
            altitude_m: altitude,
            headwind_mps: headwind,
        }
    }
}

/// Estimated state handed to the controller.
#[derive(Clone, Copy, Debug)]
pub struct Estimate {
    pub pitch_rate_rad_s: f64,
    pub pitch_rad: f64,
    pub airspeed_mps: f64,
    pub altitude_m: f64,
    /// Estimated sink rate (m/s, positive = descending).
    pub sink_mps: f64,
    pub headwind_mps: f64,
}

/// Altitude estimate low-pass time constant (s).
const ALTITUDE_TAU_S: f64 = 0.03;
/// Sink-rate estimate smoothing time constant (s).
const SINK_TAU_S: f64 = 0.10;

/// Complementary-filter grade estimator: gyro integration corrected
/// toward the measured attitude, low-passed pitch rate and airspeed,
/// a complementary altitude filter (height and vertical speed, which
/// also bridges rangefinder dropouts), and the lagged headwind
/// estimate passed through.
pub struct Estimator {
    theta_rad: Option<f64>,
    pitch_rate_rad_s: f64,
    airspeed_mps: Option<f64>,
    altitude_m: Option<f64>,
    previous_altitude_m: Option<f64>,
    altitude_rate_mps: f64,
    headwind_mps: Option<f64>,
}

impl Estimator {
    pub fn new() -> Self {
        Self {
            theta_rad: None,
            pitch_rate_rad_s: 0.0,
            airspeed_mps: None,
            altitude_m: None,
            previous_altitude_m: None,
            altitude_rate_mps: 0.0,
            headwind_mps: None,
        }
    }

    pub fn step(&mut self, meas: &Measurements, dt_s: f64) -> Estimate {
        // Pitch rate: low-pass against vibration noise.
        let q_alpha = dt_s / (0.005 + dt_s);
        self.pitch_rate_rad_s += q_alpha * (meas.pitch_rate_rad_s - self.pitch_rate_rad_s);
        // Attitude: integrate the (filtered) gyro, correct toward
        // the measured attitude with a 0.5 s time constant. The
        // gyro bias therefore appears as a bounded attitude offset
        // of about bias * 0.5 s, on top of the attitude bias.
        let theta = self.theta_rad.get_or_insert(meas.pitch_rad);
        *theta += self.pitch_rate_rad_s * dt_s;
        *theta += dt_s / (0.05 + dt_s) * (meas.pitch_rad - *theta);
        // Airspeed: light low-pass on top of the pitot lag.
        let airspeed = self.airspeed_mps.get_or_insert(meas.airspeed_mps);
        *airspeed += dt_s / (0.02 + dt_s) * (meas.airspeed_mps - *airspeed);
        // Altitude: complementary low-pass with spike gating (a
        // rangefinder spike is clamped to a 0.15 m residual before
        // it can move the estimate), vertical speed from the
        // filtered derivative of the height estimate. The sink
        // channel is the sensitive one: hotter alpha-beta gains
        // oscillated, and a lightly smoothed derivative amplified
        // flare-band rangefinder noise into the sink damping.
        let altitude = self.altitude_m.get_or_insert(meas.altitude_m);
        let residual = (meas.altitude_m - *altitude).clamp(-0.15, 0.15);
        *altitude += dt_s / (ALTITUDE_TAU_S + dt_s) * residual;
        if let Some(previous) = self.previous_altitude_m {
            let raw_rate = (*altitude - previous) / dt_s;
            self.altitude_rate_mps +=
                dt_s / (SINK_TAU_S + dt_s) * (raw_rate - self.altitude_rate_mps);
        }
        self.previous_altitude_m = Some(*altitude);
        // Headwind: smooth the GNSS-derived measurement before it
        // moves the cruise schedule.
        let headwind = self.headwind_mps.get_or_insert(meas.headwind_mps);
        *headwind += dt_s / (0.5 + dt_s) * (meas.headwind_mps - *headwind);
        // Delay compensation: predict the estimate forward by the
        // lumped loop delay (sampling + command delay + servo lag
        // is about 0.1 s) so the controller acts on where the
        // aircraft will be when its command lands, not where it
        // was when sensed. Without this the flare pitch loop
        // oscillates under estimator lag.
        const PREDICTION_S: f64 = 0.10;
        Estimate {
            pitch_rate_rad_s: self.pitch_rate_rad_s,
            pitch_rad: *theta + self.pitch_rate_rad_s * PREDICTION_S,
            airspeed_mps: *airspeed,
            altitude_m: *altitude + self.altitude_rate_mps * PREDICTION_S,
            sink_mps: -self.altitude_rate_mps,
            headwind_mps: *headwind,
        }
    }
}

impl Default for Estimator {
    fn default() -> Self {
        Self::new()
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

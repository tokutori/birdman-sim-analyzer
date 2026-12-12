//! Sensor model: true state in, raw [`SensorFrame`] out (IMU
//! bias/noise, pitot drift/lag, rangefinder noise/spikes/dropouts
//! and slant error, GNSS-delayed headwind). The frame type has
//! no sink-rate or angle-of-attack field, so truth cannot leak
//! to the controller through it. The ideal parameters return
//! the true values unchanged.

use crate::control::SensorFrame;
use crate::sim::environment::Rng;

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
    /// Vertical specific-force (accelerometer) bias (m/s²), on the
    /// down-positive specific force the vertical-fusion estimator
    /// integrates. A consumer IMU's residual bias after level
    /// calibration is of order 0.02-0.1 m/s².
    pub accel_bias_mps2: f64,
    /// Vertical specific-force vibration noise, 1 sigma (m/s²).
    pub accel_noise_mps2: f64,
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
        accel_bias_mps2: 0.05,
        accel_noise_mps2: 0.15,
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
            && self.accel_bias_mps2 == other.accel_bias_mps2
            && self.accel_noise_mps2 == other.accel_noise_mps2
    }
}

/// True state handed to the observation model each tick.
#[derive(Clone, Copy, Debug)]
pub struct TrueState {
    pub airspeed_mps: f64,
    pub altitude_m: f64,
    pub pitch_rad: f64,
    pub pitch_rate_rad_s: f64,
    /// True headwind at the CG (m/s, positive = headwind).
    pub headwind_mps: f64,
    /// True vertical specific force (m/s², down positive): the
    /// non-gravitational force per unit mass along NED down, what
    /// an IMU accelerometer aligned to the vertical reads. In a
    /// steady glide it is about -g (lift balances gravity); the
    /// CG's downward acceleration is `g + specific_force_down`.
    pub specific_force_down_mps2: f64,
    /// True heading (rad), reported exactly in the frame.
    pub heading_rad: f64,
    /// True yaw rate (rad/s), reported exactly in the frame.
    pub yaw_rate_rad_s: f64,
}

/// Stateful observation model (lags, dropout hold, GNSS delay line).
pub struct ObservationModel {
    params: ObservationParams,
    lagged_airspeed_mps: Option<f64>,
    held_altitude_m: Option<f64>,
    /// Delay line of (true headwind) samples for the GNSS channel.
    wind_delay_line: Vec<f64>,
    wind_estimate_mps: Option<f64>,
    /// Dedicated noise stream for the accelerometer channel, so
    /// adding the channel does not shift the established noise
    /// sequence of the other channels (existing stage-2/3 results
    /// reproduce bit-identically under the legacy estimator).
    /// Seeded from the run seed, so Monte Carlo trials do not all
    /// share one accelerometer noise realization.
    accel_rng: Rng,
}

impl ObservationModel {
    pub fn new(params: ObservationParams, seed: u64) -> Self {
        Self {
            params,
            lagged_airspeed_mps: None,
            held_altitude_m: None,
            wind_delay_line: Vec::new(),
            wind_estimate_mps: None,
            accel_rng: Rng::new(seed ^ 0x0ACC_E1E5),
        }
    }

    pub fn measure(&mut self, truth: &TrueState, dt_s: f64, rng: &mut Rng) -> SensorFrame {
        let p = self.params;
        if p.is_ideal() {
            return SensorFrame {
                pitch_rate_rad_s: truth.pitch_rate_rad_s,
                pitch_rad: truth.pitch_rad,
                airspeed_mps: truth.airspeed_mps,
                altitude_m: truth.altitude_m,
                headwind_mps: truth.headwind_mps,
                specific_force_down_mps2: truth.specific_force_down_mps2,
                heading_rad: truth.heading_rad,
                yaw_rate_rad_s: truth.yaw_rate_rad_s,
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

        SensorFrame {
            pitch_rate_rad_s: pitch_rate,
            pitch_rad: pitch,
            airspeed_mps: airspeed,
            altitude_m: altitude,
            headwind_mps: headwind,
            specific_force_down_mps2: truth.specific_force_down_mps2
                + p.accel_bias_mps2
                + p.accel_noise_mps2 * self.accel_rng.gaussian(),
            heading_rad: truth.heading_rad,
            yaw_rate_rad_s: truth.yaw_rate_rad_s,
        }
    }
}

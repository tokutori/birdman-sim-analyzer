//! Sensor model: true state in, raw [`SensorFrame`] out (IMU
//! bias/noise, pitot drift/lag, rangefinder noise/spikes/dropouts
//! and slant error, GNSS-delayed headwind). The frame type has
//! no sink-rate or angle-of-attack field, so truth cannot leak
//! to the controller through it. The ideal parameters return
//! the true values unchanged.
//!
//! Every sensor sits at a fixed airframe point
//! ([`SensorInstallation`], body FRD relative to the datum):
//! the pitot reads the airspeed at its nose-boom point — not
//! at the composite CG, which moves with the pilot — the IMU
//! accelerometer reads the specific force at its mounting
//! point including tangential (`omega_dot x r`) and
//! centripetal (`omega x (omega x r)`) terms about the
//! composite CG plus the moving-CG transport terms
//! (`-2 omega x v_rel - a_rel`, from the pilot-driven CG
//! motion inside the airframe), the rangefinder
//! measures from its underside point, and the GNSS antenna
//! ground velocity is taken at its point. The rangefinder
//! altitude in the frame is referred back to the datum with
//! the known installation geometry and the measured pitch, as
//! a calibrated installation would; the residual is the
//! pitch-measurement and roll geometry error, not the full
//! slant error of an uncompensated sensor.

use crate::control::SensorFrame;
use crate::sim::environment::Rng;

/// Observation-error parameters. All-zero (with `slant_error` false)
/// is the ideal observation: true values pass through unchanged.
/// Bias fields hold the actual bias of one run; the Monte Carlo
/// draw randomizes them.
#[derive(Clone, Copy, Debug)]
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
    /// Pitot scale factor (stress axis
    /// `--stress pitot-scale=`); 1.0 nominal, 0.9 / 1.1 price
    /// a +/-10% calibration error on every reading.
    pub airspeed_scale: f64,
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
    /// Slant-range measurement: the sensor measures along the
    /// body down axis from its mounting point; datum referral
    /// uses the measured pitch, leaving the roll-geometry
    /// residual. False is a slant-corrected (vertical) sensor.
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

impl Default for ObservationParams {
    /// Ideal observation: every error zero, pitot scale 1.
    fn default() -> Self {
        Self {
            gyro_bias_rad_s: 0.0,
            gyro_noise_rad_s: 0.0,
            theta_bias_rad: 0.0,
            theta_noise_rad: 0.0,
            airspeed_bias_mps: 0.0,
            airspeed_noise_mps: 0.0,
            airspeed_lag_tau_s: 0.0,
            airspeed_scale: 1.0,
            altitude_bias_m: 0.0,
            altitude_noise_m: 0.0,
            altitude_spike_prob: 0.0,
            altitude_spike_m: 0.0,
            altitude_dropout_prob: 0.0,
            slant_error: false,
            gnss_delay_s: 0.0,
            wind_lag_tau_s: 0.0,
            wind_noise_mps: 0.0,
            wind_initial_error_mps: 0.0,
            accel_bias_mps2: 0.0,
            accel_noise_mps2: 0.0,
        }
    }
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
        airspeed_scale: 1.0,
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
            && self.airspeed_scale == other.airspeed_scale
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

/// Fixed mounting points of the sensor set, body FRD metres
/// relative to the structural datum. Representative positions
/// on the bundled aircraft: pitot on a nose boom ahead of the
/// cockpit, IMU on the main beam at the wing root,
/// rangefinder on the cockpit underside, GNSS antenna on top
/// of the beam aft of the wing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorInstallation {
    pub pitot_frd_m: [f64; 3],
    pub imu_frd_m: [f64; 3],
    pub rangefinder_frd_m: [f64; 3],
    pub gnss_frd_m: [f64; 3],
}

impl Default for SensorInstallation {
    fn default() -> Self {
        Self {
            pitot_frd_m: [1.40, 0.0, 0.85],
            imu_frd_m: [0.10, 0.0, 0.70],
            rangefinder_frd_m: [0.30, 0.0, 1.28],
            gnss_frd_m: [-0.30, 0.0, 0.55],
        }
    }
}

/// Body-to-NED rotation matrix from a unit quaternion
/// (w, x, y, z), row-major: `ned[i] = sum_j R[i][j] body[j]`.
pub fn body_to_ned_matrix(quaternion_wxyz: [f64; 4]) -> [[f64; 3]; 3] {
    let [w, x, y, z] = quaternion_wxyz;
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
        ],
        [
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
        ],
        [
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

pub fn rotate(matrix: &[[f64; 3]; 3], vector: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| {
        matrix[i][0] * vector[0] + matrix[i][1] * vector[1] + matrix[i][2] * vector[2]
    })
}

pub fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Ground velocity (NED) of a fixed airframe point:
/// datum velocity plus the rotational velocity `omega x r`.
pub fn point_velocity_ned(
    datum_velocity_ned: [f64; 3],
    body_to_ned: &[[f64; 3]; 3],
    angular_velocity_body: [f64; 3],
    point_frd_m: [f64; 3],
) -> [f64; 3] {
    let rotational_ned = rotate(body_to_ned, cross(angular_velocity_body, point_frd_m));
    std::array::from_fn(|i| datum_velocity_ned[i] + rotational_ned[i])
}

/// Altitude (m above the water plane) of a fixed airframe
/// point, from the datum altitude.
pub fn point_altitude_m(
    datum_altitude_m: f64,
    body_to_ned: &[[f64; 3]; 3],
    point_frd_m: [f64; 3],
) -> f64 {
    datum_altitude_m - rotate(body_to_ned, point_frd_m)[2]
}

/// Specific force (body FRD) at a fixed airframe point,
/// from the composite-CG specific force. The CG moves
/// inside the airframe as the pilot travels, so the fixed
/// point's acceleration differs from the CG acceleration
/// by the rigid-body terms about the CG,
/// `omega_dot x dr + omega x (omega x dr)` with
/// `dr = r_point - r_cg`, minus the transport terms of the
/// CG's own motion relative to the airframe: the Coriolis
/// term `2 omega x v_rel` and the relative acceleration
/// `a_rel`, where `v_rel` / `a_rel` are the CG velocity /
/// acceleration in body axes from pilot travel
/// (`pilot_mass_fraction * pilot_velocity` along body x,
/// and its derivative). Omitting the transport terms
/// attributes the pilot's own acceleration to the IMU
/// whenever the CG channel moves.
pub fn specific_force_at_point(
    cg_specific_force_body: [f64; 3],
    angular_velocity_body: [f64; 3],
    angular_acceleration_body: [f64; 3],
    point_frd_m: [f64; 3],
    cg_frd_m: [f64; 3],
    cg_relative_velocity_body: [f64; 3],
    cg_relative_acceleration_body: [f64; 3],
) -> [f64; 3] {
    let dr = std::array::from_fn(|i| point_frd_m[i] - cg_frd_m[i]);
    let tangential = cross(angular_acceleration_body, dr);
    let centripetal = cross(angular_velocity_body, cross(angular_velocity_body, dr));
    let coriolis = cross(angular_velocity_body, cg_relative_velocity_body);
    std::array::from_fn(|i| {
        cg_specific_force_body[i] + tangential[i] + centripetal[i]
            - 2.0 * coriolis[i]
            - cg_relative_acceleration_body[i]
    })
}

/// True state handed to the observation model each tick.
#[derive(Clone, Copy, Debug)]
pub struct TrueState {
    /// Airspeed magnitude at the pitot point (m/s).
    pub airspeed_mps: f64,
    /// Altitude of the rangefinder point above water (m).
    pub altitude_m: f64,
    /// Slant range from the rangefinder point to the water
    /// plane along the body down axis (m).
    pub slant_range_m: f64,
    pub pitch_rad: f64,
    pub pitch_rate_rad_s: f64,
    /// GNSS-antenna ground velocity projected on the launch
    /// heading direction (m/s). The headwind input is the
    /// current pitot airspeed minus this component delayed
    /// by the GNSS delay: only the GNSS channel is delayed,
    /// never the pitot side (delaying the difference would
    /// also delay every airspeed change into the wind
    /// estimate).
    pub gnss_ground_speed_mps: f64,
    /// True pilot (CG) position (m), for the frame's
    /// rail-encoder channel.
    pub pilot_position_m: f64,
    /// True vertical specific force at the IMU point (m/s²,
    /// down positive), including tangential/centripetal
    /// mounting terms. In a steady glide it is about -g (lift
    /// balances gravity); the downward acceleration is
    /// `g + specific_force_down`.
    pub specific_force_down_mps2: f64,
    /// True heading (rad), reported exactly in the frame.
    pub heading_rad: f64,
    /// True yaw rate (rad/s), reported exactly in the frame.
    pub yaw_rate_rad_s: f64,
}

/// Stateful observation model (lags, dropout hold, GNSS delay line).
pub struct ObservationModel {
    params: ObservationParams,
    installation: SensorInstallation,
    lagged_airspeed_mps: Option<f64>,
    held_altitude_m: Option<f64>,
    /// Delay line of GNSS ground-speed samples (heading
    /// component) for the headwind estimate.
    gnss_delay_line: Vec<f64>,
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
    pub fn new(params: ObservationParams, seed: u64, installation: SensorInstallation) -> Self {
        Self {
            params,
            installation,
            lagged_airspeed_mps: None,
            held_altitude_m: None,
            gnss_delay_line: Vec::new(),
            wind_estimate_mps: None,
            accel_rng: Rng::new(seed ^ 0x0ACC_E1E5),
        }
    }

    /// Rangefinder altitude referred to the datum with the
    /// known installation geometry and a pitch value (the
    /// measured pitch in the error path, the true pitch in
    /// the ideal path): vertical drop from the sensor point
    /// plus the point's datum offset rotated by pitch.
    fn datum_referred_altitude_m(&self, vertical_drop_m: f64, pitch_rad: f64) -> f64 {
        let [rx, _ry, rz] = self.installation.rangefinder_frd_m;
        vertical_drop_m - rx * pitch_rad.sin() + rz * pitch_rad.cos()
    }

    pub fn measure(&mut self, truth: &TrueState, dt_s: f64, rng: &mut Rng) -> SensorFrame {
        let p = self.params;
        if p.is_ideal() {
            return SensorFrame {
                pitch_rate_rad_s: truth.pitch_rate_rad_s,
                pitch_rad: truth.pitch_rad,
                airspeed_mps: truth.airspeed_mps,
                altitude_m: self.datum_referred_altitude_m(truth.altitude_m, truth.pitch_rad),
                headwind_mps: truth.airspeed_mps - truth.gnss_ground_speed_mps,
                specific_force_down_mps2: truth.specific_force_down_mps2,
                heading_rad: truth.heading_rad,
                yaw_rate_rad_s: truth.yaw_rate_rad_s,
                pilot_position_m: Some(truth.pilot_position_m),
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
        let airspeed = *lagged * p.airspeed_scale
            + p.airspeed_bias_mps
            + p.airspeed_noise_mps * rng.gaussian();

        // Rangefinder at its underside point: slant range
        // along the body down axis (or the vertical drop for
        // a slant-corrected sensor), bias, noise (doubled in
        // the flare band), spikes and dropout hold, then
        // referral to the datum with the known installation
        // geometry and the measured pitch. The slant residual
        // after referral is the roll/pitch-measurement
        // geometry error, not the raw h/cos(theta) error.
        let range = if p.slant_error {
            truth.slant_range_m
        } else {
            truth.altitude_m
        };
        // Noise doubling is a datum-altitude band (flare
        // band), not a sensor-point band: the point sits
        // about 1.28 m below the datum, so keying on the
        // point altitude would double the noise from 3.8 m.
        let datum_altitude_approx_m = truth.altitude_m + self.installation.rangefinder_frd_m[2];
        let noise_scale = if datum_altitude_approx_m < 2.5 {
            2.0
        } else {
            1.0
        };
        let mut measured_range =
            range + p.altitude_bias_m + noise_scale * p.altitude_noise_m * rng.gaussian();
        if rng.uniform() < p.altitude_spike_prob {
            measured_range += p.altitude_spike_m * rng.gaussian();
        }
        if rng.uniform() < p.altitude_dropout_prob
            && let Some(held) = self.held_altitude_m
        {
            measured_range = held;
        }
        self.held_altitude_m = Some(measured_range);
        let vertical_drop = if p.slant_error {
            measured_range * pitch.cos()
        } else {
            measured_range
        };
        let altitude = self.datum_referred_altitude_m(vertical_drop, pitch);

        // Headwind: current pitot airspeed minus the GNSS
        // ground-speed component through its delay line,
        // then the estimate lag; starts from the pre-launch
        // measurement. Only the GNSS side is delayed — an
        // airspeed change (launch dive, flare) reaches the
        // raw difference immediately, as it does in the real
        // pitot-minus-GNSS computation.
        self.gnss_delay_line.push(truth.gnss_ground_speed_mps);
        let delay_ticks = (p.gnss_delay_s / dt_s).round() as usize;
        let delayed_gnss_mps = if self.gnss_delay_line.len() > delay_ticks {
            self.gnss_delay_line[self.gnss_delay_line.len() - 1 - delay_ticks]
        } else {
            self.gnss_delay_line[0]
        };
        let raw_headwind_mps = truth.airspeed_mps - delayed_gnss_mps;
        let estimate = self.wind_estimate_mps.get_or_insert(
            truth.airspeed_mps - truth.gnss_ground_speed_mps + p.wind_initial_error_mps,
        );
        if p.wind_lag_tau_s > 0.0 {
            *estimate += dt_s / (p.wind_lag_tau_s + dt_s) * (raw_headwind_mps - *estimate);
        } else {
            *estimate = raw_headwind_mps;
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
            pilot_position_m: Some(truth.pilot_position_m),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pitot_point_velocity_includes_rotation_not_cg_motion() {
        // Pitch rate q about the datum: a point 1.4 m ahead
        // gains downward velocity q*x; the datum velocity is
        // unchanged by pilot (CG) motion by construction.
        let rotation = body_to_ned_matrix([1.0, 0.0, 0.0, 0.0]);
        let velocity = point_velocity_ned(
            [8.0, 0.0, 0.25],
            &rotation,
            [0.0, 0.1, 0.0],
            [1.4, 0.0, 0.85],
        );
        // omega x r = (q*z, 0, -q*x) = (0.085, 0, -0.14).
        assert!((velocity[0] - 8.085).abs() < 1e-12);
        assert!((velocity[2] - 0.11).abs() < 1e-12);
    }

    #[test]
    fn imu_specific_force_includes_tangential_and_centripetal_terms() {
        // IMU 0.7 m below the CG, pitch acceleration 0.2 rad/s^2:
        // tangential term alpha x dr = (0.2*0.7, 0, 0) forward.
        // Pitch rate 0.3 rad/s: centripetal omega x (omega x dr)
        // = (0, 0, -0.09*0.7) upward (negative down).
        let force = specific_force_at_point(
            [0.0, 0.0, -9.81],
            [0.0, 0.3, 0.0],
            [0.0, 0.2, 0.0],
            [0.0, 0.0, 0.7],
            [0.0, 0.0, 0.0],
            [0.0; 3],
            [0.0; 3],
        );
        assert!((force[0] - 0.14).abs() < 1e-12, "fx {}", force[0]);
        assert!(
            (force[2] - (-9.81 - 0.063)).abs() < 1e-12,
            "fz {}",
            force[2]
        );
    }

    #[test]
    fn point_altitude_uses_fixed_offset() {
        let rotation = body_to_ned_matrix([1.0, 0.0, 0.0, 0.0]);
        assert_eq!(
            point_altitude_m(
                11.0,
                &rotation,
                SensorInstallation::default().rangefinder_frd_m
            ),
            11.0 - 1.28
        );
    }
    #[test]
    fn imu_specific_force_subtracts_moving_cg_transport_terms() {
        // Pilot travelling forward: CG relative velocity
        // v_rel = (0.1, 0, 0) m/s, relative acceleration
        // a_rel = (0.05, 0, 0) m/s^2, pitch rate q = 0.3.
        // Coriolis 2*omega x v_rel = 2*(0,0,-q*vx) =
        // (0, 0, -0.06); the fixed point sees the CG terms
        // subtracted: fx -= a_rel, fz -= (-0.06).
        let force = specific_force_at_point(
            [0.0, 0.0, -9.81],
            [0.0, 0.3, 0.0],
            [0.0; 3],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.1, 0.0, 0.0],
            [0.05, 0.0, 0.0],
        );
        assert!((force[0] - (-0.05)).abs() < 1e-12, "fx {}", force[0]);
        assert!((force[2] - (-9.81 + 0.06)).abs() < 1e-12, "fz {}", force[2]);
        // No pilot motion: transport terms vanish exactly.
        let still = specific_force_at_point(
            [0.0, 0.0, -9.81],
            [0.0, 0.3, 0.0],
            [0.0; 3],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0; 3],
            [0.0; 3],
        );
        assert_eq!(still, [0.0, 0.0, -9.81]);
    }

    #[test]
    fn headwind_delays_only_the_gnss_side() {
        // GNSS delay 0.3 s, no wind lag/noise: an airspeed
        // step reaches the headwind input immediately,
        // while a ground-speed step arrives 0.3 s late.
        let params = ObservationParams {
            gnss_delay_s: 0.3,
            ..ObservationParams::default()
        };
        // Not ideal (delay nonzero), everything else zero.
        let mut model = ObservationModel::new(params, 1, SensorInstallation::default());
        let mut rng = Rng::new(1);
        let truth = |airspeed_mps: f64, gnss_ground_speed_mps: f64| TrueState {
            airspeed_mps,
            altitude_m: 10.0,
            slant_range_m: 10.0,
            pitch_rad: 0.0,
            pitch_rate_rad_s: 0.0,
            gnss_ground_speed_mps,
            pilot_position_m: 0.0,
            specific_force_down_mps2: -9.81,
            heading_rad: 0.0,
            yaw_rate_rad_s: 0.0,
        };
        // Settle at airspeed 9, ground speed 9 (headwind 0).
        for _ in 0..40 {
            let frame = model.measure(&truth(9.0, 9.0), 0.01, &mut rng);
            assert!(frame.headwind_mps.abs() < 1e-12);
        }
        // Pitot step +1 with ground speed unchanged: the
        // raw difference moves at once.
        let frame = model.measure(&truth(10.0, 9.0), 0.01, &mut rng);
        assert!(
            (frame.headwind_mps - 1.0).abs() < 1e-12,
            "pitot step delayed: {}",
            frame.headwind_mps
        );
        // Ground-speed step +1 (both 10): headwind stays
        // +1 until the GNSS delay line delivers it.
        for _ in 0..30 {
            let frame = model.measure(&truth(10.0, 10.0), 0.01, &mut rng);
            assert!(
                (frame.headwind_mps - 1.0).abs() < 1e-12,
                "gnss step arrived early: {}",
                frame.headwind_mps
            );
        }
        let frame = model.measure(&truth(10.0, 10.0), 0.01, &mut rng);
        assert!(
            frame.headwind_mps.abs() < 1e-12,
            "gnss step never arrived: {}",
            frame.headwind_mps
        );
    }
}

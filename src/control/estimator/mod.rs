//! State estimation, owned by the controller: raw sensor frames
//! in, estimated state out (complementary-filter grade fusion).
//! Estimation is controller internals — the division decides
//! only that a [`SensorFrame`] is what the controller may
//! obtain; how it turns frames into a state estimate (which
//! filter, what sampling period) is the controller's own
//! configuration, chosen by the factory preset.
//!
//! [`EstimatingController`] wraps a law with an estimator and a
//! sampled update period; [`DirectController`] adapts a law to
//! ideal observation. Both implement [`FlightController`], the
//! only interface the runner knows.

use crate::control::{
    ActuatorCommand, AlphaSource, ControlLaw, EstimatedState, FlightController, Observation,
    SensorFrame, alpha_proxy_from,
};

/// Altitude estimate low-pass time constant (s).
const ALTITUDE_TAU_S: f64 = 0.03;
/// Sink-rate estimate smoothing time constant (s).
const SINK_TAU_S: f64 = 0.10;

/// Which altitude/sink estimator runs. The legacy complementary
/// filter differentiates the filtered rangefinder height, so the
/// sink estimate lags the true sink by the two filter constants
/// (about 0.13 s) — the sensitivity analysis priced that lag as
/// the largest single stage-2 loss (altitude channel
/// -22.5/-17.1 m). The vertical-fusion estimator instead
/// integrates the IMU vertical specific force (alpha-beta /
/// steady-state Kalman form), so sink changes appear in the
/// estimate within a tick and the rangefinder only bounds the
/// drift.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum EstimatorKind {
    /// Complementary filter with differentiated sink (the
    /// established stage-2 estimator; kept so existing results
    /// reproduce).
    #[default]
    Legacy,
    /// Vertical-acceleration fusion (alpha-beta) for height and
    /// sink rate; attitude/airspeed/headwind channels as legacy.
    VerticalFusion,
}

impl EstimatorKind {
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "legacy" => Some(Self::Legacy),
            "vertical" => Some(Self::VerticalFusion),
            _ => None,
        }
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Legacy => "legacy",
            Self::VerticalFusion => "vertical",
        }
    }
}

/// Complementary-filter grade estimator: gyro integration corrected
/// toward the measured attitude, low-passed pitch rate and airspeed,
/// a complementary altitude filter (height and vertical speed, which
/// also bridges rangefinder dropouts), and the lagged headwind
/// estimate passed through.
pub struct Estimator {
    kind: EstimatorKind,
    /// Known pitot mounting point (body FRD m from datum):
    /// the estimator refers the pitot-point airspeed back to
    /// the datum with the measured pitch rate, as a calibrated
    /// installation would. Without this, the rotational
    /// component `q * z_pitot` (about 0.85 q for the bundled
    /// nose-boom point) feeds pitch oscillation straight into
    /// the airspeed channel and its derivative term.
    pitot_frd_m: [f64; 3],
    /// Known IMU mounting point (body FRD m), for referring
    /// the accelerometer specific force to the datum.
    imu_frd_m: [f64; 3],
    /// Previous filtered pitch rate, for the angular
    /// acceleration in the IMU tangential term.
    previous_pitch_rate_rad_s: Option<f64>,
    /// Vertical-fusion rangefinder residual gain into the rate
    /// state (alpha-beta BETA). Lower values trust the
    /// accelerometer more and keep flare-band rangefinder noise
    /// (doubled below 2.5 m) out of the sink estimate.
    fusion_beta: f64,
    theta_rad: Option<f64>,
    pitch_rate_rad_s: f64,
    airspeed_mps: Option<f64>,
    altitude_m: Option<f64>,
    previous_altitude_m: Option<f64>,
    altitude_rate_mps: f64,
    headwind_mps: Option<f64>,
    /// Vertical-fusion state: filtered specific force (m/s²) and
    /// the alpha-beta height/rate pair (rate up positive).
    fusion_altitude_m: Option<f64>,
    fusion_rate_mps: f64,
    fusion_accel_mps2: f64,
    /// Estimated vertical wind (m/s, down positive) for the
    /// alpha_hat flight-path correction.
    vertical_wind_down_mps: f64,
}

impl Estimator {
    pub fn new() -> Self {
        Self::with_kind(EstimatorKind::default())
    }

    pub fn with_kind(kind: EstimatorKind) -> Self {
        Self {
            kind,
            pitot_frd_m: [1.40, 0.0, 0.85],
            imu_frd_m: [0.10, 0.0, 0.70],
            previous_pitch_rate_rad_s: None,
            fusion_beta: 0.012,
            theta_rad: None,
            pitch_rate_rad_s: 0.0,
            airspeed_mps: None,
            altitude_m: None,
            previous_altitude_m: None,
            altitude_rate_mps: 0.0,
            headwind_mps: None,
            fusion_altitude_m: None,
            fusion_rate_mps: 0.0,
            fusion_accel_mps2: 0.0,
            vertical_wind_down_mps: 0.0,
        }
    }

    /// Sets the known sensor mounting points used for datum
    /// referral compensation.
    pub fn with_installation(mut self, pitot_frd_m: [f64; 3], imu_frd_m: [f64; 3]) -> Self {
        self.pitot_frd_m = pitot_frd_m;
        self.imu_frd_m = imu_frd_m;
        self
    }

    pub fn step(&mut self, meas: &SensorFrame, dt_s: f64) -> EstimatedState {
        // Pitch rate: low-pass against vibration noise.
        let q_alpha = dt_s / (0.005 + dt_s);
        self.pitch_rate_rad_s += q_alpha * (meas.pitch_rate_rad_s - self.pitch_rate_rad_s);
        // Attitude: integrate the (filtered) gyro, correct toward
        // the measured attitude with a 0.05 s time constant. The
        // gyro bias therefore appears as a bounded attitude offset
        // of about bias * 0.05 s, on top of the attitude bias. (A
        // 0.5 s constant was measured during the error-model
        // review: it costs about 8 m at stage 2 under the exact
        // 60 ms command delay, so 0.05 s is the tuned value.)
        let theta = self.theta_rad.get_or_insert(meas.pitch_rad);
        *theta += self.pitch_rate_rad_s * dt_s;
        *theta += dt_s / (0.05 + dt_s) * (meas.pitch_rad - *theta);
        // Airspeed: refer the pitot-point measurement to the
        // datum (subtract the rotational component along the
        // body forward axis, q * z_pitot; the alpha-dependent
        // part is second order), then light low-pass on top
        // of the pitot lag.
        let datum_airspeed_mps = meas.airspeed_mps - self.pitch_rate_rad_s * self.pitot_frd_m[2];
        let airspeed = self.airspeed_mps.get_or_insert(datum_airspeed_mps);
        *airspeed += dt_s / (0.02 + dt_s) * (datum_airspeed_mps - *airspeed);
        // Altitude and sink rate, by estimator kind.
        let (altitude, altitude_rate_mps) = match self.kind {
            EstimatorKind::Legacy => {
                // Complementary low-pass with spike gating (a
                // rangefinder spike is clamped to a 0.15 m residual
                // before it can move the estimate), vertical speed
                // from the filtered derivative of the height
                // estimate. The sink channel is the sensitive one:
                // hotter alpha-beta gains oscillated, and a lightly
                // smoothed derivative amplified flare-band
                // rangefinder noise into the sink damping.
                let altitude = self.altitude_m.get_or_insert(meas.altitude_m);
                let residual = (meas.altitude_m - *altitude).clamp(-0.15, 0.15);
                *altitude += dt_s / (ALTITUDE_TAU_S + dt_s) * residual;
                if let Some(previous) = self.previous_altitude_m {
                    let raw_rate = (*altitude - previous) / dt_s;
                    self.altitude_rate_mps +=
                        dt_s / (SINK_TAU_S + dt_s) * (raw_rate - self.altitude_rate_mps);
                }
                self.previous_altitude_m = Some(*altitude);
                (*altitude, self.altitude_rate_mps)
            }
            EstimatorKind::VerticalFusion => {
                // Alpha-beta (steady-state Kalman) fusion: predict
                // height and rate with the IMU vertical specific
                // force (downward acceleration = g + f_down, so
                // altitude acceleration is its negative), then
                // correct with the rangefinder residual, spike-gated
                // like the legacy filter. Sink changes from gusts
                // and flare pitch appear in the accelerometer
                // immediately instead of after the legacy filter's
                // differentiation lag; the rangefinder bounds the
                // integration drift from accel bias.
                const GRAVITY_MPS2: f64 = 9.81;
                // Light low-pass on the accelerometer against
                // vibration noise; 20 ms keeps most of the phase
                // advantage over the legacy 130 ms sink lag.
                let accel_alpha = dt_s / (0.02 + dt_s);
                // Refer the IMU-point specific force to the
                // datum: subtract tangential/centripetal
                // mounting terms estimated from the filtered
                // pitch rate and its difference. dr is the IMU
                // offset from the datum (the composite CG sits
                // near the datum longitudinally; its pilot-
                // driven motion is the residual).
                let pitch_accel_rad_s2 = self
                    .previous_pitch_rate_rad_s
                    .map_or(0.0, |previous| (self.pitch_rate_rad_s - previous) / dt_s);
                let [drx, _dry, drz] = self.imu_frd_m;
                let q = self.pitch_rate_rad_s;
                let delta_fx = pitch_accel_rad_s2 * drz - q * q * drx;
                let delta_fz = -pitch_accel_rad_s2 * drx - q * q * drz;
                let delta_down = -meas.pitch_rad.sin() * delta_fx + meas.pitch_rad.cos() * delta_fz;
                let downward_accel = GRAVITY_MPS2 + meas.specific_force_down_mps2 - delta_down;
                self.fusion_accel_mps2 += accel_alpha * (downward_accel - self.fusion_accel_mps2);
                let altitude = self.fusion_altitude_m.get_or_insert(meas.altitude_m);
                // Predict (rate up positive).
                *altitude +=
                    self.fusion_rate_mps * dt_s - 0.5 * self.fusion_accel_mps2 * dt_s * dt_s;
                self.fusion_rate_mps -= self.fusion_accel_mps2 * dt_s;
                // Correct with the gated rangefinder residual.
                // Gains are the steady-state Kalman pair for a
                // rangefinder sigma of about 0.03-0.06 m against
                // accel noise 0.15 m/s² at 100 Hz, softened so
                // flare-band spikes cannot kick the sink estimate.
                const ALPHA: f64 = 0.10;
                let residual = (meas.altitude_m - *altitude).clamp(-0.30, 0.30);
                *altitude += ALPHA * residual;
                self.fusion_rate_mps += self.fusion_beta / dt_s * residual;
                (*altitude, self.fusion_rate_mps)
            }
        };
        let altitude = &altitude;
        self.altitude_rate_mps = altitude_rate_mps;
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
        // Vertical-wind estimation for alpha_hat: in cruise
        // the true alpha stays near the 1 g trim alpha at the
        // measured airspeed (nominal polar: CL = 93.94 / V^2
        // for the bundled aircraft at document density,
        // alpha_trim = (CL - 0.7845) / 6.135), so the residual
        // between the ground sink estimate and the predicted
        // air-relative sink identifies the vertical wind
        // (down positive) plus slowly-varying biases (attitude
        // bias enters the same residual and is absorbed the
        // same way). Updated only in cruise (altitude above
        // the flare band, where alpha departs from trim) with
        // a 3 s time constant, and frozen through the flare,
        // where the correction matters for the guard.
        if *altitude > 3.5 && *airspeed > 5.0 {
            let cl_trim = 93.94 / (*airspeed * *airspeed);
            let alpha_trim_rad = ((cl_trim - 0.7845) / 6.135).clamp(-0.05, 0.15);
            let sink_air_pred_mps = *airspeed * (alpha_trim_rad - *theta).sin();
            let residual_mps = (-self.altitude_rate_mps - sink_air_pred_mps).clamp(-1.5, 1.5);
            self.vertical_wind_down_mps +=
                dt_s / (3.0 + dt_s) * (residual_mps - self.vertical_wind_down_mps);
        }
        self.previous_pitch_rate_rad_s = Some(self.pitch_rate_rad_s);
        const PREDICTION_S: f64 = 0.10;
        let pitch_pred_rad = *theta + self.pitch_rate_rad_s * PREDICTION_S;
        let vertical_wind_down_mps = self.vertical_wind_down_mps;
        let alpha_hat_rad = alpha_proxy_from(
            pitch_pred_rad,
            -self.altitude_rate_mps,
            *airspeed,
            vertical_wind_down_mps,
        );
        EstimatedState {
            pitch_rate_rad_s: self.pitch_rate_rad_s,
            pitch_rad: pitch_pred_rad,
            airspeed_mps: *airspeed,
            altitude_m: *altitude + self.altitude_rate_mps * PREDICTION_S,
            sink_mps: -self.altitude_rate_mps,
            headwind_mps: *headwind,
            heading_rad: meas.heading_rad,
            yaw_rate_rad_s: meas.yaw_rate_rad_s,
            // Angle of attack has no sensor: alpha_hat is the
            // trajectory estimate theta - gamma_air, always
            // supplied so guard terms never vanish. The
            // vertical-wind correction is applied inside
            // `alpha_hat_rad` (see the estimator state).
            alpha_rad: Some(alpha_hat_rad),
            alpha_source: AlphaSource::EstimatedFromTrajectory,
            // Rail-encoder channel passed through exactly;
            // no estimation applies to own-body position.
            pilot_position_m: meas.pilot_position_m,
        }
    }
}

impl Default for Estimator {
    fn default() -> Self {
        Self::new()
    }
}

/// A law under ideal observation: the true state is the
/// estimate, updated every tick.
pub struct DirectController<L> {
    law: L,
    alpha_source: AlphaSource,
    last_alpha_rad: Option<f64>,
}

impl<L> DirectController<L> {
    pub fn new(law: L, alpha_source: AlphaSource) -> Self {
        Self {
            law,
            alpha_source,
            last_alpha_rad: None,
        }
    }
}

impl<L: ControlLaw> FlightController for DirectController<L> {
    fn preset_elevator_rad(&mut self, elevator_rad: f64) {
        self.law.preset_elevator_rad(elevator_rad);
    }

    fn alpha_estimate_rad(&self) -> Option<f64> {
        self.last_alpha_rad
    }

    fn alpha_guard_threshold_rad(&self) -> f64 {
        self.law.alpha_guard_threshold_rad()
    }

    fn guard_floor_binding(&self) -> bool {
        self.law.guard_floor_binding()
    }

    fn step(&mut self, observation: &Observation, dt_s: f64) -> Option<ActuatorCommand> {
        match observation {
            Observation::Ideal(state) => {
                let estimate = state.to_estimated(self.alpha_source);
                self.last_alpha_rad = estimate.alpha_rad;
                Some(self.law.step(&estimate, dt_s))
            }
            // The factory pairs this adapter with the ideal
            // observation spec only; a sensor frame here is a
            // wiring error, and holding the previous command is
            // the safe response.
            Observation::Sensors(_) => None,
        }
    }
}

/// A law under realistic sensors: the estimator runs every tick
/// (100 Hz), the law updates at its sampled period (the
/// established real-world preset is 50 Hz) and holds its command
/// between updates. Sampling is controller configuration, not
/// division or plant property.
pub struct EstimatingController<L> {
    law: L,
    estimator: Estimator,
    alpha_source: AlphaSource,
    last_alpha_rad: Option<f64>,
    sample_period_s: f64,
    /// Time until the next law update (s); due at zero.
    until_sample_s: f64,
}

impl<L> EstimatingController<L> {
    pub fn with_fusion_beta(
        law: L,
        estimator_kind: EstimatorKind,
        sample_period_s: f64,
        fusion_beta: f64,
        alpha_source: AlphaSource,
        pitot_frd_m: [f64; 3],
        imu_frd_m: [f64; 3],
    ) -> Self {
        let mut estimator =
            Estimator::with_kind(estimator_kind).with_installation(pitot_frd_m, imu_frd_m);
        estimator.fusion_beta = fusion_beta;
        Self {
            law,
            estimator,
            alpha_source,
            last_alpha_rad: None,
            sample_period_s,
            until_sample_s: 0.0,
        }
    }
}

impl<L: ControlLaw> FlightController for EstimatingController<L> {
    fn preset_elevator_rad(&mut self, elevator_rad: f64) {
        self.law.preset_elevator_rad(elevator_rad);
    }

    fn alpha_estimate_rad(&self) -> Option<f64> {
        self.last_alpha_rad
    }

    fn alpha_guard_threshold_rad(&self) -> f64 {
        self.law.alpha_guard_threshold_rad()
    }

    fn guard_floor_binding(&self) -> bool {
        self.law.guard_floor_binding()
    }

    fn step(&mut self, observation: &Observation, dt_s: f64) -> Option<ActuatorCommand> {
        // Estimation runs every tick; the law updates at its
        // sampled period. Ideal observation (the delay-only
        // channel: sampled law, true state) estimates trivially.
        let estimate = match observation {
            Observation::Sensors(frame) => self.estimator.step(frame, dt_s),
            Observation::Ideal(state) => state.to_estimated(self.alpha_source),
        };
        if self.until_sample_s <= 1e-9 {
            // Record alpha_hat only when the law actually
            // updates: that is the value its guard terms saw,
            // held between sampled updates like the command.
            // (Recording the estimator's every-tick value
            // paired a fresher estimate with the guard
            // evaluation than the guard ever saw.)
            self.last_alpha_rad = estimate.alpha_rad;
            // The law sees the sample period as its step, as
            // established (50 Hz updates of a law whose filters
            // are tuned in seconds).
            let law_dt_s = self.sample_period_s.max(dt_s);
            self.until_sample_s = self.sample_period_s;
            let command = self.law.step(&estimate, law_dt_s);
            self.until_sample_s -= dt_s;
            Some(command)
        } else {
            self.until_sample_s -= dt_s;
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct CountingLaw {
        updates: usize,
    }

    impl ControlLaw for CountingLaw {
        fn step(&mut self, _state: &EstimatedState, _dt_s: f64) -> ActuatorCommand {
            self.updates += 1;
            ActuatorCommand::none()
        }
    }

    fn frame() -> SensorFrame {
        SensorFrame {
            pitch_rate_rad_s: 0.0,
            pitch_rad: 0.0,
            airspeed_mps: 9.0,
            altitude_m: 10.0,
            headwind_mps: 0.0,
            specific_force_down_mps2: -9.81,
            heading_rad: 0.0,
            yaw_rate_rad_s: 0.0,
            pilot_position_m: None,
        }
    }

    #[test]
    fn sampled_law_updates_at_its_period() {
        // 50 Hz law on 100 Hz frames: update, hold, update, ...
        let mut controller = EstimatingController::with_fusion_beta(
            CountingLaw { updates: 0 },
            EstimatorKind::Legacy,
            0.02,
            0.012,
            AlphaSource::EstimatedFromTrajectory,
            [1.40, 0.0, 0.85],
            [0.10, 0.0, 0.70],
        );
        let observation = Observation::Sensors(frame());
        let issued: Vec<bool> = (0..6)
            .map(|_| controller.step(&observation, 0.01).is_some())
            .collect();
        assert_eq!(issued, [true, false, true, false, true, false]);
    }
}

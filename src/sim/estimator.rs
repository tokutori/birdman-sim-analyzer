//! State estimator: raw measurements in, estimated state out
//! (complementary-filter grade fusion). The ideal configuration
//! bypasses it in the runner.

use crate::sim::sensor::Measurements;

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
        // the measured attitude with a 0.05 s time constant. The
        // gyro bias therefore appears as a bounded attitude offset
        // of about bias * 0.05 s, on top of the attitude bias. (A
        // 0.5 s constant was measured during the error-model
        // review: it costs about 8 m at stage 2 under the exact
        // 60 ms command delay, so 0.05 s is the tuned value.)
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

//! External automatic controller flying the physics model through the same
//! channels the real aircraft offers, mirroring how the measured flight was
//! flown:
//!
//! - **CG movement** (pilot longitudinal position) is the primary pitch and
//!   speed channel: a speed-hold law around the trim pilot position solved
//!   for the commanded airspeed. The real aircraft has no other pitch
//!   control input that is flown continuously; its pilot shifts body weight.
//! - **Elevator** (tail incidence) is available in the physics tick as an
//!   external final-angle request: a pitch-attitude hold with pitch-rate
//!   damping around the trim pitch of the commanded speed, plus an
//!   angle-of-attack guard that unloads the wing near the stall.
//! - **Rudder**: heading hold around the launch heading. In the measured
//!   flight the rudder servo channel stayed fixed within about ±0.1°, so
//!   this law is expected to stay near neutral in calm air.
//!
//! Sign conventions were verified against the physics model itself (see
//! `docs` in README): a forward (positive) pilot position lowers the trim
//! angle of attack and raises the trim speed; the elevator and rudder signs
//! are those measured by the `--probe` mode of this crate.

/// Controller gains and limits. Speeds in m/s, angles in rad, positions in m.
pub struct Gains {
    /// CG speed-hold proportional gain: metres of pilot travel per m/s of
    /// speed error (positive error = too slow = move forward).
    pub cg_proportional_m_per_mps: f64,
    /// CG speed-hold integral gain: metres per (m/s * s).
    pub cg_integral_m_per_mps_s: f64,
    /// Elevator pitch-attitude gain: rad of incidence per rad of pitch error.
    pub elevator_pitch_gain: f64,
    /// Elevator pitch-rate damping: rad of incidence per rad/s.
    pub elevator_rate_gain: f64,
    /// Rudder heading gain: rad of incidence per rad of heading error.
    pub rudder_heading_gain: f64,
    /// Rudder yaw-rate damping: rad of incidence per rad/s.
    pub rudder_rate_gain: f64,
}

impl Default for Gains {
    fn default() -> Self {
        Self {
            cg_proportional_m_per_mps: 0.045,
            cg_integral_m_per_mps_s: 0.004,
            elevator_pitch_gain: 0.6,
            elevator_rate_gain: 0.3,
            rudder_heading_gain: 0.6,
            rudder_rate_gain: 0.4,
        }
    }
}

/// Sensor snapshot consumed by the controller once per physics tick.
#[derive(Clone, Copy, Debug)]
pub struct Sensors {
    /// Air-relative speed at the composite CG (m/s).
    pub airspeed_mps: f64,
    /// Body pitch angle (rad, nose-up positive).
    pub pitch_rad: f64,
    /// Body heading angle (rad).
    pub heading_rad: f64,
    /// Body pitch rate q (rad/s).
    pub pitch_rate_rad_s: f64,
    /// Body yaw rate r (rad/s).
    pub yaw_rate_rad_s: f64,
    /// Datum angle of attack (rad), when defined.
    pub alpha_rad: Option<f64>,
}

/// One tick of controller output.
#[derive(Clone, Copy, Debug)]
pub struct Command {
    /// Desired pilot (CG) position in metres, before mapping normalization.
    pub pilot_position_m: f64,
    /// Elevator incidence request (rad).
    pub elevator_rad: f64,
    /// Rudder incidence request (rad).
    pub rudder_rad: f64,
}

/// Angle-of-attack guard threshold (rad). The bundled polar stalls at
/// 0.149 rad; the guard starts unloading at 0.130 rad.
const ALPHA_GUARD_RAD: f64 = 0.130;
/// Elevator request clamp, inside the ±0.2 rad structural stop (rad).
const ELEVATOR_LIMIT_RAD: f64 = 0.19;
/// Rudder request clamp for the heading hold (rad). Deliberately small: the
/// measured rudder channel stayed near its neutral throughout the flight.
const RUDDER_LIMIT_RAD: f64 = 0.06;

/// Automatic CG + steering controller with a fixed commanded airspeed.
pub struct AutoController {
    target_speed_mps: f64,
    trim_pilot_position_m: f64,
    trim_pitch_rad: f64,
    launch_heading_rad: f64,
    gains: Gains,
    speed_error_integral: f64,
}

impl AutoController {
    /// Creates the controller from the trim solution at the commanded speed.
    pub fn new(
        target_speed_mps: f64,
        trim_pilot_position_m: f64,
        trim_pitch_rad: f64,
        launch_heading_rad: f64,
    ) -> Self {
        Self {
            target_speed_mps,
            trim_pilot_position_m,
            trim_pitch_rad,
            launch_heading_rad,
            gains: Gains::default(),
            speed_error_integral: 0.0,
        }
    }

    /// Advances the controller by one physics tick (`dt_s` seconds).
    pub fn step(&mut self, sensors: &Sensors, dt_s: f64) -> Command {
        // CG speed hold: feedforward trim position plus PI on speed error.
        // Positive (forward) pilot travel raises the trim speed.
        let speed_error = self.target_speed_mps - sensors.airspeed_mps;
        self.speed_error_integral =
            (self.speed_error_integral + speed_error * dt_s).clamp(-12.0, 12.0);
        let pilot_position_m = (self.trim_pilot_position_m
            + self.gains.cg_proportional_m_per_mps * speed_error
            + self.gains.cg_integral_m_per_mps_s * self.speed_error_integral)
            .clamp(-0.38, 0.38);

        // Elevator attitude hold with rate damping. The probe-verified sign
        // convention of this model: a positive elevator incidence request
        // pitches the nose down, so the law commands incidence proportional
        // to (pitch - trim pitch) plus damping on q.
        let mut elevator_rad = (self.gains.elevator_pitch_gain
            * (sensors.pitch_rad - self.trim_pitch_rad)
            + self.gains.elevator_rate_gain * sensors.pitch_rate_rad_s)
            .clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);
        // Angle-of-attack guard: beyond the guard threshold, drive the
        // elevator toward nose-down in proportion to the exceedance.
        if let Some(alpha) = sensors.alpha_rad
            && alpha > ALPHA_GUARD_RAD
        {
            let unload = 6.0 * (alpha - ALPHA_GUARD_RAD);
            elevator_rad = elevator_rad.max(unload.min(ELEVATOR_LIMIT_RAD));
        }

        // Rudder heading hold around the launch heading. Probe-verified
        // sign: a positive rudder incidence turns the aircraft left
        // (heading decreases), so the proportional term is negative on the
        // (target - current) error and the rate term damps positive r.
        let heading_error = wrap_pi(self.launch_heading_rad - sensors.heading_rad);
        let rudder_rad = (-self.gains.rudder_heading_gain * heading_error
            + self.gains.rudder_rate_gain * sensors.yaw_rate_rad_s)
            .clamp(-RUDDER_LIMIT_RAD, RUDDER_LIMIT_RAD);

        Command {
            pilot_position_m,
            elevator_rad,
            rudder_rad,
        }
    }
}

/// Wraps an angle to [-pi, pi].
pub fn wrap_pi(angle: f64) -> f64 {
    let mut wrapped = angle % std::f64::consts::TAU;
    if wrapped > std::f64::consts::PI {
        wrapped -= std::f64::consts::TAU;
    } else if wrapped < -std::f64::consts::PI {
        wrapped += std::f64::consts::TAU;
    }
    wrapped
}

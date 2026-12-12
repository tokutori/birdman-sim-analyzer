//! Legacy PI CG speed hold, preserved verbatim for same-model
//! comparison. Pure Rust, like the rest of the control layer.

use crate::control::{
    ALPHA_GUARD_RAD, ActuatorCommand, AlphaSource, ELEVATOR_ALPHA_GUARD_FLOOR_GAIN,
    ELEVATOR_LIMIT_RAD, EstimatedState, PILOT_COMMAND_LIMIT_M, RUDDER_LIMIT_RAD, wrap_pi,
};

/// The previous automatic controller, preserved as a selectable variant:
/// CG PI speed hold at a fixed commanded airspeed around that speed's
/// trim pilot position, plus the same elevator attitude hold (with
/// angle-of-attack guard) and rudder heading hold as the current law.
/// Gains and clamps are the original values: CG proportional
/// 0.045 m per m/s, CG integral 0.004 m per (m/s·s) with the integral
/// clamped to ±12 m, pilot position clamped to ±0.38 m ([`PILOT_COMMAND_LIMIT_M`]).
pub struct LegacyPiController {
    target_speed_mps: f64,
    trim_pilot_position_m: f64,
    trim_pitch_rad: f64,
    launch_heading_rad: f64,
    speed_error_integral: f64,
}

impl LegacyPiController {
    /// CG speed-hold proportional gain (m of pilot travel per m/s).
    const CG_PROPORTIONAL_M_PER_MPS: f64 = 0.045;
    /// CG speed-hold integral gain (m per (m/s·s)).
    const CG_INTEGRAL_M_PER_MPS_S: f64 = 0.004;
    /// Elevator pitch-attitude gain (rad of incidence per rad).
    const ELEVATOR_PITCH_GAIN: f64 = 0.6;
    /// Elevator pitch-rate damping (rad of incidence per rad/s).
    const ELEVATOR_RATE_GAIN: f64 = 0.3;
    /// Rudder heading gain (rad of incidence per rad).
    const RUDDER_HEADING_GAIN: f64 = 0.6;
    /// Rudder yaw-rate damping (rad of incidence per rad/s).
    const RUDDER_RATE_GAIN: f64 = 0.4;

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
            speed_error_integral: 0.0,
        }
    }

    /// Advances the controller by one physics tick (`dt_s` seconds).
    pub fn step(&mut self, sensors: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        // CG speed hold: feedforward trim position plus PI on speed error.
        // Positive (forward) pilot travel raises the trim speed.
        let speed_error = self.target_speed_mps - sensors.airspeed_mps;
        self.speed_error_integral =
            (self.speed_error_integral + speed_error * dt_s).clamp(-12.0, 12.0);
        let pilot_position_m = (self.trim_pilot_position_m
            + Self::CG_PROPORTIONAL_M_PER_MPS * speed_error
            + Self::CG_INTEGRAL_M_PER_MPS_S * self.speed_error_integral)
            .clamp(-PILOT_COMMAND_LIMIT_M, PILOT_COMMAND_LIMIT_M);

        // Elevator attitude hold with rate damping (same law and signs
        // as the current controller).
        let mut elevator_rad = (Self::ELEVATOR_PITCH_GAIN
            * (sensors.pitch_rad - self.trim_pitch_rad)
            + Self::ELEVATOR_RATE_GAIN * sensors.pitch_rate_rad_s)
            .clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);
        // Preserved as designed: this law's guard reads direct
        // alpha only. Under estimated alpha it stays silent by
        // explicit source check, not by a missing field.
        if sensors.alpha_source == AlphaSource::Direct
            && let Some(alpha) = sensors.alpha_rad
            && alpha > ALPHA_GUARD_RAD
        {
            let unload = ELEVATOR_ALPHA_GUARD_FLOOR_GAIN * (alpha - ALPHA_GUARD_RAD);
            elevator_rad = elevator_rad.max(unload.min(ELEVATOR_LIMIT_RAD));
        }

        // Rudder heading hold around the launch heading.
        let heading_error = wrap_pi(self.launch_heading_rad - sensors.heading_rad);
        let rudder_rad = (-Self::RUDDER_HEADING_GAIN * heading_error
            + Self::RUDDER_RATE_GAIN * sensors.yaw_rate_rad_s)
            .clamp(-RUDDER_LIMIT_RAD, RUDDER_LIMIT_RAD);

        ActuatorCommand::all(pilot_position_m, elevator_rad, rudder_rad)
    }
}

impl crate::control::ControlLaw for LegacyPiController {
    fn step(&mut self, input: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        LegacyPiController::step(self, input, dt_s)
    }
}

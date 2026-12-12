//! Shared controller interface types: the estimated-state input, the
//! command output, trim-table rows and small helpers. Pure Rust
//! (primitive types only, no physics-crate dependency), so the
//! control layer can be lifted into a `no_std` crate for the real
//! aircraft or the simulator ABI.

/// Estimated state consumed by the controller once per physics tick:
/// the output of the observation/estimator layer (true values in the
/// ideal runs, sensor-model estimates in the real-world runs). The
/// controller reads nothing else about the world; in particular the
/// headwind the schedule corrects for is an estimate carried here,
/// not a gain.
#[derive(Clone, Copy, Debug)]
pub struct ControllerInput {
    /// Air-relative speed at the composite CG (m/s).
    pub airspeed_mps: f64,
    /// Composite-CG altitude above the water plane (m).
    pub altitude_m: f64,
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
    /// Composite-CG sink rate (m/s, positive = descending).
    pub sink_mps: f64,
    /// Estimated uniform headwind (m/s, positive = headwind) the
    /// cruise schedule corrects for.
    pub headwind_mps: f64,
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
/// the bundled polar stall break (see [`AirframeLimits::stall_alpha_rad`]); the guard starts unloading
/// at 0.130 rad.
pub(crate) const ALPHA_GUARD_RAD: f64 = 0.130;
/// Elevator angle-of-attack guard floor gain (rad of incidence per
/// rad of alpha beyond the threshold): an independent stall
/// protection floor on the elevator channel, deliberately much
/// stronger than the law's allocated guard term (equivalent gain
/// 0.90 rad/m times CG guard 0.30 m/rad = 0.27 rad/rad). The
/// asymmetry is measured, not accidental: in the ideal divisions
/// the floor never binds (removing it leaves elevator-only
/// 372.6 m and combined 368.9 m unchanged), while under estimator
/// errors (real-world stage 2) removing it costs about 10 m
/// (351.9 m to 341.7 m). Unifying the guard into the allocation
/// would trade that protection for channel symmetry.
pub(crate) const ELEVATOR_ALPHA_GUARD_FLOOR_GAIN: f64 = 6.0;
/// Elevator request clamp, inside the ±0.2 rad structural stop (rad).
pub(crate) const ELEVATOR_LIMIT_RAD: f64 = 0.19;
/// Rudder request clamp for the heading hold (rad). Deliberately small: the
/// measured rudder channel stayed near its neutral throughout the flight.
pub(crate) const RUDDER_LIMIT_RAD: f64 = 0.06;
/// Pilot-position command clamp (m), inside the physical travel
/// the physical travel (see [`AirframeLimits::pilot_travel_limit_m`]).
pub(crate) const PILOT_COMMAND_LIMIT_M: f64 = 0.38;
/// Time constant (s) of the airspeed-derivative low-pass filter.
pub(crate) const SPEED_DERIVATIVE_TAU_S: f64 = 0.30;

/// One trim-table row: commanded speed, trim pilot position, trim pitch.
#[derive(Clone, Copy, Debug)]
pub struct TrimPoint {
    pub speed_mps: f64,
    pub pilot_position_m: f64,
    pub pitch_rad: f64,
    /// Trim datum angle of attack (rad) at this speed.
    pub alpha_rad: f64,
}

/// Backward-compatible name for the controller input (the estimated
/// state was originally called the sensor reading).
pub type Sensors = ControllerInput;

/// Airframe limits the control law needs, supplied by the runner
/// from the aircraft data so this layer stays independent of the
/// aircraft and physics crates. The default is the bundled
/// REWRITE aircraft.
#[derive(Clone, Copy, Debug)]
pub struct AirframeLimits {
    /// Composite-CG altitude at water contact (m).
    pub contact_altitude_m: f64,
    /// Stall-break datum angle of attack (rad).
    pub stall_alpha_rad: f64,
    /// Physical pilot travel limit (m, symmetric).
    pub pilot_travel_limit_m: f64,
}

impl Default for AirframeLimits {
    fn default() -> Self {
        Self {
            contact_altitude_m: 1.32,
            stall_alpha_rad: 0.14921760787408836,
            pilot_travel_limit_m: 0.4,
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

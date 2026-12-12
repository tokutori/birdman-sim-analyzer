//! Control laws. A law is a pure state machine from estimated
//! state to channel command; which channels actually move is the
//! division's actuator mask, enforced by the runner, so no law
//! lives in a division-named folder.

pub mod autopilot;
pub mod flare;
pub mod human;
pub mod human_damper;
pub mod legacy_pi;
pub mod separated;
pub mod state_feedback;

use crate::control::{ActuatorCommand, ControlLaw, EstimatedState, TrimPoint};
use state_feedback::{Allocation, AutoController, Gains};

/// Builds the state-feedback law with its output allocated
/// entirely to the elevator and the pilot position fixed at
/// `fixed_pilot_position_m` (the elevator-speed allocation).
pub fn elevator_allocated_controller(
    trim_table: Vec<TrimPoint>,
    launch_heading_rad: f64,
    mut gains: Gains,
    fixed_pilot_position_m: f64,
) -> AutoController {
    gains.allocation.mode = Allocation::Elevator;
    gains.allocation.fixed_pilot_position_m = fixed_pilot_position_m;
    AutoController::with_gains(trim_table, launch_heading_rad, gains)
}

/// Builds the ideal-observation elevator baseline: the
/// state-feedback law allocated to the elevator with
/// elevator-specific gains tuned directly (sweep over equivalent
/// gain and feedback scales on both exit states, ideal
/// observation), instead of the CG law's gains carried over.
/// This is the theoretical-ceiling yardstick the real-world
/// autopilot is measured against; it is not delay-robust and is
/// not the flight law.
pub fn ideal_tuned_controller(
    trim_table: Vec<TrimPoint>,
    launch_heading_rad: f64,
    mut gains: Gains,
    fixed_pilot_position_m: f64,
    tune: &dyn Fn(Gains) -> Gains,
) -> AutoController {
    gains.allocation.mode = Allocation::Elevator;
    gains.allocation.fixed_pilot_position_m = fixed_pilot_position_m;
    gains.allocation.elevator_equivalent_gain_rad_per_m = IDEAL_TUNED_EQUIVALENT_GAIN;
    gains.feedback.cg_proportional_m_per_mps *= IDEAL_TUNED_PROPORTIONAL_SCALE;
    gains.feedback.cg_derivative_m_per_mps2 *= IDEAL_TUNED_DERIVATIVE_SCALE;
    gains.feedback.cg_pitch_rate_m_per_rad_s *= IDEAL_TUNED_PITCH_RATE_SCALE;
    gains.feedback.cg_pitch_m_per_rad *= IDEAL_TUNED_PITCH_SCALE;
    gains.feedback.sink_damping_m_per_mps *= IDEAL_TUNED_SINK_SCALE;
    gains.schedule.flare_speed_mps = IDEAL_TUNED_FLARE_SPEED_MPS;
    AutoController::with_gains(trim_table, launch_heading_rad, tune(gains))
}

/// Ideal-tuned elevator gains (see [`ideal_tuned_controller`]):
/// coordinate-descent sweep on both exit states under ideal
/// observation, with max alpha constrained to 8.50 deg (stall
/// break 8.55 deg) — unconstrained sweeps buy about 6 m more by
/// contacting beyond the stall break, which is not a ceiling
/// worth quoting. Result: custom 373.9 m, Ryukai 491.2 m,
/// against 372.6 / 489.9 m for the CG gains carried over. The
/// elevator's faster response wants far stronger sink damping
/// and weaker pitch-rate/pitch terms than the CG law; the
/// proportional and derivative scales stay at the CG values.
pub const IDEAL_TUNED_EQUIVALENT_GAIN: f64 = 0.80;
pub const IDEAL_TUNED_PROPORTIONAL_SCALE: f64 = 1.0;
pub const IDEAL_TUNED_DERIVATIVE_SCALE: f64 = 1.0;
pub const IDEAL_TUNED_PITCH_RATE_SCALE: f64 = 0.25;
pub const IDEAL_TUNED_PITCH_SCALE: f64 = 0.2;
pub const IDEAL_TUNED_SINK_SCALE: f64 = 4.0;
pub const IDEAL_TUNED_FLARE_SPEED_MPS: f64 = 7.0;

/// Builds the state-feedback law with the damping terms split
/// between CG and elevator (the split allocation).
pub fn combined_allocated_controller(
    trim_table: Vec<TrimPoint>,
    launch_heading_rad: f64,
    mut gains: Gains,
) -> AutoController {
    gains.allocation.mode = Allocation::Split;
    AutoController::with_gains(trim_table, launch_heading_rad, gains)
}

/// No control demand on any channel: the law of the uncontrolled
/// division (formerly hands-off). The runner's mask fixing does
/// the holding; this law simply asks for nothing.
pub struct NoOpLaw;

impl ControlLaw for NoOpLaw {
    fn step(&mut self, _state: &EstimatedState, _dt_s: f64) -> ActuatorCommand {
        ActuatorCommand::none()
    }
}

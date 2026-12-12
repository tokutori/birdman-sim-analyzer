//! Elevator-only division: pilot position fixed, the whole
//! state-feedback law allocated to the elevator. The law itself is
//! the shared state-feedback law; this entry point owns the
//! allocation setting so the runner cannot mislabel a division.

use crate::control::cg_only::state_feedback::{Allocation, AutoController, Gains};
use crate::control::common::TrimPoint;

/// Builds the elevator-only controller: current state-feedback law
/// with its output allocated entirely to the elevator and the
/// pilot position fixed at `fixed_pilot_position_m`.
pub fn controller(
    trim_table: Vec<TrimPoint>,
    launch_heading_rad: f64,
    mut gains: Gains,
    fixed_pilot_position_m: f64,
) -> AutoController {
    gains.allocation.mode = Allocation::ElevatorOnly;
    gains.allocation.fixed_pilot_position_m = fixed_pilot_position_m;
    AutoController::with_gains(trim_table, launch_heading_rad, gains)
}

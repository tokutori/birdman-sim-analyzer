//! Combined division: CG movement and elevator share the
//! state-feedback law by frequency (trim feedforward and the
//! proportional speed term on the CG, damping terms split to the
//! elevator). This entry point owns the allocation setting.

use crate::control::cg_only::state_feedback::{Allocation, AutoController, Gains};
use crate::control::common::TrimPoint;

/// Builds the combined-division controller: current state-feedback
/// law with the damping terms split between CG and elevator.
pub fn controller(
    trim_table: Vec<TrimPoint>,
    launch_heading_rad: f64,
    mut gains: Gains,
) -> AutoController {
    gains.allocation.mode = Allocation::Combined;
    AutoController::with_gains(trim_table, launch_heading_rad, gains)
}

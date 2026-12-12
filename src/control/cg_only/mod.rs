//! CG-only division: pitch and speed control by pilot (CG)
//! movement alone. The state-feedback revisions and the preserved
//! legacy PI law both live here; the elevator output of these laws
//! is the attitude hold the auto mode uses, fixed at trim by the
//! runner in CG-only flight.

pub mod legacy_pi;
pub mod state_feedback;

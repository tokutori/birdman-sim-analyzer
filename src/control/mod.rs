//! External automatic controller flying the physics model through the same
//! channels the real aircraft offers, mirroring how the measured flight was
//! flown:
//!
//! - **CG movement** (pilot longitudinal position) is the primary pitch and
//!   speed channel: a state-feedback speed law around the trim pilot
//!   position of a commanded-speed schedule (cruise speed raised in a
//!   headwind for ground-glide range, flaring to a lower speed near the
//!   water with an ease-out ramp entry). The law is proportional on speed error
//!   with phase lead from the filtered speed derivative, pitch rate and
//!   pitch-attitude error, plus an angle-of-attack guard term. There is no
//!   integral term: pilot position sets the trim speed directly, so
//!   proportional feedback alone has no steady-state speed error, and the
//!   integral only added phase lag that excited the phugoid through the
//!   pilot travel speed/acceleration limits.
//! - **Elevator** (tail incidence) is available in the physics tick as an
//!   external final-angle request: a pitch-attitude hold with pitch-rate
//!   damping around the trim pitch of the commanded speed, plus an
//!   angle-of-attack guard that unloads the wing near the stall.
//! - **Rudder**: heading hold around the launch heading. In the measured
//!   flight the rudder servo channel stayed fixed within about ±0.1°, so
//!   this law is expected to stay near neutral in calm air.
//!
//! Two controller variants are kept selectable (`--controller`) so the
//! same physics model can be flown under either law for comparison:
//! [`ControllerKind::StateFeedback`] (the current distance-strategy law
//! described above, the default) and [`ControllerKind::LegacyPi`] (the
//! previous PI speed hold, preserved verbatim in gains and structure).
//! Hands-off flight (no controller) is a flight mode, not a variant.
//!
//! Sign conventions were verified against the physics model itself (see
//! `docs` in README): a forward (positive) pilot position lowers the trim
//! angle of attack and raises the trim speed; the elevator and rudder signs
//! are those measured by the `--probe` mode of this crate.

pub mod cg_only;
pub mod combined;
pub mod common;
pub mod elevator_only;

#[allow(unused_imports)]
pub use cg_only::legacy_pi::LegacyPiController;
#[allow(unused_imports)]
pub use cg_only::state_feedback::{
    Allocation, AllocationParams, AutoController, Feedback, FlareShape, Gains, Schedule,
    StateFeedbackRevision,
};
#[allow(unused_imports)]
pub use common::{AirframeLimits, Command, ControllerInput, Sensors, TrimPoint, wrap_pi};

/// Which pitch channels a flight may move: the control division,
/// orthogonal to the control law and to the observation condition.
/// The runner (actuator layer) enforces the division by locking
/// the fixed channels; the law only allocates its output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Division {
    /// CG movement only; tail fixed at trim.
    CgOnly,
    /// Elevator only; pilot position fixed.
    ElevatorOnly,
    /// CG movement and elevator together.
    Combined,
    /// No control: pilot and tail fixed.
    HandsOff,
    /// Full automatic: CG law plus elevator attitude hold and
    /// rudder heading hold (the comparison-mode division).
    Auto,
}

impl Division {
    /// Parses the `--division` command-line value.
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "cg-only" => Some(Self::CgOnly),
            "elevator-only" => Some(Self::ElevatorOnly),
            "combined" | "cg-plus-elevator" => Some(Self::Combined),
            "hands-off" => Some(Self::HandsOff),
            "auto" => Some(Self::Auto),
            _ => None,
        }
    }

    /// The `--division` command-line value naming this division.
    pub const fn name(self) -> &'static str {
        match self {
            Self::CgOnly => "cg-only",
            Self::ElevatorOnly => "elevator-only",
            Self::Combined => "combined",
            Self::HandsOff => "hands-off",
            Self::Auto => "auto",
        }
    }
}

/// A flight controller: estimated state in, channel command out.
/// Pure computation; observation, estimation and actuation live in
/// the simulation layers around it, so the same controller runs
/// under ideal and realistic observation unchanged.
pub trait FlightController {
    /// Advances the controller by one step of `dt_s` seconds.
    fn step(&mut self, input: &ControllerInput, dt_s: f64) -> Command;
}

/// Which CG speed law flies the aircraft. Both variants share the
/// elevator attitude hold and rudder heading hold; they differ only in
/// the CG channel and the commanded-speed schedule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControllerKind {
    /// State-feedback CG speed control around a commanded-speed
    /// schedule (cruise, flaring near the water), at one revision.
    StateFeedback(StateFeedbackRevision),
    /// Previous law, preserved for same-model comparison: PI speed hold
    /// at one fixed commanded airspeed around that speed's trim pilot
    /// position, with no flare schedule. Its integral term's phase lag
    /// excited the phugoid (airspeed std-dev about 0.36 m/s in cruise,
    /// 387 m from the Ryukai exit in CG-only mode, against 486 m and
    /// below 0.01 m/s for the state-feedback law).
    LegacyPi,
    /// Elevator-only division: the current state-feedback law
    /// (sf-v5 schedule and gains) allocated entirely to the
    /// elevator, pilot position fixed at the exit-speed trim.
    ElevatorOnly,
    /// Combined division: the current state-feedback law split by
    /// frequency — trim feedforward and proportional speed term
    /// on the CG, damping terms on the elevator.
    Combined,
}

impl Default for ControllerKind {
    fn default() -> Self {
        Self::StateFeedback(StateFeedbackRevision::default())
    }
}

impl ControllerKind {
    /// Parses the `--controller` command-line value: `legacy-pi`, or
    /// `state-feedback` / a state-feedback revision name.
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "legacy-pi" => Some(Self::LegacyPi),
            "elevator-only" => Some(Self::ElevatorOnly),
            "cg-plus-elevator" => Some(Self::Combined),
            _ => StateFeedbackRevision::parse(value).map(Self::StateFeedback),
        }
    }

    /// The division this law flies in the custom-exit comparison.
    /// State-feedback revisions and the legacy PI are CG laws (the
    /// runner may also fly them in the auto division); the
    /// elevator-only and combined entries are divisions of the
    /// current state-feedback law.
    pub const fn division(self) -> Division {
        match self {
            Self::StateFeedback(_) | Self::LegacyPi => Division::CgOnly,
            Self::ElevatorOnly => Division::ElevatorOnly,
            Self::Combined => Division::Combined,
        }
    }

    /// The `--controller` command-line value naming this variant.
    pub const fn name(self) -> &'static str {
        match self {
            Self::StateFeedback(revision) => revision.name(),
            Self::LegacyPi => "legacy-pi",
            Self::ElevatorOnly => "elevator-only",
            Self::Combined => "cg-plus-elevator",
        }
    }
}

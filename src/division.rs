//! A control division constrains only two things: which data the
//! controller may obtain ([`ObservationSpec`]) and which actuators
//! it may move ([`ActuatorMask`]). It knows nothing about control
//! laws: any law may fly in any division, and the runner enforces
//! the mask by overwriting disallowed channels with fixed values,
//! whatever the law commanded.

/// Which actuator channels a flight may move.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ActuatorMask {
    /// Pilot (CG) longitudinal position.
    pub allow_cg: bool,
    /// Elevator (tail) incidence.
    pub allow_elevator: bool,
    /// Rudder incidence.
    pub allow_rudder: bool,
}

impl ActuatorMask {
    /// CG movement only; tail fixed at trim, rudder neutral.
    pub const CG_ONLY: Self = Self {
        allow_cg: true,
        allow_elevator: false,
        allow_rudder: false,
    };
    /// Elevator and rudder; pilot position fixed.
    pub const ELEVATOR_ONLY: Self = Self {
        allow_cg: false,
        allow_elevator: true,
        allow_rudder: true,
    };
    /// Every channel (CG, elevator, rudder). The former "auto"
    /// comparison mode is this mask flown by the state-feedback
    /// law; it is not a separate division concept.
    pub const COMBINED: Self = Self {
        allow_cg: true,
        allow_elevator: true,
        allow_rudder: true,
    };
    /// No channel moves: uncontrolled flight.
    pub const UNCONTROLLED: Self = Self {
        allow_cg: false,
        allow_elevator: false,
        allow_rudder: false,
    };

    /// Parses the `--division` command-line value into a mask.
    /// `hands-off` is the uncontrolled mask; `auto` is the
    /// combined mask (kept as a name for the comparison mode).
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "cg-only" => Some(Self::CG_ONLY),
            "elevator-only" => Some(Self::ELEVATOR_ONLY),
            "combined" | "cg-plus-elevator" | "auto" => Some(Self::COMBINED),
            "hands-off" | "uncontrolled" => Some(Self::UNCONTROLLED),
            _ => None,
        }
    }

    /// The `--division` command-line value naming this mask.
    pub const fn name(self) -> &'static str {
        match self {
            Self::CG_ONLY => "cg-only",
            Self::ELEVATOR_ONLY => "elevator-only",
            Self::COMBINED => "combined",
            Self::UNCONTROLLED => "hands-off",
            _ => "custom",
        }
    }
}

/// What data the controller may obtain.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ObservationSpec {
    /// True state, including quantities no sensor measures
    /// (sink rate, datum angle of attack).
    #[default]
    Ideal,
    /// Raw sensor frame only; sink rate and angle of attack do
    /// not exist in the type the controller receives, so any
    /// estimate of them is the controller's own work.
    RealisticSensors,
}

pub use crate::control::AlphaSource;

/// A validated pairing of observation spec and alpha source.
/// The fields are private and every constructor enforces the
/// one impossible combination — realistic sensors with direct
/// alpha — so that combination is unrepresentable in a
/// division, a scenario, or a controller build spec.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ObservationPlan {
    spec: ObservationSpec,
    alpha_source: AlphaSource,
}

impl ObservationPlan {
    /// Ideal observation with true alpha (the established
    /// divisions).
    pub const fn ideal_direct() -> Self {
        Self {
            spec: ObservationSpec::Ideal,
            alpha_source: AlphaSource::Direct,
        }
    }

    /// Ideal observation of every quantity except alpha, which
    /// is estimated from the (true) trajectory: isolates the
    /// alpha-estimation cost from every sensor error.
    pub const fn ideal_estimated_alpha() -> Self {
        Self {
            spec: ObservationSpec::Ideal,
            alpha_source: AlphaSource::EstimatedFromTrajectory,
        }
    }

    /// Realistic sensors; alpha is necessarily estimated.
    pub const fn realistic_sensors() -> Self {
        Self {
            spec: ObservationSpec::RealisticSensors,
            alpha_source: AlphaSource::EstimatedFromTrajectory,
        }
    }

    /// Validating constructor: `None` for realistic sensors
    /// paired with direct alpha, which no sensor set here can
    /// supply.
    #[allow(dead_code)] // exercised by tests; constructors cover production pairings
    pub const fn try_new(spec: ObservationSpec, alpha_source: AlphaSource) -> Option<Self> {
        match (spec, alpha_source) {
            (ObservationSpec::RealisticSensors, AlphaSource::Direct) => None,
            _ => Some(Self { spec, alpha_source }),
        }
    }

    pub const fn spec(self) -> ObservationSpec {
        self.spec
    }

    pub const fn alpha_source(self) -> AlphaSource {
        self.alpha_source
    }
}

/// One division: an actuator mask and an observation spec, and
/// nothing else. In particular a division holds no reference to
/// any control law or controller parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Division {
    pub mask: ActuatorMask,
    pub observation: ObservationPlan,
}

impl Division {
    pub const fn new(mask: ActuatorMask, observation: ObservationPlan) -> Self {
        Self { mask, observation }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn division_names_round_trip() {
        for mask in [
            ActuatorMask::CG_ONLY,
            ActuatorMask::ELEVATOR_ONLY,
            ActuatorMask::COMBINED,
            ActuatorMask::UNCONTROLLED,
        ] {
            assert_eq!(ActuatorMask::parse(mask.name()), Some(mask));
        }
        assert_eq!(ActuatorMask::parse("auto"), Some(ActuatorMask::COMBINED));
    }

    /// Realistic sensors cannot supply direct alpha; every
    /// other pairing is constructible.
    #[test]
    fn realistic_sensors_reject_direct_alpha() {
        assert_eq!(
            ObservationPlan::try_new(ObservationSpec::RealisticSensors, AlphaSource::Direct),
            None
        );
        assert_eq!(
            ObservationPlan::try_new(
                ObservationSpec::RealisticSensors,
                AlphaSource::EstimatedFromTrajectory
            ),
            Some(ObservationPlan::realistic_sensors())
        );
        assert_eq!(
            ObservationPlan::try_new(ObservationSpec::Ideal, AlphaSource::Direct),
            Some(ObservationPlan::ideal_direct())
        );
        assert_eq!(
            ObservationPlan::try_new(ObservationSpec::Ideal, AlphaSource::EstimatedFromTrajectory),
            Some(ObservationPlan::ideal_estimated_alpha())
        );
    }
}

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

/// One division: an actuator mask and an observation spec, and
/// nothing else. In particular a division holds no reference to
/// any control law or controller parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Division {
    pub mask: ActuatorMask,
    pub observation: ObservationSpec,
}

impl Division {
    pub const fn new(mask: ActuatorMask, observation: ObservationSpec) -> Self {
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
}

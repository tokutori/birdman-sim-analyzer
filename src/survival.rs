//! The "250 m no matter what" division evaluation suite
//! (see `docs/survival-250.md`).
//!
//! The division does not ask how far a controller flies in a
//! given environment; it asks how hostile an environment it
//! can still reach 250 m in. The data structure is the
//! three-dimensional table
//!
//! ```text
//! [controller, fault axis, level] -> P(distance >= 250 m)
//! ```
//!
//! estimated by Monte Carlo over the established error model
//! (common random numbers: every controller and level sees
//! the same error draws, so differences price the fault and
//! the law, not the draw). Levels rise until the pass rate
//! falls below 50%, then that controller/axis pair stops
//! (early termination: compute goes to the transition band,
//! not the hopeless tail). The fixed improvement KPIs are
//! L90 and L50 — the highest level whose pass rate is at
//! least 90% / 50% — while the stored per-trial distances
//! and k/n counts let any threshold in 50-100% (and any
//! distance threshold) be sliced afterwards without
//! re-flying.
//!
//! Base conditions are the measured Ryukai exit (7.6 m/s,
//! 11.9 m, pitch 0) in a 1.0 m/s headwind, stage-2 plant and
//! sensors (servo, trim drag, sensor errors, 60 ms command
//! delay) with the 19-item Monte Carlo error model drawn
//! around it. The fault axis is then the only added
//! hostility: wind axes install shear/gusts, sensor axes
//! corrupt channels, and so on (see [`crate::sim::fault`]).

use std::collections::HashMap;
use std::error::Error;
use std::path::Path;

use crate::cli::Scenario;
use crate::control::FlightController;
use crate::control::fdi::{DetectorParams, ReversalDetectorController, SensorGuardController};
use crate::division::{ActuatorMask, Division, ObservationPlan};
use crate::factory::{BuildSpec, ControllerKind, build_controller};
use crate::report::provenance;
use crate::sim::fault::{
    ActuatorFault, FaultSpec, LocalWindCell, SensorChannel, SensorFault, SensorFaultKind,
    WindCellKind,
};
use crate::sim::realworld::{AircraftVariations, RealWorldConfig, SeedSet, error_draws};
use crate::sim::{ExitState, RunSpec, run_flight};

/// The division's distance threshold (m).
pub(crate) const PASS_DISTANCE_M: f64 = 250.0;
/// Base exit state: measured Ryukai exit.
const EXIT: ExitState = ExitState {
    airspeed_mps: 7.6,
    altitude_m: 11.9,
    pitch_rad: 0.0,
    pitch_rate_rad_s: 0.0,
    heading_rad: 0.0,
};
/// Base headwind (m/s), near the measured Ryukai value.
const HEADWIND_MPS: f64 = 1.0;
/// Commanded/trim reference speed (m/s).
const TARGET_SPEED_MPS: f64 = 9.25;

/// Controller-side FDI wrapper selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Wrapper {
    None,
    /// Sensor validation only.
    Guard,
    /// Elevator-reversal detection only.
    Reversal,
    /// Sensor validation inside reversal detection.
    GuardReversal,
    /// Guard + reversal detection with an active doublet
    /// probe (human damper entrant: its own demand is too
    /// small and pitch-rate-proportional for passive
    /// identification).
    GuardReversalProbe,
    /// Guard + reversal with a 1.5 s detection window.
    GuardReversalShort,
    /// Airspeed-model guard + short-window reversal.
    GuardAirspeedModelReversalShort,
    /// Guard v2 (noise-adaptive jump widening, held
    /// altitude rate) + airspeed model + short reversal.
    GuardV2AirspeedModelReversalShort,
    /// Noise-adaptive guard only (no held altitude rate)
    /// + airspeed model + short reversal.
    GuardNoiseAirspeedModelReversalShort,
    /// Noise-adaptive guard + continued altitude slope
    /// extrapolation + airspeed model + short reversal.
    GuardNoiseSlopeAirspeedModelReversalShort,
    /// Noise-adaptive guard + dead reckoning on total
    /// sensor loss (sink rate in the variant name's
    /// entrant comment) + airspeed model + short reversal.
    GuardNoiseDeadReckoning28,
    GuardNoiseDeadReckoning20,
    GuardNoiseDeadReckoning36,
    GuardNoiseDrHold0,
    GuardNoiseDrHoldFlare3,
    GuardNoiseDrHoldFlare6,
    GuardNoiseDrFixed0,
    GuardNoiseDrFixedNeg2,
    GuardNoiseDrFixedPos2,
    GuardNoiseDrFixed0Flare3,
    GuardNoiseDrFixedPos1,
    GuardNoiseDrFixedPos3,
    GuardNoiseDrFixedPos4,
    GuardNoiseDrFixedPos2Flare3,
    GuardNoiseDrFixedPos3Delay,
    GuardNoiseDrFixedPos3Delay01,
    GuardNoiseDrFixedPos3Delay02,
    /// turb84 wrapper with reversal-detector gate variants
    /// (stage 19: negative attitude bias false-trips the
    /// detector at launch; each variant prices one gate).
    GuardNoiseDrFixedPos3Delay01DetThr15,
    GuardNoiseDrFixedPos3Delay01DetThr20,
    GuardNoiseDrFixedPos3Delay01DetCorr15,
    GuardNoiseDrFixedPos3Delay01DetTicks30,
    GuardNoiseDrFixedPos3Delay01DetVar4,
    GuardNoiseDrFixedPos3Delay01DetCorr05,
    GuardNoiseDrFixedPos3Delay01DetCorr10,
    GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
    GuardNoiseDrFixedPos3Delay01DetVar2,
    GuardNoiseDrFixedPos3Delay01DetVar4Corr05,
    /// turb84 wrapper plus continued altitude slope
    /// extrapolation on a rejected altimeter (stage 16:
    /// composite-chaos freezes the altimeter at 15 s,
    /// before the flare band).
    GuardNoiseDrFixedPos3Delay01Slope,
    /// turb170 wrapper with band-limited reversal
    /// regression (stage 25: reversed wiring plus high
    /// sensor noise destroys the tick-difference q_dot).
    GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag005,
    GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01,
    GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02,
    GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag03,
    GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe,
    GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02Probe,
    GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe6,
}

/// One controller entered in the division.
struct Entrant {
    name: &'static str,
    kind: ControllerKind,
    mask: ActuatorMask,
    tune: Vec<(String, f64)>,
    wrapper: Wrapper,
}

fn entrant(name: &'static str, kind: ControllerKind, wrapper: Wrapper) -> Entrant {
    Entrant {
        name,
        kind,
        mask: kind.home_mask(),
        tune: Vec::new(),
        wrapper,
    }
}

/// A turb84 descendant: the balanced variant's tune list
/// with `extra` appended (tune application is sequential,
/// so later entries override earlier ones). Keeps stage-16
/// composite-axis candidates one line each instead of
/// repeating the full tune vector.
fn turb84_variant(name: &'static str, extra: &[(&str, f64)]) -> Entrant {
    let mut tune: Vec<(String, f64)> = [
        ("ap-kq", 0.35),
        ("ap-slew-relax-max", 0.3),
        ("ap-vfloor-gain", 0.12),
        ("ap-guard-floor-cap", 0.03),
        ("ap-guard-pitch-floor", -0.14),
        ("ap-ktheta-nosedown", 0.45),
        ("ap-ktheta-nosedown-launch", 1.0),
        ("ap-launch-fade-s", 6.0),
        ("ap-guard-pitch-floor-launch", -0.03),
        ("sf-cruise-speed", 8.5),
        ("ap-ksink", 0.24),
        ("ap-maccready-k", 2.0),
    ]
    .iter()
    .map(|(key, value)| (key.to_string(), *value))
    .collect();
    tune.extend(extra.iter().map(|(key, value)| (key.to_string(), *value)));
    Entrant {
        name,
        kind: ControllerKind::ElevatorAutopilotSlew015,
        mask: ActuatorMask::ELEVATOR_ONLY,
        tune,
        wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
    }
}

/// A turb124 descendant: turb84 tune plus the stage-19
/// detector gates (demand-variance floor + early
/// threshold), with `extra` tune overrides appended.
fn turb124_variant(name: &'static str, extra: &[(&str, f64)]) -> Entrant {
    Entrant {
        wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
        ..turb84_variant(name, extra)
    }
}

/// A quiet-lineage descendant (stage 26): the exp06-g0110
/// slew008 inner loop (exponential-decay reference
/// lambda 0.6, alpha guard 0.110 rad, command slew
/// 0.08 rad/s) behind the same FDI wrapper as turb124,
/// with launch-heading capture. The quiet lineage keeps
/// its own inner loop; only outer-loop and protection
/// traits are transplanted from the turb lineage via
/// `extra`, so the two lineages stay distinct rivals.
fn quiet_variant(name: &'static str, extra: &[(&str, f64)]) -> Entrant {
    let mut tune: Vec<(String, f64)> = vec![("ap-capture-heading".to_string(), 1.0)];
    tune.extend(extra.iter().map(|(key, value)| (key.to_string(), *value)));
    Entrant {
        name,
        kind: ControllerKind::ElevatorAutopilotExp06G0110Slew008,
        mask: ActuatorMask::ELEVATOR_ONLY,
        tune,
        wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
    }
}

/// Protection traits transplanted from turb84 to the quiet
/// lineage (stage 26): excursion-relaxed slew, stronger
/// speed-floor gain, capped/fading alpha-guard floor and
/// launch-window nose-down stiffening. Cruise speed,
/// MacCready, sink gain and energy gain are priced
/// separately per candidate.
const QUIET_PROTECTION: &[(&str, f64)] = &[
    ("ap-slew-relax-max", 0.3),
    ("ap-vfloor-gain", 0.12),
    ("ap-guard-floor-cap", 0.03),
    ("ap-guard-pitch-floor", -0.14),
    ("ap-ktheta-nosedown", 0.45),
    ("ap-ktheta-nosedown-launch", 1.0),
    ("ap-launch-fade-s", 6.0),
    ("ap-guard-pitch-floor-launch", -0.03),
];

/// Quiet lineage with the protection transplant plus
/// candidate-specific `extra` overrides.
fn quiet_protected_variant(name: &'static str, extra: &[(&str, f64)]) -> Entrant {
    let mut tune: Vec<(&str, f64)> = QUIET_PROTECTION.to_vec();
    tune.extend_from_slice(extra);
    quiet_variant(name, &tune)
}

/// The established laws, unmodified: the baseline matrix.
fn baseline_entrants() -> Vec<Entrant> {
    vec![
        entrant(
            "elevator-autopilot-slew010",
            ControllerKind::ElevatorAutopilotSlew010,
            Wrapper::None,
        ),
        entrant(
            "elevator-autopilot-slew015",
            ControllerKind::ElevatorAutopilotSlew015,
            Wrapper::None,
        ),
        entrant(
            "elevator-autopilot-exp06-flare075",
            ControllerKind::ElevatorAutopilotExp06Flare075,
            Wrapper::None,
        ),
        entrant(
            "elevator-autopilot-exp06-g0110",
            ControllerKind::ElevatorAutopilotExp06G0110,
            Wrapper::None,
        ),
        entrant(
            "elevator-autopilot-dob",
            ControllerKind::ElevatorAutopilotDob,
            Wrapper::None,
        ),
        Entrant {
            // Human CG with cruise-only command smoothing
            // (tau 0.3 s, released below 3.0 m) plus the
            // pitch-rate damper with a 2 deg/s command slew:
            // the quiet human configuration.
            name: "cg-human-damper-smooth",
            kind: ControllerKind::CgHumanDamper,
            mask: ActuatorMask::COMBINED,
            tune: vec![
                ("human-command-tau".to_string(), 0.3),
                ("human-command-release-alt".to_string(), 3.0),
                ("damper-cmd-slew-deg-s".to_string(), 2.0),
            ],
            wrapper: Wrapper::None,
        },
        entrant(
            "combined-separated",
            ControllerKind::CombinedSeparated,
            Wrapper::None,
        ),
        entrant("hands-off", ControllerKind::NoOp, Wrapper::None),
    ]
}

/// The same laws behind the FDI wrappers: the improvement
/// matrix, compared cell-by-cell against the baseline.
fn improved_entrants() -> Vec<Entrant> {
    vec![
        entrant(
            "elevator-autopilot-slew010+guard",
            ControllerKind::ElevatorAutopilotSlew010,
            Wrapper::Guard,
        ),
        entrant(
            "elevator-autopilot-slew010+reversal",
            ControllerKind::ElevatorAutopilotSlew010,
            Wrapper::Reversal,
        ),
        entrant(
            "elevator-autopilot-slew010+fdi",
            ControllerKind::ElevatorAutopilotSlew010,
            Wrapper::GuardReversal,
        ),
        entrant(
            "elevator-autopilot-dob+fdi",
            ControllerKind::ElevatorAutopilotDob,
            Wrapper::GuardReversal,
        ),
        Entrant {
            name: "cg-human-damper-smooth+fdi",
            kind: ControllerKind::CgHumanDamper,
            mask: ActuatorMask::COMBINED,
            tune: vec![
                ("human-command-tau".to_string(), 0.3),
                ("human-command-release-alt".to_string(), 3.0),
                ("damper-cmd-slew-deg-s".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardReversalProbe,
        },
        Entrant {
            // Turbulence-derated autopilot: weaker sink
            // loop, slower pitch command, faster flare
            // speed. Dryden vertical gusts otherwise feed
            // the sink loop and alpha guard at flare.
            name: "elevator-autopilot-slew015+turb+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-ksink".to_string(), 0.08),
                ("ap-theta-tau".to_string(), 0.5),
                ("ap-flare-speed".to_string(), 7.5),
            ],
            wrapper: Wrapper::GuardReversal,
        },
        Entrant {
            // Turbulence variant 2: weaker pitch-rate gain
            // (0.35 against 0.75: at light Dryden intensity
            // the stiff rate loop chases gust pitch rate and
            // loses the launch; 13/20 to 15/20 pass at
            // W20 15 kt), excursion-relaxed slew (quiet
            // 0.15 rad/s, relaxing to 0.30 only during large
            // pitch excursions, where a fixed 0.30 slew also
            // reached 15/20 but tripled elevator travel),
            // and a stronger speed-floor gain.
            name: "elevator-autopilot-slew015+turb2+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.30),
                ("ap-vfloor-gain".to_string(), 0.12),
            ],
            wrapper: Wrapper::GuardReversal,
        },
        Entrant {
            // Turbulence variant 3: turb2 plus a capped
            // alpha-guard floor and a guard pitch floor. At
            // the launch the alpha proxy reads high while
            // the sink builds, the uncapped guard floor
            // (gain 6) slams the nose down, and the dive
            // holds the proxy high — a positive feedback
            // that ends at about 30 m in light Dryden
            // turbulence. Capping the guard deflection at
            // 0.03 rad and fading the guard out below
            // -0.14 rad pitch removes the launch crash
            // (light Dryden 14/20 to 17/20 training,
            // 16/20 to 19/20 validation, moderate 7/20 to
            // 15/20) without raising the guard threshold,
            // which left the crash in place.
            name: "elevator-autopilot-slew015+turb3+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.30),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
            ],
            wrapper: Wrapper::GuardReversal,
        },
        Entrant {
            // Turbulence variant 4: turb3 with a stiffer
            // attitude gain (ktheta 1.3 against 0.70) and
            // an earlier guard pitch floor (-0.03 rad
            // against -0.14). The division realization
            // still crashed at launch in light Dryden
            // (seeds 1001/1009, about 30 m): the guard
            // fade began too late and the attitude loop
            // recovered too slowly. Division Dryden at
            // 25 runs/cell: light 18/25 to 20/25,
            // moderate 14/25 to 13/25; seed 1001 passes.
            // Sink-rate guard fade and a pitch-command
            // floor were tried and rejected (no light
            // change, moderate worse). Tradeoff: the
            // stiff attitude gain hurts aft-CG (L90
            // 3 to 1) and IMU-fault (L90 4 to 0) axes,
            // so turb4 is a Dryden-specialized variant
            // and turb3 stays the balanced one.
            name: "elevator-autopilot-slew015+turb4+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.30),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.03),
                ("ap-ktheta".to_string(), 1.3),
            ],
            wrapper: Wrapper::GuardReversal,
        },
        Entrant {
            // Turbulence variant 6: turb3 with permanent
            // nose-down-only extra pitch gain (+0.6 past -0.02 rad
            // attitude error) and the launch guard pitch floor.
            // Dryden L90 3 (as turb4) and aft-CG L90 3 (as turb3),
            // but IMU-fault L90 0: the analytic-redundancy attitude
            // lag destabilizes even one-sided stiffening.
            // Dryden-specialized variant.
            name: "elevator-autopilot-slew015+turb6+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.6),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
            ],
            wrapper: Wrapper::GuardReversal,
        },
        Entrant {
            // Turbulence variant 12: turb3 with a launch-window
            // nose-down extra pitch gain (+0.45, fading out by
            // 6 s) and the launch guard pitch floor. Dominates
            // turb3 on the division subset: Dryden L90 interp
            // 2.25 to 2.33 / L50 interp 3.50 to 3.67 (light 6/10
            // to 7/10, min 30.5 to 45.9 m), aft-CG L90 3,
            // IMU-fault L90 4 and composite unchanged. Balanced
            // successor to turb3.
            name: "elevator-autopilot-slew015+turb12+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
            ],
            wrapper: Wrapper::GuardReversal,
        },
        Entrant {
            // Turbulence variant 14: turb12 with a stiffer
            // launch-window pitch-rate gain (0.75 fading to
            // the cruise 0.35 by 6 s). Moderate Dryden is
            // unchanged (4/10, as every law tried: the
            // moderate gust sigmas at launch altitude are
            // sigma_u 2.9 m/s and sigma_w 1.5 m/s against a
            // 7.6 m/s exit, and the same seeds fail for the
            // human and combined laws), light Dryden is
            // unchanged (7/10), aft-CG L50 interp rises
            // 3.71 to 4.50, and IMU-fault L90 falls 4 to 3
            // (interp 3.50): the analytic-redundancy lag
            // prices the stiffer launch rate gain. A
            // tradeoff variant; turb12 stays balanced.
            name: "elevator-autopilot-slew015+turb14+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("ap-kq-launch".to_string(), 0.75),
            ],
            wrapper: Wrapper::GuardReversal,
        },
        Entrant {
            // Turbulence variant 19: turb15 with the
            // airspeed-model guard (pitot readings below
            // 3 m/s rejected, a dead channel's substitute
            // relaxes upward toward trim only). Pitot-fault
            // L90 2 to 4, every other measured axis equal
            // to turb15. Balanced successor to turb12.
            // Rejected on the way: altitude-model
            // integration and symmetric airspeed relaxation
            // both hurt the altimeter+pitot composite
            // (L90 2 to 1).
            name: "elevator-autopilot-slew015+turb15+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
            ],
            wrapper: Wrapper::GuardReversalShort,
        },
        Entrant {
            // Turbulence variant 19: turb15 with the
            // airspeed-model guard (pitot readings below
            // 3 m/s rejected, a dead channel's substitute
            // relaxes upward toward trim only). Pitot-fault
            // L90 2 to 4, every other measured axis equal
            // to turb15. Balanced successor to turb12.
            // Rejected on the way: altitude-model
            // integration and symmetric airspeed relaxation
            // both hurt the altimeter+pitot composite
            // (L90 2 to 1).
            name: "elevator-autopilot-slew015+turb19+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
            ],
            wrapper: Wrapper::GuardAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 44: turb19 with a slower
            // cruise schedule (8.9 m/s) and stronger sink
            // damping (ap-ksink 0.24). The composite/shear
            // level-1 failures (seeds 1000/1009) are
            // energy-starved cruise sink, not guard or
            // flare faults: no candidate moved level 1 off
            // 8/10. This variant prices the same seeds
            // higher (shear seed 1000: 194.5 to 250.0 m),
            // lifts Dryden L90 2 to 3 and shear L50 interp
            // 3.00 to 3.33, at the cost of aft-CG L90 5 to
            // 4. Balanced successor to turb19.
            name: "elevator-autopilot-slew015+turb44+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
            ],
            wrapper: Wrapper::GuardAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 51: turb44 with sink
            // damping 0.32. Same KPIs as turb44 on the
            // measured axes; kept as the stronger-sink
            // comparison.
            name: "elevator-autopilot-slew015+turb51+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.32),
            ],
            wrapper: Wrapper::GuardAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 52: turb44 with cruise
            // 8.7 m/s. Downdraft L50 2 to 3 and the best
            // composite-sensor deep levels, but Dryden
            // L90 stays 2 and aft-CG L50 falls; tradeoff
            // variant, turb44 stays balanced.
            name: "elevator-autopilot-slew015+turb52+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.7),
                ("ap-ksink".to_string(), 0.24),
            ],
            wrapper: Wrapper::GuardAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 53: turb44 with
            // MacCready speed-to-fly gain 1.0 (sustained excess
            // energy decay raises the cruise command).
            name: "elevator-autopilot-slew015+turb53+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 1.0),
            ],
            wrapper: Wrapper::GuardAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 54: turb44 with
            // MacCready speed-to-fly gain 2.0 (sustained excess
            // energy decay raises the cruise command).
            name: "elevator-autopilot-slew015+turb54+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 55: turb54 behind guard
            // v2 (noise-adaptive jump widening, held
            // altitude rate). The v1 guard converted
            // sensor noise x30 into a biased hold and
            // crashed where the unguarded law passed, and
            // decayed the analytic gamma to zero on an
            // all-channel freeze.
            name: "elevator-autopilot-slew015+turb55+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardV2AirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 56: turb55 with cruise
            // 8.7 m/s (turb52's downdraft strength) plus
            // MacCready speed-to-fly.
            name: "elevator-autopilot-slew015+turb56+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.7),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardV2AirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 57: turb56 behind the v1
            // guard, isolating the cruise change from the
            // guard change.
            name: "elevator-autopilot-slew015+turb57+fdi",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.7),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 58: turb54 behind the
            // noise-adaptive guard only. Guard v2's held
            // altitude rate hurt composite-sensor; the
            // widening alone fixed sensor-noise.
            name: "elevator-autopilot-slew015+turb58+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 59: turb58 with cruise
            // 8.7 m/s (downdraft/discrete-gust strength).
            name: "elevator-autopilot-slew015+turb59+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.7),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 62: turb58 plus continued
            // altitude slope extrapolation on altimeter
            // outage (flare schedule keeps descending).
            name: "elevator-autopilot-slew015+turb62+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseSlopeAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 63: turb62 with cruise
            // 8.7 m/s.
            name: "elevator-autopilot-slew015+turb63+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.7),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseSlopeAirspeedModelReversalShort,
        },
        Entrant {
            // Turbulence variant 64: turb58 plus dead
            // reckoning (nominal sink 0.28 m/s) when the
            // altimeter, pitot and IMU are all rejected
            // (composite-sensor all-freeze / all-NaN).
            name: "elevator-autopilot-slew015+turb64+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDeadReckoning28,
        },
        Entrant {
            // Turbulence variant 65: turb58 plus dead
            // reckoning (nominal sink 0.20 m/s) when the
            // altimeter, pitot and IMU are all rejected
            // (composite-sensor all-freeze / all-NaN).
            name: "elevator-autopilot-slew015+turb65+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDeadReckoning20,
        },
        Entrant {
            // Turbulence variant 66: turb58 plus dead
            // reckoning (nominal sink 0.36 m/s) when the
            // altimeter, pitot and IMU are all rejected
            // (composite-sensor all-freeze / all-NaN).
            name: "elevator-autopilot-slew015+turb66+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDeadReckoning36,
        },
        Entrant {
            // Turbulence variant 67: turb65 (dead
            // reckoning sink 0.20) plus holding the last
            // pre-loss elevator demand, flare ramp
            // 0.0 rad in the propagated flare band.
            name: "elevator-autopilot-slew015+turb67+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrHold0,
        },
        Entrant {
            // Turbulence variant 68: turb65 (dead
            // reckoning sink 0.20) plus holding the last
            // pre-loss elevator demand, flare ramp
            // 0.03 rad in the propagated flare band.
            name: "elevator-autopilot-slew015+turb68+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrHoldFlare3,
        },
        Entrant {
            // Turbulence variant 69: turb65 (dead
            // reckoning sink 0.20) plus holding the last
            // pre-loss elevator demand, flare ramp
            // 0.06 rad in the propagated flare band.
            name: "elevator-autopilot-slew015+turb69+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrHoldFlare6,
        },
        Entrant {
            // Turbulence variant 70: turb65 plus
            // fixed elevator 0 rad on total sensor loss.
            name: "elevator-autopilot-slew015+turb70+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixed0,
        },
        Entrant {
            // Turbulence variant 71: turb65 plus
            // fixed elevator -0.02 rad on total sensor loss.
            name: "elevator-autopilot-slew015+turb71+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedNeg2,
        },
        Entrant {
            // Turbulence variant 72: turb65 plus
            // fixed elevator +0.02 rad on total sensor loss.
            name: "elevator-autopilot-slew015+turb72+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos2,
        },
        Entrant {
            // Turbulence variant 73: turb65 plus
            // fixed elevator 0 rad, flare ramp 0.03 on total sensor loss.
            name: "elevator-autopilot-slew015+turb73+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixed0Flare3,
        },
        Entrant {
            // Turbulence variant 74: turb65 plus
            // fixed elevator +0.01 rad on total sensor loss.
            name: "elevator-autopilot-slew015+turb74+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos1,
        },
        Entrant {
            // Turbulence variant 75: turb65 plus
            // fixed elevator +0.03 rad on total sensor loss.
            name: "elevator-autopilot-slew015+turb75+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3,
        },
        Entrant {
            // Turbulence variant 76: turb65 plus
            // fixed elevator +0.04 rad on total sensor loss.
            name: "elevator-autopilot-slew015+turb76+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos4,
        },
        Entrant {
            // Turbulence variant 77: turb65 plus
            // fixed elevator +0.02 rad, flare ramp 0.03 on total sensor loss.
            name: "elevator-autopilot-slew015+turb77+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos2Flare3,
        },
        Entrant {
            // Turbulence variant 78: turb75 plus a 0.5 s
            // persistence gate before dead reckoning
            // engages (extreme noise rejects every channel
            // intermittently and must not trigger it).
            name: "elevator-autopilot-slew015+turb78+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay,
        },
        Entrant {
            // Turbulence variant 79: turb75 plus a 0.1 s
            // persistence gate before dead reckoning
            // engages (extreme noise rejects every channel
            // intermittently and must not trigger it).
            name: "elevator-autopilot-slew015+turb79+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        Entrant {
            // Turbulence variant 80: turb75 plus a 0.2 s
            // persistence gate before dead reckoning
            // engages (extreme noise rejects every channel
            // intermittently and must not trigger it).
            name: "elevator-autopilot-slew015+turb80+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay02,
        },
        Entrant {
            // Turbulence variant 81: turb79 plus fast MacCready estimate tau 0.7 s (discrete cell reaction).
            name: "elevator-autopilot-slew015+turb81+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
                ("ap-maccready-tau".to_string(), 0.7),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        Entrant {
            // Turbulence variant 82: turb79 plus MacCready tau 0.7 s, cap 2.5 m/s.
            name: "elevator-autopilot-slew015+turb82+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
                ("ap-maccready-tau".to_string(), 0.7),
                ("ap-maccready-cap".to_string(), 2.5),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        Entrant {
            // Turbulence variant 83: turb79 plus MacCready tau 0.7 s, cap 2.5, narrow fade 1 m.
            name: "elevator-autopilot-slew015+turb83+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
                ("ap-maccready-tau".to_string(), 0.7),
                ("ap-maccready-cap".to_string(), 2.5),
                ("ap-maccready-fade".to_string(), 1.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        Entrant {
            // Turbulence variant 84: turb79 plus cruise 8.5 m/s (near min sink).
            name: "elevator-autopilot-slew015+turb84+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.5),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        Entrant {
            // Turbulence variant 85: turb79 plus cruise 9.5 m/s (cell transit speed).
            name: "elevator-autopilot-slew015+turb85+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 9.5),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        Entrant {
            // Turbulence variant 86: turb79 plus ksink 0.36 (sink damping).
            name: "elevator-autopilot-slew015+turb86+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.9),
                ("ap-ksink".to_string(), 0.36),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        Entrant {
            // Turbulence variant 87: turb79 plus cruise 8.3 m/s.
            name: "elevator-autopilot-slew015+turb87+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.3),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        Entrant {
            // Turbulence variant 88: turb79 plus cruise 8.4 m/s.
            name: "elevator-autopilot-slew015+turb88+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.4),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        Entrant {
            // Turbulence variant 89: turb79 plus cruise 8.6 m/s.
            name: "elevator-autopilot-slew015+turb89+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.6),
                ("ap-ksink".to_string(), 0.24),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        Entrant {
            // Turbulence variant 90: turb84 plus ksink 0.18.
            name: "elevator-autopilot-slew015+turb90+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![
                ("ap-kq".to_string(), 0.35),
                ("ap-slew-relax-max".to_string(), 0.3),
                ("ap-vfloor-gain".to_string(), 0.12),
                ("ap-guard-floor-cap".to_string(), 0.03),
                ("ap-guard-pitch-floor".to_string(), -0.14),
                ("ap-ktheta-nosedown".to_string(), 0.45),
                ("ap-ktheta-nosedown-launch".to_string(), 1.0),
                ("ap-launch-fade-s".to_string(), 6.0),
                ("ap-guard-pitch-floor-launch".to_string(), -0.03),
                ("sf-cruise-speed".to_string(), 8.5),
                ("ap-ksink".to_string(), 0.18),
                ("ap-maccready-k".to_string(), 2.0),
            ],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01,
        },
        // Stage 16: composite-chaos candidates on turb84.
        // Level 1 (cg-10 + gust1/shear0.55 + alt-freeze15)
        // passes 20/25; the gust/shear component alone is
        // 21/25, so these price gust energy management.
        turb84_variant(
            "elevator-autopilot-slew015+turb91+fdi2",
            &[("sf-cruise-speed", 8.3)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb92+fdi2",
            &[("sf-cruise-speed", 8.7)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb93+fdi2",
            &[("ap-ksink", 0.30)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb94+fdi2",
            &[("ap-maccready-k", 3.0)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb95+fdi2",
            &[("ap-maccready-k", 1.0)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb96+fdi2",
            &[("ap-flare-start", 3.5)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb97+fdi2",
            &[("ap-flare-speed", 7.5)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb98+fdi2",
            &[("ap-guard-threshold", 0.10)],
        ),
        turb84_variant("elevator-autopilot-slew015+turb99+fdi2", &[("ap-kq", 0.25)]),
        turb84_variant(
            "elevator-autopilot-slew015+turb100+fdi2",
            &[("ap-dob-limit", 0.14)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb101+fdi2",
            &[("ap-dob-limit", 0.14), ("sf-cruise-speed", 8.7)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb102+fdi2",
            &[("sf-cruise-speed", 8.7), ("ap-ksink", 0.30)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb103+fdi2",
            &[("sf-cruise-speed", 8.7), ("ap-flare-start", 3.5)],
        ),
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01Slope,
            ..turb84_variant("elevator-autopilot-slew015+turb104+fdi2", &[])
        },
        turb84_variant(
            "elevator-autopilot-slew015+turb105+fdi2",
            &[("sf-cruise-speed", 9.25)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb106+fdi2",
            &[("ap-slew", 0.30)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb107+fdi2",
            &[("ap-ktheta", 1.0)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb108+fdi2",
            &[("ap-ktheta", 0.5)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb109+fdi2",
            &[("ap-cmd-tau", 0.15)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb110+fdi2",
            &[("ap-kv", 0.04)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb111+fdi2",
            &[("ap-vfloor", 7.8)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb112+fdi2",
            &[("ap-energy-k", 0.04)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb113+fdi2",
            &[("sf-cruise-speed", 8.7), ("ap-ktheta", 1.0)],
        ),
        turb84_variant(
            "elevator-autopilot-slew015+turb114+fdi2",
            &[("sf-cruise-speed", 9.0), ("ap-ktheta", 1.0)],
        ),
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01Slope,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb115+fdi2",
                &[("sf-cruise-speed", 8.7), ("ap-ktheta", 1.0)],
            )
        },
        turb84_variant(
            "elevator-autopilot-slew015+turb116+fdi2",
            &[
                ("sf-cruise-speed", 8.7),
                ("ap-ktheta", 1.0),
                ("ap-ksink", 0.30),
            ],
        ),
        // Stage 19: detector-gate variants on turb84
        // (negative attitude bias false-trips reversal
        // detection at launch).
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetThr15,
            ..turb84_variant("elevator-autopilot-slew015+turb117+fdi2", &[])
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetThr20,
            ..turb84_variant("elevator-autopilot-slew015+turb118+fdi2", &[])
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr15,
            ..turb84_variant("elevator-autopilot-slew015+turb119+fdi2", &[])
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetTicks30,
            ..turb84_variant("elevator-autopilot-slew015+turb120+fdi2", &[])
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4,
            ..turb84_variant("elevator-autopilot-slew015+turb121+fdi2", &[])
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr05,
            ..turb84_variant("elevator-autopilot-slew015+turb122+fdi2", &[])
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr10,
            ..turb84_variant("elevator-autopilot-slew015+turb123+fdi2", &[])
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant("elevator-autopilot-slew015+turb124+fdi2", &[])
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar2,
            ..turb84_variant("elevator-autopilot-slew015+turb125+fdi2", &[])
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Corr05,
            ..turb84_variant("elevator-autopilot-slew015+turb126+fdi2", &[])
        },
        // Stage 20: overall-champion search on turb124.
        // Weak axes at 10 runs/cell: wind-shear-gust 0,
        // composite-chaos 0, discrete-gust 1, reversed 1,
        // downdraft 2, dryden 2, tailwind 3, noise 3.
        // Each candidate combines a previously priced
        // trade-off win with the detector gates.
        turb124_variant(
            "elevator-autopilot-slew015+turb127+fdi2",
            &[("sf-cruise-speed", 8.7), ("ap-ktheta", 1.0)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb128+fdi2",
            &[("sf-cruise-speed", 9.0), ("ap-ktheta", 1.0)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb129+fdi2",
            &[
                ("sf-cruise-speed", 8.7),
                ("ap-ktheta", 1.0),
                ("ap-ksink", 0.30),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb130+fdi2",
            &[("sf-cruise-speed", 8.7)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb131+fdi2",
            &[("ap-maccready-k", 3.0), ("ap-maccready-cap", 2.0)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb132+fdi2",
            &[("ap-vfloor-gain", 0.18), ("ap-vfloor", 7.8)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb133+fdi2",
            &[("ap-slew-relax-max", 0.45)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb134+fdi2",
            &[("ap-kq", 0.45)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb135+fdi2",
            &[("ap-kv", 0.04)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb136+fdi2",
            &[("ap-flare-start", 3.5), ("ap-flare-speed", 7.5)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb137+fdi2",
            &[
                ("sf-cruise-speed", 8.7),
                ("ap-ktheta", 1.0),
                ("ap-maccready-k", 3.0),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb138+fdi2",
            &[
                ("sf-cruise-speed", 8.7),
                ("ap-ktheta", 0.75),
                ("ap-ksink", 0.30),
            ],
        ),
        // Stage 20 round 2: ktheta 1.0 gains shear/dryden/
        // aft-CG but loses imu-fault/noise/delay; price the
        // intermediate pitch gain and cruise-only variants.
        turb124_variant(
            "elevator-autopilot-slew015+turb139+fdi2",
            &[("sf-cruise-speed", 9.0)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb140+fdi2",
            &[("sf-cruise-speed", 9.0), ("ap-ktheta", 0.75)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb141+fdi2",
            &[("sf-cruise-speed", 8.9), ("ap-ktheta", 0.6)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb142+fdi2",
            &[
                ("sf-cruise-speed", 8.7),
                ("ap-ktheta", 0.6),
                ("ap-ksink", 0.30),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb143+fdi2",
            &[("sf-cruise-speed", 8.7), ("ap-guard-threshold", 0.10)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb144+fdi2",
            &[("sf-cruise-speed", 8.7), ("ap-dob-limit", 0.14)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb145+fdi2",
            &[("ap-cmd-tau", 0.15)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb146+fdi2",
            &[("sf-cruise-speed", 8.7), ("ap-energy-k", 0.04)],
        ),
        // Stage 20 round 3: turb140 (+aft) and turb146
        // (+dryden) each gain one weak axis with no loss;
        // price their combination.
        turb124_variant(
            "elevator-autopilot-slew015+turb147+fdi2",
            &[
                ("sf-cruise-speed", 9.0),
                ("ap-ktheta", 0.75),
                ("ap-energy-k", 0.04),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb148+fdi2",
            &[
                ("sf-cruise-speed", 8.7),
                ("ap-ktheta", 0.75),
                ("ap-energy-k", 0.04),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb149+fdi2",
            &[
                ("sf-cruise-speed", 9.0),
                ("ap-ktheta", 0.75),
                ("ap-energy-k", 0.02),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb150+fdi2",
            &[
                ("sf-cruise-speed", 9.0),
                ("ap-ktheta", 0.75),
                ("ap-energy-k", 0.06),
            ],
        ),
        // Stage 20 round 4: cruise >= 8.7 collapses
        // composite-sensor 6 -> 1, so price the dryden
        // gain (energy-k) and pitch gain at cruise 8.5
        // and below.
        turb124_variant(
            "elevator-autopilot-slew015+turb151+fdi2",
            &[("ap-energy-k", 0.04)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb152+fdi2",
            &[("ap-ktheta", 0.75)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb153+fdi2",
            &[("sf-cruise-speed", 8.3)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb154+fdi2",
            &[("sf-cruise-speed", 8.3), ("ap-energy-k", 0.04)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb155+fdi2",
            &[("ap-energy-k", 0.04), ("ap-ktheta", 0.75)],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb156+fdi2",
            &[("ap-energy-k", 0.02)],
        ),
        // Stage 21: weak-axis (renumbered from stage-20 turb127-136) candidates on turb124
        // (discrete gust, downdraft, composite). Each
        // prices one tune change against the balanced
        // variant; existing controllers are unchanged.
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb157+fdi2",
                &[("sf-cruise-speed", 8.8)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb158+fdi2",
                &[("sf-cruise-speed", 8.2)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb159+fdi2",
                &[("ap-maccready-k", 3.0)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb160+fdi2",
                &[("ap-maccready-k", 1.0)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb161+fdi2",
                &[("ap-ksink", 0.32)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb162+fdi2",
                &[("ap-ksink", 0.16)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb163+fdi2",
                &[("ap-kq", 0.45)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb164+fdi2",
                &[("ap-slew-relax-max", 0.45)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb165+fdi2",
                &[("ap-vfloor-gain", 0.18)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb166+fdi2",
                &[
                    ("sf-cruise-speed", 8.8),
                    ("ap-maccready-k", 3.0),
                    ("ap-ksink", 0.32),
                ],
            )
        },
        // Stage 22: turb124 + launch-heading capture
        // (initial-condition axes; renumbered from stage-20 turb127-129).
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb167+fdi2",
                &[("ap-capture-heading", 1.0)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb168+fdi2",
                &[("ap-capture-heading", 1.0), ("ap-kq-launch", 0.75)],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb169+fdi2",
                &[("ap-capture-heading", 1.0), ("ap-ktheta", 1.0)],
            )
        },
        // Stage 23: turb155 + launch-heading capture
        // (integration of stages 20 and 22).
        turb124_variant(
            "elevator-autopilot-slew015+turb170+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
            ],
        ),
        // Flare-oscillation suppression (turb191-198; renumbered
        // to avoid parallel stage-24/25 candidate names). The float
        // oscillation in calm conditions is the sink-estimate
        // noise entering the pitch command through ap-ksink
        // 0.24; candidates cut the gain, filter the sink
        // input, slow only the flare pitch command, or ratchet
        // the flare reference altitude.
        turb124_variant(
            "elevator-autopilot-slew015+turb191+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-ksink", 0.12),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb192+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-ksink", 0.10),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb193+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-sink-tau", 0.5),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb194+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-theta-tau-flare", 0.6),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb195+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-ksink", 0.12),
                ("ap-sink-tau", 0.5),
                ("ap-theta-tau-flare", 0.6),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb196+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-ksink", 0.16),
                ("ap-sink-tau", 0.5),
                ("ap-theta-tau-flare", 0.6),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb197+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-ksink", 0.12),
                ("ap-flare-monotone", 1.0),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb198+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-ksink", 0.08),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb199+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-ksink", 0.12),
                ("ap-flare-monotone", 1.0),
                ("ap-theta-tau-flare", 0.6),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb200+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-ksink", 0.16),
                ("ap-flare-monotone", 1.0),
                ("ap-theta-tau-flare", 0.6),
            ],
        ),
        // Stage 25 (cross-division slew transplant; integrated 2026-12-15): candidates on turb170.
        // Each prices one quiet/distance trait borrowed
        // from the other divisions (slew010/exp06 quiet,
        // cruise-speed distance, flare smoothing) against
        // the balanced variant; existing controllers are
        // unchanged.
        turb124_variant(
            "elevator-autopilot-slew015+turb181+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-slew", 0.10),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb182+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-slew", 0.12),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb183+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-flare-cmd-tau", 0.15),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb184+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-cmd-tau", 0.15),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb185+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("sf-cruise-speed", 8.6),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb186+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("sf-cruise-speed", 8.4),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb187+fdi2",
            &[
                ("ap-energy-k", 0.04),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
                ("ap-slew", 0.12),
                ("ap-flare-cmd-tau", 0.15),
            ],
        ),
        turb124_variant(
            "elevator-autopilot-slew015+turb188+fdi2",
            &[
                ("ap-energy-k", 0.06),
                ("ap-ktheta", 0.75),
                ("ap-capture-heading", 1.0),
            ],
        ),
        // Stage 25: turb170 + band-limited reversal
        // regression / active probe, priced on the
        // reversed-plus-noise composite axis (stage 24)
        // with false-trip axes held alongside.
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag005,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb210+fdi2",
                &[
                    ("ap-energy-k", 0.04),
                    ("ap-ktheta", 0.75),
                    ("ap-capture-heading", 1.0),
                ],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb211+fdi2",
                &[
                    ("ap-energy-k", 0.04),
                    ("ap-ktheta", 0.75),
                    ("ap-capture-heading", 1.0),
                ],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb212+fdi2",
                &[
                    ("ap-energy-k", 0.04),
                    ("ap-ktheta", 0.75),
                    ("ap-capture-heading", 1.0),
                ],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag03,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb213+fdi2",
                &[
                    ("ap-energy-k", 0.04),
                    ("ap-ktheta", 0.75),
                    ("ap-capture-heading", 1.0),
                ],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb214+fdi2",
                &[
                    ("ap-energy-k", 0.04),
                    ("ap-ktheta", 0.75),
                    ("ap-capture-heading", 1.0),
                ],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02Probe,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb215+fdi2",
                &[
                    ("ap-energy-k", 0.04),
                    ("ap-ktheta", 0.75),
                    ("ap-capture-heading", 1.0),
                ],
            )
        },
        Entrant {
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe6,
            ..turb84_variant(
                "elevator-autopilot-slew015+turb216+fdi2",
                &[
                    ("ap-energy-k", 0.04),
                    ("ap-ktheta", 0.75),
                    ("ap-capture-heading", 1.0),
                ],
            )
        },
        // Stage 26: quiet lineage chasing turb181. The
        // exp06 inner loop is kept; cruise speed and the
        // turb protection traits are transplanted and
        // priced one at a time. quiet1 is the headline
        // candidate (cruise 8.7 + protection).
        quiet_variant("elevator-autopilot-exp06-g0110-slew008+fdi2", &[]),
        quiet_protected_variant(
            "elevator-autopilot-exp06-g0110-slew008+quiet1+fdi2",
            &[("sf-cruise-speed", 8.7)],
        ),
        quiet_protected_variant(
            "elevator-autopilot-exp06-g0110-slew008+quiet2+fdi2",
            &[("sf-cruise-speed", 8.7), ("ap-maccready-k", 2.0)],
        ),
        quiet_protected_variant(
            "elevator-autopilot-exp06-g0110-slew008+quiet3+fdi2",
            &[("sf-cruise-speed", 8.7), ("ap-energy-k", 0.04)],
        ),
        quiet_variant(
            "elevator-autopilot-exp06-g0110-slew008+quiet4+fdi2",
            &[("sf-cruise-speed", 8.7)],
        ),
        quiet_protected_variant(
            "elevator-autopilot-exp06-g0110-slew008+quiet5+fdi2",
            &[
                ("sf-cruise-speed", 8.7),
                ("ap-maccready-k", 2.0),
                ("ap-ksink", 0.24),
                ("ap-energy-k", 0.04),
            ],
        ),
        quiet_protected_variant(
            "elevator-autopilot-exp06-g0110-slew008+quiet6+fdi2",
            &[
                ("sf-cruise-speed", 8.6),
                ("ap-maccready-k", 2.0),
                ("ap-ksink", 0.24),
                ("ap-energy-k", 0.04),
            ],
        ),
        quiet_protected_variant(
            "elevator-autopilot-exp06-g0110-slew008+quiet7+fdi2",
            &[
                ("sf-cruise-speed", 8.8),
                ("ap-maccready-k", 2.0),
                ("ap-ksink", 0.24),
                ("ap-energy-k", 0.04),
            ],
        ),
        quiet_protected_variant(
            "elevator-autopilot-exp06-g0110-slew008+quiet8+fdi2",
            &[
                ("sf-cruise-speed", 8.7),
                ("ap-maccready-k", 2.0),
                ("ap-ksink", 0.24),
                ("ap-energy-k", 0.04),
                ("ap-guard-threshold", 0.105),
            ],
        ),
        quiet_protected_variant(
            "elevator-autopilot-exp06-g0110-slew008+quiet9+fdi2",
            &[
                ("sf-cruise-speed", 8.7),
                ("ap-maccready-k", 2.0),
                ("ap-ksink", 0.24),
                ("ap-energy-k", 0.04),
                ("ap-slew", 0.10),
            ],
        ),
        // Cross-division tournament entrants (integration
        // 2026-12-15): the distance / quiet / CG division
        // headline forms behind the division FDI package
        // (turb124 wrapper + launch-heading capture for the
        // elevator laws; the established probe wrapper for
        // the CG laws, whose damper demand is too small for
        // passive identification). Home-division forms are
        // unchanged; these entrants price the same laws on
        // the fault axes.
        Entrant {
            name: "elevator-autopilot-cruise87-slew009+fdi2",
            kind: ControllerKind::ElevatorAutopilotCruise87Slew009,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![("ap-capture-heading".to_string(), 1.0)],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
        },
        Entrant {
            name: "elevator-autopilot-slew015-guardkq-cruise87+fdi2",
            kind: ControllerKind::ElevatorAutopilotSlew015GuardKqCruise87,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![("ap-capture-heading".to_string(), 1.0)],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
        },
        Entrant {
            name: "elevator-autopilot-exp06-g0110-slew008-guard02+fdi2",
            kind: ControllerKind::ElevatorAutopilotExp06G0110Slew008Guard02,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![("ap-capture-heading".to_string(), 1.0)],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
        },
        Entrant {
            name: "cg-human-damper-chase+fdi",
            kind: ControllerKind::CgHumanDamperChase,
            mask: ActuatorMask::COMBINED,
            tune: Vec::new(),
            wrapper: Wrapper::GuardReversalProbe,
        },
        Entrant {
            name: "cg-human-damper-step+fdi",
            kind: ControllerKind::CgHumanDamperStep,
            mask: ActuatorMask::COMBINED,
            tune: Vec::new(),
            wrapper: Wrapper::GuardReversalProbe,
        },
        // Stage 33: all-panel vibration lineage priced on
        // the survival axes. The stage-32 form and its
        // low-frequency-damped descendant, behind the same
        // FDI wrapper and heading capture as the other
        // stage-26/31 entrants.
        Entrant {
            name: "elevator-autopilot-cruise87-slew009-flare+fdi2",
            kind: ControllerKind::ElevatorAutopilotCruise87Slew009Flare,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![("ap-capture-heading".to_string(), 1.0)],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
        },
        Entrant {
            name: "elevator-autopilot-cruise87-slew009-flare05-kt08-kdv001+fdi2",
            kind: ControllerKind::ElevatorAutopilotCruise87Slew009Flare05Kt08Kdv001,
            mask: ActuatorMask::ELEVATOR_ONLY,
            tune: vec![("ap-capture-heading".to_string(), 1.0)],
            wrapper: Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15,
        },
        entrant(
            "combined-separated+fdi",
            ControllerKind::CombinedSeparated,
            Wrapper::GuardReversal,
        ),
    ]
}

/// Which entrant set to fly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SurvivalSet {
    Baseline,
    Improved,
    All,
}

impl SurvivalSet {
    pub(crate) fn parse(value: &str) -> Option<Self> {
        match value {
            "baseline" => Some(Self::Baseline),
            "improved" => Some(Self::Improved),
            "all" => Some(Self::All),
            _ => None,
        }
    }
}

/// One fault level: a label for humans and the fault spec.
struct Level {
    label: String,
    fault: FaultSpec,
}

/// One fault axis: levels in rising severity.
struct Axis {
    name: &'static str,
    levels: Vec<Level>,
}

fn all_sensor_fault(kind: SensorFaultKind, magnitude: f64) -> FaultSpec {
    let mut spec = FaultSpec::NONE;
    for channel in [
        SensorChannel::Pitot,
        SensorChannel::Altimeter,
        SensorChannel::Imu,
    ] {
        spec = spec.with_sensor(SensorFault::new(channel, kind, 0.0).with_magnitude(magnitude));
    }
    spec
}

/// One airframe-parameter axis (stage 26): the plant's
/// as-built parameters deviate from the design values the
/// controller was built from. The offset composes on top of
/// the drawn error items (common random numbers preserved);
/// the controller, its trim table and its estimator keep
/// the design aircraft. Level 1 is a plausible
/// manufacturing/design-estimation mismatch, deeper levels
/// escalate until the pass rate collapses.
fn airframe_axis(name: &'static str, levels: Vec<(String, AircraftVariations)>) -> Axis {
    Axis {
        name,
        levels: levels
            .into_iter()
            .map(|(label, airframe)| Level {
                label,
                fault: FaultSpec {
                    airframe,
                    ..FaultSpec::NONE
                },
            })
            .collect(),
    }
}

fn scale_axis(
    name: &'static str,
    label_prefix: &'static str,
    scales: &[f64],
    apply: fn(&mut AircraftVariations, f64),
) -> Axis {
    airframe_axis(
        name,
        scales
            .iter()
            .map(|&scale| {
                let mut offset = AircraftVariations::default();
                apply(&mut offset, scale);
                (format!("{label_prefix}x{scale}"), offset)
            })
            .collect(),
    )
}

/// The fault axes of the division. Longitudinal only; the
/// channel enums are the extension point for rudder and
/// crosswind axes.
fn axes() -> Vec<Axis> {
    vec![
        Axis {
            // Slow launch: exit airspeed below the measured
            // 7.6 m/s, with a growing nose-up exit pitch
            // (velocity horizontal, so pitch is the starting
            // angle of attack). The stress sweep found
            // 6.5 m/s at +8 deg collapses every controller
            // (stall exceedance 60/60); the ladder brackets
            // that cliff from above. Headwind stays at the
            // base 1.0 m/s, so ground speed falls with
            // airspeed. The controller is built around the
            // nominal exit and does not know.
            name: "slow-launch",
            levels: [
                (7.2_f64, 0.0_f64),
                (7.0, 2.0),
                (6.8, 4.0),
                (6.5, 6.0),
                (6.2, 8.0),
                (6.0, 8.0),
                (5.8, 10.0),
                (5.5, 10.0),
            ]
            .iter()
            .map(|&(airspeed, pitch_deg)| Level {
                label: format!("{airspeed}m/s+{pitch_deg}deg"),
                fault: FaultSpec {
                    exit_airspeed_delta_mps: airspeed - EXIT.airspeed_mps,
                    exit_pitch_rad: pitch_deg.to_radians(),
                    ..FaultSpec::NONE
                },
            })
            .collect(),
        },
        Axis {
            // Tailwind launch at fixed deck (ground) exit
            // speed: the base ground speed is 7.6 - 1.0 =
            // 6.6 m/s, and each level trades headwind for
            // tailwind, so the exit airspeed falls by the
            // same amount. Level 1 is calm (the measured
            // 1.0 m/s headwind already gone); deeper levels
            // are true tailwinds. Pitch stays level, which
            // separates this axis from slow-launch: same
            // airspeed loss, no nose-up attitude, and the
            // wind estimate starts wrong-signed.
            name: "tailwind-launch",
            levels: [0.0_f64, 0.5, 1.0, 1.5, 2.0, 2.5]
                .iter()
                .map(|&tailwind| Level {
                    label: if tailwind == 0.0 {
                        "calm".to_string()
                    } else {
                        format!("tail{tailwind}m/s")
                    },
                    fault: FaultSpec {
                        exit_airspeed_delta_mps: -(HEADWIND_MPS + tailwind),
                        headwind_delta_mps: -(HEADWIND_MPS + tailwind),
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        // Initial-condition axes (stage 22): one exit-state
        // component moved at a time, controller built at the
        // nominal exit. Slow speed is priced by slow-launch
        // (coupled nose-up); here fast exit, pitch alone,
        // pitch rate, heading and CG altitude are separate.
        // Altitude: the CG does not go below 10.5 m at exit
        // (deck geometry), so the low ladder stops at that
        // floor; the high ladder prices a floated-up exit.
        Axis {
            name: "init-speed-fast",
            levels: [8.5_f64, 9.5, 10.5, 12.0, 14.0]
                .iter()
                .map(|&airspeed| Level {
                    label: format!("{airspeed}m/s"),
                    fault: FaultSpec {
                        exit_airspeed_delta_mps: airspeed - EXIT.airspeed_mps,
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            name: "init-pitch-up",
            levels: [3.0_f64, 6.0, 9.0, 12.0, 15.0]
                .iter()
                .map(|&deg| Level {
                    label: format!("+{deg}deg"),
                    fault: FaultSpec {
                        exit_pitch_rad: deg.to_radians(),
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            name: "init-pitch-down",
            levels: [3.0_f64, 6.0, 9.0, 12.0, 15.0]
                .iter()
                .map(|&deg| Level {
                    label: format!("-{deg}deg"),
                    fault: FaultSpec {
                        exit_pitch_rad: -deg.to_radians(),
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            name: "init-pitch-rate-up",
            levels: [5.0_f64, 10.0, 20.0, 30.0, 45.0]
                .iter()
                .map(|&deg_s| Level {
                    label: format!("+{deg_s}deg/s"),
                    fault: FaultSpec {
                        exit_pitch_rate_rad_s: deg_s.to_radians(),
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            name: "init-pitch-rate-down",
            levels: [5.0_f64, 10.0, 20.0, 30.0, 45.0]
                .iter()
                .map(|&deg_s| Level {
                    label: format!("-{deg_s}deg/s"),
                    fault: FaultSpec {
                        exit_pitch_rate_rad_s: -deg_s.to_radians(),
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            // Heading offset from the course/wind axis:
            // velocity and attitude yaw together, so the
            // headwind gains a cross component and the
            // projected course distance shrinks. One side
            // only; the plant is laterally symmetric apart
            // from drawn errors.
            name: "init-heading",
            levels: [5.0_f64, 10.0, 20.0, 30.0, 45.0]
                .iter()
                .map(|&deg| Level {
                    label: format!("{deg}deg"),
                    fault: FaultSpec {
                        exit_heading_rad: deg.to_radians(),
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            name: "init-altitude-low",
            levels: [11.5_f64, 11.0, 10.5]
                .iter()
                .map(|&altitude| Level {
                    label: format!("{altitude}m"),
                    fault: FaultSpec {
                        exit_altitude_delta_m: altitude - EXIT.altitude_m,
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            name: "init-altitude-high",
            levels: [12.5_f64, 13.5, 15.0]
                .iter()
                .map(|&altitude| Level {
                    label: format!("{altitude}m"),
                    fault: FaultSpec {
                        exit_altitude_delta_m: altitude - EXIT.altitude_m,
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            name: "cg-aft",
            levels: [0.10_f64, 0.15, 0.20, 0.25, 0.30, 0.40]
                .iter()
                .map(|&offset| Level {
                    label: format!("-{:.0}cm", offset * 100.0),
                    fault: FaultSpec {
                        cg_offset_m: -offset,
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            name: "cg-forward",
            levels: [0.10_f64, 0.15, 0.20, 0.25, 0.30, 0.40]
                .iter()
                .map(|&offset| Level {
                    label: format!("+{:.0}cm", offset * 100.0),
                    fault: FaultSpec {
                        cg_offset_m: offset,
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            name: "wind-shear-gust",
            levels: [
                (1.0, 0.55),
                (2.0, 0.45),
                (3.0, 0.35),
                (4.0, 0.30),
                (6.0, 0.25),
            ]
            .iter()
            .map(|&(gust_scale, shear)| Level {
                label: format!("gustx{gust_scale}/shear{shear}"),
                fault: FaultSpec {
                    gust_scale,
                    shear_surface_fraction: shear,
                    ..FaultSpec::NONE
                },
            })
            .collect(),
        },
        Axis {
            name: "downdraft-cell",
            levels: [0.5_f64, 1.0, 1.5, 2.0, 3.0, 4.0]
                .iter()
                .map(|&amplitude| Level {
                    // 1-cosine discrete gust, H = 20 m.
                    label: format!("1cos-U{amplitude}-H20@100m"),
                    fault: FaultSpec {
                        wind_cell: Some(LocalWindCell::one_cosine(100.0, 20.0, amplitude)),
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            name: "vortex-cell",
            levels: [0.5_f64, 1.0, 1.5, 2.0, 3.0, 4.0]
                .iter()
                .map(|&amplitude| Level {
                    label: format!("{amplitude}m/s@100m"),
                    fault: FaultSpec {
                        wind_cell: Some(LocalWindCell {
                            kind: WindCellKind::Vortex,
                            centre_distance_m: 100.0,
                            width_m: 40.0,
                            amplitude_mps: amplitude,
                        }),
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        Axis {
            // MIL-F-8785C Dryden turbulence, low-altitude
            // form (u_g, w_g, q_g shaping filters, altitude-
            // dependent scale lengths). Levels are W20 in
            // knots: quarter/half light, then the standard
            // light (15), moderate (30) and severe (45)
            // intensities. The sub-light levels exist because
            // even light Dryden at 12 m altitude carries
            // sigma_w = 0.77 m/s, three times the stage-3 OU
            // gust; the cliff for a 250 m glide sits below
            // the standard light intensity. No mean shear:
            // the OU wind-shear-gust axis prices shear plus
            // gusts, this axis prices the standardized
            // turbulence spectrum alone.
            name: "dryden-turbulence",
            levels: [
                (3.75, "W20-3.75kt"),
                (7.5, "W20-7.5kt-half-light"),
                (15.0, "W20-15kt-light"),
                (30.0, "W20-30kt-moderate"),
                (45.0, "W20-45kt-severe"),
            ]
            .iter()
            .map(|&(w20_kt, label)| Level {
                label: label.to_string(),
                fault: FaultSpec {
                    dryden_w20_mps: w20_kt * 0.514_444,
                    ..FaultSpec::NONE
                },
            })
            .collect(),
        },
        Axis {
            // CS-25.341 discrete-gust procedure: sweep the
            // gust gradient distance H at fixed peak velocity
            // to find the worst response, instead of assuming
            // one cell width. U = 1.5 m/s downdraft at 100 m;
            // H from 10 m (sharp) to 80 m (broad, near the
            // regulation's 350 ft upper end scaled to this
            // aircraft). Severity is not monotone in H by
            // construction; the axis exists to locate the
            // worst H, and L90/L50 read as "levels survived
            // in sweep order".
            name: "discrete-gust-1cos",
            levels: [10.0_f64, 20.0, 40.0, 80.0]
                .iter()
                .map(|&h| Level {
                    label: format!("1cos-U1.5-H{h}@100m"),
                    fault: FaultSpec {
                        wind_cell: Some(LocalWindCell::one_cosine(100.0, h, 1.5)),
                        ..FaultSpec::NONE
                    },
                })
                .collect(),
        },
        // Sensor fault ladders per channel: freeze (the
        // plausible hang), stuck values, then invalid data,
        // with earlier onsets as severity rises. One axis
        // per channel keeps the matrix inside the runtime
        // budget; the fault kinds remain separately
        // available in `FaultSpec` and the composite axes.
        Axis {
            name: "pitot-fault",
            levels: vec![
                Level {
                    label: "freeze@8s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Pitot,
                        SensorFaultKind::Freeze,
                        8.0,
                    )),
                },
                Level {
                    label: "stuck-zero@8s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Pitot,
                        SensorFaultKind::StuckZero,
                        8.0,
                    )),
                },
                Level {
                    label: "stuck-zero@0s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Pitot,
                        SensorFaultKind::StuckZero,
                        0.0,
                    )),
                },
                Level {
                    label: "nan@0s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Pitot,
                        SensorFaultKind::StuckNan,
                        0.0,
                    )),
                },
            ],
        },
        Axis {
            name: "altimeter-fault",
            levels: vec![
                Level {
                    label: "freeze@8s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Altimeter,
                        SensorFaultKind::Freeze,
                        8.0,
                    )),
                },
                Level {
                    label: "stuck-max@8s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Altimeter,
                        SensorFaultKind::StuckMax,
                        8.0,
                    )),
                },
                Level {
                    label: "stuck-zero@8s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Altimeter,
                        SensorFaultKind::StuckZero,
                        8.0,
                    )),
                },
                Level {
                    label: "stuck-max@0s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Altimeter,
                        SensorFaultKind::StuckMax,
                        0.0,
                    )),
                },
            ],
        },
        Axis {
            name: "imu-fault",
            levels: vec![
                Level {
                    label: "freeze@8s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Imu,
                        SensorFaultKind::Freeze,
                        8.0,
                    )),
                },
                Level {
                    label: "freeze@0s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Imu,
                        SensorFaultKind::Freeze,
                        0.0,
                    )),
                },
                Level {
                    label: "nan@3s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Imu,
                        SensorFaultKind::Unavailable,
                        3.0,
                    )),
                },
                Level {
                    label: "nan@0s".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Imu,
                        SensorFaultKind::Unavailable,
                        0.0,
                    )),
                },
            ],
        },
        Axis {
            // IMU gyro (pitch-rate) bias from exit: the
            // plausible lie the guard cannot reject. The
            // nominal error draw is sigma 0.0017 rad/s
            // (0.1 deg/s); the ladder runs from 2.5x that to
            // a bias larger than the cruise pitch-rate
            // signal itself. Positive sign: the damper sees
            // a permanent nose-up rotation and holds a
            // nose-down incidence against it. The negative
            // sign was probed separately (stage 18) and
            // every entrant held L90 = 6, so only the
            // discriminating sign is an axis.
            name: "imu-gyro-bias",
            levels: [0.25_f64, 0.5, 1.0, 2.0, 3.0, 5.0]
                .iter()
                .map(|&deg_s| Level {
                    label: format!("q-bias+{deg_s}deg/s@0s"),
                    fault: FaultSpec::sensor(
                        SensorFault::new(SensorChannel::Imu, SensorFaultKind::Bias, 0.0)
                            .with_magnitude(deg_s.to_radians()),
                    ),
                })
                .collect(),
        },
        Axis {
            // IMU pitch-attitude bias from exit (mounting
            // misalignment): shifts the alpha proxy and the
            // attitude loop together. The nominal error
            // draw is sigma 0.4 deg; the top level exceeds
            // the alpha-guard threshold headroom, so the
            // guard reads a permanent near-stall. Positive
            // sign: perceived nose-up. The signs price
            // differently per controller (stage 18: the
            // positive sign breaks the unguarded autopilots,
            // the negative sign breaks the guarded turb84
            // at an intermediate level the guard still
            // accepts), so both signs are axes, as with
            // cg-aft / cg-forward.
            name: "imu-attitude-bias",
            levels: [0.5_f64, 1.0, 2.0, 3.0, 5.0, 8.0]
                .iter()
                .map(|&deg| Level {
                    label: format!("theta-bias+{deg}deg@0s"),
                    fault: FaultSpec::sensor(
                        SensorFault::new(SensorChannel::Imu, SensorFaultKind::AttitudeBias, 0.0)
                            .with_magnitude(deg.to_radians()),
                    ),
                })
                .collect(),
        },
        Axis {
            // Negative attitude bias: perceived nose-down,
            // so the alpha proxy reads low and the guard
            // stays silent while the attitude loop holds
            // the nose up. See the positive axis above.
            name: "imu-attitude-bias-neg",
            levels: [0.5_f64, 1.0, 2.0, 3.0, 5.0, 8.0]
                .iter()
                .map(|&deg| Level {
                    label: format!("theta-bias-{deg}deg@0s"),
                    fault: FaultSpec::sensor(
                        SensorFault::new(SensorChannel::Imu, SensorFaultKind::AttitudeBias, 0.0)
                            .with_magnitude(-deg.to_radians()),
                    ),
                })
                .collect(),
        },
        Axis {
            name: "sensor-dropout",
            levels: [0.1_f64, 0.3, 0.5, 0.8, 0.95]
                .iter()
                .map(|&prob| Level {
                    label: format!("p={prob}"),
                    fault: all_sensor_fault(SensorFaultKind::Dropout, prob),
                })
                .collect(),
        },
        Axis {
            name: "sensor-noise",
            levels: [3.0_f64, 10.0, 30.0, 100.0, 300.0]
                .iter()
                .map(|&scale| Level {
                    label: format!("x{scale}"),
                    fault: all_sensor_fault(SensorFaultKind::AddedNoise, scale),
                })
                .collect(),
        },
        Axis {
            name: "sensor-delay",
            levels: [0.05_f64, 0.10, 0.20, 0.40, 0.80]
                .iter()
                .map(|&delay| Level {
                    label: format!("+{}ms", (delay * 1000.0) as i64),
                    fault: all_sensor_fault(SensorFaultKind::AddedDelay, delay),
                })
                .collect(),
        },
        Axis {
            name: "elevator-reversed",
            levels: vec![Level {
                label: "reversed".to_string(),
                fault: FaultSpec::actuator(ActuatorFault::reversed()),
            }],
        },
        Axis {
            name: "elevator-stuck",
            levels: [20.0_f64, 12.0, 6.0, 2.0, 0.0]
                .iter()
                .map(|&onset| Level {
                    label: format!("stuck@{onset}s"),
                    fault: FaultSpec::actuator(ActuatorFault::stuck(onset)),
                })
                .chain([Level {
                    // FMEA gap closure: servo runaway to the
                    // nose-down incidence limit at 8 s.
                    label: "runaway@8s".to_string(),
                    fault: FaultSpec::actuator(ActuatorFault::runaway(8.0, 0.19)),
                }])
                .collect(),
        },
        Axis {
            name: "elevator-gain-loss",
            levels: [0.7_f64, 0.5, 0.3, 0.15, 0.05]
                .iter()
                .map(|&scale| Level {
                    label: format!("gainx{scale}"),
                    fault: FaultSpec::actuator(ActuatorFault::gain_loss(0.0, scale)),
                })
                .collect(),
        },
        // Airframe-parameter mismatch axes (stage 26): the
        // controller is designed against the document
        // aircraft; the as-built plant differs. Inertia
        // scales the whole tensor (Ixx/Iyy/Izz together:
        // one mass-distribution error), tail effectiveness
        // is the aerodynamic Cm_delta_e the design polar
        // assumed, mass is the structure (pilot stays the
        // design pilot), lift/drag scale the polar columns,
        // pitch-moment scales static stability, and tail
        // incidence is rigging error. The drawn error model
        // already prices small sigmas of some of these; these
        // axes price the deterministic ladder beyond them.
        scale_axis(
            "inertia-low",
            "I",
            &[0.7, 0.5, 0.35, 0.25, 0.15],
            |o, scale| {
                o.roll_inertia_scale = scale;
                o.pitch_inertia_scale = scale;
                o.yaw_inertia_scale = scale;
            },
        ),
        scale_axis(
            "inertia-high",
            "I",
            &[1.5, 2.0, 3.0, 4.0, 6.0],
            |o, scale| {
                o.roll_inertia_scale = scale;
                o.pitch_inertia_scale = scale;
                o.yaw_inertia_scale = scale;
            },
        ),
        scale_axis(
            "tail-effectiveness-low",
            "tail",
            &[0.8, 0.65, 0.5, 0.35, 0.2],
            |o, scale| o.tail_effectiveness_scale = scale,
        ),
        scale_axis(
            "tail-effectiveness-high",
            "tail",
            &[1.1, 1.2, 1.3, 1.4],
            |o, scale| o.tail_effectiveness_scale = scale,
        ),
        airframe_axis(
            "mass-heavy",
            [5.0_f64, 10.0, 15.0, 20.0, 30.0]
                .iter()
                .map(|&kg| {
                    (
                        format!("airframe+{kg}kg"),
                        AircraftVariations {
                            airframe_mass_delta_kg: kg,
                            ..AircraftVariations::default()
                        },
                    )
                })
                .collect(),
        ),
        airframe_axis(
            "mass-light",
            [5.0_f64, 10.0, 15.0, 20.0]
                .iter()
                .map(|&kg| {
                    (
                        format!("airframe-{kg}kg"),
                        AircraftVariations {
                            airframe_mass_delta_kg: -kg,
                            ..AircraftVariations::default()
                        },
                    )
                })
                .collect(),
        ),
        scale_axis(
            "lift-low",
            "CL",
            &[0.95, 0.9, 0.85, 0.8, 0.7],
            |o, scale| {
                o.lift_scale = scale;
                o.clmax_scale = scale;
            },
        ),
        scale_axis("drag-high", "CD", &[1.2, 1.5, 2.0, 2.5, 3.0], |o, scale| {
            o.profile_drag_scale = scale;
            o.induced_drag_scale = scale;
        }),
        scale_axis(
            "pitch-moment-weak",
            "Cm",
            &[0.8, 0.65, 0.5, 0.35, 0.2],
            |o, scale| o.pitch_moment_scale = scale,
        ),
        airframe_axis(
            "tail-incidence-pos",
            [1.0_f64, 2.0, 3.0, 5.0]
                .iter()
                .map(|&deg| {
                    (
                        format!("rigging+{deg}deg"),
                        AircraftVariations {
                            tail_incidence_offset_rad: deg.to_radians(),
                            ..AircraftVariations::default()
                        },
                    )
                })
                .collect(),
        ),
        airframe_axis(
            "tail-incidence-neg",
            [1.0_f64, 2.0, 3.0, 5.0]
                .iter()
                .map(|&deg| {
                    (
                        format!("rigging-{deg}deg"),
                        AircraftVariations {
                            tail_incidence_offset_rad: -deg.to_radians(),
                            ..AircraftVariations::default()
                        },
                    )
                })
                .collect(),
        ),
        // Combined as-built mismatch: every parameter off
        // in the unfavourable direction at once, escalating.
        // Level 1 is the "somewhat different from design"
        // aircraft; the controller still flies the design
        // trim table.
        airframe_axis(
            "composite-airframe",
            [
                // (inertia, tail, mass kg, lift, drag, Cm, rigging deg)
                (0.7_f64, 0.8, 5.0, 0.95, 1.2, 0.8, 1.0),
                (0.5, 0.65, 10.0, 0.9, 1.5, 0.65, 2.0),
                (0.35, 0.5, 15.0, 0.85, 2.0, 0.5, 3.0),
                (0.25, 0.35, 20.0, 0.8, 2.5, 0.35, 5.0),
            ]
            .iter()
            .enumerate()
            .map(|(index, &(inertia, tail, kg, lift, drag, cm, rigging))| {
                let rigging_deg: f64 = rigging;
                (
                    format!("asbuilt{}", index + 1),
                    AircraftVariations {
                        roll_inertia_scale: inertia,
                        pitch_inertia_scale: inertia,
                        yaw_inertia_scale: inertia,
                        tail_effectiveness_scale: tail,
                        airframe_mass_delta_kg: kg,
                        lift_scale: lift,
                        clmax_scale: lift,
                        profile_drag_scale: drag,
                        induced_drag_scale: drag,
                        pitch_moment_scale: cm,
                        tail_incidence_offset_rad: rigging_deg.to_radians(),
                        ..AircraftVariations::default()
                    },
                )
            })
            .collect(),
        ),
        Axis {
            // Causal composite presets: faults that plausibly
            // arrive together, not the full cross product.
            name: "composite-chaos",
            levels: vec![
                Level {
                    label: "cg-10+gust1+alt-freeze15".to_string(),
                    fault: FaultSpec {
                        cg_offset_m: -0.10,
                        gust_scale: 1.0,
                        shear_surface_fraction: 0.55,
                        ..FaultSpec::sensor(SensorFault::new(
                            SensorChannel::Altimeter,
                            SensorFaultKind::Freeze,
                            15.0,
                        ))
                    },
                },
                Level {
                    label: "cg-15+gust2+pitot-freeze8+up1".to_string(),
                    fault: FaultSpec {
                        cg_offset_m: -0.15,
                        gust_scale: 2.0,
                        shear_surface_fraction: 0.45,
                        wind_cell: Some(LocalWindCell {
                            kind: WindCellKind::Updraft,
                            centre_distance_m: 100.0,
                            width_m: 40.0,
                            amplitude_mps: 1.0,
                        }),
                        ..FaultSpec::sensor(SensorFault::new(
                            SensorChannel::Pitot,
                            SensorFaultKind::Freeze,
                            8.0,
                        ))
                    },
                },
                Level {
                    label: "cg-20+gust3+imu-freeze8+gain0.5+down1.5".to_string(),
                    fault: FaultSpec {
                        cg_offset_m: -0.20,
                        gust_scale: 3.0,
                        shear_surface_fraction: 0.35,
                        wind_cell: Some(LocalWindCell {
                            kind: WindCellKind::Downdraft,
                            centre_distance_m: 100.0,
                            width_m: 40.0,
                            amplitude_mps: 1.5,
                        }),
                        actuator: Some(ActuatorFault::gain_loss(0.0, 0.5)),
                        ..FaultSpec::sensor(SensorFault::new(
                            SensorChannel::Imu,
                            SensorFaultKind::Freeze,
                            8.0,
                        ))
                    },
                },
                Level {
                    label: "cg-25+reversed+gust2+alt-max8+down2".to_string(),
                    fault: FaultSpec {
                        cg_offset_m: -0.25,
                        gust_scale: 2.0,
                        shear_surface_fraction: 0.45,
                        wind_cell: Some(LocalWindCell {
                            kind: WindCellKind::Downdraft,
                            centre_distance_m: 100.0,
                            width_m: 40.0,
                            amplitude_mps: 2.0,
                        }),
                        actuator: Some(ActuatorFault::reversed()),
                        ..FaultSpec::sensor(SensorFault::new(
                            SensorChannel::Altimeter,
                            SensorFaultKind::StuckMax,
                            8.0,
                        ))
                    },
                },
                Level {
                    label: "cg-30+reversed+gust4+imu-nan3+down3+gain0.3".to_string(),
                    fault: FaultSpec {
                        cg_offset_m: -0.30,
                        gust_scale: 4.0,
                        shear_surface_fraction: 0.30,
                        wind_cell: Some(LocalWindCell {
                            kind: WindCellKind::Downdraft,
                            centre_distance_m: 100.0,
                            width_m: 40.0,
                            amplitude_mps: 3.0,
                        }),
                        actuator: Some(ActuatorFault::reversed()),
                        ..FaultSpec::sensor(SensorFault::new(
                            SensorChannel::Imu,
                            SensorFaultKind::Unavailable,
                            3.0,
                        ))
                    },
                },
            ],
        },
        Axis {
            name: "composite-sensor",
            levels: vec![
                Level {
                    label: "alt-freeze8".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Altimeter,
                        SensorFaultKind::Freeze,
                        8.0,
                    )),
                },
                Level {
                    label: "alt-freeze8+pitot-zero8".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Altimeter,
                        SensorFaultKind::Freeze,
                        8.0,
                    ))
                    .with_sensor(SensorFault::new(
                        SensorChannel::Pitot,
                        SensorFaultKind::StuckZero,
                        8.0,
                    )),
                },
                Level {
                    label: "alt+pitot+imu-freeze8".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Altimeter,
                        SensorFaultKind::Freeze,
                        8.0,
                    ))
                    .with_sensor(SensorFault::new(
                        SensorChannel::Pitot,
                        SensorFaultKind::Freeze,
                        8.0,
                    ))
                    .with_sensor(SensorFault::new(
                        SensorChannel::Imu,
                        SensorFaultKind::Freeze,
                        8.0,
                    )),
                },
                Level {
                    // FMEA gap closure: plausible lies. The
                    // altimeter reads 3 m high (flare late)
                    // and the pitot 2 m/s low (flies fast)
                    // from exit; every range/jump/freeze
                    // check passes both.
                    label: "alt-bias+3+pitot-bias-2@0s".to_string(),
                    fault: FaultSpec::sensor(
                        SensorFault::new(SensorChannel::Altimeter, SensorFaultKind::Bias, 0.0)
                            .with_magnitude(3.0),
                    )
                    .with_sensor(
                        SensorFault::new(SensorChannel::Pitot, SensorFaultKind::Bias, 0.0)
                            .with_magnitude(-2.0),
                    ),
                },
                Level {
                    label: "all-nan3".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Altimeter,
                        SensorFaultKind::Unavailable,
                        3.0,
                    ))
                    .with_sensor(SensorFault::new(
                        SensorChannel::Pitot,
                        SensorFaultKind::Unavailable,
                        3.0,
                    ))
                    .with_sensor(SensorFault::new(
                        SensorChannel::Imu,
                        SensorFaultKind::Unavailable,
                        3.0,
                    )),
                },
                Level {
                    label: "all-nan0".to_string(),
                    fault: FaultSpec::sensor(SensorFault::new(
                        SensorChannel::Altimeter,
                        SensorFaultKind::Unavailable,
                        0.0,
                    ))
                    .with_sensor(SensorFault::new(
                        SensorChannel::Pitot,
                        SensorFaultKind::Unavailable,
                        0.0,
                    ))
                    .with_sensor(SensorFault::new(
                        SensorChannel::Imu,
                        SensorFaultKind::Unavailable,
                        0.0,
                    )),
                },
            ],
        },
        Axis {
            // Reversed elevator wiring under added sensor
            // noise on every channel (stage 24). The
            // reversal detector reads the command/response
            // correlation from the same noisy channels, so
            // the pair prices detector robustness, not the
            // two single faults in sequence: noise can mask
            // the reversed response (late or missed
            // detection) or trip the gates on a healthy
            // surface. The noise ladder matches
            // sensor-noise. Detection behaviour need not be
            // monotone in the noise scale, so the axis is
            // discrete (every level flown).
            name: "composite-reversed-noise",
            levels: [3.0_f64, 10.0, 30.0, 100.0, 300.0]
                .iter()
                .map(|&scale| {
                    let mut fault = all_sensor_fault(SensorFaultKind::AddedNoise, scale);
                    fault.actuator = Some(ActuatorFault::reversed());
                    Level {
                        label: format!("reversed+noise-x{scale}"),
                        fault,
                    }
                })
                .collect(),
        },
    ]
}

/// One flown trial.
struct Trial {
    controller: &'static str,
    axis: &'static str,
    level: usize,
    level_label: String,
    run: usize,
    seed: u64,
    distance_m: f64,
    termination: &'static str,
    cell_max_abs_wind_mps: f64,
    cell_integral_abs_wind_m: f64,
    nonfinite_command_ticks: u64,
    detection_time_s: Option<f64>,
}

impl Trial {
    fn passed(&self) -> bool {
        self.distance_m >= PASS_DISTANCE_M
    }
}

/// Flies one trial: the entrant's law (wrapped as selected)
/// under one fault spec and one error draw.
#[allow(clippy::too_many_arguments)]
fn fly_trial(
    entrant: &Entrant,
    axis: &'static str,
    level: usize,
    level_label: &str,
    run: usize,
    seed: u64,
    zs: &[f64],
    fault: FaultSpec,
) -> Trial {
    let base = RealWorldConfig::stage2();
    let mut config = RealWorldConfig::draw_around_scaled(base, seed, zs, 1.0);
    config.fault = fault;
    let scenario = Scenario::stage2();
    let law = build_controller(&BuildSpec {
        kind: entrant.kind,
        target_speed_mps: TARGET_SPEED_MPS,
        constant_speed_mps: None,
        exit: EXIT,
        launch_heading_rad: 0.0,
        observation: ObservationPlan::realistic_sensors(),
        installation: base.installation,
        options: scenario.options,
        tune: &entrant.tune,
    });
    type DetectionHandle = Option<std::rc::Rc<std::cell::Cell<Option<f64>>>>;
    let (controller, detection_handle): (Box<dyn FlightController>, DetectionHandle) = match entrant
        .wrapper
    {
        Wrapper::None => (law, None),
        Wrapper::Guard => (Box::new(SensorGuardController::new(law)), None),
        Wrapper::Reversal => {
            let detector = ReversalDetectorController::new(law);
            let handle = detector.detection_handle();
            (Box::new(detector), Some(handle))
        }
        Wrapper::GuardReversal
        | Wrapper::GuardReversalProbe
        | Wrapper::GuardReversalShort
        | Wrapper::GuardAirspeedModelReversalShort
        | Wrapper::GuardV2AirspeedModelReversalShort
        | Wrapper::GuardNoiseAirspeedModelReversalShort
        | Wrapper::GuardNoiseSlopeAirspeedModelReversalShort
        | Wrapper::GuardNoiseDeadReckoning28
        | Wrapper::GuardNoiseDeadReckoning20
        | Wrapper::GuardNoiseDeadReckoning36
        | Wrapper::GuardNoiseDrHold0
        | Wrapper::GuardNoiseDrHoldFlare3
        | Wrapper::GuardNoiseDrHoldFlare6
        | Wrapper::GuardNoiseDrFixed0
        | Wrapper::GuardNoiseDrFixedNeg2
        | Wrapper::GuardNoiseDrFixedPos2
        | Wrapper::GuardNoiseDrFixed0Flare3
        | Wrapper::GuardNoiseDrFixedPos1
        | Wrapper::GuardNoiseDrFixedPos3
        | Wrapper::GuardNoiseDrFixedPos4
        | Wrapper::GuardNoiseDrFixedPos2Flare3
        | Wrapper::GuardNoiseDrFixedPos3Delay
        | Wrapper::GuardNoiseDrFixedPos3Delay01
        | Wrapper::GuardNoiseDrFixedPos3Delay01Slope
        | Wrapper::GuardNoiseDrFixedPos3Delay02
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetThr15
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetThr20
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr15
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetTicks30
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr05
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr10
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar2
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Corr05
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag005
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag03
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02Probe
        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe6 => {
            // Detector outside, guard inside: the detector
            // regresses on the raw pitch rate. The guard's
            // jump-limited pitch rate distorts the pitch
            // acceleration the regression needs (measured:
            // guard-outside order lost every autopilot
            // true detection). IMU-fault false signatures
            // are instead priced by the detector's
            // correlation and window gates.
            let model_airspeed = matches!(
                entrant.wrapper,
                Wrapper::GuardAirspeedModelReversalShort
                    | Wrapper::GuardV2AirspeedModelReversalShort
                    | Wrapper::GuardNoiseAirspeedModelReversalShort
                    | Wrapper::GuardNoiseSlopeAirspeedModelReversalShort
                    | Wrapper::GuardNoiseDeadReckoning28
                    | Wrapper::GuardNoiseDeadReckoning20
                    | Wrapper::GuardNoiseDeadReckoning36
                    | Wrapper::GuardNoiseDrHold0
                    | Wrapper::GuardNoiseDrHoldFlare3
                    | Wrapper::GuardNoiseDrHoldFlare6
                    | Wrapper::GuardNoiseDrFixed0
                    | Wrapper::GuardNoiseDrFixedNeg2
                    | Wrapper::GuardNoiseDrFixedPos2
                    | Wrapper::GuardNoiseDrFixed0Flare3
                    | Wrapper::GuardNoiseDrFixedPos1
                    | Wrapper::GuardNoiseDrFixedPos3
                    | Wrapper::GuardNoiseDrFixedPos4
                    | Wrapper::GuardNoiseDrFixedPos2Flare3
                    | Wrapper::GuardNoiseDrFixedPos3Delay
                    | Wrapper::GuardNoiseDrFixedPos3Delay01
                    | Wrapper::GuardNoiseDrFixedPos3Delay01Slope
                    | Wrapper::GuardNoiseDrFixedPos3Delay02
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetThr15
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetThr20
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr15
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetTicks30
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr05
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr10
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar2
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Corr05
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag005
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag03
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02Probe
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe6
            );
            let window = if matches!(
                entrant.wrapper,
                Wrapper::GuardReversalShort
                    | Wrapper::GuardAirspeedModelReversalShort
                    | Wrapper::GuardV2AirspeedModelReversalShort
                    | Wrapper::GuardNoiseAirspeedModelReversalShort
                    | Wrapper::GuardNoiseSlopeAirspeedModelReversalShort
                    | Wrapper::GuardNoiseDeadReckoning28
                    | Wrapper::GuardNoiseDeadReckoning20
                    | Wrapper::GuardNoiseDeadReckoning36
                    | Wrapper::GuardNoiseDrHold0
                    | Wrapper::GuardNoiseDrHoldFlare3
                    | Wrapper::GuardNoiseDrHoldFlare6
                    | Wrapper::GuardNoiseDrFixed0
                    | Wrapper::GuardNoiseDrFixedNeg2
                    | Wrapper::GuardNoiseDrFixedPos2
                    | Wrapper::GuardNoiseDrFixed0Flare3
                    | Wrapper::GuardNoiseDrFixedPos1
                    | Wrapper::GuardNoiseDrFixedPos3
                    | Wrapper::GuardNoiseDrFixedPos4
                    | Wrapper::GuardNoiseDrFixedPos2Flare3
                    | Wrapper::GuardNoiseDrFixedPos3Delay
                    | Wrapper::GuardNoiseDrFixedPos3Delay01
                    | Wrapper::GuardNoiseDrFixedPos3Delay01Slope
                    | Wrapper::GuardNoiseDrFixedPos3Delay02
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetThr15
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetThr20
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr15
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetTicks30
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr05
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr10
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar2
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Corr05
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag005
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag03
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02Probe
                    | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe6
            ) {
                Some(1.5)
            } else {
                None
            };
            let guard: Box<dyn FlightController> =
                if entrant.wrapper == Wrapper::GuardV2AirspeedModelReversalShort {
                    Box::new(SensorGuardController::with_guard_v2(law, model_airspeed))
                } else if entrant.wrapper == Wrapper::GuardNoiseAirspeedModelReversalShort {
                    Box::new(SensorGuardController::with_guard_options(
                        law,
                        model_airspeed,
                        true,
                        false,
                    ))
                } else if matches!(
                    entrant.wrapper,
                    Wrapper::GuardNoiseDeadReckoning28
                        | Wrapper::GuardNoiseDeadReckoning20
                        | Wrapper::GuardNoiseDeadReckoning36
                        | Wrapper::GuardNoiseDrHold0
                        | Wrapper::GuardNoiseDrHoldFlare3
                        | Wrapper::GuardNoiseDrHoldFlare6
                        | Wrapper::GuardNoiseDrFixed0
                        | Wrapper::GuardNoiseDrFixedNeg2
                        | Wrapper::GuardNoiseDrFixedPos2
                        | Wrapper::GuardNoiseDrFixed0Flare3
                        | Wrapper::GuardNoiseDrFixedPos1
                        | Wrapper::GuardNoiseDrFixedPos3
                        | Wrapper::GuardNoiseDrFixedPos4
                        | Wrapper::GuardNoiseDrFixedPos2Flare3
                        | Wrapper::GuardNoiseDrFixedPos3Delay
                        | Wrapper::GuardNoiseDrFixedPos3Delay01
                        | Wrapper::GuardNoiseDrFixedPos3Delay01Slope
                        | Wrapper::GuardNoiseDrFixedPos3Delay02
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetThr15
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetThr20
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr15
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetTicks30
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr05
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr10
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar2
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Corr05
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag005
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag03
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02Probe
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe6
                ) {
                    let sink = match entrant.wrapper {
                        Wrapper::GuardNoiseDeadReckoning36 => 0.36,
                        Wrapper::GuardNoiseDeadReckoning28 => 0.28,
                        _ => 0.20,
                    };
                    let guard = if entrant.wrapper == Wrapper::GuardNoiseDrFixedPos3Delay01Slope {
                        SensorGuardController::with_guard_options2(
                            law,
                            model_airspeed,
                            true,
                            false,
                            true,
                        )
                    } else {
                        SensorGuardController::with_guard_options(law, model_airspeed, true, false)
                    }
                    .with_dead_reckoning(sink);
                    let guard = match entrant.wrapper {
                        Wrapper::GuardNoiseDrHold0 => guard.with_dr_hold(0.0),
                        Wrapper::GuardNoiseDrHoldFlare3 => guard.with_dr_hold(0.03),
                        Wrapper::GuardNoiseDrHoldFlare6 => guard.with_dr_hold(0.06),
                        Wrapper::GuardNoiseDrFixed0 => guard.with_dr_fixed(0.0, 0.0),
                        Wrapper::GuardNoiseDrFixedNeg2 => guard.with_dr_fixed(-0.02, 0.0),
                        Wrapper::GuardNoiseDrFixedPos2 => guard.with_dr_fixed(0.02, 0.0),
                        Wrapper::GuardNoiseDrFixed0Flare3 => guard.with_dr_fixed(0.0, 0.03),
                        Wrapper::GuardNoiseDrFixedPos1 => guard.with_dr_fixed(0.01, 0.0),
                        Wrapper::GuardNoiseDrFixedPos3 => guard.with_dr_fixed(0.03, 0.0),
                        Wrapper::GuardNoiseDrFixedPos4 => guard.with_dr_fixed(0.04, 0.0),
                        Wrapper::GuardNoiseDrFixedPos2Flare3 => guard.with_dr_fixed(0.02, 0.03),
                        Wrapper::GuardNoiseDrFixedPos3Delay => {
                            guard.with_dr_fixed(0.03, 0.0).with_dr_delay(0.5)
                        }
                        Wrapper::GuardNoiseDrFixedPos3Delay01
                        | Wrapper::GuardNoiseDrFixedPos3Delay01Slope
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetThr15
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetThr20
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr15
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetTicks30
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr05
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr10
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar2
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Corr05
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag005
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag03
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02Probe
                        | Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe6 => {
                            guard.with_dr_fixed(0.03, 0.0).with_dr_delay(0.1)
                        }
                        Wrapper::GuardNoiseDrFixedPos3Delay02 => {
                            guard.with_dr_fixed(0.03, 0.0).with_dr_delay(0.2)
                        }
                        _ => guard,
                    };
                    Box::new(guard)
                } else if entrant.wrapper == Wrapper::GuardNoiseSlopeAirspeedModelReversalShort {
                    Box::new(SensorGuardController::with_guard_options2(
                        law,
                        model_airspeed,
                        true,
                        false,
                        true,
                    ))
                } else {
                    Box::new(SensorGuardController::with_model_substitute(
                        law,
                        model_airspeed,
                    ))
                };
            let detector_params = match entrant.wrapper {
                Wrapper::GuardNoiseDrFixedPos3Delay01DetThr15 => DetectorParams {
                    early_threshold: 1.5,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetThr20 => DetectorParams {
                    early_threshold: 2.0,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr15 => DetectorParams {
                    early_correlation: 0.15,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetTicks30 => DetectorParams {
                    signature_ticks: 30,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4 => DetectorParams {
                    min_demand_variance: 4.0e-4,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr05 => DetectorParams {
                    early_correlation: 0.05,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetCorr10 => DetectorParams {
                    early_correlation: 0.10,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15 => DetectorParams {
                    early_threshold: 1.5,
                    min_demand_variance: 4.0e-4,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar2 => DetectorParams {
                    min_demand_variance: 2.0e-4,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Corr05 => DetectorParams {
                    early_correlation: 0.05,
                    min_demand_variance: 4.0e-4,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag005 => DetectorParams {
                    early_threshold: 1.5,
                    min_demand_variance: 4.0e-4,
                    q_dot_lag_s: 0.05,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01 => DetectorParams {
                    early_threshold: 1.5,
                    min_demand_variance: 4.0e-4,
                    q_dot_lag_s: 0.1,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02 => DetectorParams {
                    early_threshold: 1.5,
                    min_demand_variance: 4.0e-4,
                    q_dot_lag_s: 0.2,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag03 => DetectorParams {
                    early_threshold: 1.5,
                    min_demand_variance: 4.0e-4,
                    q_dot_lag_s: 0.3,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe => DetectorParams {
                    early_threshold: 1.5,
                    min_demand_variance: 4.0e-4,
                    q_dot_lag_s: 0.1,
                    probe_amplitude_rad: 0.03,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag02Probe => DetectorParams {
                    early_threshold: 1.5,
                    min_demand_variance: 4.0e-4,
                    q_dot_lag_s: 0.2,
                    probe_amplitude_rad: 0.03,
                    ..DetectorParams::default()
                },
                Wrapper::GuardNoiseDrFixedPos3Delay01DetVar4Thr15Lag01Probe6 => DetectorParams {
                    early_threshold: 1.5,
                    min_demand_variance: 4.0e-4,
                    q_dot_lag_s: 0.1,
                    probe_amplitude_rad: 0.06,
                    ..DetectorParams::default()
                },
                _ => DetectorParams::default(),
            };
            let detector = ReversalDetectorController::with_probe_window(
                guard,
                entrant.wrapper == Wrapper::GuardReversalProbe,
                window,
            )
            .with_params(detector_params);
            let handle = detector.detection_handle();
            (Box::new(detector), Some(handle))
        }
    };
    // Launch-condition axes move the actual exit and
    // headwind; the controller above was built around the
    // nominal EXIT, so the offset is unknown to it.
    let exit = ExitState {
        airspeed_mps: EXIT.airspeed_mps + fault.exit_airspeed_delta_mps,
        altitude_m: EXIT.altitude_m + fault.exit_altitude_delta_m,
        pitch_rad: fault.exit_pitch_rad,
        pitch_rate_rad_s: fault.exit_pitch_rate_rad_s,
        heading_rad: fault.exit_heading_rad,
    };
    let result = run_flight(RunSpec {
        division: Division::new(entrant.mask, ObservationPlan::realistic_sensors()),
        controller,
        exit,
        headwind_mps: HEADWIND_MPS + fault.headwind_delta_mps,
        launch_heading_rad: 0.0,
        target_speed_mps: TARGET_SPEED_MPS,
        fixed_pilot_position_m: None,
        conditions: config,
        record_samples: false,
        stop_distance_m: Some(255.0),
        initial_elevator_rad: 0.0,
        deck_run: None,
    });
    match result {
        Ok(run_result) => {
            let distance_m = run_result.final_distance_m;
            Trial {
                controller: entrant.name,
                axis,
                level,
                level_label: level_label.to_string(),
                run,
                seed,
                distance_m: if distance_m.is_finite() {
                    distance_m
                } else {
                    0.0
                },
                termination: run_result.termination.label(),
                cell_max_abs_wind_mps: run_result.fault_exposure.cell_max_abs_wind_mps,
                cell_integral_abs_wind_m: run_result.fault_exposure.cell_integral_abs_wind_m,
                nonfinite_command_ticks: run_result.fault_exposure.nonfinite_command_ticks,
                detection_time_s: detection_handle.and_then(|handle| handle.get()),
            }
        }
        Err(_) => Trial {
            controller: entrant.name,
            axis,
            level,
            level_label: level_label.to_string(),
            run,
            seed,
            distance_m: 0.0,
            termination: "error",
            cell_max_abs_wind_mps: 0.0,
            cell_integral_abs_wind_m: 0.0,
            nonfinite_command_ticks: 0,
            detection_time_s: detection_handle.and_then(|handle| handle.get()),
        },
    }
}

/// One work unit: a run range of one (controller, axis,
/// level) cell. Individual trials are the parallel tasks
/// (dynamic queue), so a worker never waits on a whole
/// cell of long flights while others idle.
#[derive(Clone, Copy)]
struct Unit {
    controller: usize,
    axis: usize,
    level: usize,
    run_start: usize,
    run_end: usize,
}

fn run_units(
    entrants: &[Entrant],
    axes: &[Axis],
    units: &[Unit],
    draws: &[Vec<f64>],
    seed_base: u64,
) -> Vec<Trial> {
    // Flatten to single-trial tasks and pull them from a
    // shared atomic queue: flight length varies by an order
    // of magnitude between cells (a reversed elevator
    // crashes in 2 s, a passing flight flies 30 s), so
    // static assignment strands workers at every round
    // barrier. Dynamic pulling is the main parallel
    // efficiency lever under a contended CPU quota.
    let tasks: Vec<(Unit, usize)> = units
        .iter()
        .flat_map(|unit| (unit.run_start..unit.run_end).map(move |run| (*unit, run)))
        .collect();
    let workers = std::thread::available_parallelism()
        .map_or(1, |count| count.get())
        .min(4)
        .min(tasks.len().max(1));
    let run_task = |unit: &Unit, run: usize| -> Trial {
        let entrant = &entrants[unit.controller];
        // Axis index `axes.len()` is the no-fault baseline.
        let (axis_name, level_label, fault) = if unit.axis >= axes.len() {
            ("none", "baseline".to_string(), FaultSpec::NONE)
        } else {
            let axis = &axes[unit.axis];
            let level = &axis.levels[unit.level - 1];
            (axis.name, level.label.clone(), level.fault)
        };
        fly_trial(
            entrant,
            axis_name,
            unit.level,
            &level_label,
            run,
            seed_base + run as u64,
            &draws[run],
            fault,
        )
    };
    if workers <= 1 {
        return tasks
            .iter()
            .map(|(unit, run)| run_task(unit, *run))
            .collect();
    }
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|scope| {
        let handles: Vec<_> = (0..workers)
            .map(|_| {
                scope.spawn(|| {
                    let mut mine = Vec::new();
                    loop {
                        let index = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        if index >= tasks.len() {
                            break;
                        }
                        let (unit, run) = &tasks[index];
                        mine.push(run_task(unit, *run));
                    }
                    mine
                })
            })
            .collect();
        handles
            .into_iter()
            .flat_map(|handle| handle.join().expect("survival worker"))
            .collect()
    })
}

/// Adaptive trial allocation for one round of cells: fly a
/// screening half of the runs first, then spend the
/// remaining runs only on cells whose screening result is
/// mixed (neither all-pass nor all-fail). Clearly passing
/// and clearly failing cells keep the screening count;
/// transition cells, where L90/L50 are decided, get the
/// full count. This is a screening estimator: a cell with
/// true pass rate 95% screens all-pass about 77% of the
/// time at 5 screening runs and is credited at that count,
/// so L90 from an adaptive run is optimistic by up to one
/// level against a full-count run. Confirmation runs
/// (`--survival-runs 20` and up) shrink the bias; the
/// per-cell n is recorded in the summary either way.
fn run_cells_adaptive(
    entrants: &[Entrant],
    axes: &[Axis],
    cells: &[(usize, usize, usize)],
    draws: &[Vec<f64>],
    seed_base: u64,
) -> Vec<Trial> {
    let runs = draws.len();
    let screen = (runs * 2 / 5).max(3).min(runs);
    let screen_units: Vec<Unit> = cells
        .iter()
        .map(|&(controller, axis, level)| Unit {
            controller,
            axis,
            level,
            run_start: 0,
            run_end: screen,
        })
        .collect();
    let mut trials = run_units(entrants, axes, &screen_units, draws, seed_base);
    if screen < runs {
        let mut counts: HashMap<(&'static str, &'static str, usize), (usize, usize)> =
            HashMap::new();
        for trial in &trials {
            let entry = counts
                .entry((trial.controller, trial.axis, trial.level))
                .or_default();
            entry.0 += 1;
            if trial.passed() {
                entry.1 += 1;
            }
        }
        let confirm_units: Vec<Unit> = cells
            .iter()
            .filter(|&&(controller, axis, level)| {
                let axis_name = if axis >= axes.len() {
                    "none"
                } else {
                    axes[axis].name
                };
                counts
                    .get(&(entrants[controller].name, axis_name, level))
                    .is_some_and(|&(n, k)| k > 0 && k < n)
            })
            .map(|&(controller, axis, level)| Unit {
                controller,
                axis,
                level,
                run_start: screen,
                run_end: runs,
            })
            .collect();
        if !confirm_units.is_empty() {
            trials.extend(run_units(entrants, axes, &confirm_units, draws, seed_base));
        }
    }
    trials
}

/// Pass-rate summary of one cell.
struct CellSummary {
    controller: &'static str,
    axis: &'static str,
    level: usize,
    level_label: String,
    n: usize,
    k: usize,
    mean_m: f64,
    p10_m: f64,
    min_m: f64,
}

impl CellSummary {
    fn pass_rate(&self) -> f64 {
        self.k as f64 / self.n.max(1) as f64
    }
}

fn summarize(trials: &[Trial]) -> Vec<CellSummary> {
    let mut cells: HashMap<(&'static str, &'static str, usize), Vec<&Trial>> = HashMap::new();
    for trial in trials {
        cells
            .entry((trial.controller, trial.axis, trial.level))
            .or_default()
            .push(trial);
    }
    let mut summaries: Vec<CellSummary> = cells
        .into_values()
        .map(|cell| {
            let mut distances: Vec<f64> = cell.iter().map(|trial| trial.distance_m).collect();
            distances.sort_by(f64::total_cmp);
            let n = distances.len();
            CellSummary {
                controller: cell[0].controller,
                axis: cell[0].axis,
                level: cell[0].level,
                level_label: cell[0].level_label.clone(),
                n,
                k: cell.iter().filter(|trial| trial.passed()).count(),
                mean_m: distances.iter().sum::<f64>() / n as f64,
                p10_m: distances[((n - 1) as f64 * 0.10).round() as usize],
                min_m: distances[0],
            }
        })
        .collect();
    summaries.sort_by(|a, b| (a.controller, a.axis, a.level).cmp(&(b.controller, b.axis, b.level)));
    summaries
}

/// Highest level (0 = baseline only, -1 = baseline itself
/// below the threshold) whose pass rate meets `threshold`,
/// plus the linearly interpolated crossing level.
fn kpi_level(cells: &[&CellSummary], baseline_rate: f64, threshold: f64) -> (i64, f64) {
    let mut highest: i64 = if baseline_rate >= threshold { 0 } else { -1 };
    for cell in cells {
        // Contiguous from the first flown level: a pass
        // above a flown failure does not count (discrete
        // fault axes are not monotone in level). Unflown
        // levels below a passing probe count as passes by
        // the monotone-severity construction.
        if cell.pass_rate() >= threshold {
            highest = highest.max(cell.level as i64);
        } else {
            break;
        }
    }
    // Interpolated crossing: walk from the baseline through
    // the levels until the rate first drops below threshold.
    let mut previous_level = 0.0;
    let mut previous_rate = baseline_rate;
    let mut interpolated = highest as f64;
    for cell in cells {
        let rate = cell.pass_rate();
        if rate < threshold {
            if previous_rate > rate {
                let fraction = (previous_rate - threshold) / (previous_rate - rate);
                interpolated = previous_level + fraction * (cell.level as f64 - previous_level);
            } else {
                interpolated = previous_level;
            }
            break;
        }
        previous_level = cell.level as f64;
        previous_rate = rate;
        interpolated = cell.level as f64;
    }
    (highest, interpolated)
}

/// Axes whose severity is not monotone in level: discrete
/// fault kinds (freeze vs NaN), and the IMU bias ladders,
/// where a guarded controller rejects a large bias but
/// accepts an intermediate one (the guard acceptance
/// window), so a higher level can pass above a failing
/// one. These fly every level from level 1 with no early
/// termination; the KPI already counts contiguously.
fn is_discrete_axis(name: &str) -> bool {
    matches!(
        name,
        "pitot-fault"
            | "altimeter-fault"
            | "imu-fault"
            | "imu-gyro-bias"
            | "imu-attitude-bias"
            | "imu-attitude-bias-neg"
            | "elevator-stuck"
            | "composite-sensor"
            | "composite-reversed-noise"
            | "init-altitude-high"
    )
}

/// Runs the survival division matrix and writes
/// `survival-trials.csv`, `survival-summary.csv` and
/// `survival-kpi.csv` under `out_dir`.
pub(crate) fn run_survival250(
    runs: usize,
    set: SurvivalSet,
    seed_set: SeedSet,
    axis_filter: &[String],
    controller_filter: &[String],
    out_dir: &Path,
) -> Result<(), Box<dyn Error>> {
    let entrants: Vec<Entrant> = match set {
        SurvivalSet::Baseline => baseline_entrants(),
        SurvivalSet::Improved => improved_entrants(),
        SurvivalSet::All => {
            let mut all = baseline_entrants();
            all.extend(improved_entrants());
            all
        }
    };
    let entrants: Vec<Entrant> = entrants
        .into_iter()
        .filter(|entrant| {
            controller_filter.is_empty()
                || controller_filter.iter().any(|name| name == entrant.name)
        })
        .collect();
    if entrants.is_empty() {
        return Err(format!("no survival controller matches {controller_filter:?}").into());
    }
    let axes: Vec<Axis> = axes()
        .into_iter()
        .filter(|axis| axis_filter.is_empty() || axis_filter.iter().any(|name| name == axis.name))
        .collect();
    if axes.is_empty() {
        return Err(format!("no survival axis matches {axis_filter:?}").into());
    }
    let seed_base = seed_set.seed_base();
    let draws = error_draws(runs, seed_base, false);
    println!(
        "survival-250 division: {} controllers, {} fault axes, {} runs/cell, seed_set {}, seed_base {}, exit {:.1} m/s / {:.1} m, headwind {:.1} m/s, pass >= {:.0} m",
        entrants.len(),
        axes.len(),
        runs,
        seed_set.name(),
        seed_base,
        EXIT.airspeed_mps,
        EXIT.altitude_m,
        HEADWIND_MPS,
        PASS_DISTANCE_M
    );
    let mut trials: Vec<Trial> = Vec::new();
    // Baseline (no fault) once per controller, adaptively
    // allocated like every other cell.
    let baseline_cells: Vec<(usize, usize, usize)> = (0..entrants.len())
        .map(|controller| (controller, axes.len(), 0))
        .collect();
    trials.extend(run_cells_adaptive(
        &entrants,
        &axes,
        &baseline_cells,
        &draws,
        seed_base,
    ));
    // A controller whose no-fault baseline already fails
    // the 90% bar (hands-off) has L90 = -1 on every axis;
    // flying its full ladders only re-measures the baseline.
    // It flies level 1 of each axis, then stops.
    let baseline_pass: std::collections::HashMap<&'static str, f64> = {
        let mut counts: std::collections::HashMap<&'static str, (usize, usize)> =
            std::collections::HashMap::new();
        for trial in &trials {
            let entry = counts.entry(trial.controller).or_default();
            entry.0 += 1;
            if trial.passed() {
                entry.1 += 1;
            }
        }
        counts
            .into_iter()
            .map(|(name, (n, k))| (name, k as f64 / n.max(1) as f64))
            .collect()
    };
    // Level scheduling with probing and early termination.
    // Each pair probes level 3 first (levels 1-2 are mild
    // and almost every entrant passes them; flying every
    // level for every pair was the matrix cost). If the
    // probe falls below 90%, lower levels are filled in to
    // locate L90; upward levels fly while the last flown
    // level passes at least 50%. Severity is monotone in
    // level by construction (the discrete-gust H sweep is
    // the documented exception; its L90 reads in sweep
    // order from the probe).
    struct PairSchedule {
        queue: std::collections::VecDeque<usize>,
        up_next: Option<usize>,
        flown: Vec<bool>,
    }
    let mut schedules: Vec<Vec<PairSchedule>> = entrants
        .iter()
        .map(|entrant| {
            let weak_baseline = baseline_pass.get(entrant.name).copied().unwrap_or(1.0) < 0.90;
            axes.iter()
                .map(|axis| {
                    let max_level = axis.levels.len();
                    // Discrete fault axes are not monotone in
                    // level (freeze@8s vs freeze@0s vs NaN):
                    // probe scheduling would skip levels and
                    // the KPI could credit an unflown level.
                    // Fly them from level 1, all levels.
                    let discrete = is_discrete_axis(axis.name);
                    let probe = if weak_baseline || discrete {
                        1
                    } else {
                        max_level.min(3)
                    };
                    PairSchedule {
                        queue: [probe].into_iter().collect(),
                        up_next: (!weak_baseline && probe < max_level).then_some(probe + 1),
                        flown: vec![false; max_level + 1],
                    }
                })
                .collect()
        })
        .collect();
    loop {
        let mut cells: Vec<(usize, usize, usize)> = Vec::new();
        for (controller, pair_schedules) in schedules.iter_mut().enumerate() {
            for (axis, schedule) in pair_schedules.iter_mut().enumerate() {
                if let Some(level) = schedule.queue.pop_front() {
                    schedule.flown[level] = true;
                    cells.push((controller, axis, level));
                }
            }
        }
        if cells.is_empty() {
            break;
        }
        let round = run_cells_adaptive(&entrants, &axes, &cells, &draws, seed_base);
        let mut cell_counts: HashMap<(&'static str, &'static str, usize), (usize, usize)> =
            HashMap::new();
        for trial in &round {
            let entry = cell_counts
                .entry((trial.controller, trial.axis, trial.level))
                .or_default();
            entry.0 += 1;
            if trial.passed() {
                entry.1 += 1;
            }
        }
        for &(controller, axis, level) in &cells {
            let (n, k) = cell_counts
                .get(&(entrants[controller].name, axes[axis].name, level))
                .copied()
                .unwrap_or((0, 0));
            let rate = k as f64 / n.max(1) as f64;
            let schedule = &mut schedules[controller][axis];
            if rate < 0.90 && level > 1 && !schedule.flown[level - 1] {
                schedule.queue.push_back(level - 1);
            }
            if rate < 0.50 && !is_discrete_axis(axes[axis].name) {
                schedule.up_next = None;
            }
            if schedule.queue.is_empty()
                && let Some(next) = schedule.up_next
                && next <= axes[axis].levels.len()
                && !schedule.flown[next]
            {
                schedule.queue.push_back(next);
                schedule.up_next = Some(next + 1);
            }
        }
        trials.extend(round);
        println!("round done ({} trials so far)", trials.len());
    }

    let summaries = summarize(&trials);
    std::fs::create_dir_all(out_dir)?;
    // Per-trial record: distances and k/n are recoverable
    // for any threshold slicing.
    let mut trials_csv = String::from(
        "controller,axis,level,level_label,run,seed,distance_m,pass250,termination,cell_max_abs_wind_mps,cell_integral_abs_wind_m,nonfinite_command_ticks,detection_time_s\n",
    );
    let mut sorted_trials: Vec<&Trial> = trials.iter().collect();
    sorted_trials.sort_by(|a, b| {
        (a.controller, a.axis, a.level, a.run).cmp(&(b.controller, b.axis, b.level, b.run))
    });
    for trial in sorted_trials {
        trials_csv.push_str(&format!(
            "{},{},{},{},{},{},{:.2},{},{},{:.3},{:.3},{},{}\n",
            trial.controller,
            trial.axis,
            trial.level,
            trial.level_label,
            trial.run,
            trial.seed,
            trial.distance_m,
            u8::from(trial.passed()),
            trial.termination,
            trial.cell_max_abs_wind_mps,
            trial.cell_integral_abs_wind_m,
            trial.nonfinite_command_ticks,
            trial
                .detection_time_s
                .map_or(String::new(), |t| format!("{t:.2}"))
        ));
    }
    std::fs::write(out_dir.join("survival-trials.csv"), trials_csv)?;
    let mut summary_csv =
        String::from("controller,axis,level,level_label,n,k,pass_rate,mean_m,p10_m,min_m\n");
    for cell in &summaries {
        summary_csv.push_str(&format!(
            "{},{},{},{},{},{},{:.3},{:.1},{:.1},{:.1}\n",
            cell.controller,
            cell.axis,
            cell.level,
            cell.level_label,
            cell.n,
            cell.k,
            cell.pass_rate(),
            cell.mean_m,
            cell.p10_m,
            cell.min_m
        ));
    }
    std::fs::write(out_dir.join("survival-summary.csv"), summary_csv)?;
    // KPI table: L90 / L50 per controller and axis.
    let baseline_rate: HashMap<&'static str, f64> = summaries
        .iter()
        .filter(|cell| cell.axis == "none")
        .map(|cell| (cell.controller, cell.pass_rate()))
        .collect();
    let mut kpi_csv =
        String::from("controller,axis,l90,l50,l90_interp,l50_interp,baseline_pass_rate\n");
    println!("\nL90 matrix (highest level with P(>=250m) >= 90%; 0 = baseline only):");
    let axis_names: Vec<&str> = axes.iter().map(|axis| axis.name).collect();
    println!("{:<38} {}", "controller", axis_names.join(" "));
    for entrant in &entrants {
        let base_rate = baseline_rate.get(entrant.name).copied().unwrap_or(0.0);
        let mut row = format!("{:<38}", entrant.name);
        for axis in &axes {
            let cells: Vec<&CellSummary> = summaries
                .iter()
                .filter(|cell| cell.controller == entrant.name && cell.axis == axis.name)
                .collect();
            let (l90, l90_interp) = kpi_level(&cells, base_rate, 0.90);
            let (l50, l50_interp) = kpi_level(&cells, base_rate, 0.50);
            kpi_csv.push_str(&format!(
                "{},{},{},{},{:.2},{:.2},{:.3}\n",
                entrant.name, axis.name, l90, l50, l90_interp, l50_interp, base_rate
            ));
            row.push_str(&format!(" {l90:>2}"));
        }
        println!("{row}  (baseline {:.0}%)", base_rate * 100.0);
    }
    std::fs::write(out_dir.join("survival-kpi.csv"), kpi_csv)?;
    println!(
        "{}",
        provenance(
            None,
            Some(format!(
                "seed_set {}, seed_base {seed_base} (run seeds seed_base + run index)",
                seed_set.name()
            ))
        )
    );
    println!(
        "wrote {}, {} and {}",
        out_dir.join("survival-trials.csv").display(),
        out_dir.join("survival-summary.csv").display(),
        out_dir.join("survival-kpi.csv").display()
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axes_have_rising_levels_and_unique_names() {
        let axes = axes();
        assert!(axes.len() >= 15);
        let mut names: Vec<&str> = axes.iter().map(|axis| axis.name).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), axes.len());
        for axis in &axes {
            assert!(!axis.levels.is_empty(), "{}", axis.name);
        }
        // Stage 24: reversed wiring plus added noise on
        // every channel, on the sensor-noise ladder.
        let axis = axes
            .iter()
            .find(|axis| axis.name == "composite-reversed-noise")
            .expect("composite-reversed-noise axis");
        assert!(is_discrete_axis(axis.name));
        assert_eq!(axis.levels.len(), 5);
        for (level, scale) in axis.levels.iter().zip([3.0, 10.0, 30.0, 100.0, 300.0]) {
            assert_eq!(level.fault.actuator, Some(ActuatorFault::reversed()));
            let noise: Vec<&SensorFault> = level.fault.sensor.iter().flatten().collect();
            assert_eq!(noise.len(), 3);
            assert!(
                noise
                    .iter()
                    .all(|fault| fault.kind == SensorFaultKind::AddedNoise
                        && fault.magnitude == scale)
            );
        }
    }

    #[test]
    fn airframe_axes_carry_plant_side_offsets_only() {
        // Stage 26: design-vs-as-built mismatch. Every
        // airframe level must move the plant parameters and
        // nothing else (no sensor/actuator fault), and the
        // neutral fault must stay neutral so established
        // results reproduce.
        assert_eq!(FaultSpec::NONE.airframe, AircraftVariations::default());
        let axes = axes();
        for name in [
            "inertia-low",
            "inertia-high",
            "tail-effectiveness-low",
            "tail-effectiveness-high",
            "mass-heavy",
            "mass-light",
            "lift-low",
            "drag-high",
            "pitch-moment-weak",
            "tail-incidence-pos",
            "tail-incidence-neg",
            "composite-airframe",
        ] {
            let axis = axes.iter().find(|axis| axis.name == name).expect(name);
            for level in &axis.levels {
                assert_ne!(level.fault.airframe, AircraftVariations::default());
                assert!(level.fault.sensor.iter().all(Option::is_none));
                assert!(level.fault.actuator.is_none());
            }
        }
        // Composition: scales multiply, deltas add, neutral
        // offset is the identity.
        let mut drawn = AircraftVariations {
            pitch_inertia_scale: 1.1,
            airframe_mass_delta_kg: 2.0,
            ..AircraftVariations::default()
        };
        let before = drawn;
        drawn.apply_offset(&AircraftVariations::default());
        assert_eq!(drawn, before);
        drawn.apply_offset(&AircraftVariations {
            pitch_inertia_scale: 0.5,
            airframe_mass_delta_kg: 5.0,
            ..AircraftVariations::default()
        });
        assert!((drawn.pitch_inertia_scale - 0.55).abs() < 1e-12);
        assert!((drawn.airframe_mass_delta_kg - 7.0).abs() < 1e-12);
    }

    #[test]
    fn kpi_level_reads_the_transition_band() {
        let cell = |level: usize, k: usize| CellSummary {
            controller: "c",
            axis: "a",
            level,
            level_label: String::new(),
            n: 60,
            k,
            mean_m: 0.0,
            p10_m: 0.0,
            min_m: 0.0,
        };
        let cells = [cell(1, 60), cell(2, 57), cell(3, 40), cell(4, 20)];
        let refs: Vec<&CellSummary> = cells.iter().collect();
        let (l90, _) = kpi_level(&refs, 1.0, 0.90);
        let (l50, l50_interp) = kpi_level(&refs, 1.0, 0.50);
        assert_eq!(l90, 2);
        assert_eq!(l50, 3);
        assert!(l50_interp > 3.0 && l50_interp < 4.0);
        // Baseline below threshold: -1.
        let (l90, _) = kpi_level(&refs, 0.8, 0.90);
        assert_eq!(l90, 2, "levels above baseline still count");
        let empty: Vec<&CellSummary> = Vec::new();
        assert_eq!(kpi_level(&empty, 0.8, 0.90).0, -1);
        assert_eq!(kpi_level(&empty, 1.0, 0.90).0, 0);
    }
}

//! Controller factory: the one place that knows the catalogue of
//! control laws, their names, their home division mask, and how
//! a scenario preset (ideal / stage 1-3 / single error channel)
//! maps to controller configuration — estimator choice, sampled
//! update period, alpha-free form, gain scale, flare-speed
//! override, guard-release switch. Those are controller presets,
//! not plant conditions and not division properties: the
//! division constrains only the observation spec and the
//! actuator mask, and the runner receives the finished
//! controller as a `Box<dyn FlightController>`.

use crate::aircraft::{
    CONTACT_ALTITUDE_M, PILOT_TRAVEL_LIMIT_M, STALL_ALPHA_RAD, nominal_trim_at, nominal_try_trim_at,
};
use crate::control::estimator::{DirectController, EstimatingController, EstimatorKind};
use crate::control::laws::autopilot::{AutopilotParams, ElevatorAutopilot};
use crate::control::laws::human::{HumanCgController, HumanParams};
use crate::control::laws::human_damper::{DamperParams, HumanCgDamperController};
use crate::control::laws::legacy_pi::LegacyPiController;
use crate::control::laws::separated::{CombinedSeparatedController, SeparatedParams};
use crate::control::laws::state_feedback::{AutoController, Gains, StateFeedbackRevision};
use crate::control::laws::{
    NoOpLaw, combined_allocated_controller, elevator_allocated_controller, ideal_tuned_controller,
};
use crate::control::{
    AirframeLimits, ControlLaw, FlightController, NominalAircraftInfo, TrimPoint,
};
use crate::division::{ActuatorMask, ObservationPlan, ObservationSpec};
use crate::sim::ExitState;
use crate::sim::sensor::SensorInstallation;

/// Which control law flies. Names are the `--controller` values;
/// every law may fly under any division mask (the mask, not the
/// law, decides what moves), but each has a home mask used when
/// the command line does not name a division.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControllerKind {
    /// State-feedback distance-strategy law at one revision
    /// (sf-v1..sf-v5 and the rejected alternatives), speed by CG
    /// with an elevator attitude-hold demand.
    StateFeedback(StateFeedbackRevision),
    /// Previous PI speed hold, preserved for same-model
    /// comparison (387.4 m from the Ryukai exit under the CG-only
    /// mask, against 490.7 m for sf-v5).
    LegacyPi,
    /// The current state-feedback law allocated entirely to the
    /// elevator (pilot position assumed fixed at the exit trim).
    ElevatorOnly,
    /// The current state-feedback law split by frequency between
    /// CG (trim/proportional) and elevator (damping).
    Combined,
    /// Cascade elevator autopilot for the real aircraft: outer
    /// speed/flare loop to a low-passed pitch command, inner
    /// attitude/rate damper, low-bandwidth trim integral,
    /// speed-floor stall protection. Designed for estimator
    /// delay; defaults to the vertical-fusion estimator.
    ElevatorAutopilot,
    /// Autopilot with command slew 0.10 rad/s (activity-
    /// suppression variant, preserved by name).
    ElevatorAutopilotSlew010,
    /// Autopilot with command slew 0.15 rad/s.
    ElevatorAutopilotSlew015,
    /// Slew015 with cruise speed 8.5 m/s: distance-division
    /// mean-leaning variant (mean up on all seed sets, p10
    /// and stall worse on validation/test).
    ElevatorAutopilotSlew015Cruise85,
    /// Slew015 with the turb-family guard pack (guard floor
    /// cap 0.03 rad, guard pitch floor -0.14 rad), pitch-rate
    /// gain 0.35, sink gain 0.24, MacCready gain 2.0 and
    /// cruise 8.7 m/s: distance-division transplant of the
    /// 250 m division elements (mean and p10 up on all seed
    /// sets against cruise85, stall exceedance up).
    ElevatorAutopilotSlew015GuardKqCruise87,
    /// Guard pack + pitch-rate gain 0.35 + cruise 8.5 m/s:
    /// the quieter transplant (travel about 35 deg against
    /// about 50 deg for the cruise87 form, mean slightly
    /// lower).
    ElevatorAutopilotSlew015GuardKqCruise85,
    /// Distance lineage chasing turb181 without the FDI
    /// wrapper: cruise speed 8.7 m/s with command slew
    /// tightened to 0.09 rad/s. Stage2 custom exit beats
    /// turb181 on distance, travel and HF; training MC60
    /// mean/p10/travel also lead (see docs/controllers.md).
    ElevatorAutopilotCruise87Slew009,
    /// cruise87-slew009 plus the turb199 flare package
    /// (ksink 0.12, monotone flare schedule, flare pitch
    /// command tau 0.6 s) and pitch-rate gain 0.45: the
    /// all-panel vibration form (stage 32). Altitude,
    /// airspeed, pitch, alpha, sink and elevator band RMS
    /// are jointly minimised; see docs/controllers.md.
    ElevatorAutopilotCruise87Slew009Flare,
    /// Stage-32 all-panel form with the low-frequency
    /// (phugoid-band) damping restored (stage 33): pitch
    /// gain 0.80, speed-derivative gain 0.01, flare pitch
    /// command tau 0.5 s. The stage-32 form cut the
    /// above-0.5 Hz band to about a quarter of turb170 but
    /// left the 0.05-0.5 Hz band larger than
    /// cruise87-slew009 in the stage2 flare; this form
    /// brings both bands down together at a small travel
    /// and HF price. See docs/controllers.md.
    ElevatorAutopilotCruise87Slew009Flare05Kt08Kdv001,
    /// Autopilot (slew 0.10) plus energy-height-rate outer
    /// loop term (`ap-energy-k`).
    ElevatorEnergy,
    /// Autopilot (slew 0.10) with exponential-decay inner-loop
    /// reference tracking, lambda 0.6 /s, no command-rate
    /// feedforward: the quiet variant (travel and HF down
    /// about 30% / 20%, mean down about 5-8 m).
    ElevatorAutopilotExp06,
    /// exp06 with flare-band lambda raised to 0.75 /s:
    /// stall back to the slew010 level, travel still about
    /// 20% below it (mean-leaning quiet variant).
    ElevatorAutopilotExp06Flare075,
    /// exp06 with alpha guard threshold 0.110 rad:
    /// most of the 0.105 stall benefit without its test
    /// p10 loss (stall-leaning quiet variant).
    ElevatorAutopilotExp06G0110,
    /// exp06-g0110 with command slew 0.08 rad/s: travel
    /// and HF down about 17% / 6% at equal p10 and stall
    /// (quiet variant, stage 24).
    ElevatorAutopilotExp06G0110Slew008,
    /// exp06-g0110-slew008 with cruise 8.7 m/s and the
    /// turb-lineage protection transplant (excursion-
    /// relaxed slew, speed-floor gain, capped/fading
    /// alpha-guard floor, launch nose-down stiffening):
    /// the quiet lineage's stage-26 rival to turb181.
    /// Cruise 8.7 damps the phugoid the 9.35 m/s default
    /// cruise leaves (airspeed std 0.46 -> 0.11 m/s
    /// ideal); stage2 distance matches turb181 at about
    /// 29% of its elevator travel.
    ElevatorAutopilotExp06G0110Slew008Cruise87,
    /// slew008 plus the turb guard-floor cap tightened
    /// (floor cap 0.02 rad, pitch floor -0.18 rad):
    /// travel and HF down a further about 8% / 8% at
    /// equal or higher mean (quiet variant, stage 25).
    ElevatorAutopilotExp06G0110Slew008Guard02,
    /// exp06 with command slew 0.08 rad/s and alpha guard
    /// threshold 0.1125 rad (stage-24 quiet variant:
    /// elevator travel about 18% below exp06-g0110 at equal
    /// mean and slightly better p10 in all three seed sets,
    /// validation stall 5/60 against 3/60).
    ElevatorAutopilotExp06Slew008G01125,
    /// Autopilot (slew 0.10) with trim disturbance observer:
    /// disturbance estimate clamp 0.14 rad (against the
    /// established 0.04 trim-integral clamp) and slew
    /// relaxation toward 0.35 rad/s as the estimate grows.
    /// For unknown composite-CG offset: record attempts with
    /// the CG position not known exactly.
    ElevatorAutopilotDob,
    /// Elevator-allocated state-feedback law with
    /// elevator-specific tuned gains: the ideal-observation
    /// theoretical-ceiling baseline.
    ElevatorIdealTuned,
    /// sf-v5 flown through a human pilot model (reaction delay,
    /// decision refresh, perception quantization, stepped
    /// movement).
    CgHuman,
    /// Human-constrained CG law retuned for the delay: the inner
    /// state-feedback gains are scaled down and a position
    /// deadband is added, so the pilot model no longer excites
    /// pilot-induced oscillation the way sf-v5 direct does.
    CgHumanTuned,
    /// Fully separated combined law: CG trim/speed, elevator
    /// high-pass pitch-rate damper plus stall guard, no steady
    /// elevator trim.
    CombinedSeparated,
    /// Human-constrained CG law (tuned) plus an automatic
    /// elevator pitch-rate damper `delta_e = Kq * q`
    /// (`--tune damper-kq`, `--tune damper-hp-tau` for the
    /// high-pass form, `--tune damper-backlash-deg` for the
    /// linkage-play compensation, `--tune damper-flare-alt` /
    /// `damper-flare-scale` for the altitude gain schedule).
    /// Home mask combined: CG by the pilot,
    /// elevator by the damper.
    CgHumanDamper,
    /// Human CG + damper, quiet cruise smoothing and a
    /// time-based flare ramp: cruise-only command lag
    /// (tau 0.3 s, released at 3.0 m), damper command slew
    /// 2 deg/s, and after the perceived altitude crosses
    /// the flare start the altitude fed to the inner law
    /// descends by time over 10 s to a 1.60 m floor, with
    /// the alpha-guard gain scaled x3. The ramp spreads
    /// the flare pull over human perception steps instead
    /// of the altitude schedule's 2-3 quantized steps;
    /// the raised floor keeps the resulting slow float
    /// off the stall break (docs/controllers.md).
    CgHumanDamperRamp10,
    /// Human CG + damper chasing the turb lineage: ramp10
    /// recipe plus turb transplants — cruise schedule
    /// 8.5 m/s, flare speed 7.5 m/s, human gain 0.25,
    /// alpha-guard x10, damper assist alpha gain 0.5
    /// (guard-capped) and attitude gain 0.05, vertical-
    /// fusion estimator (docs/controllers.md).
    CgHumanDamperChase,
    /// Ramp10 plus the turb-line cruise-speed transplant:
    /// inner schedule cruise 9.0 m/s (turb84 settled at
    /// 8.5 m/s; 8.5 here buys mean at 9/30 stall
    /// exceedance, 9.0 is the frontier) and the flare
    /// floor raised to 1.70 m, which halves the cruise
    /// transplant's stall exceedance. See
    /// docs/controllers.md.
    CgHumanDamperRamp10Cruise90,
    /// Scheduler pilot plus elevator damper: the pilot holds
    /// the cruise trim CG position fixed and steps once to the
    /// flare trim position at the flare trigger (no CG
    /// feedback, hence no pilot-induced CG oscillation);
    /// damping is the damper's alone.
    CgHumanDamperStep,
    /// No demand on any channel (the uncontrolled division).
    NoOp,
}

impl Default for ControllerKind {
    fn default() -> Self {
        Self::StateFeedback(StateFeedbackRevision::default())
    }
}

impl ControllerKind {
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "legacy-pi" => Some(Self::LegacyPi),
            "elevator-only" => Some(Self::ElevatorOnly),
            "cg-plus-elevator" => Some(Self::Combined),
            "elevator-autopilot" => Some(Self::ElevatorAutopilot),
            "elevator-autopilot-slew010" => Some(Self::ElevatorAutopilotSlew010),
            "elevator-autopilot-slew015" => Some(Self::ElevatorAutopilotSlew015),
            "elevator-autopilot-slew015-cruise85" => Some(Self::ElevatorAutopilotSlew015Cruise85),
            "elevator-autopilot-slew015-guardkq-cruise87" => {
                Some(Self::ElevatorAutopilotSlew015GuardKqCruise87)
            }
            "elevator-autopilot-slew015-guardkq-cruise85" => {
                Some(Self::ElevatorAutopilotSlew015GuardKqCruise85)
            }
            "elevator-autopilot-cruise87-slew009" => Some(Self::ElevatorAutopilotCruise87Slew009),
            "elevator-autopilot-cruise87-slew009-flare" => {
                Some(Self::ElevatorAutopilotCruise87Slew009Flare)
            }
            "elevator-autopilot-cruise87-slew009-flare05-kt08-kdv001" => {
                Some(Self::ElevatorAutopilotCruise87Slew009Flare05Kt08Kdv001)
            }
            "elevator-energy" => Some(Self::ElevatorEnergy),
            "elevator-autopilot-exp06" => Some(Self::ElevatorAutopilotExp06),
            "elevator-autopilot-exp06-flare075" => Some(Self::ElevatorAutopilotExp06Flare075),
            "elevator-autopilot-exp06-g0110" => Some(Self::ElevatorAutopilotExp06G0110),
            "elevator-autopilot-exp06-g0110-slew008" => {
                Some(Self::ElevatorAutopilotExp06G0110Slew008)
            }
            "elevator-autopilot-exp06-g0110-slew008-cruise87" => {
                Some(Self::ElevatorAutopilotExp06G0110Slew008Cruise87)
            }
            "elevator-autopilot-exp06-g0110-slew008-guard02" => {
                Some(Self::ElevatorAutopilotExp06G0110Slew008Guard02)
            }
            "elevator-autopilot-exp06-slew008-g01125" => {
                Some(Self::ElevatorAutopilotExp06Slew008G01125)
            }
            "elevator-autopilot-dob" => Some(Self::ElevatorAutopilotDob),
            "elevator-ideal-tuned" => Some(Self::ElevatorIdealTuned),
            "cg-human" => Some(Self::CgHuman),
            "cg-human-tuned" => Some(Self::CgHumanTuned),
            "combined-separated" => Some(Self::CombinedSeparated),
            "cg-human-damper" => Some(Self::CgHumanDamper),
            "cg-human-damper-ramp10" => Some(Self::CgHumanDamperRamp10),
            "cg-human-damper-chase" => Some(Self::CgHumanDamperChase),
            "cg-human-damper-ramp10-cruise90" => Some(Self::CgHumanDamperRamp10Cruise90),
            "cg-human-damper-step" => Some(Self::CgHumanDamperStep),
            "hands-off" | "noop" => Some(Self::NoOp),
            _ => StateFeedbackRevision::parse(value).map(Self::StateFeedback),
        }
    }

    /// The `--controller` command-line value naming this law.
    pub const fn name(self) -> &'static str {
        match self {
            Self::StateFeedback(revision) => revision.name(),
            Self::LegacyPi => "legacy-pi",
            Self::ElevatorOnly => "elevator-only",
            Self::Combined => "cg-plus-elevator",
            Self::ElevatorAutopilot => "elevator-autopilot",
            Self::ElevatorAutopilotSlew010 => "elevator-autopilot-slew010",
            Self::ElevatorAutopilotSlew015 => "elevator-autopilot-slew015",
            Self::ElevatorAutopilotSlew015Cruise85 => "elevator-autopilot-slew015-cruise85",
            Self::ElevatorAutopilotSlew015GuardKqCruise87 => {
                "elevator-autopilot-slew015-guardkq-cruise87"
            }
            Self::ElevatorAutopilotSlew015GuardKqCruise85 => {
                "elevator-autopilot-slew015-guardkq-cruise85"
            }
            Self::ElevatorAutopilotCruise87Slew009 => "elevator-autopilot-cruise87-slew009",
            Self::ElevatorAutopilotCruise87Slew009Flare => {
                "elevator-autopilot-cruise87-slew009-flare"
            }
            Self::ElevatorAutopilotCruise87Slew009Flare05Kt08Kdv001 => {
                "elevator-autopilot-cruise87-slew009-flare05-kt08-kdv001"
            }
            Self::ElevatorEnergy => "elevator-energy",
            Self::ElevatorAutopilotExp06 => "elevator-autopilot-exp06",
            Self::ElevatorAutopilotExp06Flare075 => "elevator-autopilot-exp06-flare075",
            Self::ElevatorAutopilotExp06G0110 => "elevator-autopilot-exp06-g0110",
            Self::ElevatorAutopilotExp06G0110Slew008 => "elevator-autopilot-exp06-g0110-slew008",
            Self::ElevatorAutopilotExp06G0110Slew008Cruise87 => {
                "elevator-autopilot-exp06-g0110-slew008-cruise87"
            }
            Self::ElevatorAutopilotExp06G0110Slew008Guard02 => {
                "elevator-autopilot-exp06-g0110-slew008-guard02"
            }
            Self::ElevatorAutopilotExp06Slew008G01125 => "elevator-autopilot-exp06-slew008-g01125",
            Self::ElevatorAutopilotDob => "elevator-autopilot-dob",
            Self::ElevatorIdealTuned => "elevator-ideal-tuned",
            Self::CgHuman => "cg-human",
            Self::CgHumanTuned => "cg-human-tuned",
            Self::CombinedSeparated => "combined-separated",
            Self::CgHumanDamper => "cg-human-damper",
            Self::CgHumanDamperRamp10 => "cg-human-damper-ramp10",
            Self::CgHumanDamperChase => "cg-human-damper-chase",
            Self::CgHumanDamperRamp10Cruise90 => "cg-human-damper-ramp10-cruise90",
            Self::CgHumanDamperStep => "cg-human-damper-step",
            Self::NoOp => "hands-off",
        }
    }

    /// The mask this law is normally flown under, used when the
    /// command line names no division. A default, not a
    /// restriction: `--division` overrides it for any law.
    pub const fn home_mask(self) -> ActuatorMask {
        match self {
            Self::StateFeedback(_) | Self::LegacyPi | Self::CgHuman | Self::CgHumanTuned => {
                ActuatorMask::CG_ONLY
            }
            Self::ElevatorOnly
            | Self::ElevatorAutopilot
            | Self::ElevatorAutopilotSlew010
            | Self::ElevatorAutopilotSlew015
            | Self::ElevatorAutopilotSlew015Cruise85
            | Self::ElevatorAutopilotSlew015GuardKqCruise87
            | Self::ElevatorAutopilotSlew015GuardKqCruise85
            | Self::ElevatorAutopilotCruise87Slew009
            | Self::ElevatorAutopilotCruise87Slew009Flare
            | Self::ElevatorAutopilotCruise87Slew009Flare05Kt08Kdv001
            | Self::ElevatorEnergy
            | Self::ElevatorAutopilotExp06
            | Self::ElevatorAutopilotExp06Flare075
            | Self::ElevatorAutopilotExp06G0110
            | Self::ElevatorAutopilotExp06G0110Slew008
            | Self::ElevatorAutopilotExp06G0110Slew008Cruise87
            | Self::ElevatorAutopilotExp06G0110Slew008Guard02
            | Self::ElevatorAutopilotExp06Slew008G01125
            | Self::ElevatorAutopilotDob
            | Self::ElevatorIdealTuned => ActuatorMask::ELEVATOR_ONLY,
            Self::Combined
            | Self::CombinedSeparated
            | Self::CgHumanDamper
            | Self::CgHumanDamperRamp10
            | Self::CgHumanDamperChase => ActuatorMask::COMBINED,
            Self::CgHumanDamperRamp10Cruise90 => ActuatorMask::COMBINED,
            Self::CgHumanDamperStep => ActuatorMask::COMBINED,
            Self::NoOp => ActuatorMask::UNCONTROLLED,
        }
    }

    /// The estimator this law's realistic-sensors preset uses
    /// when `--estimator` does not choose one. The cascade
    /// autopilot was tuned around the vertical-fusion estimator;
    /// the established laws keep the legacy complementary filter
    /// so their stage-2/3 numbers reproduce.
    const fn default_estimator(self) -> EstimatorKind {
        match self {
            Self::ElevatorAutopilot
            | Self::ElevatorAutopilotSlew010
            | Self::ElevatorAutopilotSlew015
            | Self::ElevatorAutopilotSlew015Cruise85
            | Self::ElevatorAutopilotSlew015GuardKqCruise87
            | Self::ElevatorAutopilotSlew015GuardKqCruise85
            | Self::ElevatorAutopilotCruise87Slew009
            | Self::ElevatorAutopilotCruise87Slew009Flare
            | Self::ElevatorAutopilotCruise87Slew009Flare05Kt08Kdv001
            | Self::ElevatorEnergy
            | Self::ElevatorAutopilotExp06
            | Self::ElevatorAutopilotExp06Flare075
            | Self::ElevatorAutopilotExp06G0110
            | Self::ElevatorAutopilotExp06G0110Slew008
            | Self::ElevatorAutopilotExp06G0110Slew008Cruise87
            | Self::ElevatorAutopilotExp06G0110Slew008Guard02
            | Self::ElevatorAutopilotExp06Slew008G01125
            | Self::ElevatorAutopilotDob
            | Self::CgHumanDamperChase => EstimatorKind::VerticalFusion,
            _ => EstimatorKind::Legacy,
        }
    }
}

/// Controller preset options: everything about how the controller
/// is configured for a scenario, separated from the plant
/// conditions (`RealWorldConfig`) and the division. The stage
/// presets in `main` fill these in; `--rw-gain-scale`,
/// `--rw-flare-speed`, `--rw-no-guard-release` and `--estimator`
/// override single fields.
#[derive(Clone, Copy, Debug)]
pub struct ControllerOptions {
    /// Estimator choice; `None` is the law's preset default.
    pub estimator_kind: Option<EstimatorKind>,
    /// Sampled law-update period (s); `None` updates every tick.
    /// The realistic preset is 0.02 s (50 Hz).
    pub sample_period_s: Option<f64>,
    /// Scale on the state-feedback damping gains and elevator
    /// equivalent gain (delay-robustness retune).
    pub gain_scale: f64,
    /// Flare commanded-speed override (m/s) for the
    /// state-feedback schedule; `None` keeps the schedule.
    pub flare_speed_override_mps: Option<f64>,
    /// Keep the sf-v4/v5 angle-of-attack guard release.
    pub alpha_guard_release: bool,
}

impl Default for ControllerOptions {
    fn default() -> Self {
        Self {
            estimator_kind: None,
            sample_period_s: None,
            gain_scale: 1.0,
            flare_speed_override_mps: None,
            alpha_guard_release: true,
        }
    }
}

impl ControllerOptions {
    /// The established realistic-sensors preset: 50 Hz sampled
    /// update. (Alpha estimation is not an option here: the
    /// observation plan forces it under realistic sensors.)
    /// Estimator choice stays with the law's default unless
    /// overridden.
    pub fn realistic() -> Self {
        Self {
            sample_period_s: Some(0.02),
            ..Self::default()
        }
    }
}

/// `--tune` keys the factory understands: state-feedback gain
/// scales (`sf-*`, also the ideal-tuned sweep axes), autopilot
/// (`ap-*`), human pilot model (`human-*`) and separated
/// combined (`sep-*`). Experiment overrides, applied last, on
/// top of the law's preset.
pub const TUNE_KEYS: &[&str] = &[
    "sf-eq-gain",
    "sf-prop-scale",
    "sf-deriv-scale",
    "sf-q-scale",
    "sf-pitch-scale",
    "sf-sink-scale",
    "sf-cruise-speed",
    "sf-flare-speed",
    "ap-kv",
    "ap-ksink",
    "ap-theta-tau",
    "ap-ktheta",
    "ap-kq",
    "ap-kff",
    "ap-ki",
    "ap-slew",
    "ap-flare-speed",
    "ap-sink-k",
    "ap-flare-start",
    "ap-guard-release",
    "ap-vfloor",
    "ap-vfloor-gain",
    "ap-kdv",
    "ap-flare-cmd-tau",
    "ap-ff-tau",
    "ap-flare-monotone",
    "ap-guard-threshold",
    "ap-cmd-tau",
    "ap-energy-k",
    "ap-energy-sink",
    "ap-flare-lead-s",
    "ap-exp-lambda",
    "ap-exp-ff",
    "ap-flare-vfloor",
    "ap-flare-vfloor-gain",
    "ap-guard-vcoord",
    "ap-exp-lambda-flare",
    "ap-exp-lambda-slow",
    "ap-dob-limit",
    "ap-dob-rate",
    "ap-dob-slew-max",
    "ap-slew-relax-max",
    "ap-guard-floor-cap",
    "ap-guard-pitch-floor",
    "ap-ktheta-launch",
    "ap-launch-fade-s",
    "ap-ktheta-nosedown",
    "ap-guard-pitch-floor-launch",
    "ap-ktheta-nosedown-launch",
    "ap-kq-launch",
    "ap-maccready-k",
    "ap-maccready-tau",
    "ap-maccready-cap",
    "ap-maccready-fade",
    "ap-capture-heading",
    "ap-theta-tau-flare",
    "ap-sink-tau",
    "ap-kq-lf",
    "ap-kq-lf-tau",
    "ap-flare-monotone-leak",
    "est-beta",
    "human-delay",
    "human-decision",
    "human-alt-step",
    "human-speed-step",
    "human-step",
    "human-rate",
    "human-deadband",
    "human-gain-scale",
    "human-flare-start",
    "human-flare-ramp",
    "human-flare-trigger",
    "human-flare-floor",
    "human-alpha-guard-scale",
    "human-command-tau",
    "human-command-release-alt",
    "human-step-mode",
    "human-step-cruise-offset",
    "human-step-flare-offset",
    "sep-kq",
    "sep-hp-tau",
    "sep-slew-deg-s",
    "sep-cmd-tau",
    "damper-kq",
    "damper-hp-tau",
    "damper-backlash-deg",
    "damper-flare-alt",
    "damper-flare-scale",
    "damper-cmd-deadband-deg",
    "damper-cmd-quant-deg",
    "damper-cmd-hold-s",
    "damper-cmd-slew-deg-s",
    "damper-exp-lambda",
    "damper-exp-band-deg-s",
    "damper-exp-robust",
    "damper-exp-hold-s",
    "damper-assist-speed-gain",
    "damper-assist-cruise",
    "damper-assist-flare-speed",
    "damper-assist-theta-gain",
    "damper-assist-theta-ref-deg",
    "damper-assist-alpha-gain",
    "damper-assist-alpha-threshold",
    "damper-assist-sink-gain",
    "damper-assist-sink-ref",
    "damper-assist-limit-deg",
];

/// Nominal aircraft knowledge for one scenario, assembled from
/// the design aircraft (never the variations-applied plant).
pub fn nominal_info(
    target_speed_mps: f64,
    exit: ExitState,
    launch_heading_rad: f64,
) -> NominalAircraftInfo {
    let trim = nominal_trim_at(target_speed_mps);
    let trim_table: Vec<TrimPoint> = [7.2, 7.6, 8.0, 8.6, 9.25, 10.0, 10.6, 11.2]
        .iter()
        .filter_map(|&speed| {
            nominal_try_trim_at(speed).map(|t| TrimPoint {
                speed_mps: speed,
                pilot_position_m: t.pilot_position_m(),
                pitch_rad: t.theta_rad(),
                alpha_rad: t.alpha_rad(),
            })
        })
        .collect();
    let initial_pilot_position_m = nominal_try_trim_at(exit.airspeed_mps)
        .map(|exit_trim| exit_trim.pilot_position_m())
        .filter(|position| (-PILOT_TRAVEL_LIMIT_M..=PILOT_TRAVEL_LIMIT_M).contains(position))
        .unwrap_or_else(|| trim.pilot_position_m());
    NominalAircraftInfo {
        trim_table,
        limits: AirframeLimits {
            contact_altitude_m: CONTACT_ALTITUDE_M,
            stall_alpha_rad: STALL_ALPHA_RAD,
            pilot_travel_limit_m: PILOT_TRAVEL_LIMIT_M,
        },
        target_trim: TrimPoint {
            speed_mps: target_speed_mps,
            pilot_position_m: trim.pilot_position_m(),
            pitch_rad: trim.theta_rad(),
            alpha_rad: trim.alpha_rad(),
        },
        initial_pilot_position_m,
        launch_heading_rad,
    }
}

/// Everything needed to assemble one controller.
pub struct BuildSpec<'a> {
    pub kind: ControllerKind,
    /// Commanded/trim reference speed (m/s).
    pub target_speed_mps: f64,
    /// Constant-speed form (no flare schedule, no wind
    /// correction): the trim run representing the game's
    /// built-in controller. `None` is the distance-strategy
    /// schedule cruising at target plus the cruise offset.
    pub constant_speed_mps: Option<f64>,
    pub exit: ExitState,
    /// Launch heading (rad) the law's heading hold targets;
    /// the scenario input, matching `RunSpec`.
    pub launch_heading_rad: f64,
    pub observation: ObservationPlan,
    /// Known sensor mounting points, for the estimator's
    /// datum-referral compensation.
    pub installation: SensorInstallation,
    pub options: ControllerOptions,
    pub tune: &'a [(String, f64)],
}

/// Assembles the controller for one flight: law + preset +
/// observation adapter. Fresh state every call, so Monte Carlo
/// runs each build their own.
pub fn build_controller(spec: &BuildSpec<'_>) -> Box<dyn FlightController> {
    let info = nominal_info(spec.target_speed_mps, spec.exit, spec.launch_heading_rad);
    let law = build_law(spec, &info);
    let fusion_beta = spec
        .tune
        .iter()
        .find(|(key, _)| key == "est-beta")
        .map_or(0.012, |(_, value)| *value);
    match spec.observation.spec() {
        ObservationSpec::RealisticSensors => Box::new(EstimatingController::with_fusion_beta(
            law,
            spec.options
                .estimator_kind
                .unwrap_or_else(|| spec.kind.default_estimator()),
            spec.options.sample_period_s.unwrap_or(0.02),
            fusion_beta,
            spec.observation.alpha_source(),
            spec.installation.pitot_frd_m,
            spec.installation.imu_frd_m,
        )),
        ObservationSpec::Ideal => match spec.options.sample_period_s {
            // Sampled law under true state (the delay and
            // alpha-source comparison channels).
            Some(period) => Box::new(EstimatingController::with_fusion_beta(
                law,
                spec.options
                    .estimator_kind
                    .unwrap_or_else(|| spec.kind.default_estimator()),
                period,
                fusion_beta,
                spec.observation.alpha_source(),
                spec.installation.pitot_frd_m,
                spec.installation.imu_frd_m,
            )),
            None => Box::new(DirectController::new(law, spec.observation.alpha_source())),
        },
    }
}

fn build_law(spec: &BuildSpec<'_>, info: &NominalAircraftInfo) -> Box<dyn ControlLaw> {
    let options = &spec.options;
    // State-feedback parameter set: revision first, then the
    // controller preset (alpha-free, gain scale, flare override,
    // guard release), then experiment tune overrides. Revision
    // application rebuilds schedule/feedback terms, so preset
    // adjustments must land after it, never underneath.
    let sf_gains = |revision: StateFeedbackRevision| {
        let mut gains = match spec.constant_speed_mps {
            Some(speed) => Gains::constant_speed(speed),
            None => revision.apply(
                Gains::default()
                    .with_cruise_speed(spec.target_speed_mps + Gains::CRUISE_OFFSET_MPS),
            ),
        };
        gains.feedback.alpha_source = spec.observation.alpha_source();
        gains.feedback.cg_derivative_m_per_mps2 *= options.gain_scale;
        gains.feedback.cg_pitch_rate_m_per_rad_s *= options.gain_scale;
        gains.feedback.sink_damping_m_per_mps *= options.gain_scale;
        gains.allocation.elevator_equivalent_gain_rad_per_m *= options.gain_scale;
        if let Some(flare) = options.flare_speed_override_mps {
            gains.schedule.flare_speed_mps = flare;
        }
        if !options.alpha_guard_release {
            gains.feedback.alpha_guard_release_band_m = 0.0;
        }
        gains
    };
    let tune_sf_gains = |mut gains: Gains| {
        for (key, value) in spec.tune {
            match key.as_str() {
                "sf-eq-gain" => gains.allocation.elevator_equivalent_gain_rad_per_m = *value,
                "sf-prop-scale" => gains.feedback.cg_proportional_m_per_mps *= value,
                "sf-deriv-scale" => gains.feedback.cg_derivative_m_per_mps2 *= value,
                "sf-q-scale" => gains.feedback.cg_pitch_rate_m_per_rad_s *= value,
                "sf-pitch-scale" => gains.feedback.cg_pitch_m_per_rad *= value,
                "sf-sink-scale" => gains.feedback.sink_damping_m_per_mps *= value,
                "sf-cruise-speed" => gains.schedule.cruise_speed_mps = *value,
                "sf-flare-speed" => gains.schedule.flare_speed_mps = *value,
                _ => {}
            }
        }
        gains
    };
    let current = StateFeedbackRevision::default();
    match spec.kind {
        ControllerKind::StateFeedback(revision) => Box::new(
            AutoController::with_gains(
                info.trim_table.clone(),
                info.launch_heading_rad,
                tune_sf_gains(sf_gains(revision)),
            )
            .with_limits(info.limits),
        ),
        ControllerKind::LegacyPi => Box::new(LegacyPiController::new(
            spec.target_speed_mps,
            info.target_trim.pilot_position_m,
            info.target_trim.pitch_rad,
            info.launch_heading_rad,
        )),
        ControllerKind::ElevatorOnly => Box::new(
            elevator_allocated_controller(
                info.trim_table.clone(),
                info.launch_heading_rad,
                tune_sf_gains(sf_gains(current)),
                info.initial_pilot_position_m,
            )
            .with_limits(info.limits),
        ),
        ControllerKind::Combined => Box::new(
            combined_allocated_controller(
                info.trim_table.clone(),
                info.launch_heading_rad,
                tune_sf_gains(sf_gains(current)),
            )
            .with_limits(info.limits),
        ),
        ControllerKind::ElevatorIdealTuned => Box::new(
            ideal_tuned_controller(
                info.trim_table.clone(),
                info.launch_heading_rad,
                sf_gains(current),
                info.initial_pilot_position_m,
                // Tune lands after the tuned constants, so the
                // equivalent-gain sweep axis actually moves it.
                &|gains| tune_sf_gains(gains),
            )
            .with_limits(info.limits),
        ),
        ControllerKind::ElevatorAutopilot
        | ControllerKind::ElevatorAutopilotSlew010
        | ControllerKind::ElevatorAutopilotSlew015
        | ControllerKind::ElevatorAutopilotSlew015Cruise85
        | ControllerKind::ElevatorAutopilotSlew015GuardKqCruise87
        | ControllerKind::ElevatorAutopilotSlew015GuardKqCruise85
        | ControllerKind::ElevatorAutopilotCruise87Slew009
        | ControllerKind::ElevatorAutopilotCruise87Slew009Flare
        | ControllerKind::ElevatorAutopilotCruise87Slew009Flare05Kt08Kdv001
        | ControllerKind::ElevatorEnergy
        | ControllerKind::ElevatorAutopilotExp06
        | ControllerKind::ElevatorAutopilotExp06Flare075
        | ControllerKind::ElevatorAutopilotExp06G0110
        | ControllerKind::ElevatorAutopilotExp06G0110Slew008
        | ControllerKind::ElevatorAutopilotExp06G0110Slew008Cruise87
        | ControllerKind::ElevatorAutopilotExp06G0110Slew008Guard02
        | ControllerKind::ElevatorAutopilotExp06Slew008G01125
        | ControllerKind::ElevatorAutopilotDob => {
            let mut params = AutopilotParams::default();
            match spec.kind {
                ControllerKind::ElevatorAutopilotSlew010 => params.command_slew_rad_s = 0.10,
                ControllerKind::ElevatorAutopilotDob => {
                    params.command_slew_rad_s = 0.10;
                    params.dob_limit_rad = 0.14;
                }
                ControllerKind::ElevatorAutopilotSlew015
                | ControllerKind::ElevatorAutopilotSlew015Cruise85 => {
                    params.command_slew_rad_s = 0.15
                }
                ControllerKind::ElevatorAutopilotSlew015GuardKqCruise87
                | ControllerKind::ElevatorAutopilotSlew015GuardKqCruise85 => {
                    params.command_slew_rad_s = 0.15;
                    params.guard_floor_cap_rad = 0.03;
                    params.guard_pitch_floor_rad = -0.14;
                    params.pitch_rate_gain = 0.35;
                    if spec.kind == ControllerKind::ElevatorAutopilotSlew015GuardKqCruise87 {
                        params.sink_pitch_gain_rad_per_mps = 0.24;
                        params.maccready_gain = 2.0;
                    }
                }
                ControllerKind::ElevatorAutopilotCruise87Slew009 => {
                    params.command_slew_rad_s = 0.09
                }
                ControllerKind::ElevatorAutopilotCruise87Slew009Flare => {
                    params.command_slew_rad_s = 0.09;
                    params.sink_pitch_gain_rad_per_mps = 0.12;
                    params.flare_monotone_altitude = 1.0;
                    params.flare_pitch_command_tau_s = 0.6;
                    params.pitch_rate_gain = 0.45;
                }
                ControllerKind::ElevatorAutopilotCruise87Slew009Flare05Kt08Kdv001 => {
                    params.command_slew_rad_s = 0.09;
                    params.sink_pitch_gain_rad_per_mps = 0.12;
                    params.flare_monotone_altitude = 1.0;
                    params.flare_pitch_command_tau_s = 0.5;
                    params.pitch_rate_gain = 0.45;
                    params.pitch_gain = 0.80;
                    params.speed_derivative_pitch_gain_rad_per_mps2 = 0.01;
                }
                ControllerKind::ElevatorEnergy => {
                    params.command_slew_rad_s = 0.10;
                    params.energy_rate_gain_rad_per_mps = 0.02;
                }
                ControllerKind::ElevatorAutopilotExp06
                | ControllerKind::ElevatorAutopilotExp06Flare075
                | ControllerKind::ElevatorAutopilotExp06G0110
                | ControllerKind::ElevatorAutopilotExp06G0110Slew008
                | ControllerKind::ElevatorAutopilotExp06G0110Slew008Cruise87
                | ControllerKind::ElevatorAutopilotExp06G0110Slew008Guard02
                | ControllerKind::ElevatorAutopilotExp06Slew008G01125 => {
                    params.command_slew_rad_s = 0.10;
                    params.exp_decay_lambda_per_s = 0.6;
                    params.exp_command_ff = 0.0;
                    if spec.kind == ControllerKind::ElevatorAutopilotExp06Flare075 {
                        params.exp_decay_lambda_flare_per_s = 0.75;
                    }
                    if spec.kind == ControllerKind::ElevatorAutopilotExp06G0110
                        || spec.kind == ControllerKind::ElevatorAutopilotExp06G0110Slew008
                        || spec.kind == ControllerKind::ElevatorAutopilotExp06G0110Slew008Cruise87
                        || spec.kind == ControllerKind::ElevatorAutopilotExp06G0110Slew008Guard02
                    {
                        params.alpha_guard_threshold_rad = 0.110;
                    }
                    if spec.kind == ControllerKind::ElevatorAutopilotExp06G0110Slew008
                        || spec.kind == ControllerKind::ElevatorAutopilotExp06G0110Slew008Cruise87
                        || spec.kind == ControllerKind::ElevatorAutopilotExp06G0110Slew008Guard02
                    {
                        params.command_slew_rad_s = 0.08;
                    }
                    if spec.kind == ControllerKind::ElevatorAutopilotExp06G0110Slew008Cruise87 {
                        // Turb-lineage protection transplant
                        // (stage 26); --tune overrides below.
                        params.slew_relax_max_rad_s = 0.3;
                        params.speed_floor_gain_rad_per_mps = 0.12;
                        params.guard_floor_cap_rad = 0.03;
                        params.guard_pitch_floor_rad = -0.14;
                        params.nosedown_pitch_gain_extra = 0.45;
                        params.nosedown_launch_only = 1.0;
                        params.launch_fade_s = 6.0;
                        params.guard_pitch_floor_launch_rad = -0.03;
                        params.capture_launch_heading = 1.0;
                    }
                    if spec.kind == ControllerKind::ElevatorAutopilotExp06G0110Slew008Guard02 {
                        params.guard_floor_cap_rad = 0.02;
                        params.guard_pitch_floor_rad = -0.18;
                    }
                    if spec.kind == ControllerKind::ElevatorAutopilotExp06Slew008G01125 {
                        params.command_slew_rad_s = 0.08;
                        params.alpha_guard_threshold_rad = 0.1125;
                    }
                }
                _ => {}
            }
            for (key, value) in spec.tune {
                params.apply_tune(key, *value);
            }
            let mut schedule = tune_sf_gains(sf_gains(current)).schedule;
            if !spec.tune.iter().any(|(key, _)| key == "sf-cruise-speed") {
                match spec.kind {
                    ControllerKind::ElevatorAutopilotExp06G0110Slew008Cruise87
                    | ControllerKind::ElevatorAutopilotSlew015GuardKqCruise87 => {
                        schedule.cruise_speed_mps = 8.7;
                    }
                    ControllerKind::ElevatorAutopilotSlew015Cruise85
                    | ControllerKind::ElevatorAutopilotSlew015GuardKqCruise85 => {
                        schedule.cruise_speed_mps = 8.5;
                    }
                    _ => {}
                }
            }
            if (spec.kind == ControllerKind::ElevatorAutopilotCruise87Slew009
                || spec.kind == ControllerKind::ElevatorAutopilotCruise87Slew009Flare
                || spec.kind == ControllerKind::ElevatorAutopilotCruise87Slew009Flare05Kt08Kdv001)
                && !spec.tune.iter().any(|(key, _)| key == "sf-cruise-speed")
            {
                schedule.cruise_speed_mps = 8.7;
            }
            Box::new(
                ElevatorAutopilot::new(
                    info.trim_table.clone(),
                    info.launch_heading_rad,
                    schedule,
                    info.initial_pilot_position_m,
                    params,
                )
                .with_limits(info.limits),
            )
        }
        ControllerKind::CgHuman
        | ControllerKind::CgHumanTuned
        | ControllerKind::CgHumanDamper
        | ControllerKind::CgHumanDamperRamp10
        | ControllerKind::CgHumanDamperChase
        | ControllerKind::CgHumanDamperRamp10Cruise90
        | ControllerKind::CgHumanDamperStep => {
            let tuned = spec.kind != ControllerKind::CgHuman;
            let mut params = HumanParams::default();
            if tuned {
                params.deadband_m = 0.01;
                // Slow body movement is the effective human
                // guidance: 0.05 m/s recovers most of the PIO loss
                // (custom exit 297.2 m against 276.2 m for the
                // direct sf-v5 pilot model); faster movement
                // re-excites it through the reaction delay.
                params.position_rate_mps = 0.05;
            }
            if spec.kind == ControllerKind::CgHumanDamperStep {
                // Scheduler preset: step mode on, scheduled
                // positions from the nominal trim table at the
                // cruise and flare speeds of the inner schedule.
                params.step_mode = 1.0;
                // Screened preset (MC30 training, stage3):
                // slow monotone body movement, flare trigger
                // 2.5 m, flare position 3 cm forward of the
                // flare trim (the full trim step balloons and
                // stalls; see docs/controllers.md).
                params.position_rate_mps = 0.015;
                params.flare_trigger_altitude_m = 2.5;
                params.step_flare_offset_m = 0.03;
                let schedule = tune_sf_gains(sf_gains(current)).schedule;
                let trim_position_at = |speed: f64| {
                    let table = &info.trim_table;
                    if speed <= table[0].speed_mps {
                        return table[0].pilot_position_m;
                    }
                    for pair in table.windows(2) {
                        if speed <= pair[1].speed_mps {
                            let f = (speed - pair[0].speed_mps)
                                / (pair[1].speed_mps - pair[0].speed_mps);
                            return pair[0].pilot_position_m
                                + f * (pair[1].pilot_position_m - pair[0].pilot_position_m);
                        }
                    }
                    table[table.len() - 1].pilot_position_m
                };
                params.step_cruise_position_m = trim_position_at(schedule.cruise_speed_mps);
                params.step_flare_position_m = trim_position_at(schedule.flare_speed_mps);
            }
            let mut gain_scale = if tuned { 0.4 } else { 1.0 };
            let mut flare_start_altitude_m = None;
            let mut alpha_guard_scale = 1.0;
            if matches!(
                spec.kind,
                ControllerKind::CgHumanDamperRamp10
                    | ControllerKind::CgHumanDamperChase
                    | ControllerKind::CgHumanDamperRamp10Cruise90
            ) {
                // Preset recipe (see the variant docs);
                // explicit --tune overrides below still win.
                params.command_tau_s = 0.3;
                params.command_release_altitude_m = 3.0;
                params.flare_time_ramp_s = 10.0;
                params.flare_contact_altitude_m = 1.60;
                alpha_guard_scale = 3.0;
                if spec.kind == ControllerKind::CgHumanDamperRamp10Cruise90 {
                    params.flare_contact_altitude_m = 1.70;
                }
            }
            if spec.kind == ControllerKind::CgHumanDamperChase {
                gain_scale = 0.25;
                alpha_guard_scale = 10.0;
            }
            for (key, value) in spec.tune {
                params.apply_tune(key, *value);
                if key == "human-gain-scale" {
                    gain_scale = *value;
                }
                if key == "human-flare-start" {
                    flare_start_altitude_m = Some(*value);
                }
                if key == "human-alpha-guard-scale" {
                    alpha_guard_scale = *value;
                }
            }
            let mut gains = tune_sf_gains(sf_gains(current));
            if spec.kind == ControllerKind::CgHumanDamperChase
                && !spec.tune.iter().any(|(key, _)| key == "sf-cruise-speed")
            {
                gains.schedule.cruise_speed_mps = 8.5;
            }
            if spec.kind == ControllerKind::CgHumanDamperChase
                && !spec.tune.iter().any(|(key, _)| key == "sf-flare-speed")
            {
                gains.schedule.flare_speed_mps = 7.5;
            }
            if spec.kind == ControllerKind::CgHumanDamperRamp10Cruise90
                && !spec.tune.iter().any(|(key, _)| key == "sf-cruise-speed")
            {
                gains.schedule.cruise_speed_mps = 9.0;
            }
            if let Some(start) = flare_start_altitude_m {
                // Raising the flare start altitude spreads the
                // altitude-based flare over more perception
                // steps; the time-based trigger follows it.
                gains.schedule.flare_start_altitude_m = start;
                params.flare_trigger_altitude_m = start;
            }
            gains.feedback.cg_proportional_m_per_mps *= gain_scale;
            gains.feedback.cg_derivative_m_per_mps2 *= gain_scale;
            gains.feedback.cg_pitch_rate_m_per_rad_s *= gain_scale;
            gains.feedback.cg_pitch_m_per_rad *= gain_scale;
            gains.feedback.sink_damping_m_per_mps *= gain_scale;
            gains.feedback.cg_alpha_guard_m_per_rad *= alpha_guard_scale;
            let human = HumanCgController::new(
                AutoController::with_gains(info.trim_table.clone(), info.launch_heading_rad, gains)
                    .with_limits(info.limits),
                params,
            );
            if matches!(
                spec.kind,
                ControllerKind::CgHumanDamper
                    | ControllerKind::CgHumanDamperRamp10
                    | ControllerKind::CgHumanDamperChase
                    | ControllerKind::CgHumanDamperRamp10Cruise90
                    | ControllerKind::CgHumanDamperStep
            ) {
                let mut damper_params = DamperParams::default();
                if matches!(
                    spec.kind,
                    ControllerKind::CgHumanDamperRamp10
                        | ControllerKind::CgHumanDamperChase
                        | ControllerKind::CgHumanDamperRamp10Cruise90
                        | ControllerKind::CgHumanDamperStep
                ) {
                    damper_params.cmd_slew_rad_s = 2.0_f64.to_radians();
                }
                if spec.kind == ControllerKind::CgHumanDamperChase {
                    damper_params.assist_alpha_gain = 0.5;
                    damper_params.assist_theta_gain = 0.05;
                }
                for (key, value) in spec.tune {
                    damper_params.apply_tune(key, *value);
                }
                Box::new(HumanCgDamperController::new(human, damper_params))
            } else {
                Box::new(human)
            }
        }
        ControllerKind::CombinedSeparated => {
            let mut params = SeparatedParams::default();
            for (key, value) in spec.tune {
                params.apply_tune(key, *value);
            }
            Box::new(CombinedSeparatedController::new(
                AutoController::with_gains(
                    info.trim_table.clone(),
                    info.launch_heading_rad,
                    tune_sf_gains(sf_gains(current)),
                )
                .with_limits(info.limits),
                params,
            ))
        }
        ControllerKind::NoOp => Box::new(NoOpLaw),
    }
}

#[cfg(test)]
mod tests {
    use super::ControllerKind;

    #[test]
    fn slew_and_energy_variants_round_trip_by_name() {
        for name in [
            "elevator-autopilot",
            "elevator-autopilot-slew010",
            "elevator-autopilot-slew015",
            "elevator-autopilot-slew015-cruise85",
            "elevator-autopilot-slew015-guardkq-cruise87",
            "elevator-autopilot-slew015-guardkq-cruise85",
            "elevator-autopilot-cruise87-slew009",
            "elevator-autopilot-cruise87-slew009-flare",
            "elevator-energy",
            "elevator-autopilot-exp06",
            "elevator-autopilot-exp06-flare075",
            "elevator-autopilot-exp06-g0110",
            "elevator-autopilot-exp06-g0110-slew008",
            "elevator-autopilot-exp06-g0110-slew008-cruise87",
            "elevator-autopilot-exp06-g0110-slew008-guard02",
            "elevator-autopilot-exp06-slew008-g01125",
            "elevator-autopilot-dob",
            "cg-human-damper",
            "cg-human-damper-ramp10",
            "cg-human-damper-chase",
            "cg-human-damper-ramp10-cruise90",
        ] {
            let kind = ControllerKind::parse(name).expect(name);
            assert_eq!(kind.name(), name);
        }
    }
}

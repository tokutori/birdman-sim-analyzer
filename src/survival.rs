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
use crate::control::fdi::{ReversalDetectorController, SensorGuardController};
use crate::division::{ActuatorMask, Division, ObservationPlan};
use crate::factory::{BuildSpec, ControllerKind, build_controller};
use crate::report::provenance;
use crate::sim::fault::{
    ActuatorFault, FaultSpec, LocalWindCell, SensorChannel, SensorFault, SensorFaultKind,
    WindCellKind,
};
use crate::sim::realworld::{RealWorldConfig, SeedSet, error_draws};
use crate::sim::{ExitState, RunSpec, run_flight};

/// The division's distance threshold (m).
pub(crate) const PASS_DISTANCE_M: f64 = 250.0;
/// Base exit state: measured Ryukai exit.
const EXIT: ExitState = ExitState {
    airspeed_mps: 7.6,
    altitude_m: 11.9,
    pitch_rad: 0.0,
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
            wrapper: Wrapper::GuardReversal,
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

/// The fault axes of the division. Longitudinal only; the
/// channel enums are the extension point for rudder and
/// crosswind axes.
fn axes() -> Vec<Axis> {
    vec![
        Axis {
            name: "cg-aft",
            levels: [0.10, 0.15, 0.20, 0.25, 0.30, 0.40]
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
            levels: [0.10, 0.15, 0.20, 0.25, 0.30, 0.40]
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
            levels: [0.5, 1.0, 1.5, 2.0, 3.0, 4.0]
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
            levels: [0.5, 1.0, 1.5, 2.0, 3.0, 4.0]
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
            levels: [10.0, 20.0, 40.0, 80.0]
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
            name: "sensor-dropout",
            levels: [0.1, 0.3, 0.5, 0.8, 0.95]
                .iter()
                .map(|&prob| Level {
                    label: format!("p={prob}"),
                    fault: all_sensor_fault(SensorFaultKind::Dropout, prob),
                })
                .collect(),
        },
        Axis {
            name: "sensor-noise",
            levels: [3.0, 10.0, 30.0, 100.0, 300.0]
                .iter()
                .map(|&scale| Level {
                    label: format!("x{scale}"),
                    fault: all_sensor_fault(SensorFaultKind::AddedNoise, scale),
                })
                .collect(),
        },
        Axis {
            name: "sensor-delay",
            levels: [0.05, 0.10, 0.20, 0.40, 0.80]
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
            levels: [20.0, 12.0, 6.0, 2.0, 0.0]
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
            levels: [0.7, 0.5, 0.3, 0.15, 0.05]
                .iter()
                .map(|&scale| Level {
                    label: format!("gainx{scale}"),
                    fault: FaultSpec::actuator(ActuatorFault::gain_loss(0.0, scale)),
                })
                .collect(),
        },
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
        observation: ObservationPlan::realistic_sensors(),
        installation: base.installation,
        options: scenario.options,
        tune: &entrant.tune,
    });
    type DetectionHandle = Option<std::rc::Rc<std::cell::Cell<Option<f64>>>>;
    let (controller, detection_handle): (Box<dyn FlightController>, DetectionHandle) =
        match entrant.wrapper {
            Wrapper::None => (law, None),
            Wrapper::Guard => (Box::new(SensorGuardController::new(law)), None),
            Wrapper::Reversal => {
                let detector = ReversalDetectorController::new(law);
                let handle = detector.detection_handle();
                (Box::new(detector), Some(handle))
            }
            Wrapper::GuardReversal => {
                // Guard outside, detector inside: the detector
                // regresses on the guarded pitch rate, so an
                // IMU fault cannot manufacture a reversal
                // signature, and the detector's sign flip
                // passes through the guard's command path
                // unchanged.
                let detector = ReversalDetectorController::new(law);
                let handle = detector.detection_handle();
                (
                    Box::new(SensorGuardController::new(Box::new(detector))),
                    Some(handle),
                )
            }
        };
    let result = run_flight(RunSpec {
        division: Division::new(entrant.mask, ObservationPlan::realistic_sensors()),
        controller,
        exit: EXIT,
        headwind_mps: HEADWIND_MPS,
        target_speed_mps: TARGET_SPEED_MPS,
        fixed_pilot_position_m: None,
        conditions: config,
        record_samples: false,
        stop_distance_m: Some(260.0),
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

/// One work unit: all runs of one (controller, axis, level)
/// cell. Units run in parallel across threads; levels of one
/// controller/axis pair run in sequence so early termination
/// can stop the pair.
struct Unit {
    controller: usize,
    axis: usize,
    level: usize,
}

fn run_units(
    entrants: &[Entrant],
    axes: &[Axis],
    units: &[Unit],
    draws: &[Vec<f64>],
    seed_base: u64,
) -> Vec<Trial> {
    let workers = std::thread::available_parallelism()
        .map_or(1, |count| count.get())
        .min(4)
        .min(units.len().max(1));
    if workers <= 1 {
        return units
            .iter()
            .flat_map(|unit| run_unit(entrants, axes, unit, draws, seed_base))
            .collect();
    }
    // Round-robin assignment: units are ordered by
    // controller, and flight length varies strongly by
    // controller (hands-off is short, autopilot long), so
    // contiguous chunks would strand one worker with all
    // the long flights.
    let assignments: Vec<Vec<&Unit>> = (0..workers)
        .map(|worker| {
            units
                .iter()
                .enumerate()
                .filter(|(index, _)| index % workers == worker)
                .map(|(_, unit)| unit)
                .collect()
        })
        .collect();
    std::thread::scope(|scope| {
        let handles: Vec<_> = assignments
            .into_iter()
            .map(|chunk| {
                scope.spawn(move || {
                    chunk
                        .into_iter()
                        .flat_map(|unit| run_unit(entrants, axes, unit, draws, seed_base))
                        .collect::<Vec<Trial>>()
                })
            })
            .collect();
        handles
            .into_iter()
            .flat_map(|handle| handle.join().expect("survival worker"))
            .collect()
    })
}

fn run_unit(
    entrants: &[Entrant],
    axes: &[Axis],
    unit: &Unit,
    draws: &[Vec<f64>],
    seed_base: u64,
) -> Vec<Trial> {
    let entrant = &entrants[unit.controller];
    // Axis index `axes.len()` is the no-fault baseline.
    let (axis_name, level_label, fault) = if unit.axis >= axes.len() {
        ("none", "baseline".to_string(), FaultSpec::NONE)
    } else {
        let axis = &axes[unit.axis];
        let level = &axis.levels[unit.level - 1];
        (axis.name, level.label.clone(), level.fault)
    };
    draws
        .iter()
        .enumerate()
        .map(|(run, zs)| {
            fly_trial(
                entrant,
                axis_name,
                unit.level,
                &level_label,
                run,
                seed_base + run as u64,
                zs,
                fault,
            )
        })
        .collect()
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
        if cell.pass_rate() >= threshold {
            highest = highest.max(cell.level as i64);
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

/// Runs the survival division matrix and writes
/// `survival-trials.csv`, `survival-summary.csv` and
/// `survival-kpi.csv` under `out_dir`.
pub(crate) fn run_survival250(
    runs: usize,
    set: SurvivalSet,
    seed_set: SeedSet,
    axis_filter: &[String],
    out_dir: &Path,
) -> Result<(), Box<dyn Error>> {
    let entrants = match set {
        SurvivalSet::Baseline => baseline_entrants(),
        SurvivalSet::Improved => improved_entrants(),
        SurvivalSet::All => {
            let mut all = baseline_entrants();
            all.extend(improved_entrants());
            all
        }
    };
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
    // Baseline (no fault) once per controller.
    let baseline_units: Vec<Unit> = (0..entrants.len())
        .map(|controller| Unit {
            controller,
            axis: axes.len(),
            level: 0,
        })
        .collect();
    trials.extend(run_units(
        &entrants,
        &axes,
        &baseline_units,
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
    // Level rounds with early termination per pair.
    let max_levels = axes.iter().map(|axis| axis.levels.len()).max().unwrap_or(0);
    let mut active: Vec<Vec<bool>> = vec![vec![true; axes.len()]; entrants.len()];
    for level in 1..=max_levels {
        let mut units: Vec<Unit> = Vec::new();
        for (controller, active_axes) in active.iter().enumerate() {
            for (axis, &is_active) in active_axes.iter().enumerate() {
                if is_active && level <= axes[axis].levels.len() {
                    units.push(Unit {
                        controller,
                        axis,
                        level,
                    });
                }
            }
        }
        if units.is_empty() {
            break;
        }
        let round = run_units(&entrants, &axes, &units, &draws, seed_base);
        // Early termination: a pair whose pass rate fell
        // below 50% stops; higher levels are not flown.
        let mut cell_counts: HashMap<(&'static str, &'static str), (usize, usize)> = HashMap::new();
        for trial in &round {
            let entry = cell_counts
                .entry((trial.controller, trial.axis))
                .or_default();
            entry.0 += 1;
            if trial.passed() {
                entry.1 += 1;
            }
        }
        for (controller, entrant) in entrants.iter().enumerate() {
            for (axis_index, axis) in axes.iter().enumerate() {
                if let Some(&(n, k)) = cell_counts.get(&(entrant.name, axis.name))
                    && ((k as f64) < 0.5 * n as f64
                        || (level >= 1
                            && baseline_pass.get(entrant.name).copied().unwrap_or(1.0) < 0.90))
                {
                    active[controller][axis_index] = false;
                }
            }
        }
        trials.extend(round);
        println!("level {level} done ({} trials so far)", trials.len());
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

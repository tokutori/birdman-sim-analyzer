//! birdman-sim-analyzer: evaluation of `birdman-sim-physics` against
//! measured flight data. See README.md for purpose, data policy and the
//! versioning/pinning policy. Evaluation only; not a blocking gate.

mod aircraft;
mod analysis;
mod control;
mod division;
mod factory;
mod sim;

use std::error::Error;
use std::path::PathBuf;
use std::process::ExitCode;

use analysis::chart::{ChartSeries, draw_overlay};
use analysis::measured::{load_measured, load_measured_csv};
use analysis::metrics::{
    FlightMetrics, SeriesPoint, TransientAnalysis, analyze_transient, compute_metrics,
};
use control::estimator::EstimatorKind;
use division::{ActuatorMask, Division, ObservationSpec};
use factory::{
    BuildSpec, ControllerKind, ControllerOptions, TUNE_KEYS, build_controller, nominal_info,
};
use sim::realworld::{ERROR_ITEMS, RealWorldConfig, RwChannel, error_draws};
use sim::{ExitState, FlightRun, RYUKAI_EXIT_STATE, RunSpec, run_flight};

/// One scenario selection from the command line: plant
/// conditions, the division's observation spec, and the
/// controller preset paired with them. The three are separate
/// axes (conditions / data / controller configuration); the
/// stage presets set them together as established.
#[derive(Clone, Copy)]
struct Scenario {
    conditions: Option<RealWorldConfig>,
    observation: ObservationSpec,
    options: ControllerOptions,
}

impl Scenario {
    fn none() -> Self {
        Self {
            conditions: None,
            observation: ObservationSpec::Ideal,
            options: ControllerOptions::default(),
        }
    }

    fn preset(name: &str) -> Option<Self> {
        let conditions = RealWorldConfig::preset(name)?;
        let realistic = matches!(name, "stage2" | "stage3");
        Some(Self {
            conditions: Some(conditions),
            observation: if realistic {
                ObservationSpec::RealisticSensors
            } else {
                ObservationSpec::Ideal
            },
            options: if realistic {
                ControllerOptions::realistic()
            } else {
                ControllerOptions::default()
            },
        })
    }

    fn stage2() -> Self {
        Self::preset("stage2").expect("stage2 preset exists")
    }

    fn stage3() -> Self {
        Self::preset("stage3").expect("stage3 preset exists")
    }

    fn only_channel(channel: RwChannel) -> Self {
        let conditions = Some(RealWorldConfig::only_channel(channel));
        match channel {
            // Sensor channels: realistic observation, estimator
            // on, law updated every tick (as established for the
            // single-channel diagnostics).
            RwChannel::Imu | RwChannel::Airspeed | RwChannel::Altitude | RwChannel::Wind => Self {
                conditions,
                observation: ObservationSpec::RealisticSensors,
                options: ControllerOptions::default(),
            },
            // Delay channel: true state, 50 Hz sampled law.
            RwChannel::Delay => Self {
                conditions,
                observation: ObservationSpec::Ideal,
                options: ControllerOptions {
                    sample_period_s: Some(0.02),
                    ..ControllerOptions::default()
                },
            },
            // Alpha-free is a controller preset under ideal
            // observation; the plant stays stage 1.
            RwChannel::AlphaFree => Self {
                conditions,
                observation: ObservationSpec::Ideal,
                options: ControllerOptions {
                    alpha_free: true,
                    ..ControllerOptions::default()
                },
            },
        }
    }
}

/// Flies one ideal-conditions flight with the given law under
/// the given mask (the comparison and log-file modes).
#[allow(clippy::too_many_arguments)]
fn fly_ideal(
    kind: ControllerKind,
    mask: ActuatorMask,
    target_speed_mps: f64,
    constant_speed_mps: Option<f64>,
    exit: ExitState,
    fixed_pilot_position_m: Option<f64>,
) -> Result<FlightRun, Box<dyn Error>> {
    run_flight(RunSpec {
        division: Division::new(mask, ObservationSpec::Ideal),
        controller: build_controller(&BuildSpec {
            kind,
            target_speed_mps,
            constant_speed_mps,
            exit,
            observation: ObservationSpec::Ideal,
            options: ControllerOptions::default(),
            tune: &[],
        }),
        exit,
        headwind_mps: 0.0,
        target_speed_mps,
        fixed_pilot_position_m,
        conditions: RealWorldConfig::ideal(),
    })
}

/// Commanded airspeed of the best-glide run (m/s): the rebuilt aircraft's
/// best-glide speed from its steady-glide polar.
const BEST_GLIDE_SPEED_MPS: f64 = 9.25;
/// Commanded airspeed of the trim run (m/s): the document trim speed, the
/// speed the game's built-in controller holds.
const TRIM_SPEED_MPS: f64 = aircraft::TRIM_AIRSPEED_MPS;

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}

/// Parses one finite numeric option value, erroring on a missing
/// or unparsable value instead of silently falling back to a
/// default (a typo must not change the flight being evaluated).
fn parse_finite(value: Option<&String>, option: &str) -> Result<f64, Box<dyn Error>> {
    let value = value.ok_or_else(|| format!("{option} needs a value"))?;
    let parsed: f64 = value
        .parse()
        .map_err(|_| format!("{option} needs a numeric value, got: {value}"))?;
    if !parsed.is_finite() {
        return Err(format!("{option} needs a finite value, got: {value}").into());
    }
    Ok(parsed)
}

fn run() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|arg| arg == "--probe") {
        // The probe is a standalone mode; combining it with other
        // options would silently ignore them.
        if args.len() != 1 {
            return Err("--probe takes no other arguments".into());
        }
        return sim::probe_signs();
    }
    let mut data_dir: Option<PathBuf> = std::env::var_os("TORICA_DATA_DIR").map(PathBuf::from);
    let mut out_dir = PathBuf::from("results");
    let mut hands_off = false;
    let mut cg_only = false;
    let mut log_file: Option<PathBuf> = None;
    let mut exit_speed: Option<f64> = None;
    let mut exit_altitude: Option<f64> = None;
    let mut exit_pitch_deg: Option<f64> = None;
    let mut target_speed: Option<f64> = None;
    let mut also_target_speed: Option<f64> = None;
    let mut headwind: f64 = 0.0;
    let mut custom_exit = false;
    let mut controller_kind = ControllerKind::default();
    let mut controller_explicit = false;
    let mut division: Option<ActuatorMask> = None;
    let mut sensors: Option<bool> = None; // Some(true) = realistic
    let mut scenario = Scenario::none();
    let mut monte_carlo: Option<usize> = None;
    let mut monte_carlo_lhs = false;
    let mut mc_save_runs: Vec<usize> = Vec::new();
    let mut error_sensitivity = false;
    let mut rw_seed: u64 = 1;
    let mut rw_seed_explicit = false;
    let mut tune: Vec<(String, f64)> = Vec::new();
    let mut estimator_kind: Option<EstimatorKind> = None;
    let mut iter = args.iter();
    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--data-dir" => {
                data_dir = Some(PathBuf::from(
                    iter.next().ok_or("--data-dir needs a value")?,
                ));
            }
            "--out-dir" => {
                out_dir = iter
                    .next()
                    .map(PathBuf::from)
                    .ok_or("--out-dir needs a value")?;
            }
            "--hands-off" => hands_off = true,
            "--cg-only" => cg_only = true,
            "--log-file" => {
                log_file = Some(PathBuf::from(
                    iter.next().ok_or("--log-file needs a value")?,
                ));
            }
            "--exit-speed" => {
                exit_speed = Some(parse_finite(iter.next(), "--exit-speed")?);
            }
            "--exit-altitude" => {
                exit_altitude = Some(parse_finite(iter.next(), "--exit-altitude")?);
            }
            "--exit-pitch-deg" => {
                exit_pitch_deg = Some(parse_finite(iter.next(), "--exit-pitch-deg")?);
            }
            "--target-speed" => {
                target_speed = Some(parse_finite(iter.next(), "--target-speed")?);
            }
            "--also-target-speed" => {
                also_target_speed = Some(parse_finite(iter.next(), "--also-target-speed")?);
            }
            "--headwind" => {
                headwind = parse_finite(iter.next(), "--headwind")?;
            }
            "--custom-exit" => custom_exit = true,
            "--controller" => {
                let value = iter.next().ok_or("--controller needs a value")?;
                controller_explicit = true;
                controller_kind = ControllerKind::parse(value).ok_or_else(|| {
                    format!("unknown controller: {value} (state-feedback, a sf-* revision name, legacy-pi, elevator-only, cg-plus-elevator, elevator-autopilot, elevator-ideal-tuned, cg-human, cg-human-tuned, or combined-separated)")
                })?;
            }
            "--division" => {
                let value = iter.next().ok_or("--division needs a value")?;
                division = Some(ActuatorMask::parse(value).ok_or_else(|| {
                    format!("unknown division: {value} (cg-only, elevator-only, combined, hands-off, or auto)")
                })?);
            }
            "--sensors" => {
                let value = iter.next().ok_or("--sensors needs a value")?;
                sensors = Some(match value.as_str() {
                    "ideal" => false,
                    "realistic" => true,
                    _ => {
                        return Err(format!("unknown sensors: {value} (ideal or realistic)").into());
                    }
                });
            }
            "--realworld" => {
                let value = iter.next().ok_or("--realworld needs a value")?;
                scenario = Scenario::preset(value).ok_or_else(|| {
                    format!("unknown realworld preset: {value} (ideal, stage1, stage2, or stage3)")
                })?;
            }
            "--rw-only" => {
                let value = iter.next().ok_or("--rw-only needs a value")?;
                let channel = RwChannel::parse(value).ok_or_else(|| {
                    format!("unknown rw channel: {value} (imu, airspeed, altitude, wind, delay, or alpha-free)")
                })?;
                scenario = Scenario::only_channel(channel);
            }
            "--estimator" => {
                let value = iter.next().ok_or("--estimator needs a value")?;
                estimator_kind =
                    Some(EstimatorKind::parse(value).ok_or_else(|| {
                        format!("unknown estimator: {value} (legacy or vertical)")
                    })?);
            }
            "--rw-seed" => {
                rw_seed = iter
                    .next()
                    .and_then(|v| v.parse().ok())
                    .ok_or("--rw-seed needs an integer value")?;
                rw_seed_explicit = true;
            }
            "--tune" => {
                let value = iter.next().ok_or("--tune needs key=value")?;
                let (key, raw) = value.split_once('=').ok_or("--tune needs key=value")?;
                if !TUNE_KEYS.contains(&key) {
                    return Err(format!(
                        "unknown tune key: {key} (one of {})",
                        TUNE_KEYS.join(", ")
                    )
                    .into());
                }
                let parsed: f64 = raw
                    .parse()
                    .map_err(|_| format!("--tune {key} needs a numeric value, got: {raw}"))?;
                if !parsed.is_finite() {
                    return Err(format!("--tune {key} needs a finite value").into());
                }
                tune.push((key.to_string(), parsed));
            }
            "--monte-carlo-lhs" => monte_carlo_lhs = true,
            "--mc-save-runs" => {
                let value = iter.next().ok_or("--mc-save-runs needs a comma list")?;
                mc_save_runs = value
                    .split(',')
                    .map(|part| {
                        part.parse::<usize>()
                            .map_err(|_| "--mc-save-runs needs run indices")
                    })
                    .collect::<Result<Vec<_>, _>>()?;
            }
            "--error-sensitivity" => error_sensitivity = true,
            "--monte-carlo" => {
                let count: usize = iter
                    .next()
                    .ok_or("--monte-carlo needs a run count")?
                    .parse()
                    .map_err(|_| "--monte-carlo needs a positive run count")?;
                if count == 0 {
                    return Err("--monte-carlo needs a positive run count".into());
                }
                monte_carlo = Some(count);
            }
            // Controller-preset overrides (the --rw- prefix is
            // historical: these tune the controller, not the
            // plant). Without an explicit scenario they select
            // the stage-2 base, as established.
            "--rw-gain-scale" => {
                let scale: f64 = parse_finite(iter.next(), "--rw-gain-scale")?;
                if scenario.conditions.is_none() {
                    scenario = Scenario::stage2();
                }
                scenario.options.gain_scale = scale;
            }
            "--rw-flare-speed" => {
                let speed: f64 = parse_finite(iter.next(), "--rw-flare-speed")?;
                if scenario.conditions.is_none() {
                    scenario = Scenario::stage2();
                }
                scenario.options.flare_speed_override_mps = Some(speed);
            }
            "--rw-no-guard-release" => {
                if scenario.conditions.is_none() {
                    scenario = Scenario::stage2();
                }
                scenario.options.alpha_guard_release = false;
            }
            "--trim-drag-k" => {
                let k: f64 = parse_finite(iter.next(), "--trim-drag-k")?;
                if scenario.conditions.is_none() {
                    scenario = Scenario::preset("stage1").expect("stage1 preset exists");
                }
                if let Some(conditions) = &mut scenario.conditions {
                    conditions.trim_drag_k_tail = k;
                }
            }
            other => return Err(format!("unknown argument: {other}").into()),
        }
    }
    // Cross-option validation: options that only apply to one mode
    // must not be silently ignored in another.
    if monte_carlo.is_some() && !custom_exit {
        return Err("--monte-carlo requires --custom-exit".into());
    }
    if !mc_save_runs.is_empty() && monte_carlo.is_none() {
        return Err("--mc-save-runs requires --monte-carlo".into());
    }
    if monte_carlo_lhs && monte_carlo.is_none() {
        return Err("--monte-carlo-lhs requires --monte-carlo".into());
    }
    if error_sensitivity && !custom_exit {
        return Err("--error-sensitivity requires --custom-exit".into());
    }
    if error_sensitivity && monte_carlo.is_some() {
        return Err("--error-sensitivity and --monte-carlo are mutually exclusive".into());
    }
    if scenario.conditions.is_some() && !custom_exit {
        return Err("--realworld/--rw-* require --custom-exit".into());
    }
    if headwind != 0.0 && !custom_exit {
        return Err("--headwind requires --custom-exit".into());
    }
    if !tune.is_empty() && !custom_exit {
        return Err("--tune requires --custom-exit".into());
    }
    if estimator_kind.is_some() && !custom_exit {
        return Err("--estimator requires --custom-exit".into());
    }
    if custom_exit && log_file.is_some() {
        return Err("--custom-exit and --log-file are mutually exclusive".into());
    }
    if custom_exit && hands_off && controller_explicit {
        return Err("--hands-off and --controller are mutually exclusive".into());
    }
    if custom_exit && cg_only {
        return Err(
            "--cg-only does not apply to --custom-exit (the controller selects the division)"
                .into(),
        );
    }
    // The comparison and log-file modes fly fixed masks (combined
    // for the auto comparison, CG-only for the log comparison)
    // under their established labels, so laws whose home mask is
    // neither are rejected there rather than flown under a label
    // that does not describe them. In --custom-exit any law may
    // fly under any mask.
    if !custom_exit
        && matches!(
            controller_kind,
            ControllerKind::ElevatorOnly
                | ControllerKind::Combined
                | ControllerKind::ElevatorAutopilot
                | ControllerKind::ElevatorIdealTuned
                | ControllerKind::CombinedSeparated
        )
    {
        return Err(format!(
            "--controller {} requires --custom-exit (the comparison and --log-file modes fly the combined/CG-only masks)",
            controller_kind.name()
        )
        .into());
    }
    // Orthogonal axes: --division (which channels may move),
    // --controller (which law), --sensors (what data it may
    // obtain). No axis restricts another: any law may fly under
    // any mask, and the runner enforces the mask. The defaults
    // only fill in what the command line left open — a division
    // without a controller selects the established law for that
    // mask, a controller without a division flies its home mask.
    if division.is_some() && !custom_exit {
        return Err("--division requires --custom-exit".into());
    }
    if sensors.is_some() && !custom_exit {
        return Err("--sensors requires --custom-exit".into());
    }
    if let Some(realistic) = sensors {
        if scenario.conditions.is_some() {
            return Err("--sensors and --realworld/--rw-* are mutually exclusive".into());
        }
        scenario = if realistic {
            Scenario::stage2()
        } else {
            Scenario::preset("ideal").expect("ideal preset exists")
        };
    }
    if hands_off && custom_exit {
        division = Some(ActuatorMask::UNCONTROLLED);
        controller_kind = ControllerKind::NoOp;
    }
    if let Some(mask) = division
        && !controller_explicit
        && !hands_off
    {
        controller_kind = match mask {
            ActuatorMask::CG_ONLY => ControllerKind::default(),
            ActuatorMask::ELEVATOR_ONLY => ControllerKind::ElevatorOnly,
            ActuatorMask::COMBINED => ControllerKind::Combined,
            ActuatorMask::UNCONTROLLED => ControllerKind::NoOp,
            _ => controller_kind,
        };
        if mask == ActuatorMask::UNCONTROLLED {
            hands_off = true;
        }
    }
    if custom_exit {
        return run_custom_exit(CustomExitArgs {
            out_dir: &out_dir,
            exit_speed,
            exit_altitude,
            exit_pitch_deg,
            target_speed,
            headwind_mps: headwind,
            controller_kind,
            mask: division,
            hands_off,
            scenario: {
                let mut scenario = scenario;
                if let Some(conditions) = &mut scenario.conditions {
                    conditions.seed = rw_seed;
                }
                scenario
            },
            estimator_kind,
            monte_carlo,
            monte_carlo_lhs,
            mc_save_runs,
            error_sensitivity,
            // Monte Carlo run seeds start here: the explicit
            // --rw-seed when given, else the historical 1000.
            mc_seed_base: if rw_seed_explicit { rw_seed } else { 1000 },
            tune,
        });
    }
    if let Some(log_file) = log_file {
        return run_second_test(
            &log_file,
            &out_dir,
            exit_speed,
            exit_altitude,
            exit_pitch_deg,
            target_speed,
            also_target_speed,
            controller_kind,
        );
    }
    let data_dir = data_dir.unwrap_or_else(|| {
        PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join("workspace/torica-logs")
    });

    let measured = load_measured(&data_dir)?;
    let measured_points: Vec<SeriesPoint> = measured
        .iter()
        .map(|sample| SeriesPoint {
            t_s: sample.t_s,
            altitude_m: sample.altitude_m,
            airspeed_mps: sample.airspeed_mps,
            distance_m: sample.distance_m,
        })
        .collect();

    // The auto comparison: the law under the combined mask.
    let best_glide = fly_ideal(
        controller_kind,
        ActuatorMask::COMBINED,
        BEST_GLIDE_SPEED_MPS,
        None,
        RYUKAI_EXIT_STATE,
        None,
    )?;
    // The trim run holds one constant speed, as the game's built-in
    // controller does; the distance strategy's flare does not apply.
    let trim = fly_ideal(
        ControllerKind::default(),
        ActuatorMask::COMBINED,
        TRIM_SPEED_MPS,
        Some(TRIM_SPEED_MPS),
        RYUKAI_EXIT_STATE,
        None,
    )?;

    std::fs::create_dir_all(&out_dir)?;
    write_sim_csv(&out_dir.join("sim-auto-best-glide.csv"), &best_glide)?;
    write_sim_csv(&out_dir.join("sim-auto-trim.csv"), &trim)?;

    // Optional extra configurations for the dip-and-recovery question:
    // hands-off fixings at both trim solutions, and CG-only control.
    // The 9.25 m/s series are also kept as points for the control-mode
    // chart drawn below.
    let mut extra_runs: Vec<(&str, FlightRun)> = Vec::new();
    let mut hands_off_best_points: Option<Vec<SeriesPoint>> = None;
    let mut cg_only_points: Option<Vec<SeriesPoint>> = None;
    if hands_off {
        let hands_off_best = fly_ideal(
            ControllerKind::NoOp,
            ActuatorMask::UNCONTROLLED,
            BEST_GLIDE_SPEED_MPS,
            None,
            RYUKAI_EXIT_STATE,
            Some(
                nominal_info(BEST_GLIDE_SPEED_MPS, RYUKAI_EXIT_STATE)
                    .target_trim
                    .pilot_position_m,
            ),
        )?;
        write_sim_csv(
            &out_dir.join("sim-hands-off-best-glide.csv"),
            &hands_off_best,
        )?;
        hands_off_best_points = Some(sim_points(&hands_off_best));
        extra_runs.push((
            "Simulated, hands-off @ 9.25 m/s trim fixing",
            hands_off_best,
        ));
        let hands_off_trim = fly_ideal(
            ControllerKind::NoOp,
            ActuatorMask::UNCONTROLLED,
            TRIM_SPEED_MPS,
            None,
            RYUKAI_EXIT_STATE,
            Some(
                nominal_info(TRIM_SPEED_MPS, RYUKAI_EXIT_STATE)
                    .target_trim
                    .pilot_position_m,
            ),
        )?;
        write_sim_csv(&out_dir.join("sim-hands-off-trim.csv"), &hands_off_trim)?;
        extra_runs.push((
            "Simulated, hands-off @ 10.60 m/s trim fixing",
            hands_off_trim,
        ));
    }
    if cg_only {
        let cg_only_run = fly_ideal(
            controller_kind,
            ActuatorMask::CG_ONLY,
            BEST_GLIDE_SPEED_MPS,
            None,
            RYUKAI_EXIT_STATE,
            None,
        )?;
        write_sim_csv(&out_dir.join("sim-cg-only.csv"), &cg_only_run)?;
        cg_only_points = Some(sim_points(&cg_only_run));
        extra_runs.push(("Simulated, CG-only control, distance strategy", cg_only_run));
    }

    let best_points = sim_points(&best_glide);
    let trim_points = sim_points(&trim);
    let rows = [
        (
            "Measured (TORICA 25th, Ryukai)",
            compute_metrics(&measured_points),
        ),
        (
            "Simulated, auto CG+steering, distance strategy",
            compute_metrics(&best_points),
        ),
        (
            "Simulated, auto CG+steering @ 10.60 m/s",
            compute_metrics(&trim_points),
        ),
    ];

    let max_time = rows
        .iter()
        .map(|(_, metrics)| metrics.flight_time_s)
        .fold(0.0_f64, f64::max);
    draw_overlay(
        &out_dir.join("flight-log-comparison-auto.png"),
        "Flight-log comparison: measured vs auto-controlled simulation (t = 0 at platform exit)",
        &[
            ChartSeries {
                label: "Measured (TORICA)",
                color: (0, 0, 0),
                points: &measured_points,
            },
            ChartSeries {
                label: "Sim auto, distance strategy",
                color: (200, 30, 30),
                points: &best_points,
            },
            ChartSeries {
                label: "Sim auto @ 10.60 m/s (trim)",
                color: (30, 80, 200),
                points: &trim_points,
            },
        ],
        max_time.ceil(),
    )?;

    // Control-mode chart for the dip-and-recovery follow-up: the same
    // measured flight against the three 9.25 m/s configurations (full
    // auto control, hands-off trim fixing, CG-only control). Drawn only
    // when both extra configurations were run.
    if let (Some(hands_off_points), Some(cg_points)) = (&hands_off_best_points, &cg_only_points) {
        draw_overlay(
            &out_dir.join("ryukai-control-modes.png"),
            "Ryukai (TORICA 25th): control-mode comparison (t = 0 at platform exit)",
            &[
                ChartSeries {
                    label: "Measured (TORICA)",
                    color: (0, 0, 0),
                    points: &measured_points,
                },
                ChartSeries {
                    label: "Sim auto, distance strategy",
                    color: (200, 30, 30),
                    points: &best_points,
                },
                ChartSeries {
                    label: "Sim hands-off @ 9.25 m/s trim fixing",
                    color: (20, 150, 70),
                    points: hands_off_points,
                },
                ChartSeries {
                    label: "Sim CG-only, distance strategy",
                    color: (230, 120, 20),
                    points: cg_points,
                },
            ],
            max_time.ceil(),
        )?;
    }

    let mut table = metrics_table(&rows);
    if !extra_runs.is_empty() {
        // Transient analyses need the series, not just the metrics.
        let mut all_points: Vec<(&str, Vec<SeriesPoint>)> = vec![
            ("Measured (TORICA 25th, Ryukai)", measured_points.clone()),
            (
                "Simulated, auto CG+steering, distance strategy",
                best_points.clone(),
            ),
            (
                "Simulated, auto CG+steering @ 10.60 m/s",
                trim_points.clone(),
            ),
        ];
        for (label, run) in &extra_runs {
            all_points.push((label, sim_points(run)));
        }
        let transient_rows: Vec<TransientRow> = all_points
            .iter()
            .map(|(label, points)| TransientRow {
                label,
                metrics: compute_metrics(points),
                transient: analyze_transient(points),
            })
            .collect();
        table.push_str(&transient_section(&transient_rows));
    }
    // Preserve a previously generated marked second-test section: the
    // default pipeline rewrites metrics.md, the second-test mode owns
    // its marked block.
    let metrics_path = out_dir.join("metrics.md");
    if let Ok(existing) = std::fs::read_to_string(&metrics_path)
        && let (Some(start), Some(end)) = (
            existing.find(RAY_SECTION_START),
            existing.find(RAY_SECTION_END),
        )
    {
        let preserved = &existing[start..end + RAY_SECTION_END.len()];
        table.push('\n');
        table.push_str(preserved);
        table.push('\n');
    }
    std::fs::write(&metrics_path, &table)?;
    println!("{table}");
    for (label, run) in [("best glide", &best_glide), ("trim", &trim)] {
        match run.contact_time_s {
            Some(t) => println!("simulated {label} run: water contact at {t:.2} s"),
            None => println!("simulated {label} run: no water contact within the time cap"),
        }
    }
    for (label, run) in &extra_runs {
        match run.contact_time_s {
            Some(t) => println!("simulated {label} run: water contact at {t:.2} s"),
            None => println!("simulated {label} run: no water contact within the time cap"),
        }
    }
    println!(
        "wrote {} and per-flight CSVs under {}",
        out_dir.join("flight-log-comparison-auto.png").display(),
        out_dir.display()
    );
    Ok(())
}

/// Dip depths of the first test (TORICA 25th, Ryukai), from the sections
/// above: the reference pair for the systematic-shortfall question.
const RYUKAI_MEASURED_DIP_M: f64 = 5.76;
const RYUKAI_CG_ONLY_DIP_M: f64 = 3.37;

/// Second-test mode (`--log-file`): compares one external aligned
/// measured log against CG-only simulations initialized at that log's
/// exit state. Written for the 24th-generation Ray flight (extraction:
/// `scripts/extract-ray-log.py`); the exit state and target speeds come
/// from the command line so the mode stays a generic log-file path.
/// The primary run's target is the measured flight's own steady speed
/// (the shared [10, 30] s window mean) unless `--target-speed` is
/// given, so the transient shape is compared at matched conditions.
/// Results are merged into `<out_dir>/metrics.md` as a marked section
/// (replaced on re-runs) and the simulated series are written as CSVs.
#[allow(clippy::too_many_arguments)]
fn run_second_test(
    log_file: &std::path::Path,
    out_dir: &std::path::Path,
    exit_speed: Option<f64>,
    exit_altitude: Option<f64>,
    exit_pitch_deg: Option<f64>,
    target_speed: Option<f64>,
    also_target_speed: Option<f64>,
    controller_kind: ControllerKind,
) -> Result<(), Box<dyn Error>> {
    let measured = load_measured_csv(log_file)?;
    let measured_points: Vec<SeriesPoint> = measured
        .iter()
        .map(|sample| SeriesPoint {
            t_s: sample.t_s,
            altitude_m: sample.altitude_m,
            airspeed_mps: sample.airspeed_mps,
            distance_m: sample.distance_m,
        })
        .collect();
    let measured_metrics = compute_metrics(&measured_points);
    let exit = ExitState {
        airspeed_mps: exit_speed.unwrap_or(measured[0].airspeed_mps),
        altitude_m: exit_altitude.unwrap_or(measured[0].altitude_m),
        pitch_rad: exit_pitch_deg.unwrap_or(0.0).to_radians(),
    };
    let primary_target = target_speed.unwrap_or(measured_metrics.steady_speed_mps);

    let primary = fly_ideal(
        controller_kind,
        ActuatorMask::CG_ONLY,
        primary_target,
        None,
        exit,
        None,
    )?;
    std::fs::create_dir_all(out_dir)?;
    write_sim_csv(&out_dir.join("sim-cg-only-logfile.csv"), &primary)?;
    let mut runs: Vec<(String, FlightRun)> = vec![(
        format!("Simulated, CG-only @ {primary_target:.2} m/s (matched)"),
        primary,
    )];
    if let Some(also) = also_target_speed {
        let extra = fly_ideal(
            controller_kind,
            ActuatorMask::CG_ONLY,
            also,
            None,
            exit,
            None,
        )?;
        write_sim_csv(&out_dir.join("sim-cg-only-logfile-alt.csv"), &extra)?;
        runs.push((format!("Simulated, CG-only @ {also:.2} m/s"), extra));
    }

    let mut rows: Vec<TransientRow> = vec![TransientRow {
        label: "Measured (TORICA 24th, Ray)",
        metrics: measured_metrics,
        transient: analyze_transient(&measured_points),
    }];
    let mut run_points: Vec<Vec<SeriesPoint>> = Vec::new();
    for (label, run) in &runs {
        let points = sim_points(run);
        rows.push(TransientRow {
            label,
            metrics: compute_metrics(&points),
            transient: analyze_transient(&points),
        });
        run_points.push(points);
    }

    // Overlay chart of the second test: measured Ray against the
    // CG-only runs (matched target first, the second target when run).
    let chart_max_time = rows
        .iter()
        .map(|row| row.metrics.flight_time_s)
        .fold(0.0_f64, f64::max)
        .ceil();
    let primary_label = format!("Sim CG-only @ {primary_target:.2} m/s (matched)");
    let alt_label = also_target_speed.map(|also| format!("Sim CG-only @ {also:.2} m/s"));
    let mut chart_series: Vec<ChartSeries> = vec![ChartSeries {
        label: "Measured (TORICA 24th, Ray)",
        color: (0, 0, 0),
        points: &measured_points,
    }];
    let run_colors = [(200, 30, 30), (30, 80, 200)];
    for (index, points) in run_points.iter().enumerate() {
        let label = if index == 0 {
            primary_label.as_str()
        } else {
            alt_label
                .as_deref()
                .unwrap_or("Sim CG-only (second target)")
        };
        chart_series.push(ChartSeries {
            label,
            color: run_colors[index.min(run_colors.len() - 1)],
            points,
        });
    }
    draw_overlay(
        &out_dir.join("ray-comparison.png"),
        "Ray (TORICA 24th): measured vs CG-only simulation (t = 0 at platform exit)",
        &chart_series,
        chart_max_time,
    )?;

    let section = ray_section(&rows, exit);
    let metrics_path = out_dir.join("metrics.md");
    let existing = std::fs::read_to_string(&metrics_path).unwrap_or_default();
    let merged = merge_marked_section(&existing, &section);
    std::fs::write(&metrics_path, merged)?;
    println!("{section}");
    for (label, run) in &runs {
        match run.contact_time_s {
            Some(t) => println!("simulated {label} run: water contact at {t:.2} s"),
            None => println!("simulated {label} run: no water contact within the time cap"),
        }
    }
    println!(
        "wrote {} and per-flight CSVs under {}",
        out_dir.join("ray-comparison.png").display(),
        out_dir.display()
    );
    Ok(())
}

/// Custom-exit mode (`--custom-exit`): one flight from the exit
/// state given by `--exit-speed` (airspeed, m/s),
/// `--exit-altitude` (composite-CG altitude, m), `--exit-pitch-deg`
/// (velocity horizontal) and `--headwind` (uniform headwind, m/s;
/// initial ground speed = exit airspeed - headwind), under the
/// selected division mask, control law and observation spec.
/// Defaults are the Ryukai exit state in calm air, CG-only mask,
/// sf-v5, ideal observation. With `--hands-off` (or
/// `--division hands-off` with no controller) the flight is
/// uncontrolled: pilot position and tail incidence stay fixed at
/// the exit-speed trim the controlled revisions start from.
struct CustomExitArgs<'a> {
    out_dir: &'a std::path::Path,
    exit_speed: Option<f64>,
    exit_altitude: Option<f64>,
    exit_pitch_deg: Option<f64>,
    target_speed: Option<f64>,
    headwind_mps: f64,
    controller_kind: ControllerKind,
    mask: Option<ActuatorMask>,
    hands_off: bool,
    scenario: Scenario,
    monte_carlo: Option<usize>,
    monte_carlo_lhs: bool,
    mc_save_runs: Vec<usize>,
    error_sensitivity: bool,
    mc_seed_base: u64,
    tune: Vec<(String, f64)>,
    estimator_kind: Option<EstimatorKind>,
}

fn run_custom_exit(args: CustomExitArgs<'_>) -> Result<(), Box<dyn Error>> {
    let CustomExitArgs {
        out_dir,
        exit_speed,
        exit_altitude,
        exit_pitch_deg,
        target_speed,
        headwind_mps,
        controller_kind,
        mask,
        hands_off,
        scenario,
        monte_carlo,
        monte_carlo_lhs,
        mc_save_runs,
        error_sensitivity,
        mc_seed_base,
        tune,
        estimator_kind,
    } = args;
    // --estimator selects the controller's estimator only; it does
    // not choose a preset. Single runs default to the stage-2
    // base, Monte Carlo / sensitivity to stage 3, as established.
    // With an explicit scenario it switches the observation to
    // realistic sensors (an estimator needs a sensor frame).
    let mut scenario = scenario;
    if let Some(kind) = estimator_kind {
        if scenario.conditions.is_none() && monte_carlo.is_none() && !error_sensitivity {
            scenario = Scenario::stage2();
        }
        scenario.observation = ObservationSpec::RealisticSensors;
        scenario.options.estimator_kind = Some(kind);
    }
    let exit = ExitState {
        airspeed_mps: exit_speed.unwrap_or(RYUKAI_EXIT_STATE.airspeed_mps),
        altitude_m: exit_altitude.unwrap_or(RYUKAI_EXIT_STATE.altitude_m),
        pitch_rad: exit_pitch_deg.unwrap_or(0.0).to_radians(),
    };
    let target = target_speed.unwrap_or(BEST_GLIDE_SPEED_MPS);
    let mask = mask.unwrap_or_else(|| controller_kind.home_mask());
    if let Some(runs) = monte_carlo {
        // The base scenario is inherited whole — conditions,
        // observation spec, controller preset — and only the
        // error items are randomized around it. Without an
        // explicit scenario the base is stage 3, as before.
        let base = if scenario.conditions.is_none() {
            let mut base = Scenario::stage3();
            base.options.estimator_kind = scenario.options.estimator_kind;
            base
        } else {
            scenario
        };
        return run_monte_carlo(
            target,
            mask,
            exit,
            headwind_mps,
            controller_kind,
            runs,
            monte_carlo_lhs,
            &mc_save_runs,
            base,
            mc_seed_base,
            out_dir,
            &tune,
        );
    }
    if error_sensitivity {
        let base = if scenario.conditions.is_none() {
            let mut base = Scenario::stage3();
            base.options.estimator_kind = scenario.options.estimator_kind;
            base
        } else {
            scenario
        };
        return run_error_sensitivity(
            target,
            mask,
            exit,
            headwind_mps,
            controller_kind,
            base,
            out_dir,
            &tune,
        );
    }
    let run = run_flight(RunSpec {
        division: Division::new(mask, scenario.observation),
        controller: build_controller(&BuildSpec {
            kind: controller_kind,
            target_speed_mps: target,
            constant_speed_mps: None,
            exit,
            observation: scenario.observation,
            options: scenario.options,
            tune: &tune,
        }),
        exit,
        headwind_mps,
        target_speed_mps: target,
        fixed_pilot_position_m: None,
        conditions: scenario.conditions.unwrap_or_else(RealWorldConfig::ideal),
    })?;
    std::fs::create_dir_all(out_dir)?;
    let csv_path = out_dir.join(if hands_off {
        "sim-hands-off-custom.csv".to_string()
    } else {
        match controller_kind {
            ControllerKind::ElevatorOnly => "sim-elevator-only-custom.csv".to_string(),
            ControllerKind::Combined => "sim-cg-plus-elevator-custom.csv".to_string(),
            ControllerKind::StateFeedback(_) | ControllerKind::LegacyPi => {
                "sim-cg-only-custom.csv".to_string()
            }
            other => format!("sim-{}-custom.csv", other.name()),
        }
    });
    write_sim_csv(&csv_path, &run)?;

    let samples = &run.samples;
    let last = samples.last().ok_or("empty flight")?;
    // True body pitch rate from the flight state; differencing the
    // quantized pitch output would invent 0.1 deg/s pulses in cruise.
    let max_pitch_rate_deg_s = samples
        .iter()
        .map(|sample| sample.pitch_rate_deg_s.abs())
        .fold(0.0_f64, f64::max);
    // Cruise speed oscillation: airspeed std over [15, 35] s.
    let cruise: Vec<f64> = samples
        .iter()
        .filter(|sample| (15.0..=35.0).contains(&sample.t_s))
        .map(|sample| sample.airspeed_mps)
        .collect();
    let cruise_std = if cruise.len() > 1 {
        let mean = cruise.iter().sum::<f64>() / cruise.len() as f64;
        (cruise.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / cruise.len() as f64).sqrt()
    } else {
        f64::NAN
    };
    // Float: the metrics definition (contiguous tail segment below
    // 1.5 m CG altitude), shared with the comparison tables so the
    // same flight reports the same float everywhere.
    let metrics = compute_metrics(&sim_points(&run));
    let float_duration_s = metrics.float_duration_s;
    let float_sink_mps = metrics.float_sink_mps;
    if hands_off {
        println!(
            "custom exit: airspeed {:.2} m/s, altitude {:.2} m, pitch {:+.1} deg, headwind {:.2} m/s (initial ground speed {:.2} m/s), hands-off (pilot and tail fixed at exit trim)",
            exit.airspeed_mps,
            exit.altitude_m,
            exit.pitch_rad.to_degrees(),
            headwind_mps,
            exit.airspeed_mps - headwind_mps,
        );
    } else {
        let division = match mask {
            ActuatorMask::ELEVATOR_ONLY => "elevator-only",
            ActuatorMask::COMBINED => "CG+elevator combined",
            ActuatorMask::UNCONTROLLED => "hands-off",
            _ => "CG-only",
        };
        println!(
            "custom exit: airspeed {:.2} m/s, altitude {:.2} m, pitch {:+.1} deg, headwind {:.2} m/s (initial ground speed {:.2} m/s), {division}, controller {}",
            exit.airspeed_mps,
            exit.altitude_m,
            exit.pitch_rad.to_degrees(),
            headwind_mps,
            exit.airspeed_mps - headwind_mps,
            controller_kind.name(),
        );
    }
    println!("distance (ground): {:.1} m", last.distance_m);
    match run.contact_time_s {
        Some(t) => println!("flight time (water contact): {t:.2} s"),
        None => println!("flight time: no water contact within the time cap"),
    }
    println!("max |pitch rate|: {max_pitch_rate_deg_s:.2} deg/s");
    println!("cruise airspeed std [15, 35] s: {cruise_std:.3} m/s");
    println!("float (< 1.5 m): {float_duration_s:.2} s, mean sink {float_sink_mps:.3} m/s");
    println!(
        "contact state: airspeed {:.2} m/s, alpha {:.2} deg, drag {:.1} N",
        last.airspeed_mps, last.alpha_deg, last.drag_n
    );
    println!("wrote {}", csv_path.display());
    Ok(())
}

const RAY_SECTION_START: &str = "<!-- ray-second-test:start -->";
const RAY_SECTION_END: &str = "<!-- ray-second-test:end -->";

/// Replaces the marked Ray section inside `existing`, or appends it.
fn merge_marked_section(existing: &str, section: &str) -> String {
    if let (Some(start), Some(end)) = (
        existing.find(RAY_SECTION_START),
        existing.find(RAY_SECTION_END),
    ) {
        let mut merged = String::from(&existing[..start]);
        merged.push_str(section);
        merged.push_str(&existing[end + RAY_SECTION_END.len()..]);
        merged
    } else if existing.is_empty() {
        format!("# Flight-log comparison metrics (t = 0 at platform exit)\n\n{section}")
    } else {
        format!("{}\n{section}", existing.trim_end())
    }
}

/// The Ray second-test section of metrics.md. The exit-identification
/// figures are the output of `scripts/extract-ray-log.py` on
/// `25th_Analysis/FlightLogs/2024_Ray.xlsx`; the comparison values are
/// computed here so the section stays reproducible.
fn ray_section(rows: &[TransientRow], exit: ExitState) -> String {
    let fmt = |value: f64, unit: &str| {
        if value.is_nan() {
            "n/a".to_string()
        } else {
            format!("{value:.2} {unit}")
        }
    };
    let opt =
        |value: Option<f64>, unit: &str| value.map_or("none detected".into(), |v| fmt(v, unit));
    let mut section = String::new();
    section.push_str(RAY_SECTION_START);
    section.push_str(
        "\n## Second test: 24th-generation Ray flight, CG-only control\n\n\
         Purpose: the first test (Ryukai, above) left the simulator's CG-only \
         dip shallower than measured (3.37 m against 5.76 m). This section runs \
         the same CG-only comparison against a second measured flight — the \
         24th-generation aircraft \"Ray\" (2024), from `25th_Analysis/\
         FlightLogs/2024_Ray.xlsx`, extracted by `scripts/extract-ray-log.py` — \
         to check whether that shortfall is systematic.\n\n\
         Reservations:\n\n\
         - Ray's log has no AoA/AoS channels, so no wind estimation is \
         possible. The air is treated as calm; any measured ground/air \
         difference cannot be separated.\n\
         - No design parameter set for Ray exists in torica-org, so the \
         physics side remains the REWRITE-derived aircraft of the first \
         test. This is a cross-airframe test of the transient behaviour \
         class, not a matched-airframe validation.\n\
         - Altitude is the team's own fused estimate (Sheet2's offset \
         variant: Sheet1's lake-relative pressure altitude + 2.107 m, \
         reading ~0 at water contact), centred-moving-averaged over \
         0.5 s against the pressure column's +-1 m sample noise. GPS \
         altitude was checked and rejected (step-wise updates; it reads \
         below water level mid-flight). The underside ultrasonic range \
         corroborates the dip shape (valid echoes of 2.0-3.2 m at the \
         dip) but saturates above 10 m, so it cannot arbitrate the \
         absolute level; the pressure series reads 1.4-2.0 m below the \
         ultrasonic range in the low float, an unresolved reference \
         difference that cancels in the dip depth.\n\n",
    );
    section.push_str(&format!(
        "Platform exit, identified from the log's own channels: file t = \
         3.12 +- 0.2 s. The ultrasonic range sits at deck distance (0.79 m \
         falling to 0.28 m along the sloped deck) and jumps to its 10 m \
         saturation between file t = 3.089 and 3.145 (midpoint 3.117); \
         the GPS track reaches the 10 m deck length at file t = 3.03; \
         the airspeed integral reaches 10 m at file t = 2.24 raw and \
         2.75 with the stationary SDP reading (1.20 m/s) removed — the \
         weakest channel, as the SDP reads airflow before the aircraft \
         moves; the longitudinal accel mean changes from -0.76 m/s^2 in \
         the second before the jump to +0.53 m/s^2 in the second after. \
         Exit state: airspeed {:.2} m/s, altitude {:.2} m, pitch {:+.1} \
         deg (the pull-up was already under way on the deck; the \
         measured pitch maximum after exit is +17.1 deg at +0.94 s). \
         The simulation is initialized at that state, velocity \
         horizontal, so it starts at the measured angle of attack. The \
         primary CG-only target is the measured flight's own steady \
         speed (the [10, 30] s window mean below).\n\n",
        exit.airspeed_mps,
        exit.altitude_m,
        exit.pitch_rad.to_degrees(),
    ));
    section.push_str("| Metric |");
    for row in rows {
        section.push_str(&format!(" {} |", row.label));
    }
    section.push_str("\n|---|");
    for _ in rows {
        section.push_str("---|");
    }
    section.push('\n');
    let line = |name: &str, pick: &dyn Fn(&TransientRow) -> String, section: &mut String| {
        let mut row = format!("| {name} |");
        for item in rows {
            row.push_str(&format!(" {} |", pick(item)));
        }
        row.push('\n');
        section.push_str(&row);
    };
    line(
        "Flight time",
        &|r| fmt(r.metrics.flight_time_s, "s"),
        &mut section,
    );
    line(
        "Distance",
        &|r| r.metrics.distance_m.map_or("n/a".into(), |d| fmt(d, "m")),
        &mut section,
    );
    line(
        "Exit altitude",
        &|r| fmt(r.metrics.exit_altitude_m, "m"),
        &mut section,
    );
    line(
        "Transient altitude loss (first 8 s)",
        &|r| fmt(r.metrics.dip_depth_m, "m"),
        &mut section,
    );
    line(
        "Dip minimum at",
        &|r| fmt(r.metrics.dip_time_s, "s"),
        &mut section,
    );
    line(
        "Recovery (+1.0 m above dip min)",
        &|r| {
            r.metrics
                .recovery_time_s
                .map_or("none".into(), |t| fmt(t, "s"))
        },
        &mut section,
    );
    line(
        "Altitude at 7.3 s",
        &|r| fmt(r.transient.altitude_at_7_3_m, "m"),
        &mut section,
    );
    line(
        "Gain above dip min by 7.3 s",
        &|r| fmt(r.transient.gain_above_min_by_7_3_m, "m"),
        &mut section,
    );
    line(
        "Phugoid period (5-30 s)",
        &|r| opt(r.transient.phugoid_period_s, "s"),
        &mut section,
    );
    line(
        "Phugoid amplitude (5-30 s)",
        &|r| opt(r.transient.phugoid_amplitude_mps, "m/s"),
        &mut section,
    );
    line(
        "Steady speed 10-30 s",
        &|r| fmt(r.metrics.steady_speed_mps, "m/s"),
        &mut section,
    );
    line(
        "Steady sink 10-30 s",
        &|r| fmt(r.metrics.steady_sink_mps, "m/s"),
        &mut section,
    );
    line(
        "Float duration < 1.5 m",
        &|r| fmt(r.metrics.float_duration_s, "s"),
        &mut section,
    );
    line(
        "Float sink",
        &|r| fmt(r.metrics.float_sink_mps, "m/s"),
        &mut section,
    );

    // Systematic-shortfall verdict, generated from the computed values.
    let measured = &rows[0];
    let matched = &rows[1];
    let ryukai_shortfall = RYUKAI_MEASURED_DIP_M - RYUKAI_CG_ONLY_DIP_M;
    let ray_shortfall = measured.metrics.dip_depth_m - matched.metrics.dip_depth_m;
    // Run-quality notes: a primary run that contacts water long before
    // the measured flight ends has its "dip" on a flight that never
    // sustains the glide, and a second run, when present, corroborates
    // (or weakens) the shortfall on a sustained flight.
    let mut run_notes = String::new();
    if matched.metrics.flight_time_s < 0.6 * measured.metrics.flight_time_s {
        run_notes.push_str(&format!(
            " Note on the primary run: at the matched target the \
             simulation contacts water at {:.2} s without sustaining \
             the measured flight's long float, so its dip minimum is \
             the opening of a terminal descent rather than a recovered \
             transient.",
            matched.metrics.flight_time_s,
        ));
    }
    if let Some(alt) = rows.get(2) {
        run_notes.push_str(&format!(
            " The second, higher-target run sustains the flight \
             ({:.2} s, {:.1} m) and shows a shortfall of {:.2} m on \
             the same definition.",
            alt.metrics.flight_time_s,
            alt.metrics.distance_m.unwrap_or(f64::NAN),
            measured.metrics.dip_depth_m - alt.metrics.dip_depth_m,
        ));
    }
    section.push_str(&format!(
        "\nDip-depth shortfall of the CG-only simulation, both tests:\n\n\
         | Test | Measured dip | Simulated CG-only dip | Shortfall |\n\
         |---|---|---|---|\n\
         | Ryukai (25th, matched airframe family) | {RYUKAI_MEASURED_DIP_M:.2} m | \
         {RYUKAI_CG_ONLY_DIP_M:.2} m | {ryukai_shortfall:.2} m |\n\
         | Ray (24th, cross-airframe) | {:.2} m | {:.2} m | {ray_shortfall:.2} m |\n\n",
        measured.metrics.dip_depth_m, matched.metrics.dip_depth_m,
    ));
    if ray_shortfall >= 1.0 {
        section.push_str(&format!(
            "Verdict: the shortfall is systematic. On both measured flights \
             the CG-only simulation's dip is shallower than the measured \
             dip — by {ryukai_shortfall:.2} m on Ryukai and by \
             {ray_shortfall:.2} m on Ray — although the two flights differ \
             in generation, exit speed and dip size. Under CG-only control \
             the model does not convert as much height into the launch \
             transient as the real aircraft do; the deficit sits in the \
             bare longitudinal dynamics at the low-speed, high-incidence \
             exit condition (Ray exits at {:.2} m/s with the pull-up \
             already at {:+.1} deg), not in one flight's data or in the \
             elevator channel, which this control mode does not use.{run_notes}\n",
            exit.airspeed_mps,
            exit.pitch_rad.to_degrees(),
        ));
    } else if ray_shortfall <= -1.0 {
        section.push_str(&format!(
            "Verdict: the shortfall is not systematic. On Ray the CG-only \
             simulation's dip is deeper than measured by {:.2} m, against \
             the {ryukai_shortfall:.2} m shortfall on Ryukai; the sign \
             flips between the two flights, so the Ryukai deficit does \
             not generalize — it is specific to that flight's conditions \
             or data, not a property of the model class.{run_notes}\n",
            -ray_shortfall,
        ));
    } else {
        section.push_str(&format!(
            "Verdict: on Ray the CG-only dip matches the measured dip \
             within {ray_shortfall:.2} m, so the {ryukai_shortfall:.2} m \
             shortfall on Ryukai does not reproduce at the same size on \
             the second flight. The shortfall is not confirmed as \
             systematic; it may belong to Ryukai's exit conditions \
             (higher exit speed, level attitude) rather than to the \
             model class as a whole.{run_notes}\n",
        ));
    }
    section.push_str(RAY_SECTION_END);
    section.push('\n');
    section
}

fn sim_points(run: &FlightRun) -> Vec<SeriesPoint> {
    run.samples
        .iter()
        .map(|sample| SeriesPoint {
            t_s: sample.t_s,
            altitude_m: sample.altitude_m,
            airspeed_mps: sample.airspeed_mps,
            distance_m: Some(sample.distance_m),
        })
        .collect()
}

/// Monte Carlo robustness evaluation: error items (see
/// `ERROR_ITEMS`) drawn around the inherited base config —
/// truncated-normal deviates, or Latin-hypercube strata with
/// `--monte-carlo-lhs`. The controller's trim references stay
/// nominal (see `run_flight`), so the draws price design /
/// manufacturing / measurement error against the design-exact
/// benchmark. Reports mean and lower-percentile distance and the
/// worst contact-alpha margin; per-run results and deviates go
/// to a CSV. Non-finite runs are counted and excluded from the
/// statistics instead of panicking the sort.
#[allow(clippy::too_many_arguments)]
fn run_monte_carlo(
    target_speed_mps: f64,
    mask: ActuatorMask,
    exit: ExitState,
    headwind_mps: f64,
    controller_kind: ControllerKind,
    runs: usize,
    latin_hypercube: bool,
    save_runs: &[usize],
    base: Scenario,
    seed_base: u64,
    out_dir: &std::path::Path,
    tune: &[(String, f64)],
) -> Result<(), Box<dyn Error>> {
    let base_conditions = base.conditions.unwrap_or_else(RealWorldConfig::stage3);
    // Stall break from the single aircraft constant, not a rounded
    // copy: 0.1492176 rad = 8.550 deg.
    let stall_break_deg = aircraft::STALL_ALPHA_RAD.to_degrees();
    let draws = error_draws(runs, seed_base, latin_hypercube);
    let mut distances = Vec::new();
    let mut contact_alphas = Vec::new();
    let mut max_alphas = Vec::new();
    let mut non_finite_runs = 0_usize;
    let mut rows =
        String::from("run,seed,distance_m,flight_time_s,contact_alpha_deg,max_alpha_deg");
    for item in ERROR_ITEMS {
        rows.push_str(&format!(",z_{}", item.name));
    }
    rows.push('\n');
    for (run_index, zs) in draws.iter().enumerate() {
        let seed = seed_base + run_index as u64;
        let config = RealWorldConfig::draw_around(base_conditions, seed, zs);
        let run = run_flight(RunSpec {
            division: Division::new(mask, base.observation),
            controller: build_controller(&BuildSpec {
                kind: controller_kind,
                target_speed_mps,
                constant_speed_mps: None,
                exit,
                observation: base.observation,
                options: base.options,
                tune,
            }),
            exit,
            headwind_mps,
            target_speed_mps,
            fixed_pilot_position_m: None,
            conditions: config,
        })?;
        if save_runs.contains(&run_index) {
            std::fs::create_dir_all(out_dir)?;
            write_sim_csv(
                &out_dir.join(format!(
                    "monte-carlo-{}-run{run_index}.csv",
                    controller_kind.name()
                )),
                &run,
            )?;
        }
        let last = run.samples.last().ok_or("empty flight")?;
        let max_alpha = run
            .samples
            .iter()
            .map(|sample| sample.alpha_deg)
            .fold(f64::MIN, f64::max);
        if last.distance_m.is_finite() && last.alpha_deg.is_finite() && max_alpha.is_finite() {
            distances.push(last.distance_m);
            contact_alphas.push(last.alpha_deg);
            max_alphas.push(max_alpha);
        } else {
            non_finite_runs += 1;
        }
        rows.push_str(&format!(
            "{},{},{:.2},{:.2},{:.3},{:.3}",
            run_index,
            seed,
            last.distance_m,
            run.contact_time_s.unwrap_or(f64::NAN),
            last.alpha_deg,
            max_alpha
        ));
        for z in zs {
            rows.push_str(&format!(",{z:.3}"));
        }
        rows.push('\n');
    }
    std::fs::create_dir_all(out_dir)?;
    let csv_path = out_dir.join(format!("monte-carlo-{}.csv", controller_kind.name()));
    std::fs::write(&csv_path, rows)?;
    if distances.is_empty() {
        return Err("monte carlo: every run was non-finite".into());
    }

    let percentile = |values: &[f64], fraction: f64| {
        let mut sorted = values.to_vec();
        sorted.sort_by(f64::total_cmp);
        let index = ((sorted.len() - 1) as f64 * fraction).round() as usize;
        sorted[index]
    };
    let mean = distances.iter().sum::<f64>() / distances.len() as f64;
    let std =
        (distances.iter().map(|d| (d - mean).powi(2)).sum::<f64>() / distances.len() as f64).sqrt();
    let stall_runs = max_alphas.iter().filter(|a| **a > stall_break_deg).count();
    println!(
        "monte carlo: {} runs{}, division {}, controller {}, estimator {}, exit airspeed {:.2} m/s, altitude {:.2} m, pitch {:+.1} deg, headwind {:.2} m/s, base gain_scale {:.2}, flare_speed_override {:.2} m/s, guard_release {}, trim_drag_k {:.2}, seed_base {}",
        runs,
        if latin_hypercube {
            " (latin hypercube)"
        } else {
            ""
        },
        mask.name(),
        controller_kind.name(),
        base.options
            .estimator_kind
            .map_or("preset-default", |kind| kind.name()),
        exit.airspeed_mps,
        exit.altitude_m,
        exit.pitch_rad.to_degrees(),
        headwind_mps,
        base.options.gain_scale,
        base.options.flare_speed_override_mps.unwrap_or(0.0),
        base.options.alpha_guard_release,
        base_conditions.trim_drag_k_tail,
        seed_base
    );
    println!(
        "distance: mean {:.1} m, std {:.1} m, p50 {:.1} m, p10 {:.1} m, p5 {:.1} m, min {:.1} m, max {:.1} m",
        mean,
        std,
        percentile(&distances, 0.50),
        percentile(&distances, 0.10),
        percentile(&distances, 0.05),
        percentile(&distances, 0.0),
        percentile(&distances, 1.0)
    );
    println!(
        "contact alpha: mean {:.2} deg, max {:.2} deg (stall break {:.2} deg, worst margin {:.2} deg)",
        contact_alphas.iter().sum::<f64>() / contact_alphas.len() as f64,
        percentile(&contact_alphas, 1.0),
        stall_break_deg,
        stall_break_deg - percentile(&contact_alphas, 1.0)
    );
    println!(
        "runs with max alpha beyond stall break: {} / {}",
        stall_runs, runs
    );
    if non_finite_runs > 0 {
        println!("non-finite runs excluded from statistics: {non_finite_runs} / {runs}");
    }
    println!("wrote {}", csv_path.display());
    Ok(())
}

/// One-at-a-time error sensitivity: the design-exact benchmark
/// (base config with every error item nominal) against each item
/// moved alone to +/-1 sigma and +/-2 sigma, everything else
/// nominal, same noise seed throughout. Sorted by worst distance
/// loss so the manufacturing/calibration priorities read off the
/// top. The profile-drag item is centred at +5%, so its -1 sigma
/// point is the design-exact aircraft.
#[allow(clippy::too_many_arguments)]
fn run_error_sensitivity(
    target_speed_mps: f64,
    mask: ActuatorMask,
    exit: ExitState,
    headwind_mps: f64,
    controller_kind: ControllerKind,
    base: Scenario,
    out_dir: &std::path::Path,
    tune: &[(String, f64)],
) -> Result<(), Box<dyn Error>> {
    let stall_break_deg = aircraft::STALL_ALPHA_RAD.to_degrees();
    let base_conditions = base.conditions.unwrap_or_else(RealWorldConfig::stage3);
    let fly = |config: RealWorldConfig| -> Result<(f64, f64, f64), Box<dyn Error>> {
        let run = run_flight(RunSpec {
            division: Division::new(mask, base.observation),
            controller: build_controller(&BuildSpec {
                kind: controller_kind,
                target_speed_mps,
                constant_speed_mps: None,
                exit,
                observation: base.observation,
                options: base.options,
                tune,
            }),
            exit,
            headwind_mps,
            target_speed_mps,
            fixed_pilot_position_m: None,
            conditions: config,
        })?;
        let last = run.samples.last().ok_or("empty flight")?;
        let max_alpha = run
            .samples
            .iter()
            .map(|sample| sample.alpha_deg)
            .fold(f64::MIN, f64::max);
        Ok((last.distance_m, last.alpha_deg, stall_break_deg - max_alpha))
    };
    let nominal = base_conditions.nominal_errors();
    let (benchmark_m, benchmark_alpha, benchmark_margin) = fly(nominal)?;
    println!(
        "error sensitivity: controller {}, exit airspeed {:.2} m/s, altitude {:.2} m, pitch {:+.1} deg, headwind {:.2} m/s",
        controller_kind.name(),
        exit.airspeed_mps,
        exit.altitude_m,
        exit.pitch_rad.to_degrees(),
        headwind_mps
    );
    println!(
        "benchmark (design-exact): distance {benchmark_m:.1} m, contact alpha {benchmark_alpha:.2} deg, stall margin (max alpha) {benchmark_margin:.2} deg"
    );
    println!(
        "{:<20} {:<16} {:>22} {:>22} {:>22} {:>22} {:>10}",
        "item", "1 sigma", "-2 sigma", "-1 sigma", "+1 sigma", "+2 sigma", "worst dm"
    );
    let mut table: Vec<(f64, String, String)> = Vec::new();
    let mut csv =
        String::from("item,sigma,z,distance_m,delta_m,contact_alpha_deg,stall_margin_deg\n");
    csv.push_str(&format!(
        "benchmark,,0,{benchmark_m:.2},0,{benchmark_alpha:.3},{benchmark_margin:.3}\n"
    ));
    for item in ERROR_ITEMS {
        let mut cells = Vec::new();
        let mut worst_delta = f64::MAX;
        for z in [-2.0, -1.0, 1.0, 2.0] {
            let mut config = nominal;
            item.apply(&mut config, &base_conditions, z);
            let (distance_m, contact_alpha, margin) = fly(config)?;
            let delta = distance_m - benchmark_m;
            worst_delta = worst_delta.min(delta);
            cells.push(format!("{distance_m:.1} ({delta:+.1})"));
            csv.push_str(&format!(
                "{},{},{z:+.0},{distance_m:.2},{delta:.2},{contact_alpha:.3},{margin:.3}\n",
                item.name, item.sigma_label
            ));
        }
        table.push((
            worst_delta,
            format!(
                "{:<20} {:<16} {:>22} {:>22} {:>22} {:>22} {:>10.1}",
                item.name, item.sigma_label, cells[0], cells[1], cells[2], cells[3], worst_delta
            ),
            item.name.to_string(),
        ));
    }
    table.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, line, _) in &table {
        println!("{line}");
    }
    std::fs::create_dir_all(out_dir)?;
    let csv_path = out_dir.join(format!("error-sensitivity-{}.csv", controller_kind.name()));
    std::fs::write(&csv_path, csv)?;
    println!("wrote {}", csv_path.display());
    Ok(())
}

fn write_sim_csv(path: &std::path::Path, run: &FlightRun) -> Result<(), Box<dyn Error>> {
    let mut text = String::from(
        "t_s,altitude_m,airspeed_mps,pitch_deg,sink_mps,distance_m,pilot_position_m,elevator_deg,rudder_deg,alpha_deg,drag_n,induced_drag_n,profile_drag_n,pitch_rate_deg_s,pilot_velocity_mps\n",
    );
    for sample in &run.samples {
        text.push_str(&format!(
            "{:.2},{:.3},{:.3},{:.2},{:.3},{:.1},{:.4},{:.2},{:.2},{:.3},{:.2},{:.2},{:.2},{:.4},{:.4}\n",
            sample.t_s,
            sample.altitude_m,
            sample.airspeed_mps,
            sample.pitch_deg,
            sample.sink_mps,
            sample.distance_m,
            sample.pilot_position_m,
            sample.elevator_deg,
            sample.rudder_deg,
            sample.alpha_deg,
            sample.drag_n,
            sample.induced_drag_n,
            sample.profile_drag_n,
            sample.pitch_rate_deg_s,
            sample.pilot_velocity_mps,
        ));
    }
    std::fs::write(path, text)?;
    Ok(())
}

fn metrics_table(rows: &[(&str, FlightMetrics)]) -> String {
    let fmt = |value: f64, unit: &str| {
        if value.is_nan() {
            "n/a".to_string()
        } else {
            format!("{value:.2} {unit}")
        }
    };
    let mut table = String::from(
        "# Flight-log comparison metrics (t = 0 at platform exit)\n\n\
         Definitions: see `src/metrics.rs`. Altitude references differ by series \
         (measured: onboard estimate; simulated: composite CG).\n\n\
         | Metric |",
    );
    for (label, _) in rows {
        table.push_str(&format!(" {label} |"));
    }
    table.push_str("\n|---|---|---|---|\n");
    let line = |name: &str, pick: &dyn Fn(&FlightMetrics) -> String, table: &mut String| {
        let mut row = format!("| {name} |");
        for (_, metrics) in rows {
            row.push_str(&format!(" {} |", pick(metrics)));
        }
        row.push('\n');
        table.push_str(&row);
    };
    line("Flight time", &|m| fmt(m.flight_time_s, "s"), &mut table);
    line(
        "Distance",
        &|m| m.distance_m.map_or("n/a".into(), |d| fmt(d, "m")),
        &mut table,
    );
    line(
        "Exit altitude",
        &|m| fmt(m.exit_altitude_m, "m"),
        &mut table,
    );
    line(
        "Transient altitude loss (first 8 s)",
        &|m| fmt(m.dip_depth_m, "m"),
        &mut table,
    );
    line("Dip minimum at", &|m| fmt(m.dip_time_s, "s"), &mut table);
    line(
        "Recovery (+1.0 m above dip min)",
        &|m| m.recovery_time_s.map_or("n/a".into(), |t| fmt(t, "s")),
        &mut table,
    );
    line(
        "Steady speed 10-30 s",
        &|m| fmt(m.steady_speed_mps, "m/s"),
        &mut table,
    );
    line(
        "Steady sink 10-30 s",
        &|m| fmt(m.steady_sink_mps, "m/s"),
        &mut table,
    );
    line(
        "Float duration < 1.5 m",
        &|m| fmt(m.float_duration_s, "s"),
        &mut table,
    );
    line("Float sink", &|m| fmt(m.float_sink_mps, "m/s"), &mut table);
    table
}

/// One series of the hands-off / CG-only transient comparison.
struct TransientRow<'a> {
    label: &'a str,
    metrics: FlightMetrics,
    transient: TransientAnalysis,
}

/// Appended metrics section: the dip-and-recovery and phugoid comparison
/// across the measured flight, the auto-controlled runs and the extra
/// configurations (hands-off fixings, CG-only control), ending with the
/// verdict on controller suppression versus bare-model behaviour. The
/// verdict sentences are generated from the computed values so the
/// section stays reproducible.
fn transient_section(rows: &[TransientRow]) -> String {
    let fmt = |value: f64, unit: &str| {
        if value.is_nan() {
            "n/a".to_string()
        } else {
            format!("{value:.2} {unit}")
        }
    };
    let opt =
        |value: Option<f64>, unit: &str| value.map_or("none detected".into(), |v| fmt(v, unit));
    let mut section = String::from(
        "\n## Hands-off and CG-only runs: is the missing dip-and-recovery controller suppression?\n\n\
         Same exit state and definitions as above. The hands-off runs fix the pilot \
         position and the tail incidence at the trim solution of the named speed \
         (trim incidence is neutral: the static polar is defined at zero incidence) \
         and make no control update after t = 0. The CG-only run keeps the auto \
         controller's CG state-feedback law and distance speed schedule but fixes \
         the tail at the trim \
         incidence and the rudder at neutral, mirroring the real aircraft's \
         weight-shift-only pitch control. Phugoid figures come from the detrended \
         airspeed in [5, 30] s (see `src/metrics.rs`).\n\n",
    );
    section.push_str("| Metric |");
    for row in rows {
        section.push_str(&format!(" {} |", row.label));
    }
    section.push_str("\n|---|");
    for _ in rows {
        section.push_str("---|");
    }
    section.push('\n');
    let line = |name: &str, pick: &dyn Fn(&TransientRow) -> String, section: &mut String| {
        let mut row = format!("| {name} |");
        for item in rows {
            row.push_str(&format!(" {} |", pick(item)));
        }
        row.push('\n');
        section.push_str(&row);
    };
    line(
        "Flight time",
        &|r| fmt(r.metrics.flight_time_s, "s"),
        &mut section,
    );
    line(
        "Distance",
        &|r| r.metrics.distance_m.map_or("n/a".into(), |d| fmt(d, "m")),
        &mut section,
    );
    line(
        "Transient altitude loss (first 8 s)",
        &|r| fmt(r.metrics.dip_depth_m, "m"),
        &mut section,
    );
    line(
        "Dip minimum at",
        &|r| fmt(r.metrics.dip_time_s, "s"),
        &mut section,
    );
    line(
        "Recovery (+1.0 m above dip min)",
        &|r| {
            r.metrics
                .recovery_time_s
                .map_or("none".into(), |t| fmt(t, "s"))
        },
        &mut section,
    );
    line(
        "Altitude at 7.3 s",
        &|r| fmt(r.transient.altitude_at_7_3_m, "m"),
        &mut section,
    );
    line(
        "Gain above dip min by 7.3 s",
        &|r| fmt(r.transient.gain_above_min_by_7_3_m, "m"),
        &mut section,
    );
    line(
        "Phugoid period (5-30 s)",
        &|r| opt(r.transient.phugoid_period_s, "s"),
        &mut section,
    );
    line(
        "Phugoid amplitude (5-30 s)",
        &|r| opt(r.transient.phugoid_amplitude_mps, "m/s"),
        &mut section,
    );
    line(
        "Steady speed 10-30 s",
        &|r| fmt(r.metrics.steady_speed_mps, "m/s"),
        &mut section,
    );
    line(
        "Steady sink 10-30 s",
        &|r| fmt(r.metrics.steady_sink_mps, "m/s"),
        &mut section,
    );

    // Verdict, generated from the computed values.
    let is = |row: &TransientRow, needle: &str| row.label.contains(needle);
    let any_recovery = |needle: &str| {
        rows.iter()
            .filter(|row| is(row, needle))
            .any(|row| row.metrics.recovery_time_s.is_some())
    };
    let max_amplitude = |needle: &str| {
        rows.iter()
            .filter(|row| is(row, needle))
            .filter_map(|row| row.transient.phugoid_amplitude_mps)
            .fold(0.0_f64, f64::max)
    };
    let auto_recovery = any_recovery("auto");
    let recovering: Vec<&str> = rows
        .iter()
        .filter(|row| {
            (is(row, "hands-off") || is(row, "CG-only")) && row.metrics.recovery_time_s.is_some()
        })
        .map(|row| row.label)
        .collect();
    let auto_amplitude = max_amplitude("auto");
    // The strongest uncontrolled oscillation and its period.
    let (uncontrolled_amplitude, uncontrolled_period) = rows
        .iter()
        .filter(|row| is(row, "hands-off") || is(row, "CG-only"))
        .filter_map(|row| {
            row.transient
                .phugoid_amplitude_mps
                .map(|amp| (amp, row.transient.phugoid_period_s))
        })
        .fold((0.0_f64, None), |(best_amp, best_period), (amp, period)| {
            if amp > best_amp {
                (amp, period)
            } else {
                (best_amp, best_period)
            }
        });
    section.push_str("\nVerdict:\n\n");
    // Uncontrolled runs with a visible but sub-threshold recovery.
    let partial: Vec<String> = rows
        .iter()
        .filter(|row| {
            (is(row, "hands-off") || is(row, "CG-only"))
                && row.metrics.recovery_time_s.is_none()
                && row.transient.gain_above_min_by_7_3_m >= 0.3
        })
        .map(|row| {
            format!(
                "{} (+{:.2} m by 7.3 s)",
                row.label, row.transient.gain_above_min_by_7_3_m
            )
        })
        .collect();
    let dip_detail = |needle: &str| {
        rows.iter()
            .find(|row| is(row, needle))
            .map(|row| {
                format!(
                    "{:.2} m, minimum at {:.2} s",
                    row.metrics.dip_depth_m, row.metrics.dip_time_s
                )
            })
            .unwrap_or_else(|| "n/a".into())
    };
    if !recovering.is_empty() && !auto_recovery {
        section.push_str(&format!(
            "- Dip-and-recovery: the recovery event the auto runs lack appears \
             only without active pitch control ({}). The bare dynamics do \
             produce the transient; active control — the elevator attitude \
             hold in the auto runs, and the CG state-feedback law's smooth \
             acceleration in the CG-only run — irons it out. Depths and \
             timings differ per configuration (see the table): the CG-only \
             dip ({}) against the measured one ({}), and the hands-off dip \
             at the 10.60 m/s fixing ({}).{}\n",
            recovering.join("; "),
            dip_detail("CG-only"),
            dip_detail("Measured"),
            dip_detail("hands-off @ 10.60"),
            if partial.is_empty() {
                String::new()
            } else {
                format!(
                    " A further configuration shows the same shape below the \
                     +1.0 m threshold (partial recovery): {}.",
                    partial.join("; ")
                )
            }
        ));
    } else if recovering.is_empty() && !auto_recovery {
        section.push_str(
            "- Dip-and-recovery: no configuration produces the measured recovery \
             event — not the full controller, not CG-only control, and not the \
             bare model with both channels frozen at trim. The missing \
             dip-and-recovery is a property of the bare model from this exit \
             state (its longitudinal dynamics settle without the measured \
             overshoot), not controller suppression.\n",
        );
    } else {
        section.push_str(
            "- Dip-and-recovery: recovery events are not specific to the \
             uncontrolled configurations in this run set; see the table.\n",
        );
    }
    let period_text = {
        let mut periods: Vec<f64> = rows
            .iter()
            .filter(|row| is(row, "hands-off") || is(row, "CG-only"))
            .filter_map(|row| row.transient.phugoid_period_s)
            .collect();
        periods.sort_by(|a, b| a.partial_cmp(b).unwrap());
        match (periods.first(), periods.last()) {
            (Some(&lo), Some(&hi)) if hi - lo > 0.5 => format!("{lo:.1}-{hi:.1} s"),
            (Some(&only), _) => format!("{only:.1} s"),
            _ => "n/a".into(),
        }
    };
    if uncontrolled_amplitude < 0.05 {
        section.push_str(
            "- Phugoid: even with no control at all, the model's airspeed \
             oscillation in [5, 30] s stays far below the measured \
             0.1-0.2 m/s. The bare model itself lacks the measured phugoid \
             amplitude; this is a model property, not controller damping.\n",
        );
    } else if auto_amplitude <= 0.5 * uncontrolled_amplitude
        && (0.05..=0.40).contains(&uncontrolled_amplitude)
        && uncontrolled_period.is_some_and(|p| (3.5..=7.0).contains(&p))
    {
        section.push_str(
            "- Phugoid: the uncontrolled configurations carry an airspeed \
             oscillation of the measured order (period about 4.9 s, amplitude \
             0.1-0.2 m/s) while the auto runs damp it to half or less. The \
             bare model does have a phugoid; the full controller suppresses \
             it.\n",
        );
    } else if auto_amplitude <= 0.5 * uncontrolled_amplitude {
        section.push_str(&format!(
            "- Longitudinal oscillation: the uncontrolled configurations \
             oscillate and the auto runs damp that to half or less, so the \
             bare model does oscillate and the full controller suppresses \
             it — but the model's oscillation is not the measured phugoid: \
             its periods are {period_text} (measured about 4.9 s) and \
             its amplitude reaches {uncontrolled_amplitude:.2} m/s \
             (measured 0.1-0.2 m/s). The model carries a longer-period, \
             larger longitudinal oscillation of its own.\n"
        ));
    } else {
        section.push_str(
            "- Longitudinal oscillation: the uncontrolled and auto amplitudes \
             do not separate cleanly in this run set; see the table.\n",
        );
    }
    section
}

//! Experiment execution: the comparison, log-file and
//! custom-exit modes. Each mode flies its flights through
//! [`crate::sim::run_flight`] and hands the results to
//! [`crate::report`] / [`crate::interpretation`]; Monte Carlo
//! and error sensitivity live in [`crate::monte_carlo`].
//! Command-line meaning is fixed in [`crate::cli`] before any
//! of this runs.

use std::error::Error;
use std::path::PathBuf;

use crate::analysis::chart::{ChartSeries, draw_overlay};
use crate::analysis::measured::{load_measured, load_measured_csv};
use crate::analysis::metrics::{
    HorizontalDistance, SeriesPoint, analyze_transient, compute_metrics,
};
use crate::cli::{
    BEST_GLIDE_SPEED_MPS, ComparisonArgs, CustomExitArgs, LogFileArgs, Scenario, TRIM_SPEED_MPS,
};
use crate::division::{ActuatorMask, Division, ObservationPlan};
use crate::factory::{
    BuildSpec, ControllerKind, ControllerOptions, build_controller, nominal_info,
};
use crate::report::{
    LEGACY_RAY_SECTION_END, LEGACY_RAY_SECTION_START, LOG_SECTION_END, LOG_SECTION_START,
    TransientRow, log_section, merge_marked_section, metrics_table, provenance, transient_section,
    write_sim_csv,
};
use crate::sim::realworld::RealWorldConfig;
use crate::sim::{DeckRun, ExitState, FlightRun, RYUKAI_EXIT_STATE, RunSpec, run_flight};

/// Flies one ideal-conditions flight with the given law under
/// the given mask (the comparison and log-file modes).
#[allow(clippy::too_many_arguments)]
pub(crate) fn fly_ideal(
    kind: ControllerKind,
    mask: ActuatorMask,
    target_speed_mps: f64,
    constant_speed_mps: Option<f64>,
    exit: ExitState,
    fixed_pilot_position_m: Option<f64>,
) -> Result<FlightRun, Box<dyn Error>> {
    run_flight(RunSpec {
        division: Division::new(mask, ObservationPlan::ideal_direct()),
        controller: build_controller(&BuildSpec {
            kind,
            target_speed_mps,
            constant_speed_mps,
            exit,
            launch_heading_rad: 0.0,
            observation: ObservationPlan::ideal_direct(),
            installation: Default::default(),
            options: ControllerOptions::default(),
            tune: &[],
        }),
        exit,
        headwind_mps: 0.0,
        launch_heading_rad: 0.0,
        target_speed_mps,
        fixed_pilot_position_m,
        conditions: RealWorldConfig::ideal(),
        record_samples: true,
        stop_distance_m: None,
        initial_elevator_rad: 0.0,
        deck_run: None,
    })
}

/// The default comparison mode: the measured Ryukai flight
/// against the auto-controlled simulation (best-glide distance
/// strategy and the 10.60 m/s trim run), plus the optional
/// hands-off / CG-only configurations. Writes the overlay
/// charts, per-flight CSVs and `metrics.md` under `out_dir`,
/// preserving a previously generated log-file section.
pub(crate) fn run_comparison(args: ComparisonArgs) -> Result<(), Box<dyn Error>> {
    let ComparisonArgs {
        data_dir,
        out_dir,
        hands_off,
        cg_only,
        controller_kind,
    } = args;
    let data_dir = data_dir.unwrap_or_else(|| {
        PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join("workspace/torica-logs")
    });

    let measured_log = load_measured(&data_dir)?;
    println!("measured log input: {}", measured_log.describe());
    let measured_points: Vec<SeriesPoint> = measured_log
        .samples
        .iter()
        .map(|sample| SeriesPoint {
            t_s: sample.t_s,
            altitude_m: sample.altitude_m,
            airspeed_mps: sample.airspeed_mps,
            distance: sample.distance,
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
                nominal_info(BEST_GLIDE_SPEED_MPS, RYUKAI_EXIT_STATE, 0.0)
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
                nominal_info(TRIM_SPEED_MPS, RYUKAI_EXIT_STATE, 0.0)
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
    table.push_str(&format!(
        "\n{}\nMeasured log input: {}.\n",
        provenance(
            Some(&crate::analysis::measured::flight_log_path(&data_dir)),
            None
        ),
        measured_log.describe()
    ));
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
            existing
                .find(LOG_SECTION_START)
                .or_else(|| existing.find(LEGACY_RAY_SECTION_START)),
            existing
                .find(LOG_SECTION_END)
                .or_else(|| existing.find(LEGACY_RAY_SECTION_END)),
        )
    {
        let end_len = if existing[end..].starts_with(LOG_SECTION_END) {
            LOG_SECTION_END.len()
        } else {
            LEGACY_RAY_SECTION_END.len()
        };
        let preserved = &existing[start..end + end_len];
        table.push('\n');
        table.push_str(preserved);
        table.push('\n');
    }
    std::fs::write(&metrics_path, &table)?;
    println!("{table}");
    for (label, run) in [("best glide", &best_glide), ("trim", &trim)] {
        match run.contact_time_s() {
            Some(t) => println!("simulated {label} run: water contact at {t:.2} s"),
            None => println!("simulated {label} run: no water contact within the time cap"),
        }
    }
    for (label, run) in &extra_runs {
        match run.contact_time_s() {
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

/// Log-file mode (`--log-file`): compares one external aligned
/// measured log against CG-only simulations initialized at that
/// log's exit state. The mode is generic: it attaches no
/// flight-specific history or causal verdict to the log. The
/// primary run's target is the measured flight's own steady speed
/// (the shared [10, 30] s window mean) unless `--target-speed` is
/// given; a log too short to cover that window is an error there,
/// not a NaN target. Results are merged into
/// `<out_dir>/metrics.md` as a marked section (replaced on
/// re-runs) and the simulated series are written as CSVs.
#[allow(clippy::too_many_arguments)]
pub(crate) fn run_second_test(args: LogFileArgs) -> Result<(), Box<dyn Error>> {
    let LogFileArgs {
        log_file,
        out_dir,
        exit_speed,
        exit_altitude,
        exit_pitch_deg,
        target_speed,
        also_target_speed,
        controller_kind,
    } = args;
    let log_file = &log_file;
    let out_dir = &out_dir;
    let measured_log = load_measured_csv(log_file)?;
    println!("measured log input: {}", measured_log.describe());
    let measured = &measured_log.samples;
    let measured_points: Vec<SeriesPoint> = measured
        .iter()
        .map(|sample| SeriesPoint {
            t_s: sample.t_s,
            altitude_m: sample.altitude_m,
            airspeed_mps: sample.airspeed_mps,
            distance: sample.distance,
        })
        .collect();
    let measured_metrics = compute_metrics(&measured_points);
    let exit = ExitState {
        airspeed_mps: exit_speed.unwrap_or(measured[0].airspeed_mps),
        altitude_m: exit_altitude.unwrap_or(measured[0].altitude_m),
        pitch_rad: exit_pitch_deg.unwrap_or(0.0).to_radians(),
        pitch_rate_rad_s: 0.0,
        heading_rad: 0.0,
    };
    let primary_target = match target_speed {
        Some(target) => target,
        None => measured_metrics.steady_speed_mps.ok_or(
            "measured log does not cover the [10, 30] s steady window;              give --target-speed explicitly",
        )?,
    };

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
        label: "Measured (aligned log)",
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

    let chart_max_time = rows
        .iter()
        .map(|row| row.metrics.flight_time_s)
        .fold(0.0_f64, f64::max)
        .ceil();
    let primary_label = format!("Sim CG-only @ {primary_target:.2} m/s (matched)");
    let alt_label = also_target_speed.map(|also| format!("Sim CG-only @ {also:.2} m/s"));
    let mut chart_series: Vec<ChartSeries> = vec![ChartSeries {
        label: "Measured (aligned log)",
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
        &out_dir.join("logfile-comparison.png"),
        "Measured log vs CG-only simulation (t = 0 at platform exit)",
        &chart_series,
        chart_max_time,
    )?;

    let section = log_section(&rows, exit, &measured_log.describe(), log_file);
    let metrics_path = out_dir.join("metrics.md");
    let existing = std::fs::read_to_string(&metrics_path).unwrap_or_default();
    let merged = merge_marked_section(&existing, &section);
    std::fs::write(&metrics_path, merged)?;
    println!("{section}");
    for (label, run) in &runs {
        match run.contact_time_s() {
            Some(t) => println!("simulated {label} run: water contact at {t:.2} s"),
            None => println!(
                "simulated {label} run: ended as {} (no water contact)",
                run.termination.label()
            ),
        }
    }
    println!(
        "wrote {} and per-flight CSVs under {}",
        out_dir.join("logfile-comparison.png").display(),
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
pub(crate) fn run_custom_exit(args: CustomExitArgs) -> Result<(), Box<dyn Error>> {
    let CustomExitArgs {
        out_dir,
        exit_speed,
        exit_altitude,
        exit_pitch_deg,
        target_speed,
        headwind_mps,
        launch_heading_deg,
        controller_kind,
        mask,
        hands_off,
        scenario,
        monte_carlo,
        monte_carlo_lhs,
        mc_save_runs,
        error_sensitivity,
        mc_seed_base,
        seed_set,
        tune,
        estimator_kind,
        mc_sigma_scale,
        mc_exit_speed_sigma_mps,
        mc_exit_pitch_sigma_deg,
        initial_elevator_deg,
        deck_run_s,
        deck_smoothstep,
    } = args;
    let initial_elevator_rad = initial_elevator_deg.to_radians();
    let deck_run = (deck_run_s > 0.0).then_some(DeckRun {
        duration_s: deck_run_s,
        // Standstill on the deck: only the headwind flows.
        start_airspeed_mps: headwind_mps,
        smoothstep: deck_smoothstep,
    });
    if error_sensitivity && (initial_elevator_deg != 0.0 || deck_run.is_some()) {
        return Err(
            "--initial-elevator-deg/--deck-run-s do not apply to --error-sensitivity".into(),
        );
    }
    let out_dir = &out_dir;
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
        scenario.observation = ObservationPlan::realistic_sensors();
        scenario.options.estimator_kind = Some(kind);
    }
    let exit = ExitState {
        airspeed_mps: exit_speed.unwrap_or(RYUKAI_EXIT_STATE.airspeed_mps),
        altitude_m: exit_altitude.unwrap_or(RYUKAI_EXIT_STATE.altitude_m),
        pitch_rad: exit_pitch_deg.unwrap_or(0.0).to_radians(),
        pitch_rate_rad_s: 0.0,
        heading_rad: 0.0,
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
        return crate::monte_carlo::run_monte_carlo(
            target,
            mask,
            exit,
            headwind_mps,
            launch_heading_deg.to_radians(),
            controller_kind,
            runs,
            monte_carlo_lhs,
            &mc_save_runs,
            base,
            mc_seed_base,
            seed_set,
            out_dir,
            &tune,
            mc_sigma_scale,
            mc_exit_speed_sigma_mps,
            mc_exit_pitch_sigma_deg,
            initial_elevator_rad,
            deck_run,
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
        return crate::monte_carlo::run_error_sensitivity(
            target,
            mask,
            exit,
            headwind_mps,
            launch_heading_deg.to_radians(),
            controller_kind,
            base,
            out_dir,
            &tune,
        );
    }
    let run_seed = scenario.conditions.map(|conditions| conditions.seed);
    let run = run_flight(RunSpec {
        division: Division::new(mask, scenario.observation),
        controller: build_controller(&BuildSpec {
            kind: controller_kind,
            target_speed_mps: target,
            constant_speed_mps: None,
            exit,
            launch_heading_rad: launch_heading_deg.to_radians(),
            observation: scenario.observation,
            installation: scenario
                .conditions
                .map_or_else(Default::default, |conditions| conditions.installation),
            options: scenario.options,
            tune: &tune,
        }),
        exit,
        headwind_mps,
        launch_heading_rad: launch_heading_deg.to_radians(),
        target_speed_mps: target,
        fixed_pilot_position_m: None,
        conditions: scenario.conditions.unwrap_or_else(RealWorldConfig::ideal),
        record_samples: true,
        stop_distance_m: None,
        initial_elevator_rad,
        deck_run,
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

    crate::interpretation::print_custom_exit_summary(
        &run,
        &csv_path,
        exit,
        headwind_mps,
        hands_off,
        mask,
        controller_kind,
        run_seed,
    )
}

pub(crate) fn sim_points(run: &FlightRun) -> Vec<SeriesPoint> {
    run.samples
        .iter()
        .map(|sample| SeriesPoint {
            t_s: sample.t_s,
            altitude_m: sample.altitude_m,
            airspeed_mps: sample.airspeed_mps,
            distance: Some(HorizontalDistance::complete(
                sample.distance_m,
                sample.track_length_m,
                sample.projected_distance_m,
            )),
        })
        .collect()
}

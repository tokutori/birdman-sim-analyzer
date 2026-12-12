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
    FlightMetrics, HorizontalDistance, OscillationEstimate, SeriesPoint, TransientAnalysis,
    analyze_transient, compute_metrics,
};
use control::estimator::EstimatorKind;
use division::{ActuatorMask, Division, ObservationPlan};
use factory::{
    BuildSpec, ControllerKind, ControllerOptions, TUNE_KEYS, build_controller, nominal_info,
};
use sim::realworld::{
    ERROR_ITEMS, RealWorldConfig, RwChannel, SeedSet, error_draws, wilson_interval_95,
};
use sim::{ExitState, FlightRun, FlightTermination, RYUKAI_EXIT_STATE, RunSpec, run_flight};

/// One scenario selection from the command line: plant
/// conditions, the division's observation spec, and the
/// controller preset paired with them. The three are separate
/// axes (conditions / data / controller configuration); the
/// stage presets set them together as established.
#[derive(Clone, Copy)]
struct Scenario {
    conditions: Option<RealWorldConfig>,
    observation: ObservationPlan,
    options: ControllerOptions,
}

impl Scenario {
    fn none() -> Self {
        Self {
            conditions: None,
            observation: ObservationPlan::ideal_direct(),
            options: ControllerOptions::default(),
        }
    }

    fn preset(name: &str) -> Option<Self> {
        let conditions = RealWorldConfig::preset(name)?;
        let realistic = matches!(name, "stage2" | "stage3");
        Some(Self {
            conditions: Some(conditions),
            observation: if realistic {
                ObservationPlan::realistic_sensors()
            } else {
                ObservationPlan::ideal_direct()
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
            // Sensor/delay channels and their nominal base:
            // identical control period (50 Hz), estimator (the
            // law's preset), control law and alpha source
            // (estimated from trajectory, forced by the plan);
            // only the named channel's error parameters — or,
            // for delay, the lumped command delay — differ.
            RwChannel::Nominal
            | RwChannel::Imu
            | RwChannel::Airspeed
            | RwChannel::Altitude
            | RwChannel::Wind
            | RwChannel::Delay => Self {
                conditions,
                observation: ObservationPlan::realistic_sensors(),
                options: ControllerOptions::realistic(),
            },
            // Alpha-source pair: ideal observation of every
            // other quantity at the same 50 Hz sampled update;
            // only the alpha source differs.
            RwChannel::AlphaDirect => Self {
                conditions,
                observation: ObservationPlan::ideal_direct(),
                options: ControllerOptions {
                    sample_period_s: Some(0.02),
                    ..ControllerOptions::default()
                },
            },
            RwChannel::AlphaFree => Self {
                conditions,
                observation: ObservationPlan::ideal_estimated_alpha(),
                options: ControllerOptions {
                    sample_period_s: Some(0.02),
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
        division: Division::new(mask, ObservationPlan::ideal_direct()),
        controller: build_controller(&BuildSpec {
            kind,
            target_speed_mps,
            constant_speed_mps,
            exit,
            observation: ObservationPlan::ideal_direct(),
            installation: Default::default(),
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

/// Physics dependency pin recorded with every result so a number
/// can be traced to the model that produced it. Read from
/// Cargo.lock at compile time so the record cannot drift from
/// the dependency actually built.
fn physics_pin() -> (String, String) {
    let lock = include_str!("../Cargo.lock");
    let mut in_physics = false;
    let (mut version, mut rev) = (String::new(), String::new());
    for line in lock.lines() {
        if line == "[[package]]" {
            in_physics = false;
        } else if line == "name = \"birdman-sim-physics\"" {
            in_physics = true;
        } else if in_physics {
            if let Some(value) = line.strip_prefix("version = \"") {
                version = value.trim_end_matches('"').to_string();
            } else if let Some((_, value)) = line.split_once("#") {
                rev = value.trim_end_matches('"').to_string();
            }
        }
    }
    (rev, version)
}

/// FNV-1a 64-bit hash of a file's bytes, hex. Identifies the exact
/// measured-data input without copying TORICA data into this repo.
fn file_hash(path: &std::path::Path) -> String {
    match std::fs::read(path) {
        Ok(bytes) => {
            let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
            for byte in &bytes {
                hash ^= u64::from(*byte);
                hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
            }
            format!("fnv1a64:{hash:016x} ({} bytes)", bytes.len())
        }
        Err(_) => "unavailable".to_string(),
    }
}

/// Analyzer commit of the checkout this binary was built
/// from (the manifest directory, not the caller's working
/// directory — running from another repo must not record
/// that repo's HEAD), with `-dirty` appended when the tree
/// has uncommitted changes, or "unknown" outside a git
/// checkout.
fn analyzer_commit() -> String {
    let manifest_dir = env!("CARGO_MANIFEST_DIR");
    let head = std::process::Command::new("git")
        .args(["-C", manifest_dir, "rev-parse", "HEAD"])
        .output();
    let commit = match head {
        Ok(output) if output.status.success() => {
            String::from_utf8_lossy(&output.stdout).trim().to_string()
        }
        _ => return "unknown".to_string(),
    };
    let dirty = std::process::Command::new("git")
        .args(["-C", manifest_dir, "status", "--porcelain"])
        .output()
        .is_ok_and(|output| output.status.success() && !output.stdout.is_empty());
    if dirty {
        format!("{commit}-dirty")
    } else {
        commit
    }
}

/// Experiment provenance block recorded with generated results:
/// analyzer commit, physics pin and model version, measured-data
/// identity, CLI arguments and seed. Interpretation is kept out;
/// this is identification only.
fn provenance(input: Option<&std::path::Path>, seed: Option<String>) -> String {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (physics_rev, physics_crate_version) = physics_pin();
    let mut text = format!(
        "Provenance: analyzer commit {}; physics rev {} (crate {}, PHYSICS_MODEL_VERSION {}); CLI args: {}",
        analyzer_commit(),
        physics_rev,
        physics_crate_version,
        birdman_sim_physics::PHYSICS_MODEL_VERSION,
        if args.is_empty() {
            "(none)".to_string()
        } else {
            args.join(" ")
        },
    );
    if let Some(path) = input {
        text.push_str(&format!(
            "; measured input {} {}",
            path.display(),
            file_hash(path)
        ));
    }
    if let Some(seed) = seed {
        text.push_str(&format!("; {seed}"));
    }
    text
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
    if args.iter().any(|arg| arg == "--linearize") {
        // Standalone analysis mode; only --target-speed may
        // accompany it.
        let mut speed = BEST_GLIDE_SPEED_MPS;
        let mut iter = args.iter();
        while let Some(arg) = iter.next() {
            match arg.as_str() {
                "--linearize" => {}
                "--target-speed" => {
                    speed = parse_finite(iter.next(), "--target-speed")?;
                }
                other => {
                    return Err(
                        format!("--linearize takes only --target-speed, got: {other}").into(),
                    );
                }
            }
        }
        print!("{}", analysis::linearization::report(speed));
        println!("{}", provenance(None, None));
        return Ok(());
    }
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
    let mut seed_set: Option<SeedSet> = None;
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
                    format!("unknown controller: {value} (state-feedback, a sf-* revision name, legacy-pi, elevator-only, cg-plus-elevator, elevator-autopilot, elevator-ideal-tuned, cg-human, cg-human-tuned, combined-separated, or cg-human-damper)")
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
                    format!("unknown rw channel: {value} (nominal, imu, airspeed, altitude, wind, delay, alpha-direct, or alpha-free)")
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
            "--seed-set" => {
                let value = iter.next().ok_or("--seed-set needs a value")?;
                seed_set = Some(SeedSet::parse(value).ok_or_else(|| {
                    format!("unknown seed set: {value} (training, validation, or test)")
                })?);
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
            "--backlash-scale" => {
                // Servo linkage backlash scale (1.0 = nominal
                // 0.5 deg half-width, 0 = no play). Without an
                // explicit scenario it selects stage1 (servo
                // layer under ideal observation), so the play
                // can be priced with and without sensor errors.
                let scale: f64 = parse_finite(iter.next(), "--backlash-scale")?;
                if scenario.conditions.is_none() {
                    scenario = Scenario::preset("stage1").expect("stage1 preset exists");
                }
                if let Some(conditions) = &mut scenario.conditions {
                    conditions.backlash_scale = scale;
                }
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
    if seed_set.is_some() && monte_carlo.is_none() {
        return Err("--seed-set requires --monte-carlo".into());
    }
    if seed_set.is_some() && rw_seed_explicit {
        return Err(
            "--seed-set and --rw-seed are mutually exclusive (the set defines the seed base)"
                .into(),
        );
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
                | ControllerKind::CgHumanDamper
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
            // Monte Carlo run seeds start here: the seed
            // set's base when named, else the explicit
            // --rw-seed, else the training base (historical
            // 1000).
            mc_seed_base: seed_set.map_or_else(
                || {
                    if rw_seed_explicit {
                        rw_seed
                    } else {
                        SeedSet::Training.seed_base()
                    }
                },
                SeedSet::seed_base,
            ),
            seed_set: seed_set.unwrap_or_default(),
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
    table.push_str(&format!(
        "\n{}\nMeasured log input: {}.\n",
        provenance(Some(&analysis::measured::flight_log_path(&data_dir)), None),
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
    seed_set: SeedSet,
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
        seed_set,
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
        scenario.observation = ObservationPlan::realistic_sensors();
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
            seed_set,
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
    let run_seed = scenario.conditions.map(|conditions| conditions.seed);
    let run = run_flight(RunSpec {
        division: Division::new(mask, scenario.observation),
        controller: build_controller(&BuildSpec {
            kind: controller_kind,
            target_speed_mps: target,
            constant_speed_mps: None,
            exit,
            observation: scenario.observation,
            installation: scenario
                .conditions
                .map_or_else(Default::default, |conditions| conditions.installation),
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
    println!(
        "distance: displacement {:.1} m, track length {:.1} m, projected {:.1} m",
        last.distance_m, last.track_length_m, last.projected_distance_m
    );
    println!(
        "{}",
        provenance(None, run_seed.map(|seed| format!("seed {seed}")))
    );
    match run.contact_time_s() {
        Some(t) => println!("flight time (water contact): {t:.2} s"),
        None => println!("flight time: no water contact within the time cap"),
    }
    println!("max |pitch rate|: {max_pitch_rate_deg_s:.2} deg/s");
    println!("cruise airspeed std [15, 35] s: {cruise_std:.3} m/s");
    println!(
        "float (< 1.5 m): {float_duration_s:.2} s, mean sink {}",
        float_sink_mps.map_or("n/a".into(), |v| format!("{v:.3} m/s"))
    );
    println!(
        "contact state: airspeed {:.2} m/s, alpha {:.2} deg, drag {:.1} N",
        last.airspeed_mps, last.alpha_deg, last.drag_n
    );
    let alpha_eval = run.alpha_evaluation;
    println!(
        "alpha evaluation ({} samples): e_alpha mean {:+.3} deg, rms {:.3} deg, max |e| {:.3} deg; guard intervention {:.2} s, missed {:.2} s, false {:.2} s",
        alpha_eval.samples,
        alpha_eval.mean_e_alpha_deg,
        alpha_eval.rms_e_alpha_deg,
        alpha_eval.max_abs_e_alpha_deg,
        alpha_eval.guard_intervention_s,
        alpha_eval.guard_missed_s,
        alpha_eval.guard_false_s
    );
    println!("wrote {}", csv_path.display());
    Ok(())
}

const LOG_SECTION_START: &str = "<!-- log-file-section:start -->";
const LOG_SECTION_END: &str = "<!-- log-file-section:end -->";
/// Markers of the pre-generic section; recognized so re-runs
/// replace it instead of leaving a stale flight-specific block.
const LEGACY_RAY_SECTION_START: &str = "<!-- ray-second-test:start -->";
const LEGACY_RAY_SECTION_END: &str = "<!-- ray-second-test:end -->";

/// Replaces the marked log-file section inside `existing`, or appends it.
fn merge_marked_section(existing: &str, section: &str) -> String {
    let bounds = existing
        .find(LOG_SECTION_START)
        .zip(existing.find(LOG_SECTION_END))
        .map(|(start, end)| (start, end + LOG_SECTION_END.len()))
        .or_else(|| {
            existing
                .find(LEGACY_RAY_SECTION_START)
                .zip(existing.find(LEGACY_RAY_SECTION_END))
                .map(|(start, end)| (start, end + LEGACY_RAY_SECTION_END.len()))
        });
    if let Some((start, end)) = bounds {
        let mut merged = String::from(&existing[..start]);
        merged.push_str(section);
        merged.push_str(&existing[end..]);
        merged
    } else if existing.is_empty() {
        format!("# Flight-log comparison metrics (t = 0 at platform exit)\n\n{section}")
    } else {
        format!("{}\n{section}", existing.trim_end())
    }
}

/// Distance cell under one definition; "n/a" when the source does
/// not carry that definition (never substituted by another one).
fn distance_cell(
    distance: Option<HorizontalDistance>,
    pick: fn(&HorizontalDistance) -> Option<f64>,
) -> String {
    distance
        .and_then(|d| pick(&d))
        .map_or("n/a".into(), |d| format!("{d:.2} m"))
}

/// The generic log-file section of metrics.md: computed values and
/// their differences only. Causal interpretation is deliberately
/// not generated here: with different pilot input history, initial
/// angular velocity, wind, sensor response and airframe, an output
/// difference does not identify a model error on its own.
fn log_section(
    rows: &[TransientRow],
    exit: ExitState,
    input_description: &str,
    log_file: &std::path::Path,
) -> String {
    let fmt = |value: f64, unit: &str| {
        if value.is_nan() {
            "n/a".to_string()
        } else {
            format!("{value:.2} {unit}")
        }
    };
    let opt = |value: Option<f64>, unit: &str| value.map_or("n/a".into(), |v| fmt(v, unit));
    let mut section = String::new();
    section.push_str(LOG_SECTION_START);
    section.push_str(&format!(
        "\n## Log-file comparison: measured log vs CG-only simulation\n\n\
         Exit state: airspeed {:.2} m/s, altitude {:.2} m, pitch {:+.1} deg \
         (velocity horizontal). Measured log input: {input_description}.\n\n\
         {}\n\n",
        exit.airspeed_mps,
        exit.altitude_m,
        exit.pitch_rad.to_degrees(),
        provenance(Some(log_file), None),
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
        "Distance, displacement",
        &|r| distance_cell(r.metrics.distance, |d| d.displacement_m),
        &mut section,
    );
    line(
        "Distance, track length",
        &|r| distance_cell(r.metrics.distance, |d| d.track_length_m),
        &mut section,
    );
    line(
        "Distance, projected",
        &|r| distance_cell(r.metrics.distance, |d| d.projected_m),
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
        &|r| opt(r.transient.altitude_at_7_3_m, "m"),
        &mut section,
    );
    line(
        "Gain above dip min by 7.3 s",
        &|r| opt(r.transient.gain_above_min_by_7_3_m, "m"),
        &mut section,
    );
    line(
        "Phugoid period (5-30 s)",
        &|r| match r.transient.phugoid {
            OscillationEstimate::Detected { period_s, .. } => opt(period_s, "s"),
            other => other.label().into(),
        },
        &mut section,
    );
    line(
        "Phugoid amplitude (5-30 s)",
        &|r| match r.transient.phugoid {
            OscillationEstimate::Detected { amplitude_mps, .. } => fmt(amplitude_mps, "m/s"),
            other => other.label().into(),
        },
        &mut section,
    );
    line(
        "Steady speed 10-30 s",
        &|r| opt(r.metrics.steady_speed_mps, "m/s"),
        &mut section,
    );
    line(
        "Steady sink 10-30 s",
        &|r| opt(r.metrics.steady_sink_mps, "m/s"),
        &mut section,
    );
    line(
        "Float duration < 1.5 m",
        &|r| fmt(r.metrics.float_duration_s, "s"),
        &mut section,
    );
    line(
        "Float sink",
        &|r| opt(r.metrics.float_sink_mps, "m/s"),
        &mut section,
    );
    let measured = &rows[0];
    let matched = &rows[1];
    section.push_str(&format!(
        "\nDip-depth difference (measured minus simulated CG-only): {:.2} m \
         (measured {:.2} m, simulated {:.2} m). This is a difference of \
         outputs under different pilot input history, initial angular \
         velocity, wind, altitude-sensor response and possibly airframe; \
         it does not by itself identify which of those, or the aerodynamic \
         model, accounts for it.\n",
        measured.metrics.dip_depth_m - matched.metrics.dip_depth_m,
        measured.metrics.dip_depth_m,
        matched.metrics.dip_depth_m,
    ));
    section.push_str(LOG_SECTION_END);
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
            distance: Some(HorizontalDistance::complete(
                sample.distance_m,
                sample.track_length_m,
                sample.projected_distance_m,
            )),
        })
        .collect()
}

/// Whether a Monte Carlo run enters the distance/contact
/// statistics: only finite water-contact runs do. Time-limit runs
/// are right-censored and numerical failures are unusable; both are
/// counted and reported separately.
#[derive(Clone, Copy, Debug, PartialEq)]
enum McInclusion {
    Included,
    TimeLimitCensored,
    NumericalFailure,
}

fn mc_inclusion(termination: FlightTermination, finite: bool) -> McInclusion {
    match termination {
        FlightTermination::WaterContact { .. } if finite => McInclusion::Included,
        FlightTermination::TimeLimit { .. } => McInclusion::TimeLimitCensored,
        _ => McInclusion::NumericalFailure,
    }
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
    seed_set: SeedSet,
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
    let mut e_alpha_rms = Vec::new();
    let mut guard_missed = Vec::new();
    let mut stall_exceeded = Vec::new();
    let mut non_finite_runs = 0_usize;
    let mut time_limit_runs = 0_usize;
    let mut rows = String::from(
        "run,seed,distance_m,flight_time_s,contact_alpha_deg,max_alpha_deg,termination",
    );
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
                installation: base_conditions.installation,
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
        // Only water-contact runs enter the distance/contact
        // statistics. A time-capped run is right-censored: its
        // distance so far is a lower bound, and its final alpha is
        // not a contact alpha.
        match mc_inclusion(
            run.termination,
            last.distance_m.is_finite() && last.alpha_deg.is_finite() && max_alpha.is_finite(),
        ) {
            McInclusion::Included => {
                distances.push(last.distance_m);
                contact_alphas.push(last.alpha_deg);
                max_alphas.push(max_alpha);
                e_alpha_rms.push(run.alpha_evaluation.rms_e_alpha_deg);
                guard_missed.push(run.alpha_evaluation.guard_missed_s);
                // Exceedance against this draw's own (varied)
                // stall break, not the nominal one.
                stall_exceeded.push(
                    max_alpha
                        > stall_break_deg + config.variations.stall_alpha_offset_rad.to_degrees(),
                );
            }
            McInclusion::TimeLimitCensored => time_limit_runs += 1,
            McInclusion::NumericalFailure => non_finite_runs += 1,
        }
        rows.push_str(&format!(
            "{},{},{:.2},{},{:.3},{:.3},{}",
            run_index,
            seed,
            last.distance_m,
            run.contact_time_s()
                .map_or("".into(), |t| format!("{t:.2}")),
            last.alpha_deg,
            max_alpha,
            run.termination.label()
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
        return Err(format!(
            "monte carlo: no water-contact run to summarize ({time_limit_runs} time-limit, {non_finite_runs} numerical-failure of {runs})"
        )
        .into());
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
    let stall_runs = stall_exceeded.iter().filter(|exceeded| **exceeded).count();
    println!(
        "monte carlo: {} runs{}, division {}, controller {}, estimator {}, exit airspeed {:.2} m/s, altitude {:.2} m, pitch {:+.1} deg, headwind {:.2} m/s, base gain_scale {:.2}, flare_speed_override {:.2} m/s, guard_release {}, trim_drag_k {:.2}, seed_set {}, seed_base {}",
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
        seed_set.name(),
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
    let (wilson_low, wilson_high) = wilson_interval_95(stall_runs, distances.len());
    println!(
        "runs with max alpha beyond stall break: {} / {} water-contact runs ({:.1}%, Wilson 95% CI [{:.1}%, {:.1}%])",
        stall_runs,
        distances.len(),
        100.0 * stall_runs as f64 / distances.len() as f64,
        100.0 * wilson_low,
        100.0 * wilson_high
    );
    println!(
        "alpha evaluation: e_alpha rms mean {:.3} deg (max run {:.3} deg); guard missed mean {:.2} s, max {:.2} s",
        e_alpha_rms.iter().sum::<f64>() / e_alpha_rms.len() as f64,
        percentile(&e_alpha_rms, 1.0),
        guard_missed.iter().sum::<f64>() / guard_missed.len() as f64,
        percentile(&guard_missed, 1.0)
    );
    if time_limit_runs > 0 {
        println!(
            "time-limit runs (right-censored, excluded from distance/contact statistics): {time_limit_runs} / {runs}"
        );
    }
    if non_finite_runs > 0 {
        println!("numerical-failure runs excluded from statistics: {non_finite_runs} / {runs}");
    }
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
    let fly =
        |config: RealWorldConfig| -> Result<(f64, f64, f64, FlightTermination), Box<dyn Error>> {
            let run = run_flight(RunSpec {
                division: Division::new(mask, base.observation),
                controller: build_controller(&BuildSpec {
                    kind: controller_kind,
                    target_speed_mps,
                    constant_speed_mps: None,
                    exit,
                    observation: base.observation,
                    installation: base_conditions.installation,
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
            Ok((
                last.distance_m,
                last.alpha_deg,
                stall_break_deg + config.variations.stall_alpha_offset_rad.to_degrees() - max_alpha,
                run.termination,
            ))
        };
    let nominal = base_conditions.nominal_errors();
    let (benchmark_m, benchmark_alpha, benchmark_margin, benchmark_termination) = fly(nominal)?;
    println!(
        "error sensitivity: controller {}, exit airspeed {:.2} m/s, altitude {:.2} m, pitch {:+.1} deg, headwind {:.2} m/s",
        controller_kind.name(),
        exit.airspeed_mps,
        exit.altitude_m,
        exit.pitch_rad.to_degrees(),
        headwind_mps
    );
    println!(
        "benchmark (design-exact): distance {benchmark_m:.1} m, contact alpha {benchmark_alpha:.2} deg, stall margin (max alpha) {benchmark_margin:.2} deg, termination {}",
        benchmark_termination.label()
    );
    println!(
        "{}",
        provenance(None, Some(format!("seed {}", base_conditions.seed)))
    );
    println!(
        "{:<20} {:<16} {:>22} {:>22} {:>22} {:>22} {:>10}",
        "item", "1 sigma", "-2 sigma", "-1 sigma", "+1 sigma", "+2 sigma", "worst dm"
    );
    let mut table: Vec<(f64, String, String)> = Vec::new();
    let mut csv = String::from(
        "item,sigma,z,distance_m,delta_m,contact_alpha_deg,stall_margin_deg,termination\n",
    );
    csv.push_str(&format!(
        "benchmark,,0,{benchmark_m:.2},0,{benchmark_alpha:.3},{benchmark_margin:.3},{}\n",
        benchmark_termination.label()
    ));
    for item in ERROR_ITEMS {
        let mut cells = Vec::new();
        let mut worst_delta = f64::MAX;
        for z in [-2.0, -1.0, 1.0, 2.0] {
            let mut config = nominal;
            item.apply(&mut config, &base_conditions, z);
            let (distance_m, contact_alpha, margin, termination) = fly(config)?;
            let delta = distance_m - benchmark_m;
            worst_delta = worst_delta.min(delta);
            cells.push(format!("{distance_m:.1} ({delta:+.1})"));
            csv.push_str(&format!(
                "{},{},{z:+.0},{distance_m:.2},{delta:.2},{contact_alpha:.3},{margin:.3},{}\n",
                item.name,
                item.sigma_label,
                termination.label()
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
        "t_s,altitude_m,airspeed_mps,pitch_deg,sink_mps,distance_m,pilot_position_m,elevator_deg,rudder_deg,alpha_deg,drag_n,induced_drag_n,profile_drag_n,pitch_rate_deg_s,pilot_velocity_mps,track_length_m,projected_distance_m,alpha_hat_deg,e_alpha_deg\n",
    );
    for sample in &run.samples {
        text.push_str(&format!(
            "{:.2},{:.3},{:.3},{:.2},{:.3},{:.1},{:.4},{:.2},{:.2},{:.3},{:.2},{:.2},{:.2},{:.4},{:.4},{:.1},{:.1},{:.3},{:.3}\n",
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
            sample.track_length_m,
            sample.projected_distance_m,
            sample.alpha_hat_deg,
            sample.e_alpha_deg,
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
         Definitions: see `src/analysis/metrics.rs`. Altitude references differ \
         by series (measured: onboard estimate; simulated: composite CG). \
         Distance is reported under three independent definitions \
         (displacement, cumulative track length, projection on the initial \
         flight direction); compare only like with like.\n\n\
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
        "Distance, displacement",
        &|m| distance_cell(m.distance, |d| d.displacement_m),
        &mut table,
    );
    line(
        "Distance, track length",
        &|m| distance_cell(m.distance, |d| d.track_length_m),
        &mut table,
    );
    line(
        "Distance, projected",
        &|m| distance_cell(m.distance, |d| d.projected_m),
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
        &|m| m.steady_speed_mps.map_or("n/a".into(), |v| fmt(v, "m/s")),
        &mut table,
    );
    line(
        "Steady sink 10-30 s",
        &|m| m.steady_sink_mps.map_or("n/a".into(), |v| fmt(v, "m/s")),
        &mut table,
    );
    line(
        "Float duration < 1.5 m",
        &|m| fmt(m.float_duration_s, "s"),
        &mut table,
    );
    line(
        "Float sink",
        &|m| m.float_sink_mps.map_or("n/a".into(), |v| fmt(v, "m/s")),
        &mut table,
    );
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
/// configurations (hands-off fixings, CG-only control), ending with a
/// factual summary generated from the computed values. Causal
/// interpretation is not generated (see the summary note).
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
         airspeed in [5, 30] s (see `src/analysis/metrics.rs`).\n\n",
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
        "Distance, displacement",
        &|r| distance_cell(r.metrics.distance, |d| d.displacement_m),
        &mut section,
    );
    line(
        "Distance, track length",
        &|r| distance_cell(r.metrics.distance, |d| d.track_length_m),
        &mut section,
    );
    line(
        "Distance, projected",
        &|r| distance_cell(r.metrics.distance, |d| d.projected_m),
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
        &|r| opt(r.transient.altitude_at_7_3_m, "m"),
        &mut section,
    );
    line(
        "Gain above dip min by 7.3 s",
        &|r| opt(r.transient.gain_above_min_by_7_3_m, "m"),
        &mut section,
    );
    line(
        "Phugoid period (5-30 s)",
        &|r| match r.transient.phugoid {
            OscillationEstimate::Detected { period_s, .. } => opt(period_s, "s"),
            other => other.label().into(),
        },
        &mut section,
    );
    line(
        "Phugoid amplitude (5-30 s)",
        &|r| match r.transient.phugoid {
            OscillationEstimate::Detected { amplitude_mps, .. } => fmt(amplitude_mps, "m/s"),
            other => other.label().into(),
        },
        &mut section,
    );
    line(
        "Steady speed 10-30 s",
        &|r| opt(r.metrics.steady_speed_mps, "m/s"),
        &mut section,
    );
    line(
        "Steady sink 10-30 s",
        &|r| opt(r.metrics.steady_sink_mps, "m/s"),
        &mut section,
    );

    // Factual summary generated from the computed values. No
    // causal attribution is generated: the configurations differ
    // in control input as well as in the plant, and the measured
    // flight differs in pilot input, wind and sensor response, so
    // these rows alone do not identify a cause.
    let recovering: Vec<&str> = rows
        .iter()
        .filter(|row| row.metrics.recovery_time_s.is_some())
        .map(|row| row.label)
        .collect();
    section.push_str("\nSummary (values only; no causal attribution is generated):\n\n");
    section.push_str(&format!(
        "- Recovery event (+1.0 m above the dip minimum) present in: {}.\n",
        if recovering.is_empty() {
            "none of the configurations".to_string()
        } else {
            recovering.join("; ")
        }
    ));
    for row in rows {
        let oscillation = match row.transient.phugoid.amplitude_mps() {
            Some(amplitude_mps) => format!(
                "detected, period {}, amplitude {amplitude_mps:.2} m/s",
                row.transient
                    .phugoid
                    .period_s()
                    .map_or("n/a".into(), |v| format!("{v:.2} s"))
            ),
            None => row.transient.phugoid.label().to_string(),
        };
        section.push_str(&format!(
            "- {}: dip {:.2} m at {:.2} s, gain by 7.3 s {}, oscillation (5-30 s) {}.\n",
            row.label,
            row.metrics.dip_depth_m,
            row.metrics.dip_time_s,
            row.transient
                .gain_above_min_by_7_3_m
                .map_or("n/a".into(), |v| format!("{v:+.2} m")),
            oscillation,
        ));
    }
    section
}

#[cfg(test)]
mod mc_tests {
    use super::*;

    /// A run still flying at the 150 s cap is right-censored, never
    /// pooled with water-contact distances.
    #[test]
    fn time_limit_run_is_censored_not_included() {
        assert_eq!(
            mc_inclusion(FlightTermination::TimeLimit { time_s: 150.0 }, true),
            McInclusion::TimeLimitCensored
        );
        assert_eq!(
            mc_inclusion(FlightTermination::WaterContact { time_s: 40.0 }, true),
            McInclusion::Included
        );
        assert_eq!(
            mc_inclusion(FlightTermination::WaterContact { time_s: 40.0 }, false),
            McInclusion::NumericalFailure
        );
        assert_eq!(
            mc_inclusion(FlightTermination::NumericalFailure, true),
            McInclusion::NumericalFailure
        );
    }
}

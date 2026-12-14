//! Command-line parsing: option handling, cross-option
//! validation and mode selection. Parsing produces a [`Mode`]
//! value and nothing else; execution lives in
//! [`crate::experiments`] (and [`crate::monte_carlo`]), so a
//! parsing change cannot silently alter a flight, and an
//! experiment change cannot silently alter what a command line
//! means.

use std::error::Error;
use std::path::PathBuf;

use crate::aircraft;
use crate::control::estimator::EstimatorKind;
use crate::division::{ActuatorMask, ObservationPlan};
use crate::factory::{ControllerKind, ControllerOptions, TUNE_KEYS};
use crate::sim::realworld::{RealWorldConfig, RwChannel, SeedSet};
use crate::survival::SurvivalSet;

/// One scenario selection from the command line: plant
/// conditions, the division's observation spec, and the
/// controller preset paired with them. The three are separate
/// axes (conditions / data / controller configuration); the
/// stage presets set them together as established.
#[derive(Clone, Copy)]
pub(crate) struct Scenario {
    pub(crate) conditions: Option<RealWorldConfig>,
    pub(crate) observation: ObservationPlan,
    pub(crate) options: ControllerOptions,
}

impl Scenario {
    pub(crate) fn none() -> Self {
        Self {
            conditions: None,
            observation: ObservationPlan::ideal_direct(),
            options: ControllerOptions::default(),
        }
    }

    pub(crate) fn preset(name: &str) -> Option<Self> {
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

    pub(crate) fn stage2() -> Self {
        Self::preset("stage2").expect("stage2 preset exists")
    }

    pub(crate) fn stage3() -> Self {
        Self::preset("stage3").expect("stage3 preset exists")
    }

    pub(crate) fn only_channel(channel: RwChannel) -> Self {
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

/// Commanded airspeed of the best-glide run (m/s): the rebuilt aircraft's
/// best-glide speed from its steady-glide polar.
pub(crate) const BEST_GLIDE_SPEED_MPS: f64 = 9.25;
/// Commanded airspeed of the trim run (m/s): the document trim speed, the
/// speed the game's built-in controller holds.
pub(crate) const TRIM_SPEED_MPS: f64 = aircraft::TRIM_AIRSPEED_MPS;

/// What one invocation was asked to do.
pub(crate) enum Mode {
    /// `--linearize` or `--derivative-sensitivity` at one trim
    /// speed (standalone analysis; no flight is flown).
    Linearize { speed_mps: f64, sensitivity: bool },
    /// `--probe`: sign/trim sanity checks.
    Probe,
    /// The default measured-vs-simulated comparison.
    Comparison(ComparisonArgs),
    /// `--log-file`: one external aligned measured log against
    /// CG-only simulations.
    LogFile(LogFileArgs),
    /// `--custom-exit`: one flight (or Monte Carlo / error
    /// sensitivity) from a specified exit state.
    CustomExit(Box<CustomExitArgs>),
    /// `--survival250`: the "250 m no matter what" division
    /// matrix (see `crate::survival`).
    Survival250(SurvivalArgs),
}

/// Arguments of the `--survival250` mode.
pub(crate) struct SurvivalArgs {
    pub(crate) out_dir: PathBuf,
    pub(crate) runs: usize,
    pub(crate) set: SurvivalSet,
    pub(crate) seed_set: SeedSet,
    /// `--survival-axes a,b,c`: restrict the matrix to these
    /// fault axes (improvement-loop iteration on the axes a
    /// change targets). Empty = all axes.
    pub(crate) axes: Vec<String>,
    /// `--survival-controllers a,b`: restrict the matrix to
    /// these entrant names (exact). Empty = all entrants.
    pub(crate) controllers: Vec<String>,
}

/// Arguments of the default comparison mode.
pub(crate) struct ComparisonArgs {
    pub(crate) data_dir: Option<PathBuf>,
    pub(crate) out_dir: PathBuf,
    pub(crate) hands_off: bool,
    pub(crate) cg_only: bool,
    pub(crate) controller_kind: ControllerKind,
}

/// Arguments of the `--log-file` mode.
pub(crate) struct LogFileArgs {
    pub(crate) log_file: PathBuf,
    pub(crate) out_dir: PathBuf,
    pub(crate) exit_speed: Option<f64>,
    pub(crate) exit_altitude: Option<f64>,
    pub(crate) exit_pitch_deg: Option<f64>,
    pub(crate) target_speed: Option<f64>,
    pub(crate) also_target_speed: Option<f64>,
    pub(crate) controller_kind: ControllerKind,
}

/// Arguments of the `--custom-exit` mode (see
/// [`crate::experiments::run_custom_exit`]).
pub(crate) struct CustomExitArgs {
    pub(crate) out_dir: PathBuf,
    pub(crate) exit_speed: Option<f64>,
    pub(crate) exit_altitude: Option<f64>,
    pub(crate) exit_pitch_deg: Option<f64>,
    pub(crate) target_speed: Option<f64>,
    pub(crate) headwind_mps: f64,
    /// Launch heading (deg, NED yaw; 0 = north, the
    /// established scenario).
    pub(crate) launch_heading_deg: f64,
    pub(crate) controller_kind: ControllerKind,
    pub(crate) mask: Option<ActuatorMask>,
    pub(crate) hands_off: bool,
    pub(crate) scenario: Scenario,
    pub(crate) monte_carlo: Option<usize>,
    pub(crate) monte_carlo_lhs: bool,
    pub(crate) mc_save_runs: Vec<usize>,
    pub(crate) error_sensitivity: bool,
    pub(crate) mc_seed_base: u64,
    pub(crate) seed_set: SeedSet,
    pub(crate) tune: Vec<(String, f64)>,
    pub(crate) estimator_kind: Option<EstimatorKind>,
    /// Monte Carlo stress axes (`--stress`): error-model
    /// widening and exit-state randomization sigmas. Neutral
    /// defaults (1.0 / 0 / 0) reproduce the established MC.
    pub(crate) mc_sigma_scale: f64,
    pub(crate) mc_exit_speed_sigma_mps: f64,
    pub(crate) mc_exit_pitch_sigma_deg: f64,
    /// Elevator incidence (deg) held at exit (deck
    /// pre-positioning); 0 is the established neutral start.
    pub(crate) initial_elevator_deg: f64,
    /// Deck-run duration (s) before exit with the controller
    /// live; 0 starts the controller at exit.
    pub(crate) deck_run_s: f64,
    /// Smoothstep deck speed profile instead of linear.
    pub(crate) deck_smoothstep: bool,
}

/// Stress-axis keys for `--stress key=value`: deterministic
/// plant / actuator / sensor degradation applied on top of
/// the Monte Carlo error draws (and to single runs), plus
/// the MC-level widening keys. Every default is neutral, so
/// representative numbers are unchanged without `--stress`.
pub(crate) const STRESS_KEYS: &[&str] = &[
    "tail-effectiveness",
    "pitch-inertia-scale",
    "cg-offset-m",
    "servo-tau-s",
    "command-delay-ms",
    "elevator-limit-deg",
    "pitot-scale",
    "altitude-dropout-prob",
    "airspeed-lag-tau-s",
    "dryden-w20-kt",
    "sigma-scale",
    "exit-speed-sigma",
    "exit-pitch-sigma-deg",
];

/// Parses one finite numeric option value, erroring on a missing
/// or unparsable value instead of silently falling back to a
/// default (a typo must not change the flight being evaluated).
pub(crate) fn parse_finite(value: Option<&String>, option: &str) -> Result<f64, Box<dyn Error>> {
    let value = value.ok_or_else(|| format!("{option} needs a value"))?;
    let parsed: f64 = value
        .parse()
        .map_err(|_| format!("{option} needs a numeric value, got: {value}"))?;
    if !parsed.is_finite() {
        return Err(format!("{option} needs a finite value, got: {value}").into());
    }
    Ok(parsed)
}

pub(crate) fn parse(args: Vec<String>) -> Result<Mode, Box<dyn Error>> {
    if args
        .iter()
        .any(|arg| arg == "--linearize" || arg == "--derivative-sensitivity")
    {
        // Standalone analysis mode; only --target-speed may
        // accompany it.
        let mut speed = BEST_GLIDE_SPEED_MPS;
        let mut iter = args.iter();
        while let Some(arg) = iter.next() {
            match arg.as_str() {
                "--linearize" | "--derivative-sensitivity" => {}
                "--target-speed" => {
                    speed = parse_finite(iter.next(), "--target-speed")?;
                }
                other => {
                    return Err(
                        format!(
                            "--linearize/--derivative-sensitivity take only --target-speed, got: {other}"
                        )
                        .into(),
                    );
                }
            }
        }
        return Ok(Mode::Linearize {
            speed_mps: speed,
            sensitivity: args.iter().any(|arg| arg == "--derivative-sensitivity"),
        });
    }
    if args.iter().any(|arg| arg == "--probe") {
        // The probe is a standalone mode; combining it with other
        // options would silently ignore them.
        if args.len() != 1 {
            return Err("--probe takes no other arguments".into());
        }
        return Ok(Mode::Probe);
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
    let mut launch_heading_deg: f64 = 0.0;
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
    let mut mc_sigma_scale = 1.0_f64;
    let mut mc_exit_speed_sigma_mps = 0.0_f64;
    let mut mc_exit_pitch_sigma_deg = 0.0_f64;
    let mut stress_used = false;
    let mut initial_elevator_deg: f64 = 0.0;
    let mut deck_run_s: f64 = 0.0;
    let mut deck_smoothstep = false;
    let mut survival250 = false;
    let mut survival_runs: usize = 8;
    let mut survival_set = SurvivalSet::Baseline;
    let mut survival_axes: Vec<String> = Vec::new();
    let mut survival_controllers: Vec<String> = Vec::new();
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
            "--launch-heading-deg" => {
                launch_heading_deg = parse_finite(iter.next(), "--launch-heading-deg")?;
            }
            "--custom-exit" => custom_exit = true,
            "--initial-elevator-deg" => {
                initial_elevator_deg = parse_finite(iter.next(), "--initial-elevator-deg")?;
            }
            "--deck-run-s" => {
                deck_run_s = parse_finite(iter.next(), "--deck-run-s")?;
            }
            "--deck-smoothstep" => deck_smoothstep = true,
            "--controller" => {
                let value = iter.next().ok_or("--controller needs a value")?;
                controller_explicit = true;
                controller_kind = ControllerKind::parse(value).ok_or_else(|| {
                    format!("unknown controller: {value} (state-feedback, a sf-* revision name, legacy-pi, elevator-only, cg-plus-elevator, elevator-autopilot, elevator-autopilot-slew010, elevator-autopilot-slew015, elevator-autopilot-slew015-cruise85, elevator-autopilot-cruise87-slew009, elevator-autopilot-slew015-guardkq-cruise87, elevator-autopilot-slew015-guardkq-cruise85, elevator-energy, elevator-autopilot-exp06, elevator-autopilot-exp06-flare075, elevator-autopilot-exp06-g0110, elevator-autopilot-exp06-g0110-slew008, elevator-autopilot-exp06-g0110-slew008-cruise87, elevator-autopilot-dob, elevator-ideal-tuned, cg-human, cg-human-tuned, combined-separated, elevator-autopilot-exp06-g0110-slew008-guard02, elevator-autopilot-exp06-slew008-g01125, cg-human-damper, cg-human-damper-ramp10, or cg-human-damper-chase, or cg-human-damper-ramp10-cruise90, or cg-human-damper)")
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
            "--stress" => {
                let value = iter.next().ok_or("--stress needs key=value")?;
                let (key, raw) = value.split_once('=').ok_or("--stress needs key=value")?;
                if !STRESS_KEYS.contains(&key) {
                    return Err(format!(
                        "unknown stress key: {key} (one of {})",
                        STRESS_KEYS.join(", ")
                    )
                    .into());
                }
                let parsed: f64 = raw
                    .parse()
                    .map_err(|_| format!("--stress {key} needs a numeric value, got: {raw}"))?;
                if !parsed.is_finite() {
                    return Err(format!("--stress {key} needs a finite value").into());
                }
                stress_used = true;
                // MC-level keys do not touch the plant config.
                match key {
                    "sigma-scale" => {
                        if parsed <= 0.0 {
                            return Err("--stress sigma-scale must be positive".into());
                        }
                        mc_sigma_scale = parsed;
                        continue;
                    }
                    "exit-speed-sigma" => {
                        if parsed < 0.0 {
                            return Err("--stress exit-speed-sigma must be non-negative".into());
                        }
                        mc_exit_speed_sigma_mps = parsed;
                        continue;
                    }
                    "exit-pitch-sigma-deg" => {
                        if parsed < 0.0 {
                            return Err("--stress exit-pitch-sigma-deg must be non-negative".into());
                        }
                        mc_exit_pitch_sigma_deg = parsed;
                        continue;
                    }
                    _ => {}
                }
                if scenario.conditions.is_none() {
                    scenario = Scenario::stage3();
                }
                let conditions = scenario
                    .conditions
                    .as_mut()
                    .expect("stress selects a scenario");
                match key {
                    "tail-effectiveness" => {
                        if !(0.1..=1.4).contains(&parsed) {
                            return Err(
                                "--stress tail-effectiveness must be within 0.1..=1.4".into()
                            );
                        }
                        conditions.variations.tail_effectiveness_scale = parsed;
                    }
                    "pitch-inertia-scale" => {
                        if parsed <= 0.0 {
                            return Err("--stress pitch-inertia-scale must be positive".into());
                        }
                        conditions.variations.pitch_inertia_scale = parsed;
                    }
                    "cg-offset-m" => {
                        conditions.variations.cg_offset_m = parsed;
                        conditions.stress_cg_offset_m = parsed;
                    }
                    "servo-tau-s" => {
                        if parsed < 0.0 {
                            return Err("--stress servo-tau-s must be non-negative".into());
                        }
                        conditions.elevator_servo_tau_s = parsed;
                    }
                    "command-delay-ms" => {
                        if parsed < 0.0 {
                            return Err("--stress command-delay-ms must be non-negative".into());
                        }
                        conditions.command_delay_s = parsed / 1000.0;
                    }
                    "elevator-limit-deg" => {
                        if parsed <= 0.0 {
                            return Err("--stress elevator-limit-deg must be positive".into());
                        }
                        conditions.elevator_angle_limit_rad = parsed.to_radians();
                    }
                    "pitot-scale" => {
                        if parsed <= 0.0 {
                            return Err("--stress pitot-scale must be positive".into());
                        }
                        conditions.observation.airspeed_scale = parsed;
                    }
                    "altitude-dropout-prob" => {
                        if !(0.0..=1.0).contains(&parsed) {
                            return Err(
                                "--stress altitude-dropout-prob must be within 0..=1".into()
                            );
                        }
                        conditions.observation.altitude_dropout_prob = parsed;
                    }
                    "airspeed-lag-tau-s" => {
                        if parsed < 0.0 {
                            return Err("--stress airspeed-lag-tau-s must be non-negative".into());
                        }
                        conditions.observation.airspeed_lag_tau_s = parsed;
                    }
                    "dryden-w20-kt" => {
                        // MIL-F-8785C Dryden turbulence at the
                        // given W20 (light 15 kt, moderate
                        // 30 kt), replacing the OU gust process
                        // exactly as the survival division's
                        // dryden-turbulence axis does, so laws
                        // can be swept under turbulence with
                        // --tune outside the division matrix.
                        if parsed < 0.0 {
                            return Err("--stress dryden-w20-kt must be non-negative".into());
                        }
                        conditions.environment.dryden_w20_mps = parsed * 0.514_444;
                    }
                    _ => unreachable!("stress key checked above"),
                }
            }
            "--survival250" => survival250 = true,
            "--survival-runs" => {
                let count: usize = iter
                    .next()
                    .ok_or("--survival-runs needs a run count")?
                    .parse()
                    .map_err(|_| "--survival-runs needs a positive run count")?;
                if count == 0 {
                    return Err("--survival-runs needs a positive run count".into());
                }
                survival_runs = count;
            }
            "--survival-set" => {
                let value = iter.next().ok_or("--survival-set needs a value")?;
                survival_set = SurvivalSet::parse(value).ok_or_else(|| {
                    format!("unknown survival set: {value} (baseline, improved, or all)")
                })?;
            }
            "--survival-axes" => {
                let value = iter.next().ok_or("--survival-axes needs a comma list")?;
                survival_axes = value.split(',').map(str::to_string).collect();
            }
            "--survival-controllers" => {
                let value = iter
                    .next()
                    .ok_or("--survival-controllers needs a comma list")?;
                survival_controllers = value.split(',').map(str::to_string).collect();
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
            "--cg-offset-m" => {
                // Deterministic composite-CG offset (m, airframe
                // COM offset; composite shift is 47/104 of it),
                // unknown to the controller: the record-attempt
                // axis. Same wiring as `--stress cg-offset-m=`.
                let offset: f64 = parse_finite(iter.next(), "--cg-offset-m")?;
                if scenario.conditions.is_none() {
                    scenario = Scenario::stage3();
                }
                if let Some(conditions) = &mut scenario.conditions {
                    conditions.variations.cg_offset_m = offset;
                    conditions.stress_cg_offset_m = offset;
                }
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
    if seed_set.is_some() && monte_carlo.is_none() && !survival250 {
        return Err("--seed-set requires --monte-carlo or --survival250".into());
    }
    if survival250
        && (controller_explicit
            || division.is_some()
            || sensors.is_some()
            || !tune.is_empty()
            || stress_used
            || headwind != 0.0
            || hands_off
            || cg_only)
    {
        return Err(
            "--survival250 defines its own controllers and conditions (no --controller/--division/--sensors/--tune/--stress/--headwind/--hands-off/--cg-only)"
                .into(),
        );
    }
    if survival250 && (custom_exit || monte_carlo.is_some() || log_file.is_some()) {
        return Err(
            "--survival250 is its own mode (not with --custom-exit/--monte-carlo/--log-file)"
                .into(),
        );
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
    if launch_heading_deg != 0.0 && !custom_exit {
        return Err("--launch-heading-deg requires --custom-exit".into());
    }
    if (initial_elevator_deg != 0.0 || deck_run_s != 0.0 || deck_smoothstep) && !custom_exit {
        return Err(
            "--initial-elevator-deg/--deck-run-s/--deck-smoothstep require --custom-exit".into(),
        );
    }
    if initial_elevator_deg.abs() > 10.9 {
        return Err(
            "--initial-elevator-deg must be within the servo angle limit (±10.9 deg)".into(),
        );
    }
    if !(0.0..=30.0).contains(&deck_run_s) {
        return Err("--deck-run-s must be within 0..=30 s".into());
    }
    if !tune.is_empty() && !custom_exit {
        return Err("--tune requires --custom-exit".into());
    }
    if stress_used && !custom_exit {
        return Err("--stress requires --custom-exit".into());
    }
    if (mc_sigma_scale != 1.0 || mc_exit_speed_sigma_mps > 0.0 || mc_exit_pitch_sigma_deg > 0.0)
        && monte_carlo.is_none()
    {
        return Err("--stress sigma-scale/exit-*-sigma require --monte-carlo".into());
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
    if survival250 {
        return Ok(Mode::Survival250(SurvivalArgs {
            out_dir,
            runs: survival_runs,
            set: survival_set,
            seed_set: seed_set.unwrap_or_default(),
            axes: survival_axes,
            controllers: survival_controllers,
        }));
    }
    if custom_exit {
        return Ok(Mode::CustomExit(Box::new(CustomExitArgs {
            out_dir,
            exit_speed,
            exit_altitude,
            exit_pitch_deg,
            target_speed,
            headwind_mps: headwind,
            launch_heading_deg,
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
            mc_sigma_scale,
            mc_exit_speed_sigma_mps,
            mc_exit_pitch_sigma_deg,
            initial_elevator_deg,
            deck_run_s,
            deck_smoothstep,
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
        })));
    }
    if let Some(log_file) = log_file {
        return Ok(Mode::LogFile(LogFileArgs {
            log_file,
            out_dir,
            exit_speed,
            exit_altitude,
            exit_pitch_deg,
            target_speed,
            also_target_speed,
            controller_kind,
        }));
    }
    Ok(Mode::Comparison(ComparisonArgs {
        data_dir,
        out_dir,
        hands_off,
        cg_only,
        controller_kind,
    }))
}

//! Monte Carlo robustness evaluation and one-at-a-time error
//! sensitivity: repeated custom-exit flights under drawn
//! real-world error items, summarized as distance/contact
//! statistics and per-run CSVs. Split from
//! [`crate::experiments`] because the aggregation rules
//! (censoring, exclusion, percentiles) are the substance here,
//! not the flying.

use std::error::Error;

use crate::aircraft;
use crate::analysis::elevator_activity::{
    COMPOSITE_K_M_PER_DEG, HIGH_FREQUENCY_CUTOFF_HZ, elevator_activity, high_frequency_rms,
};
use crate::cli::Scenario;
use crate::division::{ActuatorMask, Division};
use crate::factory::{BuildSpec, ControllerKind, build_controller};
use crate::report::{provenance, write_sim_csv};
use crate::sim::environment::Rng;
use crate::sim::realworld::{
    ERROR_ITEMS, RealWorldConfig, SeedSet, error_draws, wilson_interval_95,
};
use crate::sim::{DeckRun, ExitState, FlightTermination, RunSpec, run_flight};

/// Whether a Monte Carlo run enters the distance/contact
/// statistics: only finite water-contact runs do. Time-limit runs
/// are right-censored and numerical failures are unusable; both are
/// counted and reported separately.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum McInclusion {
    Included,
    TimeLimitCensored,
    NumericalFailure,
}

pub(crate) fn mc_inclusion(termination: FlightTermination, finite: bool) -> McInclusion {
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
pub(crate) fn run_monte_carlo(
    target_speed_mps: f64,
    mask: ActuatorMask,
    exit: ExitState,
    headwind_mps: f64,
    launch_heading_rad: f64,
    controller_kind: ControllerKind,
    runs: usize,
    latin_hypercube: bool,
    save_runs: &[usize],
    base: Scenario,
    seed_base: u64,
    seed_set: SeedSet,
    out_dir: &std::path::Path,
    tune: &[(String, f64)],
    sigma_scale: f64,
    exit_speed_sigma_mps: f64,
    exit_pitch_sigma_deg: f64,
    initial_elevator_rad: f64,
    deck_run: Option<DeckRun>,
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
    let mut exceedance_missed = Vec::new();
    let mut stall_exceeded = Vec::new();
    let mut elevator_travels = Vec::new();
    let mut elevator_rate_rms = Vec::new();
    let mut elevator_reversals = Vec::new();
    let mut q_hf_rms = Vec::new();
    let mut elevator_hf_rms = Vec::new();
    let mut non_finite_runs = 0_usize;
    let mut time_limit_runs = 0_usize;
    let mut rows = String::from(
        "run,seed,distance_m,flight_time_s,contact_alpha_deg,max_alpha_deg,termination,elevator_travel_deg,elevator_rate_rms_deg_s,elevator_max_abs_deg,elevator_sign_reversals,q_hf_rms_deg_s,elevator_hf_rms_deg",
    );
    for item in ERROR_ITEMS {
        rows.push_str(&format!(",z_{}", item.name));
    }
    rows.push('\n');
    for (run_index, zs) in draws.iter().enumerate() {
        let seed = seed_base + run_index as u64;
        let config = RealWorldConfig::draw_around_scaled(base_conditions, seed, zs, sigma_scale);
        // Exit-state randomization (stress axes): drawn from a
        // seed stream disjoint from the error items and the
        // in-flight noise, truncated at +/-3 sigma. The
        // controller still builds against the nominal exit.
        let run_exit = if exit_speed_sigma_mps > 0.0 || exit_pitch_sigma_deg > 0.0 {
            let mut exit_rng = Rng::new(seed ^ 0xE417_57A7);
            ExitState {
                airspeed_mps: exit.airspeed_mps
                    + exit_speed_sigma_mps * exit_rng.truncated_gaussian(),
                pitch_rad: exit.pitch_rad
                    + exit_pitch_sigma_deg.to_radians() * exit_rng.truncated_gaussian(),
                ..exit
            }
        } else {
            exit
        };
        let run = run_flight(RunSpec {
            division: Division::new(mask, base.observation),
            controller: build_controller(&BuildSpec {
                kind: controller_kind,
                target_speed_mps,
                constant_speed_mps: None,
                exit,
                launch_heading_rad,
                observation: base.observation,
                installation: base_conditions.installation,
                options: base.options,
                tune,
            }),
            exit: run_exit,
            headwind_mps,
            launch_heading_rad,
            target_speed_mps,
            fixed_pilot_position_m: None,
            conditions: config,
            record_samples: true,
            stop_distance_m: None,
            initial_elevator_rad,
            deck_run,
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
        let activity = elevator_activity(
            run.samples
                .iter()
                .map(|sample| (sample.t_s, sample.elevator_deg)),
        );
        let run_q_hf_rms = high_frequency_rms(
            run.samples
                .iter()
                .map(|sample| (sample.t_s, sample.pitch_rate_deg_s)),
            HIGH_FREQUENCY_CUTOFF_HZ,
        );
        let run_elevator_hf_rms = high_frequency_rms(
            run.samples
                .iter()
                .map(|sample| (sample.t_s, sample.elevator_deg)),
            HIGH_FREQUENCY_CUTOFF_HZ,
        );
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
                exceedance_missed.push(run.alpha_evaluation.exceedance_missed_s);
                // Exceedance against this draw's own (varied)
                // stall break, not the nominal one.
                elevator_travels.push(activity.total_travel_deg);
                elevator_rate_rms.push(activity.rate_rms_deg_s);
                elevator_reversals.push(activity.sign_reversals as f64);
                q_hf_rms.push(run_q_hf_rms);
                elevator_hf_rms.push(run_elevator_hf_rms);
                stall_exceeded.push(
                    max_alpha
                        > stall_break_deg + config.variations.stall_alpha_offset_rad.to_degrees(),
                );
            }
            McInclusion::TimeLimitCensored => time_limit_runs += 1,
            McInclusion::NumericalFailure => non_finite_runs += 1,
        }
        rows.push_str(&format!(
            "{},{},{:.2},{},{:.3},{:.3},{},{:.2},{:.3},{:.3},{},{:.4},{:.4}",
            run_index,
            seed,
            last.distance_m,
            run.contact_time_s()
                .map_or("".into(), |t| format!("{t:.2}")),
            last.alpha_deg,
            max_alpha,
            run.termination.label(),
            activity.total_travel_deg,
            activity.rate_rms_deg_s,
            activity.max_abs_deg,
            activity.sign_reversals,
            run_q_hf_rms,
            run_elevator_hf_rms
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
        "monte carlo: {} runs{}, division {}, controller {}, estimator {}, exit airspeed {:.2} m/s, altitude {:.2} m, pitch {:+.1} deg, headwind {:.2} m/s, base gain_scale {:.2}, flare_speed_override {:.2} m/s, guard_release {}, trim_drag_k {:.2}, seed_set {}, seed_base {}, sigma_scale {:.2}, exit_speed_sigma {:.2} m/s, exit_pitch_sigma {:.2} deg",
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
        seed_base,
        sigma_scale,
        exit_speed_sigma_mps,
        exit_pitch_sigma_deg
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
        "alpha evaluation: e_alpha rms mean {:.3} deg (max run {:.3} deg); exceedance missed mean {:.2} s, max {:.2} s",
        e_alpha_rms.iter().sum::<f64>() / e_alpha_rms.len() as f64,
        percentile(&e_alpha_rms, 1.0),
        exceedance_missed.iter().sum::<f64>() / exceedance_missed.len() as f64,
        percentile(&exceedance_missed, 1.0)
    );
    let mean_of = |values: &[f64]| values.iter().sum::<f64>() / values.len() as f64;
    println!(
        "elevator activity: total travel mean {:.1} deg (p90 {:.1}), rate RMS mean {:.2} deg/s, sign reversals mean {:.0}",
        mean_of(&elevator_travels),
        percentile(&elevator_travels, 0.90),
        mean_of(&elevator_rate_rms),
        mean_of(&elevator_reversals)
    );
    println!(
        "high-frequency RMS (> {HIGH_FREQUENCY_CUTOFF_HZ} Hz): pitch rate q mean {:.3} deg/s, elevator mean {:.3} deg",
        mean_of(&q_hf_rms),
        mean_of(&elevator_hf_rms)
    );
    let composite: Vec<String> = COMPOSITE_K_M_PER_DEG
        .iter()
        .map(|k| format!("k={k}: {:.1} m", mean - k * mean_of(&elevator_travels)))
        .collect();
    println!(
        "composite mean distance - k*mean travel [{}]",
        composite.join(", ")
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
pub(crate) fn run_error_sensitivity(
    target_speed_mps: f64,
    mask: ActuatorMask,
    exit: ExitState,
    headwind_mps: f64,
    launch_heading_rad: f64,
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
                    launch_heading_rad,
                    observation: base.observation,
                    installation: base_conditions.installation,
                    options: base.options,
                    tune,
                }),
                exit,
                headwind_mps,
                launch_heading_rad,
                target_speed_mps,
                fixed_pilot_position_m: None,
                conditions: config,
                record_samples: true,
                stop_distance_m: None,
                initial_elevator_rad: 0.0,
                deck_run: None,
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

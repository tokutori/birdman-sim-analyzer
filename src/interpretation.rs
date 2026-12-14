//! Reading computed results back as factual summary
//! sentences: the transient-comparison summary, the log-file
//! dip-difference note and the custom-exit console summary.
//!
//! The boundary is deliberate and predates this module: these
//! sentences state values and differences only. Causal
//! attribution is not generated, because the configurations
//! differ in control input as well as in the plant and the
//! measured flights differ in pilot input, wind and sensor
//! response, so the rows alone do not identify a cause.
//! Keeping the sentences here, apart from the table formatting
//! in [`crate::report`] and the flying in
//! [`crate::experiments`], keeps that boundary reviewable.

use std::error::Error;
use std::path::Path;

use crate::analysis::elevator_activity::{
    COMPOSITE_K_M_PER_DEG, HIGH_FREQUENCY_CUTOFF_HZ, elevator_activity, high_frequency_rms,
};
use crate::analysis::metrics::compute_metrics;
use crate::division::ActuatorMask;
use crate::experiments::sim_points;
use crate::factory::ControllerKind;
use crate::report::{TransientRow, provenance};
use crate::sim::{ExitState, FlightRun};

/// The dip-depth difference paragraph of the log-file section:
/// a difference of outputs, explicitly not an attribution.
pub(crate) fn dip_difference_note(measured_dip_depth_m: f64, matched_dip_depth_m: f64) -> String {
    format!(
        "\nDip-depth difference (measured minus simulated CG-only): {:.2} m \
         (measured {:.2} m, simulated {:.2} m). This is a difference of \
         outputs under different pilot input history, initial angular \
         velocity, wind, altitude-sensor response and possibly airframe; \
         it does not by itself identify which of those, or the aerodynamic \
         model, accounts for it.\n",
        measured_dip_depth_m - matched_dip_depth_m,
        measured_dip_depth_m,
        matched_dip_depth_m,
    )
}

/// Factual summary of the transient comparison, generated from
/// the computed values (see the module note on attribution).
pub(crate) fn transient_summary(rows: &[TransientRow]) -> String {
    let mut summary = String::new();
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
    summary.push_str("\nSummary (values only; no causal attribution is generated):\n\n");
    summary.push_str(&format!(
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
        let damped = match row.transient.damped_fit {
            Some(fit)
                if fit.amplitude_mps
                    >= crate::analysis::damped_oscillation::MIN_DETECTED_AMPLITUDE_MPS =>
            {
                format!(
                    ", damped fit period {:.2} s, amplitude {:.2} m/s, decay lambda {:.3} 1/s",
                    fit.period_s, fit.amplitude_mps, fit.decay_per_s
                )
            }
            _ => String::new(),
        };
        summary.push_str(&format!(
            "- {}: dip {:.2} m at {:.2} s, gain by 7.3 s {}, oscillation (5-30 s) {}{}.\n",
            row.label,
            row.metrics.dip_depth_m,
            row.metrics.dip_time_s,
            row.transient
                .gain_above_min_by_7_3_m
                .map_or("n/a".into(), |v| format!("{v:+.2} m")),
            oscillation,
            damped,
        ));
    }
    summary
}

/// Console summary of one custom-exit flight: distance, flight
/// time, pitch-rate and cruise-oscillation readings, float and
/// contact state, and the alpha-evaluation aggregates. Values
/// only; the flight itself is flown by
/// [`crate::experiments::run_custom_exit`].
#[allow(clippy::too_many_arguments)]
pub(crate) fn print_custom_exit_summary(
    run: &FlightRun,
    csv_path: &Path,
    exit: ExitState,
    headwind_mps: f64,
    hands_off: bool,
    mask: ActuatorMask,
    controller_kind: ControllerKind,
    run_seed: Option<u64>,
) -> Result<(), Box<dyn Error>> {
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
    let metrics = compute_metrics(&sim_points(run));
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
    // Elevator activity: surface motion priced against the
    // distance, so fine chattering cannot hide behind metres.
    let activity = elevator_activity(
        samples
            .iter()
            .map(|sample| (sample.t_s, sample.elevator_deg)),
    );
    let composite: Vec<String> = COMPOSITE_K_M_PER_DEG
        .iter()
        .map(|k| format!("k={k}: {:.1} m", activity.composite_m(last.distance_m, *k)))
        .collect();
    println!(
        "elevator activity: total travel {:.1} deg, rate RMS {:.2} deg/s, max |delta| {:.2} deg, sign reversals {}; composite distance - k*travel [{}]",
        activity.total_travel_deg,
        activity.rate_rms_deg_s,
        activity.max_abs_deg,
        activity.sign_reversals,
        composite.join(", ")
    );
    // High-frequency content (above the phugoid band) of the
    // pitch rate and of the surface: the control must not
    // excite oscillation it then has to damp.
    let q_hf_rms = high_frequency_rms(
        samples
            .iter()
            .map(|sample| (sample.t_s, sample.pitch_rate_deg_s)),
        HIGH_FREQUENCY_CUTOFF_HZ,
    );
    let elevator_hf_rms = high_frequency_rms(
        samples
            .iter()
            .map(|sample| (sample.t_s, sample.elevator_deg)),
        HIGH_FREQUENCY_CUTOFF_HZ,
    );
    println!(
        "high-frequency RMS (> {HIGH_FREQUENCY_CUTOFF_HZ} Hz): pitch rate q {q_hf_rms:.3} deg/s, elevator {elevator_hf_rms:.3} deg"
    );
    let alpha_eval = run.alpha_evaluation;
    println!(
        "alpha evaluation ({} samples): e_alpha mean {:+.3} deg, rms {:.3} deg, max |e| {:.3} deg; guard intervention (floor binding) {:.2} s; exceedance both {:.2} s, missed {:.2} s, false {:.2} s",
        alpha_eval.samples,
        alpha_eval.mean_e_alpha_deg,
        alpha_eval.rms_e_alpha_deg,
        alpha_eval.max_abs_e_alpha_deg,
        alpha_eval.guard_intervention_s,
        alpha_eval.exceedance_both_s,
        alpha_eval.exceedance_missed_s,
        alpha_eval.exceedance_false_s
    );
    println!("wrote {}", csv_path.display());
    Ok(())
}

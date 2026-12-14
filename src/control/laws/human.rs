//! Human-constrained CG controller: the ideal state-feedback
//! law (sf-v5) flown through a pilot model — reaction delay,
//! coarse stepped movement and perception quantization — so the
//! distance cost of human limits, and operating guidance that
//! survives them, can be measured against the ideal reference.
//!
//! Pilot model:
//! - **Reaction delay**: the perceived state lags the true
//!   estimated state by `delay_s` (0.2-0.4 s human range).
//! - **Perception quantization**: perceived altitude and airspeed
//!   are rounded to coarse steps (visual / instrument reading),
//!   and the perceived state refreshes at a decision period
//!   rather than every tick.
//! - **Stepped movement**: the commanded pilot position moves in
//!   discrete steps at a limited rate, as a pilot shifting body
//!   weight in increments rather than servoing continuously.
//!
//! The inner law is unchanged sf-v5; only its input and output
//! pass through the pilot model.

use std::collections::VecDeque;

use crate::control::ControlLaw;
use crate::control::laws::state_feedback::AutoController;
use crate::control::{ActuatorCommand, EstimatedState};

/// Human pilot-model parameters.
#[derive(Clone, Copy, Debug)]
pub struct HumanParams {
    /// Reaction delay (s).
    pub delay_s: f64,
    /// Decision refresh period (s): perceived state updates this
    /// often, held between updates.
    pub decision_period_s: f64,
    /// Perceived-altitude quantization step (m).
    pub altitude_step_m: f64,
    /// Perceived-airspeed quantization step (m/s).
    pub airspeed_step_mps: f64,
    /// Pilot-position command step (m): body shifts in increments.
    pub position_step_m: f64,
    /// Pilot-position command rate limit (m/s).
    pub position_rate_mps: f64,
    /// Deadband (m): the commanded position only moves when the
    /// law's target differs from it by more than this, so small
    /// corrections are not chased through the reaction delay.
    pub deadband_m: f64,
    /// Time-based flare ramp duration (s); 0 disables. The
    /// altitude-based flare schedule crosses its whole band in
    /// 2-3 perception-quantization steps, so the trim
    /// feedforward jumps in steps and, through the reaction
    /// delay, balloons. With this set, once the perceived
    /// altitude first falls below the flare start altitude the
    /// altitude fed to the inner law descends linearly by time
    /// over this duration instead of following the perceived
    /// altitude: a slow, steady pull the pilot can execute,
    /// immune to ballooning back above the flare start.
    pub flare_time_ramp_s: f64,
    /// Altitude (m) at which the time-based flare triggers;
    /// matches the inner schedule's flare start altitude.
    pub flare_trigger_altitude_m: f64,
    /// Contact altitude (m) the synthetic altitude descends to.
    pub flare_contact_altitude_m: f64,
    /// First-order lag (s) on the pilot-position command; 0
    /// disables. A pilot who deliberately moves smoothly —
    /// low-frequency weight shift only, not reacting to every
    /// perception-quantization step — is modelled by a strong
    /// lag here plus a low rate limit, leaving oscillatory
    /// damping to the automatic elevator damper.
    pub command_tau_s: f64,
    /// Altitude (m) at/below which command smoothing is fully
    /// released (tau -> 0 over the 1 m band above it), so the
    /// flare pull is not delayed by cruise smoothing. 0 keeps
    /// smoothing at all altitudes (previous behaviour).
    pub command_release_altitude_m: f64,
    /// Step-schedule mode: 1 makes the pilot a scheduler, not a
    /// feedback controller. The pilot holds the cruise trim
    /// position fixed for the whole cruise (no reaction to
    /// perceived state, so no pilot-induced oscillation) and
    /// steps once, at the human body rate, to the flare trim
    /// position when the perceived altitude falls below the
    /// flare trigger. The initial pull-up is the same step
    /// executed at launch: from the exit trim position to the
    /// cruise position. Oscillatory damping is left entirely
    /// to the automatic elevator damper.
    pub step_mode: f64,
    /// Scheduled cruise pilot position (m), set from the trim
    /// table by the factory; tune adds an offset.
    pub step_cruise_position_m: f64,
    /// Scheduled flare pilot position (m), set from the trim
    /// table by the factory; tune adds an offset.
    pub step_flare_position_m: f64,
    /// Offset (m) added to the scheduled cruise position.
    pub step_cruise_offset_m: f64,
    /// Offset (m) added to the scheduled flare position.
    pub step_flare_offset_m: f64,
}

impl Default for HumanParams {
    fn default() -> Self {
        Self {
            delay_s: 0.30,
            decision_period_s: 0.25,
            altitude_step_m: 0.25,
            airspeed_step_mps: 0.5,
            position_step_m: 0.02,
            position_rate_mps: 0.10,
            deadband_m: 0.0,
            flare_time_ramp_s: 0.0,
            flare_trigger_altitude_m: 2.0,
            flare_contact_altitude_m: 1.32,
            command_tau_s: 0.0,
            command_release_altitude_m: 0.0,
            step_mode: 0.0,
            step_cruise_position_m: 0.0,
            step_flare_position_m: 0.0,
            step_cruise_offset_m: 0.0,
            step_flare_offset_m: 0.0,
        }
    }
}

impl HumanParams {
    /// Applies one `--tune human-*` override; false if unknown.
    pub fn apply_tune(&mut self, key: &str, value: f64) -> bool {
        match key {
            "human-delay" => self.delay_s = value,
            "human-decision" => self.decision_period_s = value,
            "human-alt-step" => self.altitude_step_m = value,
            "human-speed-step" => self.airspeed_step_mps = value,
            "human-step" => self.position_step_m = value,
            "human-rate" => self.position_rate_mps = value,
            "human-deadband" => self.deadband_m = value,
            "human-flare-ramp" => self.flare_time_ramp_s = value,
            "human-flare-trigger" => self.flare_trigger_altitude_m = value,
            "human-flare-floor" => self.flare_contact_altitude_m = value,
            "human-command-tau" => self.command_tau_s = value.max(0.0),
            "human-command-release-alt" => self.command_release_altitude_m = value.max(0.0),
            "human-step-mode" => self.step_mode = value.clamp(0.0, 1.0),
            "human-step-cruise-offset" => self.step_cruise_offset_m = value.clamp(-0.4, 0.4),
            "human-step-flare-offset" => self.step_flare_offset_m = value.clamp(-0.4, 0.4),
            _ => return false,
        }
        true
    }
}

fn quantize(value: f64, step: f64) -> f64 {
    if step > 0.0 {
        (value / step).round() * step
    } else {
        value
    }
}

/// sf-v5 flown through the pilot model (see module docs).
pub struct HumanCgController {
    inner: AutoController,
    params: HumanParams,
    /// Delay line of perceived states (oldest first).
    delay_line: VecDeque<EstimatedState>,
    /// Held perceived state between decision updates.
    perceived: Option<EstimatedState>,
    /// Time since the last decision update (s).
    since_decision_s: f64,
    /// Stepped pilot-position command state (m).
    commanded_position_m: Option<f64>,
    /// Low-passed pilot-position command state (m).
    smoothed_position_m: Option<f64>,
    /// Elapsed time (s) since the time-based flare triggered.
    flare_elapsed_s: Option<f64>,
    /// Step-schedule flare latch: once triggered, the flare
    /// position is held to contact (no re-triggering on a
    /// balloon back above the trigger altitude).
    step_flare_latched: bool,
}

impl HumanCgController {
    pub fn new(inner: AutoController, params: HumanParams) -> Self {
        Self {
            inner,
            params,
            delay_line: VecDeque::new(),
            perceived: None,
            since_decision_s: f64::INFINITY,
            commanded_position_m: None,
            smoothed_position_m: None,
            flare_elapsed_s: None,
            step_flare_latched: false,
        }
    }
}

impl ControlLaw for HumanCgController {
    fn step(&mut self, input: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        // Reaction delay: queue the current state, perceive the
        // state from `delay_s` ago.
        self.delay_line.push_back(*input);
        let delay_ticks = (self.params.delay_s / dt_s).round() as usize;
        while self.delay_line.len() > delay_ticks + 1 {
            self.delay_line.pop_front();
        }
        let delayed = *self.delay_line.front().unwrap_or(input);
        // Decision refresh with perception quantization.
        self.since_decision_s += dt_s;
        if self.perceived.is_none() || self.since_decision_s >= self.params.decision_period_s {
            self.since_decision_s = 0.0;
            let mut perceived = delayed;
            perceived.altitude_m = quantize(perceived.altitude_m, self.params.altitude_step_m);
            perceived.airspeed_mps =
                quantize(perceived.airspeed_mps, self.params.airspeed_step_mps);
            self.perceived = Some(perceived);
        }
        let mut perceived = self.perceived.unwrap_or(delayed);
        if self.params.step_mode > 0.5 {
            // Scheduler pilot (see step_mode): fixed cruise
            // position, one latched step to the flare position
            // at the perceived-altitude trigger, executed at
            // the human body rate. No feedback path exists, so
            // the pilot cannot oscillate the CG.
            if perceived.altitude_m < self.params.flare_trigger_altitude_m {
                self.step_flare_latched = true;
            }
            let target = if self.step_flare_latched {
                self.params.step_flare_position_m + self.params.step_flare_offset_m
            } else {
                self.params.step_cruise_position_m + self.params.step_cruise_offset_m
            };
            let initial = input.pilot_position_m.unwrap_or(target);
            let position = self.commanded_position_m.get_or_insert(initial);
            let max_step = self.params.position_rate_mps * dt_s;
            *position += (target - *position).clamp(-max_step, max_step);
            self.smoothed_position_m = Some(*position);
            return ActuatorCommand {
                pilot_position_m: Some(*position),
                elevator_rad: None,
                rudder_rad: None,
            };
        }
        // Time-based flare: after the trigger, the altitude fed
        // to the inner law descends by time, not by perceived
        // altitude (see HumanParams::flare_time_ramp_s).
        if self.params.flare_time_ramp_s > 0.0 {
            if self.flare_elapsed_s.is_none()
                && perceived.altitude_m < self.params.flare_trigger_altitude_m
            {
                self.flare_elapsed_s = Some(0.0);
            }
            if let Some(elapsed) = &mut self.flare_elapsed_s {
                *elapsed += dt_s;
                let fraction = (*elapsed / self.params.flare_time_ramp_s).clamp(0.0, 1.0);
                // Follow the perceived descent when it is faster,
                // but never let a balloon back above the ramp
                // re-trigger the cruise trim: the fed altitude
                // is the lower of the two.
                let ramp_altitude_m = self.params.flare_trigger_altitude_m
                    + fraction
                        * (self.params.flare_contact_altitude_m
                            - self.params.flare_trigger_altitude_m);
                perceived.altitude_m = perceived.altitude_m.min(ramp_altitude_m);
            }
        }
        let command = self.inner.step(&perceived, dt_s);
        // Stepped, rate-limited body movement toward the law's
        // desired position.
        let target = quantize(
            command.pilot_position_m.unwrap_or(0.0),
            self.params.position_step_m,
        );
        // Non-step laws keep the established start (commanded
        // position initialised at the first target); only the
        // step scheduler starts from the actual body position.
        // Changing this silently moved cg-human 276.3 -> 281.5 m
        // in integration testing (2026-12-15).
        let position = self.commanded_position_m.get_or_insert(target);
        if (target - *position).abs() > self.params.deadband_m {
            let max_step = self.params.position_rate_mps * dt_s;
            *position += (target - *position).clamp(-max_step, max_step);
        }
        // Cruise-only smoothing: tau fades to zero through the
        // 1 m band above the release altitude (smoothstep), so
        // the flare pull executes at full human rate while
        // cruise weight shift stays low-frequency only.
        let tau_eff_s = if self.params.command_release_altitude_m > 0.0 {
            let f =
                ((input.altitude_m - self.params.command_release_altitude_m) / 1.0).clamp(0.0, 1.0);
            self.params.command_tau_s * f * f * (3.0 - 2.0 * f)
        } else {
            self.params.command_tau_s
        };
        let output_position_m = if tau_eff_s > 0.0 {
            let smoothed = self.smoothed_position_m.get_or_insert(*position);
            let alpha = dt_s / (tau_eff_s + dt_s);
            *smoothed += alpha * (*position - *smoothed);
            *smoothed
        } else {
            self.smoothed_position_m = Some(*position);
            *position
        };
        ActuatorCommand {
            pilot_position_m: Some(output_position_m),
            elevator_rad: command.elevator_rad,
            rudder_rad: command.rudder_rad,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{HumanCgController, HumanParams};
    use crate::control::ControlLaw;

    /// Step schedule: cruise position held fixed regardless of
    /// perceived state, one latched monotone step to the flare
    /// position at the trigger, no return on ballooning.
    #[test]
    fn step_schedule_holds_then_steps_once_monotonically() {
        use crate::control::TrimPoint;
        use crate::control::laws::state_feedback::{AutoController, Gains};
        use crate::control::{AlphaSource, EstimatedState};
        let trim_table = vec![
            TrimPoint {
                speed_mps: 7.0,
                pilot_position_m: -0.1,
                pitch_rad: 0.05,
                alpha_rad: 0.10,
            },
            TrimPoint {
                speed_mps: 11.0,
                pilot_position_m: 0.1,
                pitch_rad: -0.02,
                alpha_rad: 0.0,
            },
        ];
        let params = HumanParams {
            step_mode: 1.0,
            step_cruise_position_m: 0.05,
            step_flare_position_m: -0.15,
            position_rate_mps: 0.05,
            ..HumanParams::default()
        };
        let mut pilot = HumanCgController::new(
            AutoController::with_gains(trim_table, 0.0, Gains::default()),
            params,
        );
        let state = |altitude_m: f64| EstimatedState {
            airspeed_mps: 9.0,
            altitude_m,
            pitch_rad: 0.0,
            heading_rad: 0.0,
            pitch_rate_rad_s: 0.0,
            yaw_rate_rad_s: 0.0,
            alpha_rad: Some(0.05),
            alpha_source: AlphaSource::Direct,
            sink_mps: 0.25,
            headwind_mps: 0.0,
            pilot_position_m: Some(0.05),
        };
        // Cruise: fixed at the scheduled position.
        for _ in 0..100 {
            let cmd = pilot.step(&state(6.0), 0.02);
            assert_eq!(cmd.pilot_position_m, Some(0.05));
        }
        // Flare trigger: monotone movement to the flare
        // position at the body rate, then held; ballooning
        // back above the trigger does not reverse it.
        let mut previous = 0.05;
        for tick in 0..300 {
            let altitude = if tick < 150 { 1.8 } else { 5.0 };
            let pos = pilot.step(&state(altitude), 0.02).pilot_position_m.unwrap();
            assert!(pos <= previous + 1e-12, "non-monotone {previous} -> {pos}");
            assert!(previous - pos <= 0.05 * 0.02 + 1e-12);
            previous = pos;
        }
        assert_eq!(previous, -0.15);
    }

    #[test]
    fn cruise_smoothing_release_tune_keys() {
        let mut params = HumanParams::default();
        assert!(params.apply_tune("human-command-tau", 0.5));
        assert!(params.apply_tune("human-command-release-alt", 3.0));
        assert_eq!(params.command_tau_s, 0.5);
        assert_eq!(params.command_release_altitude_m, 3.0);
        assert!(!params.apply_tune("human-command-unknown", 1.0));
    }
}

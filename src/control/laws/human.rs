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
        let perceived = self.perceived.unwrap_or(delayed);
        let command = self.inner.step(&perceived, dt_s);
        // Stepped, rate-limited body movement toward the law's
        // desired position.
        let target = quantize(
            command.pilot_position_m.unwrap_or(0.0),
            self.params.position_step_m,
        );
        let position = self.commanded_position_m.get_or_insert(target);
        if (target - *position).abs() > self.params.deadband_m {
            let max_step = self.params.position_rate_mps * dt_s;
            *position += (target - *position).clamp(-max_step, max_step);
        }
        ActuatorCommand {
            pilot_position_m: Some(*position),
            elevator_rad: command.elevator_rad,
            rudder_rad: command.rudder_rad,
        }
    }
}

//! Fully separated combined law: trim and speed by
//! CG movement, gust/flare oscillation suppression by the
//! elevator as a high-pass pitch-rate damper plus stall guard.
//!
//! The established combined allocation splits one law's damping
//! terms 15% to the elevator; under estimator delay the delayed
//! CG channel and the elevator interfere and the division falls
//! behind elevator-only. Here the elevator carries no steady
//! trim at all (no trim drag, nothing for the CG channel to
//! fight): its command is the high-pass component of pitch rate
//! only, so it acts on gusts and flare oscillation and is
//! silent in steady flight. The CG channel flies the sf-v5
//! schedule and feedback unchanged (through the shared law with
//! the elevator output discarded by construction here).

use crate::control::ControlLaw;
use crate::control::laws::state_feedback::AutoController;
use crate::control::{
    ALPHA_GUARD_RAD, ActuatorCommand, ELEVATOR_LIMIT_RAD, EstimatedState, alpha_guard_floor_rad,
    alpha_proxy_rad,
};

/// Separated-combined parameters.
#[derive(Clone, Copy, Debug)]
pub struct SeparatedParams {
    /// Elevator pitch-rate damper gain (rad incidence per rad/s
    /// of high-pass pitch rate). Swept on stage2/stage3 and the
    /// Monte Carlo tail: 0.6 balances mean and p5 (MC60 custom
    /// mean 269.1, p10 126.9, p5 107.9, stall exceedance 3/60,
    /// against 260.4 / 126.3 / 108.1 / 5 at 0.25); ideal
    /// observation is insensitive (the high-pass content is
    /// near zero in smooth flight).
    pub damper_gain_rad_per_rad_s: f64,
    /// High-pass corner time constant (s): pitch-rate content
    /// slower than this belongs to the CG channel.
    pub high_pass_tau_s: f64,
    /// Command slew limit (rad/s); 0 unlimited (default).
    pub cmd_slew_rad_s: f64,
    /// Command low-pass tau (s); 0 disables (default).
    pub cmd_tau_s: f64,
}

impl Default for SeparatedParams {
    fn default() -> Self {
        Self {
            damper_gain_rad_per_rad_s: 0.6,
            high_pass_tau_s: 1.0,
            cmd_slew_rad_s: 0.0,
            cmd_tau_s: 0.0,
        }
    }
}

impl SeparatedParams {
    /// Applies one `--tune sep-*` override; false if unknown.
    pub fn apply_tune(&mut self, key: &str, value: f64) -> bool {
        match key {
            "sep-kq" => self.damper_gain_rad_per_rad_s = value,
            "sep-hp-tau" => self.high_pass_tau_s = value,
            "sep-slew-deg-s" => self.cmd_slew_rad_s = value.clamp(0.0, 90.0).to_radians(),
            "sep-cmd-tau" => self.cmd_tau_s = value.clamp(0.0, 2.0),
            _ => return false,
        }
        true
    }
}

/// CG trim/speed law plus high-pass elevator damper (see module
/// docs).
pub struct CombinedSeparatedController {
    cg_law: AutoController,
    params: SeparatedParams,
    /// Low-passed pitch rate: the slow component the CG owns.
    slow_pitch_rate_rad_s: f64,
    issued_rad: f64,
    lp_rad: Option<f64>,
    /// Whether the guard floor pushed the elevator demand
    /// up at the most recent update (binding), for guard
    /// evaluation.
    last_guard_floor_binding: bool,
}

impl CombinedSeparatedController {
    pub fn new(cg_law: AutoController, params: SeparatedParams) -> Self {
        Self {
            cg_law,
            params,
            slow_pitch_rate_rad_s: 0.0,
            issued_rad: 0.0,
            lp_rad: None,
            last_guard_floor_binding: false,
        }
    }
}

impl ControlLaw for CombinedSeparatedController {
    fn guard_floor_binding(&self) -> bool {
        self.last_guard_floor_binding
    }

    fn step(&mut self, input: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        let cg_command = self.cg_law.step(input, dt_s);
        // High-pass pitch rate: fast content only.
        let alpha = dt_s / (self.params.high_pass_tau_s + dt_s);
        self.slow_pitch_rate_rad_s += alpha * (input.pitch_rate_rad_s - self.slow_pitch_rate_rad_s);
        let fast_pitch_rate = input.pitch_rate_rad_s - self.slow_pitch_rate_rad_s;
        let mut elevator_rad = self.params.damper_gain_rad_per_rad_s * fast_pitch_rate;
        // Stall guard floor (alpha proxy), the elevator's only
        // other duty.
        let guard_floor_rad = alpha_guard_floor_rad(alpha_proxy_rad(input), ALPHA_GUARD_RAD);
        self.last_guard_floor_binding = guard_floor_rad > elevator_rad;
        elevator_rad = elevator_rad.max(guard_floor_rad);
        let mut elevator_rad = elevator_rad.clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);
        if self.params.cmd_tau_s > 0.0 {
            let state = self.lp_rad.get_or_insert(elevator_rad);
            let a = dt_s / (self.params.cmd_tau_s + dt_s);
            *state += a * (elevator_rad - *state);
            elevator_rad = *state;
        }
        if self.params.cmd_slew_rad_s > 0.0 {
            let max_step = self.params.cmd_slew_rad_s * dt_s;
            elevator_rad =
                self.issued_rad + (elevator_rad - self.issued_rad).clamp(-max_step, max_step);
        }
        self.issued_rad = elevator_rad;
        ActuatorCommand {
            pilot_position_m: cg_command.pilot_position_m,
            elevator_rad: Some(elevator_rad),
            rudder_rad: cg_command.rudder_rad,
        }
    }
}

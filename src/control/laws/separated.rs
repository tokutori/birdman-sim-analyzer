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
    ALPHA_GUARD_RAD, ActuatorCommand, AirframeLimits, ELEVATOR_LIMIT_RAD, EstimatedState,
    alpha_guard_floor_rad, alpha_proxy_rad,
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
}

impl Default for SeparatedParams {
    fn default() -> Self {
        Self {
            damper_gain_rad_per_rad_s: 0.6,
            high_pass_tau_s: 1.0,
        }
    }
}

impl SeparatedParams {
    /// Applies one `--tune sep-*` override; false if unknown.
    pub fn apply_tune(&mut self, key: &str, value: f64) -> bool {
        match key {
            "sep-kq" => self.damper_gain_rad_per_rad_s = value,
            "sep-hp-tau" => self.high_pass_tau_s = value,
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
    limits: AirframeLimits,
    /// Low-passed pitch rate: the slow component the CG owns.
    slow_pitch_rate_rad_s: f64,
}

impl CombinedSeparatedController {
    pub fn new(cg_law: AutoController, params: SeparatedParams) -> Self {
        Self {
            cg_law,
            params,
            limits: AirframeLimits::default(),
            slow_pitch_rate_rad_s: 0.0,
        }
    }

    pub fn with_limits(mut self, limits: AirframeLimits) -> Self {
        self.limits = limits;
        self
    }
}

impl ControlLaw for CombinedSeparatedController {
    fn step(&mut self, input: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        let cg_command = self.cg_law.step(input, dt_s);
        // High-pass pitch rate: fast content only.
        let alpha = dt_s / (self.params.high_pass_tau_s + dt_s);
        self.slow_pitch_rate_rad_s += alpha * (input.pitch_rate_rad_s - self.slow_pitch_rate_rad_s);
        let fast_pitch_rate = input.pitch_rate_rad_s - self.slow_pitch_rate_rad_s;
        let mut elevator_rad = self.params.damper_gain_rad_per_rad_s * fast_pitch_rate;
        // Stall guard floor (alpha proxy), the elevator's only
        // other duty.
        elevator_rad = elevator_rad.max(alpha_guard_floor_rad(
            alpha_proxy_rad(input),
            ALPHA_GUARD_RAD,
        ));
        let _ = self.limits;
        ActuatorCommand {
            pilot_position_m: cg_command.pilot_position_m,
            elevator_rad: Some(elevator_rad.clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD)),
            rudder_rad: cg_command.rudder_rad,
        }
    }
}

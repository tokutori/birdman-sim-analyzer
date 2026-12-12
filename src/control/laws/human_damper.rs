//! Human CG control plus an automatic elevator pitch-rate
//! damper: the pilot flies pitch by weight shift through the
//! human model (cg-human-tuned), and a simple device adds
//! elevator incidence `delta_e = Kq * q` (or the high-pass
//! component of q) from the IMU pitch rate. The damper reads
//! the estimated state directly — it is not subject to the
//! pilot's reaction delay or perception quantization — and
//! replaces the inner law's elevator demand entirely, so the
//! elevator carries no steady trim, only rate damping (and,
//! in the raw-q form, opposition to the intentional flare
//! pull-up, which is part of what the evaluation measures).

use crate::control::ControlLaw;
use crate::control::laws::human::HumanCgController;
use crate::control::{ActuatorCommand, ELEVATOR_LIMIT_RAD, EstimatedState};

/// Elevator pitch-rate damper parameters.
#[derive(Clone, Copy, Debug)]
pub struct DamperParams {
    /// Damper gain Kq (s): elevator incidence (rad, positive
    /// nose-down) per pitch rate (rad/s, positive nose-up).
    pub kq_s: f64,
    /// High-pass time constant (s) on pitch rate; 0 is raw q.
    /// With a high-pass, steady pitch rate (the sustained
    /// flare pull-up) passes to the CG channel and only
    /// oscillatory content is damped.
    pub high_pass_tau_s: f64,
}

impl Default for DamperParams {
    fn default() -> Self {
        Self {
            kq_s: 0.2,
            high_pass_tau_s: 0.0,
        }
    }
}

impl DamperParams {
    /// Applies one `--tune damper-*` override; false if unknown.
    pub fn apply_tune(&mut self, key: &str, value: f64) -> bool {
        match key {
            "damper-kq" => self.kq_s = value,
            "damper-hp-tau" => self.high_pass_tau_s = value,
            _ => return false,
        }
        true
    }
}

/// Human CG law plus elevator pitch-rate damper (see module
/// docs).
pub struct HumanCgDamperController {
    human: HumanCgController,
    params: DamperParams,
    /// Low-passed pitch rate: the slow component subtracted
    /// in the high-pass form.
    slow_pitch_rate_rad_s: f64,
}

impl HumanCgDamperController {
    pub fn new(human: HumanCgController, params: DamperParams) -> Self {
        Self {
            human,
            params,
            slow_pitch_rate_rad_s: 0.0,
        }
    }
}

impl ControlLaw for HumanCgDamperController {
    fn step(&mut self, input: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        let command = self.human.step(input, dt_s);
        let damped_rate_rad_s = if self.params.high_pass_tau_s > 0.0 {
            let alpha = dt_s / (self.params.high_pass_tau_s + dt_s);
            self.slow_pitch_rate_rad_s +=
                alpha * (input.pitch_rate_rad_s - self.slow_pitch_rate_rad_s);
            input.pitch_rate_rad_s - self.slow_pitch_rate_rad_s
        } else {
            input.pitch_rate_rad_s
        };
        ActuatorCommand {
            pilot_position_m: command.pilot_position_m,
            elevator_rad: Some(
                (self.params.kq_s * damped_rate_rad_s)
                    .clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD),
            ),
            rudder_rad: command.rudder_rad,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::AlphaSource;

    fn state(pitch_rate_rad_s: f64) -> EstimatedState {
        EstimatedState {
            airspeed_mps: 9.0,
            altitude_m: 5.0,
            pitch_rad: 0.0,
            heading_rad: 0.0,
            pitch_rate_rad_s,
            yaw_rate_rad_s: 0.0,
            alpha_rad: Some(0.05),
            alpha_source: AlphaSource::Direct,
            sink_mps: 0.25,
            headwind_mps: 0.0,
        }
    }

    #[test]
    fn raw_damper_opposes_pitch_rate() {
        // The human inner law needs a trim table; build the
        // damper around a minimal human controller through the
        // factory-free path: use Gains default with a two-row
        // trim table.
        use crate::control::TrimPoint;
        use crate::control::laws::human::HumanParams;
        use crate::control::laws::state_feedback::{AutoController, Gains};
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
        let human = HumanCgController::new(
            AutoController::with_gains(trim_table, 0.0, Gains::default()),
            HumanParams::default(),
        );
        let mut damper = HumanCgDamperController::new(
            human,
            DamperParams {
                kq_s: 0.2,
                high_pass_tau_s: 0.0,
            },
        );
        // q = +2.49 deg/s = 0.0435 rad/s: delta_e = 0.0087 rad,
        // exactly the servo backlash half-width.
        let command = damper.step(&state(0.0435), 0.02);
        assert!((command.elevator_rad.unwrap() - 0.0087).abs() < 1e-9);
    }
}

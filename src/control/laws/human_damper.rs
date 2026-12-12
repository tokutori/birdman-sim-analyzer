//! Human CG control plus an automatic elevator pitch-rate
//! damper: the pilot flies pitch by weight shift through the
//! human model (cg-human-tuned), and a simple device adds
//! elevator incidence `delta_e = Kq * q` (or the high-pass
//! component of q) from the IMU pitch rate. The damper reads
//! the estimated state directly — it is not subject to the
//! pilot's reaction delay or perception quantization — and
//! replaces the inner law's elevator demand entirely, so the
//! elevator carries no steady trim, only rate damping.
//!
//! Two practical corrections sit on top of the bare law:
//!
//! - Backlash compensation: the linkage play (half-width
//!   0.5 deg in the actuator model) otherwise swallows the
//!   whole command at small pitch rates — at Kq = 0.2 s the
//!   surface does not move until |q| exceeds 2.49 deg/s. The
//!   command therefore carries the inverse dead zone: the
//!   desired incidence plus the play half-width in the
//!   direction of the demand, so the surface tracks the
//!   desired incidence instead of waiting out the play. A
//!   small demand deadband keeps gyro noise around zero from
//!   chattering the command across the play.
//! - Flare gain scheduling by altitude: raw-q damping also
//!   opposes the intentional flare pull-up. Below the flare
//!   altitude the gain is scaled down (to a quarter by default),
//!   ramping linearly over the metre above it so the
//!   transition does not step the command. Altitude is used
//!   rather than a pilot cut-off switch because the
//!   observation contract carries no pilot-input channel.

use crate::control::ControlLaw;
use crate::control::laws::human::HumanCgController;
use crate::control::{ActuatorCommand, ELEVATOR_LIMIT_RAD, EstimatedState};

/// Altitude band (m) above the flare altitude over which the
/// gain scale ramps from its flare value back to 1.
const FLARE_RAMP_M: f64 = 1.0;

/// Fraction of the backlash compensation below which the
/// desired incidence is treated as zero, so noise around
/// q = 0 does not flip the command across the play. At the
/// default compensation and gain this is a pitch-rate
/// deadband of about 0.12 deg/s.
const DEMAND_DEADBAND_FRACTION: f64 = 0.05;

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
    /// Linkage backlash half-width (rad) compensated by the
    /// inverse dead zone; 0 disables compensation. The
    /// default matches the actuator model's 0.5 deg play.
    pub backlash_comp_rad: f64,
    /// Estimated CG altitude (m) at and below which the
    /// flare gain scale applies in full. Matches the inner
    /// schedule's flare start altitude by default.
    pub flare_altitude_m: f64,
    /// Gain multiplier at and below the flare altitude:
    /// 0 cuts the damper for the flare, 1 keeps full gain.
    pub flare_gain_scale: f64,
}

impl Default for DamperParams {
    fn default() -> Self {
        Self {
            kq_s: 0.2,
            high_pass_tau_s: 0.0,
            backlash_comp_rad: 0.0087,
            flare_altitude_m: 2.0,
            flare_gain_scale: 0.25,
        }
    }
}

impl DamperParams {
    /// Applies one `--tune damper-*` override; false if unknown.
    /// Values are clamped to their meaningful ranges so a
    /// mistyped override cannot invert the compensation or
    /// the gain schedule.
    pub fn apply_tune(&mut self, key: &str, value: f64) -> bool {
        match key {
            "damper-kq" => self.kq_s = value,
            "damper-hp-tau" => self.high_pass_tau_s = value,
            "damper-backlash-deg" => {
                self.backlash_comp_rad = value.clamp(0.0, 2.0).to_radians()
            }
            "damper-flare-alt" => self.flare_altitude_m = value.clamp(0.0, 10.0),
            "damper-flare-scale" => self.flare_gain_scale = value.clamp(0.0, 1.0),
            _ => return false,
        }
        true
    }

    /// Gain multiplier for an estimated altitude: the flare
    /// scale at and below the flare altitude, 1 above the
    /// ramp band, linear in between.
    fn gain_scale(&self, altitude_m: f64) -> f64 {
        let scale = self.flare_gain_scale.clamp(0.0, 1.0);
        if altitude_m <= self.flare_altitude_m {
            scale
        } else if altitude_m >= self.flare_altitude_m + FLARE_RAMP_M {
            1.0
        } else {
            let fraction = (altitude_m - self.flare_altitude_m) / FLARE_RAMP_M;
            scale + (1.0 - scale) * fraction
        }
    }

    /// Servo command for a desired surface incidence: the
    /// inverse dead zone of the linkage play. Demands inside
    /// the small noise deadband command neutral.
    fn compensated_command(&self, desired_rad: f64) -> f64 {
        let comp = self.backlash_comp_rad.max(0.0);
        if desired_rad.abs() <= DEMAND_DEADBAND_FRACTION * comp {
            0.0
        } else {
            (desired_rad + comp * desired_rad.signum())
                .clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD)
        }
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
        let desired_rad = (self.params.kq_s
            * self.params.gain_scale(input.altitude_m)
            * damped_rate_rad_s)
            .clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);
        ActuatorCommand {
            pilot_position_m: command.pilot_position_m,
            elevator_rad: Some(self.params.compensated_command(desired_rad)),
            rudder_rad: command.rudder_rad,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::AlphaSource;

    fn state(pitch_rate_rad_s: f64) -> EstimatedState {
        state_at(pitch_rate_rad_s, 5.0)
    }

    fn state_at(pitch_rate_rad_s: f64, altitude_m: f64) -> EstimatedState {
        EstimatedState {
            airspeed_mps: 9.0,
            altitude_m,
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

    fn damper(params: DamperParams) -> HumanCgDamperController {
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
        HumanCgDamperController::new(human, params)
    }

    #[test]
    fn raw_damper_opposes_pitch_rate() {
        let mut damper = damper(DamperParams {
            backlash_comp_rad: 0.0,
            ..DamperParams::default()
        });
        // q = +2.49 deg/s = 0.0435 rad/s: delta_e = 0.0087 rad,
        // exactly the servo backlash half-width.
        let command = damper.step(&state(0.0435), 0.02);
        assert!((command.elevator_rad.unwrap() - 0.0087).abs() < 1e-9);
    }

    #[test]
    fn backlash_compensation_crosses_the_play_at_small_rates() {
        let mut damper = damper(DamperParams::default());
        // q = 0.5 deg/s: desired incidence is only 0.00175 rad,
        // deep inside the 0.0087 rad play. The compensated
        // command must clear the play so the surface actually
        // reaches the desired incidence.
        let q = 0.5_f64.to_radians();
        let command = damper.step(&state(q), 0.02);
        let desired = 0.2 * q;
        assert!((command.elevator_rad.unwrap() - (desired + 0.0087)).abs() < 1e-12);
        // Sign flips carry the compensation with them.
        let command = damper.step(&state(-q), 0.02);
        assert!((command.elevator_rad.unwrap() - (-desired - 0.0087)).abs() < 1e-12);
        // Noise-level demand inside the deadband commands neutral
        // instead of chattering across the play.
        let command = damper.step(&state(0.05_f64.to_radians()), 0.02);
        assert_eq!(command.elevator_rad.unwrap(), 0.0);
    }

    #[test]
    fn flare_altitude_cuts_the_gain_with_a_ramp() {
        let mut damper = damper(DamperParams {
            backlash_comp_rad: 0.0,
            flare_gain_scale: 0.0,
            ..DamperParams::default()
        });
        let q = 0.0435;
        // Above the ramp band (flare altitude 2.0 m + 1.0 m):
        // full gain.
        let command = damper.step(&state_at(q, 3.0), 0.02);
        assert!((command.elevator_rad.unwrap() - 0.0087).abs() < 1e-9);
        // Mid-ramp: half gain.
        let command = damper.step(&state_at(q, 2.5), 0.02);
        assert!((command.elevator_rad.unwrap() - 0.00435).abs() < 1e-9);
        // At and below the flare altitude: damper cut.
        let command = damper.step(&state_at(q, 2.0), 0.02);
        assert_eq!(command.elevator_rad.unwrap(), 0.0);
        let command = damper.step(&state_at(q, 1.4), 0.02);
        assert_eq!(command.elevator_rad.unwrap(), 0.0);
    }

    #[test]
    fn tune_keys_cover_compensation_and_flare_schedule() {
        let mut params = DamperParams::default();
        assert!(params.apply_tune("damper-backlash-deg", 0.0));
        assert_eq!(params.backlash_comp_rad, 0.0);
        assert!(params.apply_tune("damper-backlash-deg", 0.5));
        assert!((params.backlash_comp_rad - 0.5_f64.to_radians()).abs() < 1e-15);
        assert!(params.apply_tune("damper-flare-alt", 2.5));
        assert_eq!(params.flare_altitude_m, 2.5);
        assert!(params.apply_tune("damper-flare-scale", 0.25));
        assert_eq!(params.flare_gain_scale, 0.25);
        // Out-of-range overrides clamp instead of inverting.
        assert!(params.apply_tune("damper-backlash-deg", -1.0));
        assert_eq!(params.backlash_comp_rad, 0.0);
        assert!(params.apply_tune("damper-flare-scale", 2.0));
        assert_eq!(params.flare_gain_scale, 1.0);
        assert!(!params.apply_tune("damper-unknown", 1.0));
    }
}

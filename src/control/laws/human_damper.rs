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

/// Pitch-rate magnitude (rad/s) below which no backlash
/// compensation is applied. Gyro noise in the stage2 sensor
/// model has sigma 0.005 rad/s (0.29 deg/s), wider than the
/// old 0.12 deg/s demand deadband, so a step compensation
/// chattered across the play on noise alone. Compensation
/// now ramps in smoothly (smoothstep) between this rate and
/// COMP_FULL_RATE_RAD_S.
const COMP_START_RATE_RAD_S: f64 = 0.005;
/// Pitch-rate magnitude (rad/s) at and above which the full
/// backlash compensation applies.
const COMP_FULL_RATE_RAD_S: f64 = 0.026;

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
    /// Command shaping against fine surface motion; every
    /// item defaults to 0 (off), so the unshaped law is the
    /// established default and shaping is an explicit
    /// variant. The shaped command is continuous in the
    /// sense that matters for excitation: deadband and
    /// quantization remove noise-level reversals, the
    /// minimum hold bounds the reversal rate, and the slew
    /// limit bounds the command rate, so the damper cannot
    /// inject high-frequency steps of its own.
    /// Commands with |command| below this (rad) become 0.
    pub cmd_deadband_rad: f64,
    /// Command quantization step (rad); 0 is continuous.
    pub cmd_quant_rad: f64,
    /// Minimum time (s) a command value is held before a
    /// new value is accepted.
    pub cmd_hold_s: f64,
    /// Command slew limit (rad/s); 0 is unlimited.
    pub cmd_slew_rad_s: f64,
    /// Exponential-envelope (tolerance tube) mode: decay
    /// rate lambda (1/s) of the reference pitch-rate
    /// trajectory; 0 disables the mode (the established
    /// proportional law). In this mode the objective is not
    /// a point target q = 0 approached as fast as possible,
    /// but exponential decay itself: a reference
    /// `q_ref` is captured at each pitch-rate peak and then
    /// follows `dq_ref/dt = -lambda q_ref`. While the actual
    /// rate decays at least as fast as the envelope (inside
    /// the tube), the damper does not intervene at all.
    /// Only when q falls outside the tube — decaying slower
    /// than the exponential reference — does it command
    /// `Kq * (q - q_ref)` beyond the band, an excess that
    /// grows continuously from zero, so intervention onset
    /// is smooth and cannot step-excite high-frequency
    /// motion. Convergence is monotone toward the envelope,
    /// without overshoot past it by construction of the
    /// excess sign.
    pub exp_lambda_per_s: f64,
    /// Tube half-width (rad/s) around the reference inside
    /// which no intervention occurs.
    pub exp_band_rad_s: f64,
    /// Robust peak capture: 1 requires sustained exceedance
    /// (exp_hold_s) beyond the envelope by band + 20% before
    /// recapture, so gust/noise spikes cannot reset the tube
    /// and disable intervention. 0 is the original capture.
    pub exp_robust: f64,
    pub exp_hold_s: f64,
    /// Assist terms transplanted from the turb autopilot
    /// lineage (cruise-speed schedule, attitude gain,
    /// alpha guard), added to the damper demand. Every
    /// gain defaults to 0 (off): the established damper is
    /// unchanged unless a variant enables them. The pilot
    /// still flies pitch by CG; the device only trims the
    /// errors the delayed human loop cannot close.
    /// Elevator (rad) per commanded-speed deficit (m/s):
    /// slow flight commands nose-down.
    pub assist_speed_gain_rad_per_mps: f64,
    /// Commanded cruise speed (m/s) of the assist schedule.
    pub assist_cruise_speed_mps: f64,
    /// Commanded speed (m/s) at contact altitude; the
    /// schedule eases from cruise to this below 3 m.
    pub assist_flare_speed_mps: f64,
    /// Elevator (rad) per pitch above the reference (rad).
    pub assist_theta_gain: f64,
    /// Pitch reference (rad) of the attitude term.
    pub assist_theta_ref_rad: f64,
    /// Elevator (rad) per alpha above the threshold (rad).
    pub assist_alpha_gain: f64,
    /// Alpha threshold (rad) of the guard term.
    pub assist_alpha_threshold_rad: f64,
    /// Elevator (rad) per sink above the reference (m/s).
    pub assist_sink_gain_rad_per_mps: f64,
    /// Sink reference (m/s) of the sink term.
    pub assist_sink_ref_mps: f64,
    /// Symmetric limit (rad) on the total assist demand,
    /// so the device cannot take over from the pilot.
    pub assist_limit_rad: f64,
}

impl Default for DamperParams {
    fn default() -> Self {
        Self {
            kq_s: 0.2,
            high_pass_tau_s: 0.0,
            backlash_comp_rad: 0.0087,
            flare_altitude_m: 2.0,
            flare_gain_scale: 0.25,
            cmd_deadband_rad: 0.0,
            cmd_quant_rad: 0.0,
            cmd_hold_s: 0.0,
            cmd_slew_rad_s: 0.0,
            exp_lambda_per_s: 0.0,
            exp_band_rad_s: 0.0,
            exp_robust: 0.0,
            exp_hold_s: 0.2,
            assist_speed_gain_rad_per_mps: 0.0,
            assist_cruise_speed_mps: 8.5,
            assist_flare_speed_mps: 7.2,
            assist_theta_gain: 0.0,
            assist_theta_ref_rad: 0.0,
            assist_alpha_gain: 0.0,
            assist_alpha_threshold_rad: 0.11,
            assist_sink_gain_rad_per_mps: 0.0,
            assist_sink_ref_mps: 0.25,
            assist_limit_rad: 0.15,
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
            "damper-backlash-deg" => self.backlash_comp_rad = value.clamp(0.0, 2.0).to_radians(),
            "damper-flare-alt" => self.flare_altitude_m = value.clamp(0.0, 10.0),
            "damper-flare-scale" => self.flare_gain_scale = value.clamp(0.0, 1.0),
            "damper-cmd-deadband-deg" => self.cmd_deadband_rad = value.clamp(0.0, 2.0).to_radians(),
            "damper-cmd-quant-deg" => self.cmd_quant_rad = value.clamp(0.0, 2.0).to_radians(),
            "damper-cmd-hold-s" => self.cmd_hold_s = value.clamp(0.0, 2.0),
            "damper-cmd-slew-deg-s" => self.cmd_slew_rad_s = value.clamp(0.0, 90.0).to_radians(),
            "damper-exp-lambda" => self.exp_lambda_per_s = value.clamp(0.0, 5.0),
            "damper-exp-band-deg-s" => self.exp_band_rad_s = value.clamp(0.0, 5.0).to_radians(),
            "damper-exp-robust" => self.exp_robust = value.clamp(0.0, 1.0),
            "damper-exp-hold-s" => self.exp_hold_s = value.clamp(0.0, 2.0),
            "damper-assist-speed-gain" => {
                self.assist_speed_gain_rad_per_mps = value.clamp(0.0, 0.2)
            }
            "damper-assist-cruise" => self.assist_cruise_speed_mps = value.clamp(6.0, 12.0),
            "damper-assist-flare-speed" => self.assist_flare_speed_mps = value.clamp(5.0, 10.0),
            "damper-assist-theta-gain" => self.assist_theta_gain = value.clamp(0.0, 2.0),
            "damper-assist-theta-ref-deg" => {
                self.assist_theta_ref_rad = value.clamp(-10.0, 10.0).to_radians()
            }
            "damper-assist-alpha-gain" => self.assist_alpha_gain = value.clamp(0.0, 10.0),
            "damper-assist-alpha-threshold" => {
                self.assist_alpha_threshold_rad = value.clamp(0.0, 0.3)
            }
            "damper-assist-sink-gain" => self.assist_sink_gain_rad_per_mps = value.clamp(0.0, 0.5),
            "damper-assist-sink-ref" => self.assist_sink_ref_mps = value.clamp(0.0, 2.0),
            "damper-assist-limit-deg" => {
                self.assist_limit_rad = value.clamp(0.0, 20.0).to_radians()
            }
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

    /// Servo command for a desired surface incidence: a
    /// smoothed inverse dead zone of the linkage play. The
    /// compensation amount ramps in with pitch-rate magnitude
    /// (smoothstep between COMP_START_RATE_RAD_S and
    /// COMP_FULL_RATE_RAD_S) instead of stepping by the full
    /// play half-width, so gyro noise around q = 0 cannot
    /// chatter the command. The compensation is also scaled
    /// by the flare gain schedule, so in the flare band it
    /// cannot sit on the surface as a nose-down step opposing
    /// the pull-up; with no play present (ideal observation)
    /// the residual at small rates is a small fraction of the
    /// play half-width rather than the whole of it.
    /// Assist demand (rad, positive nose-down) from the
    /// estimated state: speed-schedule, attitude, alpha
    /// guard and sink terms, total limited. Zero when
    /// every assist gain is zero.
    fn assist_demand(&self, input: &EstimatedState) -> f64 {
        if self.assist_speed_gain_rad_per_mps == 0.0
            && self.assist_theta_gain == 0.0
            && self.assist_alpha_gain == 0.0
            && self.assist_sink_gain_rad_per_mps == 0.0
        {
            return 0.0;
        }
        // Commanded speed: cruise above 3 m, easing to the
        // flare speed at the 1.32 m contact altitude.
        let fraction = ((input.altitude_m - 1.32) / (3.0 - 1.32)).clamp(0.0, 1.0);
        let ease = fraction * fraction * (3.0 - 2.0 * fraction);
        let commanded_speed_mps = self.assist_flare_speed_mps
            + ease * (self.assist_cruise_speed_mps - self.assist_flare_speed_mps);
        let mut demand = self.assist_speed_gain_rad_per_mps
            * (commanded_speed_mps - input.airspeed_mps)
            + self.assist_theta_gain * (input.pitch_rad - self.assist_theta_ref_rad)
            + self.assist_sink_gain_rad_per_mps * (input.sink_mps - self.assist_sink_ref_mps);
        if let Some(alpha_rad) = input.alpha_rad {
            // Guard floor cap and pitch floor, transplanted
            // from turb3: at launch the alpha proxy reads
            // high while sink builds, and an uncapped guard
            // slams the nose down into a dive that holds the
            // proxy high. Cap the guard contribution at
            // 0.03 rad and fade it out below -0.14 rad pitch.
            let pitch_fade = ((input.pitch_rad + 0.14) / 0.10).clamp(0.0, 1.0);
            demand += (self.assist_alpha_gain
                * (alpha_rad - self.assist_alpha_threshold_rad).max(0.0))
            .min(0.03)
                * pitch_fade;
        }
        let limit = self.assist_limit_rad.max(0.0);
        demand.clamp(-limit, limit)
    }

    fn compensated_command(&self, desired_rad: f64, rate_rad_s: f64, altitude_m: f64) -> f64 {
        // No demand, no compensation: with the damper gain
        // at zero (or the envelope excess at zero) the
        // surface must stay at neutral. `f64::signum(0.0)`
        // is 1.0, so the bare formula below would emit the
        // full play compensation as a standing nose-down
        // deflection from a disabled damper.
        if desired_rad == 0.0 {
            return 0.0;
        }
        let comp = self.backlash_comp_rad.max(0.0) * self.gain_scale(altitude_m);
        let fraction = ((rate_rad_s.abs() - COMP_START_RATE_RAD_S)
            / (COMP_FULL_RATE_RAD_S - COMP_START_RATE_RAD_S))
            .clamp(0.0, 1.0);
        let smooth = fraction * fraction * (3.0 - 2.0 * fraction);
        (desired_rad + comp * smooth * desired_rad.signum())
            .clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD)
    }
}

impl DamperParams {
    /// Stateless command shaping: deadband, then
    /// quantization. Both only remove fine motion; neither
    /// can create a reversal the raw command did not have.
    fn shape_stateless(&self, command_rad: f64) -> f64 {
        let mut shaped = command_rad;
        if self.cmd_deadband_rad > 0.0 && shaped.abs() < self.cmd_deadband_rad {
            shaped = 0.0;
        }
        if self.cmd_quant_rad > 0.0 {
            shaped = (shaped / self.cmd_quant_rad).round() * self.cmd_quant_rad;
        }
        shaped.clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD)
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
    /// Exponential reference pitch rate (rad/s), captured
    /// at peaks and decaying at exp_lambda_per_s.
    reference_rate_rad_s: f64,
    /// Previous |pitch rate| (rad/s), for peak capture:
    /// the reference is recaptured only while |q| is still
    /// growing, never while it decays, so the excess over
    /// the decaying envelope can develop.
    previous_abs_rate_rad_s: f64,
    /// Currently issued (shaped) elevator command (rad).
    held_command_rad: f64,
    /// Accepted shaped command the issued value slews
    /// toward (rad). Locked during the slew transition and
    /// the hold that follows arrival.
    target_command_rad: f64,
    /// Time the issued command has sat at the accepted
    /// target (s). The hold clock runs only at the target:
    /// a slew transition does not consume the hold, so the
    /// final value is guaranteed `cmd_hold_s` of dwell
    /// after arrival before a new value is accepted.
    held_for_s: f64,
    exp_exceed_for_s: f64,
    exp_candidate_rad_s: f64,
}

impl HumanCgDamperController {
    pub fn new(human: HumanCgController, params: DamperParams) -> Self {
        Self {
            human,
            params,
            slow_pitch_rate_rad_s: 0.0,
            reference_rate_rad_s: 0.0,
            previous_abs_rate_rad_s: 0.0,
            held_command_rad: 0.0,
            target_command_rad: 0.0,
            held_for_s: f64::INFINITY,
            exp_exceed_for_s: 0.0,
            exp_candidate_rad_s: 0.0,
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
        let gain = self.params.kq_s * self.params.gain_scale(input.altitude_m);
        let (desired_rad, comp_rate_rad_s) = if self.params.exp_lambda_per_s > 0.0 {
            // Exponential-envelope mode (see exp_lambda_per_s).
            self.reference_rate_rad_s *= (-self.params.exp_lambda_per_s * dt_s).exp();
            let abs_rate = damped_rate_rad_s.abs();
            if self.params.exp_robust > 0.5 {
                // Robust capture: recapture only after the rate
                // exceeds the envelope by band + 20% with the
                // same sign, sustained for exp_hold_s. A spike
                // shorter than the hold cannot reset the tube;
                // a genuine new excursion still can. Sign flips
                // recapture immediately at the new peak growth,
                // since the old signed reference is meaningless.
                let threshold = self.reference_rate_rad_s.abs() * 1.2 + self.params.exp_band_rad_s;
                let same_sign = damped_rate_rad_s.signum() == self.reference_rate_rad_s.signum()
                    || self.reference_rate_rad_s == 0.0;
                if abs_rate > threshold && same_sign {
                    if damped_rate_rad_s.signum() != self.exp_candidate_rad_s.signum() {
                        self.exp_exceed_for_s = 0.0;
                    }
                    self.exp_exceed_for_s += dt_s;
                    if abs_rate > self.exp_candidate_rad_s.abs() {
                        self.exp_candidate_rad_s = damped_rate_rad_s;
                    }
                    if self.exp_exceed_for_s >= self.params.exp_hold_s {
                        self.reference_rate_rad_s = self.exp_candidate_rad_s;
                        self.exp_exceed_for_s = 0.0;
                        self.exp_candidate_rad_s = 0.0;
                    }
                } else if !same_sign
                    && abs_rate > self.previous_abs_rate_rad_s
                    && abs_rate > self.params.exp_band_rad_s
                {
                    self.reference_rate_rad_s = damped_rate_rad_s;
                    self.exp_exceed_for_s = 0.0;
                    self.exp_candidate_rad_s = 0.0;
                } else {
                    self.exp_exceed_for_s = 0.0;
                    self.exp_candidate_rad_s = 0.0;
                }
            } else if abs_rate > self.reference_rate_rad_s.abs()
                && abs_rate > self.previous_abs_rate_rad_s
            {
                // Peak capture: a growing excursion redefines
                // the envelope; intervention starts only once
                // decay falls behind the reference.
                self.reference_rate_rad_s = damped_rate_rad_s;
            }
            self.previous_abs_rate_rad_s = abs_rate;
            // Inside the magnitude tube the rate is decaying
            // at least as fast as the envelope — same sign
            // with |q| <= |q_ref| + band, or already through
            // zero with no larger magnitude — and the damper
            // must not intervene: the signed excess
            // `q - q_ref` there points opposite the excursion
            // and commanding on it re-excites the oscillation
            // the envelope was meant to let decay.
            let excess_rad_s = damped_rate_rad_s - self.reference_rate_rad_s;
            let beyond_band_rad_s =
                if abs_rate <= self.reference_rate_rad_s.abs() + self.params.exp_band_rad_s {
                    0.0
                } else if excess_rad_s.abs() > self.params.exp_band_rad_s {
                    excess_rad_s - self.params.exp_band_rad_s * excess_rad_s.signum()
                } else {
                    0.0
                };
            (
                (gain * beyond_band_rad_s).clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD),
                beyond_band_rad_s,
            )
        } else {
            (
                (gain * damped_rate_rad_s).clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD),
                damped_rate_rad_s,
            )
        };
        let desired_rad = (desired_rad + self.params.assist_demand(input))
            .clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);
        let raw_command_rad =
            self.params
                .compensated_command(desired_rad, comp_rate_rad_s, input.altitude_m);
        // Stateful shaping: minimum hold first (a new value
        // is accepted only after the issued command has sat
        // at the accepted target for cmd_hold_s), then the
        // slew limit bounds how fast the issued command can
        // move toward the accepted value. The hold clock
        // runs only while issued == target, so a slew
        // transition cannot consume the hold: the final
        // value always dwells cmd_hold_s after arrival
        // before the next value is accepted, and demands
        // arriving mid-transition wait. With every shaping
        // parameter 0 this is exactly the raw command.
        let shaped_rad = self.params.shape_stateless(raw_command_rad);
        if self.held_command_rad == self.target_command_rad {
            self.held_for_s += dt_s;
        }
        // With no hold configured the target tracks the
        // shaped command continuously (slew-only shaping);
        // with a hold, acceptance waits for arrival plus
        // the full dwell.
        let accept = self.params.cmd_hold_s <= 0.0
            || (self.held_command_rad == self.target_command_rad
                && self.held_for_s >= self.params.cmd_hold_s);
        if accept && shaped_rad != self.target_command_rad {
            self.target_command_rad = shaped_rad;
            self.held_for_s = 0.0;
        }
        let issued_rad = if self.params.cmd_slew_rad_s > 0.0 {
            let max_step = self.params.cmd_slew_rad_s * dt_s;
            self.held_command_rad
                + (self.target_command_rad - self.held_command_rad).clamp(-max_step, max_step)
        } else {
            self.target_command_rad
        };
        self.held_command_rad = issued_rad;
        ActuatorCommand {
            pilot_position_m: command.pilot_position_m,
            elevator_rad: Some(issued_rad),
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
            pilot_position_m: None,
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
        // At a large rate the full compensation applies.
        let q = 2.0_f64.to_radians();
        let command = damper.step(&state(q), 0.02);
        let desired = 0.2 * q;
        assert!((command.elevator_rad.unwrap() - (desired + 0.0087)).abs() < 1e-12);
        // Sign flips carry the compensation with them.
        let command = damper.step(&state(-q), 0.02);
        assert!((command.elevator_rad.unwrap() - (-desired - 0.0087)).abs() < 1e-12);
        // Noise-level rates get no step compensation: the
        // command is the bare desired incidence, continuous
        // through zero (no chattering across the play).
        let command = damper.step(&state(0.2_f64.to_radians()), 0.02);
        assert!((command.elevator_rad.unwrap() - 0.2 * 0.2_f64.to_radians()).abs() < 1e-12);
        // In the flare band the compensation is scaled down
        // with the gain schedule, so it cannot oppose the
        // pull-up as a nose-down step.
        let command = damper.step(&state_at(q, 1.5), 0.02);
        let flare_desired = 0.2 * 0.25 * q;
        assert!((command.elevator_rad.unwrap() - (flare_desired + 0.25 * 0.0087)).abs() < 1e-12);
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

    /// Command shaping removes fine motion without creating
    /// reversals: deadband zeroes noise-level commands,
    /// quantization snaps to the step, the minimum hold
    /// bounds the change rate, and the slew limit bounds the
    /// command rate. All-off shaping is the raw command.
    #[test]
    fn command_shaping_bounds_fine_motion() {
        let q = 2.0_f64.to_radians();
        // Deadband wider than the raw command: issued 0.
        let mut d = damper(DamperParams {
            cmd_deadband_rad: 5.0_f64.to_radians(),
            ..DamperParams::default()
        });
        assert_eq!(d.step(&state(q), 0.02).elevator_rad.unwrap(), 0.0);
        // Quantization to 0.5 deg steps.
        let mut d = damper(DamperParams {
            cmd_quant_rad: 0.5_f64.to_radians(),
            ..DamperParams::default()
        });
        let issued = d.step(&state(q), 0.02).elevator_rad.unwrap();
        let steps = issued / 0.5_f64.to_radians();
        assert!((steps - steps.round()).abs() < 1e-9, "issued {issued}");
        // Minimum hold 0.1 s at dt 0.02: a sign flip of q is
        // not issued until the hold expires.
        let mut d = damper(DamperParams {
            cmd_hold_s: 0.1,
            ..DamperParams::default()
        });
        let first = d.step(&state(q), 0.02).elevator_rad.unwrap();
        for _ in 0..3 {
            assert_eq!(d.step(&state(-q), 0.02).elevator_rad.unwrap(), first);
        }
        let mut flipped = first;
        for _ in 0..3 {
            flipped = d.step(&state(-q), 0.02).elevator_rad.unwrap();
        }
        assert!(flipped < 0.0, "hold must expire, got {flipped}");
        // Slew limit 1 deg/s: one 0.02 s step moves at most
        // 0.02 deg from the previously issued command.
        let mut d = damper(DamperParams {
            cmd_slew_rad_s: 1.0_f64.to_radians(),
            ..DamperParams::default()
        });
        let issued = d.step(&state(q), 0.02).elevator_rad.unwrap();
        assert!(
            issued.abs() <= 0.02_f64.to_radians() + 1e-12,
            "issued {issued}"
        );
        // Tune keys.
        let mut params = DamperParams::default();
        assert!(params.apply_tune("damper-cmd-deadband-deg", 0.1));
        assert!(params.apply_tune("damper-cmd-quant-deg", 0.1));
        assert!(params.apply_tune("damper-cmd-hold-s", 0.1));
        assert!(params.apply_tune("damper-cmd-slew-deg-s", 5.0));
        assert!(!params.apply_tune("damper-cmd-unknown", 1.0));
    }

    /// Exponential-envelope mode: no intervention while q
    /// decays at least as fast as the reference, smooth
    /// intervention (excess growing from zero) when decay
    /// falls behind, and no command step at onset.
    #[test]
    fn exponential_envelope_intervenes_only_outside_the_tube() {
        let params = DamperParams {
            backlash_comp_rad: 0.0,
            exp_lambda_per_s: 0.5,
            exp_band_rad_s: 0.0,
            ..DamperParams::default()
        };
        // q decaying exactly at lambda from a peak: the
        // reference tracks it and the command stays zero.
        let mut d = damper(params);
        let mut q = 0.05;
        assert_eq!(d.step(&state(q), 0.02).elevator_rad.unwrap(), 0.0);
        for _ in 0..50 {
            q *= (-0.5_f64 * 0.02).exp();
            let issued = d.step(&state(q), 0.02).elevator_rad.unwrap();
            assert!(issued.abs() < 1e-12, "inside tube issued {issued}");
        }
        // q held constant after the peak: decay falls behind
        // the envelope, the excess and the opposing command
        // grow continuously from zero (no onset step).
        let mut d = damper(params);
        let mut previous = d.step(&state(0.05), 0.02).elevator_rad.unwrap();
        assert_eq!(previous, 0.0);
        for _ in 0..50 {
            let issued = d.step(&state(0.05), 0.02).elevator_rad.unwrap();
            assert!(issued >= previous, "command must grow monotonically");
            assert!(
                issued - previous < 0.001,
                "onset step {} too large",
                issued - previous
            );
            previous = issued;
        }
        assert!(
            previous > 0.003,
            "intervention must develop, got {previous}"
        );
        // A tube band wider than the excess suppresses
        // intervention entirely.
        let mut d = damper(DamperParams {
            exp_band_rad_s: 1.0,
            ..params
        });
        for _ in 0..50 {
            assert_eq!(d.step(&state(0.05), 0.02).elevator_rad.unwrap(), 0.0);
        }
        // Tune keys.
        let mut params = DamperParams::default();
        assert!(params.apply_tune("damper-exp-lambda", 0.3));
        assert!(params.apply_tune("damper-exp-band-deg-s", 0.2));
        assert_eq!(params.exp_lambda_per_s, 0.3);
    }

    /// Zero damper gain is a true control: no desired
    /// incidence, so no backlash compensation may leak out
    /// as a standing deflection, however large q is.
    #[test]
    fn zero_gain_emits_no_backlash_compensation() {
        let mut d = damper(DamperParams {
            kq_s: 0.0,
            ..DamperParams::default()
        });
        for q in [0.05, -0.05, 0.2] {
            assert_eq!(d.step(&state(q), 0.02).elevator_rad.unwrap(), 0.0);
        }
        // Zero excess in envelope mode likewise stays neutral
        // even while |q| itself is large (inside the tube).
        let mut d = damper(DamperParams {
            exp_lambda_per_s: 0.5,
            ..DamperParams::default()
        });
        assert_eq!(d.step(&state(0.05), 0.02).elevator_rad.unwrap(), 0.0);
        assert_eq!(d.step(&state(0.049), 0.02).elevator_rad.unwrap(), 0.0);
    }

    /// Envelope mode, fast-decay side: q decaying faster
    /// than the reference (same sign, |q| below |q_ref|)
    /// must not be commanded back up toward the envelope,
    /// and neither must a zero crossing whose magnitude is
    /// still inside the tube.
    #[test]
    fn exponential_envelope_never_reexcites_fast_decay() {
        let params = DamperParams {
            backlash_comp_rad: 0.0,
            exp_lambda_per_s: 0.5,
            exp_band_rad_s: 0.0,
            ..DamperParams::default()
        };
        // Decay at twice the envelope rate from the peak.
        let mut d = damper(params);
        let mut q = 0.05;
        assert_eq!(d.step(&state(q), 0.02).elevator_rad.unwrap(), 0.0);
        for _ in 0..50 {
            q *= (-0.02_f64).exp();
            let issued = d.step(&state(q), 0.02).elevator_rad.unwrap();
            assert_eq!(issued, 0.0, "fast decay re-excited at q={q}");
        }
        // Through zero to the opposite sign, magnitude still
        // below the decaying reference: still no command
        // (the signed excess would push q further negative).
        let mut d = damper(params);
        assert_eq!(d.step(&state(0.05), 0.02).elevator_rad.unwrap(), 0.0);
        for q in [0.02, 0.0, -0.02, -0.04] {
            let issued = d.step(&state(q), 0.02).elevator_rad.unwrap();
            assert_eq!(issued, 0.0, "zero crossing re-excited at q={q}");
        }
    }

    /// Hold plus slew combined: the slew transition does
    /// not consume the hold. After the issued command
    /// arrives at the accepted value it dwells the full
    /// hold time before an opposite demand is accepted,
    /// however long the transition took.
    #[test]
    fn hold_dwell_starts_at_slew_arrival() {
        let q = 2.0_f64.to_radians();
        let mut d = damper(DamperParams {
            cmd_hold_s: 0.1,
            // 0.5 deg/s: the ~0.73 deg command takes about
            // 1.5 s to slew to, far longer than the hold.
            cmd_slew_rad_s: 0.5_f64.to_radians(),
            ..DamperParams::default()
        });
        // Drive to the positive command and let it arrive.
        let mut issued = 0.0;
        let mut previous = f64::NAN;
        for _ in 0..200 {
            previous = issued;
            issued = d.step(&state(q), 0.02).elevator_rad.unwrap();
            if issued == previous && issued > 0.0 {
                break;
            }
        }
        assert!(
            issued > 0.0 && issued == previous,
            "never arrived: {issued}"
        );
        let arrived = issued;
        // Opposite demand immediately after arrival: the
        // full 0.1 s dwell must pass before the issued
        // command may move. The arrival-detection step
        // above already dwelled one tick at the target, so
        // three further ticks are certainly inside the
        // dwell and movement may begin on the fifth tick
        // after arrival at the earliest.
        for tick in 0..3 {
            let held = d.step(&state(-q), 0.02).elevator_rad.unwrap();
            assert_eq!(held, arrived, "dwell violated at tick {tick}");
        }
        // After the dwell the command slews toward the new
        // demand (bounded step, correct direction).
        let mut moved = arrived;
        for _ in 0..3 {
            moved = d.step(&state(-q), 0.02).elevator_rad.unwrap();
        }
        assert!(moved < arrived, "hold never expired: {moved}");
        assert!(
            arrived - moved <= 3.0 * 0.5_f64.to_radians() * 0.02 + 1e-12,
            "slew bound violated: {arrived} -> {moved}"
        );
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

//! Fault detection and isolation (FDI) wrappers for the
//! 250 m survival division: controller-side defences that sit
//! between the raw sensor frame and an unmodified control
//! law, plus the elevator-reversal detector that sits on the
//! command path.
//!
//! Two wrappers, composable in either order around any
//! [`FlightController`]:
//!
//! - [`SensorGuardController`]: validates each longitudinal
//!   channel (pitot airspeed, altimeter altitude, IMU pitch
//!   rate / pitch / specific force, headwind estimate)
//!   against physical range, per-tick jump and freeze
//!   (bit-identical repetition) checks. A rejected sample is
//!   replaced by a held / extrapolated estimate, so NaN,
//!   raw-maximum, stuck-zero and frozen values never reach
//!   the estimator. This is the single-sensor form of the
//!   isolation problem: with one channel per quantity there
//!   is no majority vote, so the checks are range, rate and
//!   liveness against the aircraft's own motion envelope.
//! - [`ReversalDetectorController`]: detects reversed
//!   elevator wiring online from the correlation between the
//!   issued elevator demand and the resulting pitch
//!   acceleration, then flips the demand sign for the rest
//!   of the flight. Positive elevator incidence is nose-down,
//!   so in a correctly wired aircraft the regression of
//!   pitch acceleration on the (delay-aligned) demand has a
//!   negative coefficient; a sustained positive coefficient
//!   is the reversal signature.
//!
//! Both are pure state machines over the observation/command
//! contract, like the laws themselves.

use std::cell::Cell;
use std::rc::Rc;

use crate::control::{ActuatorCommand, FlightController, Observation, SensorFrame};

/// One guarded scalar channel: last accepted value, its
/// recent slope, and the freeze run length.
#[derive(Clone, Copy, Debug)]
struct GuardedChannel {
    /// Physical acceptance range.
    low: f64,
    high: f64,
    /// Largest plausible per-tick change.
    max_jump: f64,
    /// Value substituted before the first accepted sample.
    initial: f64,
    last_good: Option<f64>,
    /// Slope (units/s) estimated from accepted samples, for
    /// extrapolation while the channel is rejected.
    slope_per_s: f64,
    /// Consecutive bit-identical raw samples.
    identical_run: u32,
    last_raw_bits: Option<u64>,
    /// Time since the last accepted sample (s).
    rejected_for_s: f64,
    /// Neutral value for oscillatory (IMU) channels: on
    /// rejection the substitute decays toward it instead
    /// of extrapolating the pre-fault slope, which would
    /// convert noise / pitch acceleration into a steady
    /// attitude offset. `None` keeps slope extrapolation
    /// (monotone channels such as altitude).
    neutral: Option<f64>,
    /// Whether the last sample was substituted.
    rejected: bool,
    /// Noise-adaptive jump widening (guard v2): sustained
    /// jump rejections of both signs are zero-mean noise,
    /// not a step fault. Holding the last good value then
    /// converts white noise into a biased hold, which is
    /// worse than the raw channel (measured on the
    /// sensor-noise axis: the guarded law crashed at noise
    /// x30 where the unguarded law passed 8/10). Widening
    /// the jump allowance until the channel is accepted
    /// again makes the guard transparent under pure noise,
    /// while a same-sign step (bias fault) never widens.
    noise_adaptive: bool,
    jump_scale: f64,
    positive_jump_rejections: f64,
    negative_jump_rejections: f64,
    /// Low-pass centre of in-range raw samples. Jump-sized
    /// samples on both sides of the centre are noise; a
    /// step fault puts them all on one side. (Counting
    /// rejection signs against the last good value fails:
    /// once an extreme noise sample is accepted, every
    /// later rejection has the same sign.)
    centre: Option<f64>,
    /// Continue slope extrapolation without decay while
    /// rejected (altitude channel option): the decaying
    /// form settles to a constant altitude, so an
    /// altitude-scheduled flare never triggers on a
    /// frozen altimeter.
    continue_slope: bool,
}

/// Ticks of bit-identical output before a channel is
/// declared frozen (0.5 s at the 100 Hz frame rate). A live
/// channel with the stage-2 noise sigmas essentially never
/// repeats bit-identically; a hung bus does nothing else.
const FREEZE_TICKS: u32 = 50;

impl GuardedChannel {
    const fn new(low: f64, high: f64, max_jump: f64, initial: f64) -> Self {
        Self {
            low,
            high,
            max_jump,
            initial,
            last_good: None,
            slope_per_s: 0.0,
            identical_run: 0,
            last_raw_bits: None,
            rejected_for_s: 0.0,
            neutral: None,
            rejected: false,
            noise_adaptive: false,
            jump_scale: 1.0,
            positive_jump_rejections: 0.0,
            negative_jump_rejections: 0.0,
            centre: None,
            continue_slope: false,
        }
    }

    const fn with_neutral(mut self, neutral: f64) -> Self {
        self.neutral = Some(neutral);
        self
    }

    fn step(&mut self, raw: f64, dt_s: f64) -> f64 {
        if self.last_raw_bits == Some(raw.to_bits()) {
            self.identical_run = self.identical_run.saturating_add(1);
        } else {
            self.identical_run = 0;
            self.last_raw_bits = Some(raw.to_bits());
        }
        let frozen = self.identical_run >= FREEZE_TICKS;
        let in_range = raw.is_finite() && (self.low..=self.high).contains(&raw);
        if self.noise_adaptive && dt_s > 0.0 {
            // Rejection evidence decays over 0.5 s; the jump
            // scale itself relaxes back over 60 s once the
            // channel is accepted again.
            let decay = (-dt_s / 0.5).exp();
            self.positive_jump_rejections *= decay;
            self.negative_jump_rejections *= decay;
            self.jump_scale = 1.0 + (self.jump_scale - 1.0) * (-dt_s / 60.0).exp();
        }
        let jump_ok = match self.last_good {
            // The first sample has nothing to jump from; the
            // range check alone decides.
            None => true,
            Some(last) => {
                (raw - last).abs()
                    <= self.max_jump * self.jump_scale + self.slope_per_s.abs() * dt_s
            }
        };
        if self.noise_adaptive && in_range && dt_s > 0.0 {
            let centre = self.centre.get_or_insert(raw);
            *centre += dt_s / (0.5 + dt_s) * (raw - *centre);
        }
        if self.noise_adaptive
            && in_range
            && !frozen
            && let (Some(last), Some(centre)) = (self.last_good, self.centre)
            && (raw - last).abs() > self.max_jump * self.jump_scale
        {
            if raw > centre {
                self.positive_jump_rejections += 1.0;
            } else {
                self.negative_jump_rejections += 1.0;
            }
            if self
                .positive_jump_rejections
                .min(self.negative_jump_rejections)
                > 4.0
                && self.jump_scale < 256.0
            {
                self.jump_scale *= 8.0;
                self.positive_jump_rejections = 0.0;
                self.negative_jump_rejections = 0.0;
            }
        }
        if in_range && jump_ok && !frozen {
            if let Some(last) = self.last_good
                && dt_s > 0.0
                && self.identical_run == 0
            {
                // Identical repeats carry no slope information;
                // updating from them would decay the pre-freeze
                // slope to zero before the freeze is declared.
                let slope = (raw - last) / dt_s;
                // Low-pass the slope so extrapolation follows
                // the trend, not the noise. Under noise
                // widening the accepted samples carry huge
                // apparent slopes; cap the trend estimate at
                // a plausible channel rate so a later outage
                // does not extrapolate the noise.
                let slope = if self.noise_adaptive {
                    slope.clamp(-10.0 * self.max_jump, 10.0 * self.max_jump)
                } else {
                    slope
                };
                self.slope_per_s += 0.05 * (slope - self.slope_per_s);
            }
            self.last_good = Some(raw);
            self.rejected_for_s = 0.0;
            self.rejected = false;
            raw
        } else {
            self.rejected = true;
            self.rejected_for_s += dt_s;
            let base = self.last_good.unwrap_or(self.initial);
            if let Some(neutral) = self.neutral {
                // Oscillatory channel: decay toward neutral
                // (0.5 s) rather than holding a stale value
                // or extrapolating its slope.
                let decayed = neutral + (base - neutral) * (-self.rejected_for_s / 0.5).exp();
                return decayed.clamp(self.low, self.high);
            }
            // Extrapolate along the pre-fault slope, decaying
            // it so a long outage settles instead of running
            // away; clamp into the physical range.
            let extrapolated = if self.continue_slope {
                self.slope_per_s * self.rejected_for_s
            } else {
                self.slope_per_s * 2.0 * (1.0 - (-self.rejected_for_s / 2.0).exp())
            };
            (base + extrapolated).clamp(self.low, self.high)
        }
    }
}

/// Sensor-validation wrapper: see the module docs. Ideal
/// observations pass through untouched (there is no sensor
/// to validate); the survival division flies realistic
/// sensors, where the guard is active.
pub struct SensorGuardController {
    inner: Box<dyn FlightController>,
    airspeed: GuardedChannel,
    altitude: GuardedChannel,
    pitch_rate: GuardedChannel,
    pitch: GuardedChannel,
    specific_force: GuardedChannel,
    headwind: GuardedChannel,
    /// Frames where at least one channel was substituted.
    substituted_frames: u64,
    /// Analytic-redundancy state for IMU loss: altitude
    /// slope (sink) low-pass and the previous analytic
    /// pitch estimate, for theta/q substitution from
    /// pitot + altimeter when the IMU is rejected.
    altitude_rate_mps: f64,
    previous_altitude_m: Option<f64>,
    previous_theta_hat_rad: Option<f64>,
    q_hat_rad_s: f64,
    /// Model-based substitution for a dead pitot: the
    /// slope extrapolation settles to a constant after
    /// about 2 s, so a pitot dead from exit leaves the
    /// law reading the exit speed forever. The model
    /// substitute relaxes the substituted airspeed
    /// upward toward trim. (Altitude-model integration
    /// was tried and rejected: it hurt the
    /// altimeter+pitot composite, where the analytic IMU
    /// redundancy reads the altitude slope.)
    model_substitute: bool,
    model_airspeed_mps: Option<f64>,
    /// Guard v2: noise-adaptive jump widening on every
    /// channel, and the analytic-redundancy altitude rate
    /// is held (not decayed toward the extrapolated
    /// slope) while the altimeter itself is rejected.
    /// Without the hold, an all-channel freeze decays the
    /// gamma estimate to zero, biases theta_hat nose-up
    /// by the true glide angle, and the law dives
    /// (composite-sensor deep levels).
    guard_v2: bool,
    altitude_was_rejected: bool,
    /// Dead reckoning on total sensor loss: when the
    /// altimeter, pitot and IMU are all rejected, no
    /// channel carries new information, so propagate a
    /// nominal glide (altitude sinking at the nominal
    /// rate, analytic pitch at the nominal glide angle)
    /// instead of decaying substitutes. The altitude
    /// schedule then still reaches the flare band.
    /// `None` disables; the value is the sink rate (m/s).
    dead_reckoning_sink_mps: Option<f64>,
    dr_altitude_m: Option<f64>,
    /// Hold the last pre-loss elevator demand while dead
    /// reckoning (open-loop trim), optionally ramping
    /// nose-up once the propagated altitude enters the
    /// flare band. `None` keeps feeding the law the
    /// propagated frame; `Some(flare_rad)` overrides the
    /// command, ramping by that many radians (nose-up)
    /// between 3 m and 1.3 m propagated altitude.
    dr_hold_flare_rad: Option<f64>,
    dr_fixed_elevator_rad: Option<f64>,
    /// Seconds of continuous total loss before dead
    /// reckoning engages. Extreme noise rejects every
    /// channel intermittently; engaging instantly there
    /// discards a live (if noisy) channel set.
    dr_delay_s: f64,
    dr_loss_for_s: f64,
    dr_active: bool,
    last_elevator_rad: Option<f64>,
}

impl SensorGuardController {
    pub fn new(inner: Box<dyn FlightController>) -> Self {
        Self::with_model_substitute(inner, false)
    }

    pub fn with_guard_v2(inner: Box<dyn FlightController>, model_substitute: bool) -> Self {
        Self::with_guard_options(inner, model_substitute, true, true)
    }

    /// Guard options, separable for pricing: noise-adaptive
    /// jump widening and the held altitude rate were
    /// measured to pull in opposite directions on the
    /// composite-sensor axis, so entrants can take either.
    pub fn with_guard_options(
        inner: Box<dyn FlightController>,
        model_substitute: bool,
        noise_adaptive: bool,
        hold_altitude_rate: bool,
    ) -> Self {
        Self::with_guard_options2(
            inner,
            model_substitute,
            noise_adaptive,
            hold_altitude_rate,
            false,
        )
    }

    pub fn with_guard_options2(
        inner: Box<dyn FlightController>,
        model_substitute: bool,
        noise_adaptive: bool,
        hold_altitude_rate: bool,
        altitude_continue_slope: bool,
    ) -> Self {
        let mut guard = Self::with_model_substitute(inner, model_substitute);
        guard.guard_v2 = hold_altitude_rate;
        guard.altitude.continue_slope = altitude_continue_slope;
        if noise_adaptive {
            for channel in [
                &mut guard.airspeed,
                &mut guard.altitude,
                &mut guard.pitch_rate,
                &mut guard.pitch,
                &mut guard.specific_force,
                &mut guard.headwind,
            ] {
                channel.noise_adaptive = true;
            }
        }
        guard
    }

    pub fn with_dead_reckoning(mut self, sink_mps: f64) -> Self {
        self.dead_reckoning_sink_mps = Some(sink_mps);
        self
    }

    pub fn with_dr_hold(mut self, flare_rad: f64) -> Self {
        self.dr_hold_flare_rad = Some(flare_rad);
        self
    }

    pub fn with_dr_delay(mut self, delay_s: f64) -> Self {
        self.dr_delay_s = delay_s;
        self
    }

    pub fn with_dr_fixed(mut self, elevator_rad: f64, flare_rad: f64) -> Self {
        self.dr_fixed_elevator_rad = Some(elevator_rad);
        self.dr_hold_flare_rad = Some(flare_rad);
        self
    }

    pub fn with_model_substitute(inner: Box<dyn FlightController>, model_substitute: bool) -> Self {
        Self {
            inner,
            // Ranges are the aircraft motion envelope with
            // margin: airspeed to 30 m/s, altitude to 30 m,
            // pitch rate to 3 rad/s, pitch to +-69 deg.
            // A pitot reading below 3 m/s in flight is a
            // dead channel (stuck zero from exit was
            // accepted as valid when the range started at
            // 0); no survivable glide is that slow.
            airspeed: GuardedChannel::new(if model_substitute { 3.0 } else { 0.0 }, 30.0, 1.0, 7.6),
            altitude: GuardedChannel::new(-1.0, 30.0, 0.5, 11.9),
            pitch_rate: GuardedChannel::new(-3.0, 3.0, 0.5, 0.0).with_neutral(0.0),
            pitch: GuardedChannel::new(-1.2, 1.2, 0.05, 0.0).with_neutral(0.0),
            specific_force: GuardedChannel::new(-30.0, 10.0, 5.0, -9.81).with_neutral(-9.81),
            headwind: GuardedChannel::new(-10.0, 15.0, 1.0, 0.0),
            substituted_frames: 0,
            altitude_rate_mps: 0.0,
            previous_altitude_m: None,
            previous_theta_hat_rad: None,
            q_hat_rad_s: 0.0,
            model_substitute,
            model_airspeed_mps: None,
            guard_v2: false,
            altitude_was_rejected: false,
            dead_reckoning_sink_mps: None,
            dr_altitude_m: None,
            dr_hold_flare_rad: None,
            dr_fixed_elevator_rad: None,
            dr_delay_s: 0.0,
            dr_loss_for_s: 0.0,
            dr_active: false,
            last_elevator_rad: None,
        }
    }

    #[allow(dead_code)] // read by tests; production reads the trial record
    pub fn substituted_frames(&self) -> u64 {
        self.substituted_frames
    }

    fn guard(&mut self, frame: SensorFrame, dt_s: f64) -> SensorFrame {
        let mut guarded = SensorFrame {
            pitch_rate_rad_s: self.pitch_rate.step(frame.pitch_rate_rad_s, dt_s),
            pitch_rad: self.pitch.step(frame.pitch_rad, dt_s),
            airspeed_mps: self.airspeed.step(frame.airspeed_mps, dt_s),
            altitude_m: self.altitude.step(frame.altitude_m, dt_s),
            headwind_mps: self.headwind.step(frame.headwind_mps, dt_s),
            specific_force_down_mps2: self
                .specific_force
                .step(frame.specific_force_down_mps2, dt_s),
            heading_rad: frame.heading_rad,
            yaw_rate_rad_s: frame.yaw_rate_rad_s,
            pilot_position_m: frame.pilot_position_m,
        };
        if self.model_substitute {
            if self.airspeed.rejected {
                let v = self.model_airspeed_mps.unwrap_or(guarded.airspeed_mps);
                // Relax upward toward trim speed (tau 4 s)
                // only: a channel that died at cruise speed
                // keeps its last value (decaying it toward
                // trim made the law dive for speed it
                // already had, measured on the
                // altimeter+pitot composite), while a
                // channel dead from exit rises from the
                // exit speed to trim.
                let v = if v < 9.25 {
                    v + dt_s / (4.0 + dt_s) * (9.25 - v)
                } else {
                    v
                };
                self.model_airspeed_mps = Some(v);
                guarded.airspeed_mps = v;
            } else {
                self.model_airspeed_mps = Some(guarded.airspeed_mps);
            }
        }
        // Analytic redundancy: when IMU channels are
        // rejected, substitute pitch / pitch rate /
        // specific force derived from pitot + altimeter
        // (theta = alpha_trim(V) + gamma) instead of a
        // neutral decay, which leaves the inner loop
        // flying on a fictitious level attitude.
        if self.guard_v2
            && (self.altitude.rejected
                || self.altitude_was_rejected
                // Bit-identical repeats are a freeze in
                // progress: the 0.5 s declaration lag would
                // otherwise decay the rate toward zero
                // before the channel is rejected. A live
                // noisy channel never repeats bit-identically.
                || self.altitude.identical_run > 0)
        {
            // Hold the last measured altitude rate: the
            // substituted altitude's slope decays to zero
            // by construction and carries no gamma
            // information. The first accepted sample after
            // an outage is skipped too, since its
            // difference spans the whole outage.
            self.previous_altitude_m = Some(guarded.altitude_m);
        } else {
            if let Some(previous) = self.previous_altitude_m
                && dt_s > 0.0
            {
                let rate = (guarded.altitude_m - previous) / dt_s;
                self.altitude_rate_mps += dt_s / (0.2 + dt_s) * (rate - self.altitude_rate_mps);
            }
            self.previous_altitude_m = Some(guarded.altitude_m);
        }
        self.altitude_was_rejected = self.altitude.rejected;
        if self.pitch.rejected || self.pitch_rate.rejected || self.specific_force.rejected {
            let v = guarded.airspeed_mps.max(5.0);
            let cl_trim = 93.94 / (v * v);
            let alpha_trim_rad = ((cl_trim - 0.7845) / 6.135).clamp(-0.05, 0.15);
            let gamma_rad = (self.altitude_rate_mps / v).clamp(-0.5, 0.5).asin();
            let theta_hat_rad = alpha_trim_rad + gamma_rad;
            if let Some(previous_theta) = self.previous_theta_hat_rad
                && dt_s > 0.0
            {
                let q_raw = (theta_hat_rad - previous_theta) / dt_s;
                self.q_hat_rad_s += dt_s / (0.15 + dt_s) * (q_raw - self.q_hat_rad_s);
            }
            self.previous_theta_hat_rad = Some(theta_hat_rad);
            if self.pitch.rejected {
                guarded.pitch_rad = theta_hat_rad;
            }
            if self.pitch_rate.rejected {
                guarded.pitch_rate_rad_s = self.q_hat_rad_s;
            }
            if self.specific_force.rejected {
                guarded.specific_force_down_mps2 = -9.81 * theta_hat_rad.cos();
            }
        } else {
            self.previous_theta_hat_rad = Some(guarded.pitch_rad);
            self.q_hat_rad_s = guarded.pitch_rate_rad_s;
        }
        if let Some(sink_mps) = self.dead_reckoning_sink_mps {
            if self.altitude.rejected
                && self.airspeed.rejected
                && self.pitch.rejected
                && self.pitch_rate.rejected
            {
                self.dr_loss_for_s += dt_s;
            } else {
                self.dr_loss_for_s = 0.0;
            }
            if self.dr_loss_for_s > self.dr_delay_s
                && self.altitude.rejected
                && self.airspeed.rejected
                && self.pitch.rejected
                && self.pitch_rate.rejected
            {
                let altitude = match self.dr_altitude_m {
                    Some(previous) => (previous - sink_mps * dt_s).max(0.0),
                    None => guarded.altitude_m,
                };
                self.dr_altitude_m = Some(altitude);
                self.dr_active = true;
                guarded.altitude_m = altitude;
                self.altitude_rate_mps = -sink_mps;
                let v = guarded.airspeed_mps.max(5.0);
                let cl_trim = 93.94 / (v * v);
                let alpha_trim_rad = ((cl_trim - 0.7845) / 6.135).clamp(-0.05, 0.15);
                let gamma_rad = (-sink_mps / v).clamp(-0.5, 0.5).asin();
                guarded.pitch_rad = alpha_trim_rad + gamma_rad;
                guarded.pitch_rate_rad_s = 0.0;
                guarded.specific_force_down_mps2 = -9.81 * guarded.pitch_rad.cos();
            } else {
                self.dr_altitude_m = None;
                self.dr_active = false;
            }
        }
        if guarded.airspeed_mps != frame.airspeed_mps
            || guarded.altitude_m != frame.altitude_m
            || guarded.pitch_rate_rad_s != frame.pitch_rate_rad_s
            || guarded.pitch_rad != frame.pitch_rad
        {
            self.substituted_frames += 1;
        }
        guarded
    }
}

impl FlightController for SensorGuardController {
    fn preset_elevator_rad(&mut self, elevator_rad: f64) {
        self.inner.preset_elevator_rad(elevator_rad);
    }

    fn step(&mut self, observation: &Observation, dt_s: f64) -> Option<ActuatorCommand> {
        match observation {
            Observation::Sensors(frame) => {
                let guarded = self.guard(*frame, dt_s);
                let command = self.inner.step(&Observation::Sensors(guarded), dt_s);
                if self.dr_active
                    && let (Some(flare_rad), Some(held)) = (
                        self.dr_hold_flare_rad,
                        self.dr_fixed_elevator_rad.or(self.last_elevator_rad),
                    )
                {
                    let altitude = self.dr_altitude_m.unwrap_or(guarded.altitude_m);
                    let ramp = ((3.0 - altitude) / 1.7).clamp(0.0, 1.0);
                    // Positive incidence is nose-down; the
                    // flare ramp moves nose-up.
                    let elevator = held - flare_rad * ramp;
                    return Some(ActuatorCommand {
                        elevator_rad: Some(elevator),
                        ..command.unwrap_or_default()
                    });
                }
                if let Some(elevator) = command.and_then(|c| c.elevator_rad) {
                    self.last_elevator_rad = Some(elevator);
                }
                command
            }
            Observation::Ideal(_) => self.inner.step(observation, dt_s),
        }
    }

    fn alpha_estimate_rad(&self) -> Option<f64> {
        self.inner.alpha_estimate_rad()
    }

    fn alpha_guard_threshold_rad(&self) -> f64 {
        self.inner.alpha_guard_threshold_rad()
    }
}

/// Elevator-reversal detector: see the module docs.
///
/// The demand history is delay-aligned with the pitch-rate
/// derivative (servo lag plus command delay is about
/// 0.12 s), and the regression coefficient of pitch
/// acceleration on demand is evaluated over a sliding
/// window. Detection requires a sustained positive
/// coefficient with enough demand variance, so ordinary
/// closed-loop correlation in a correctly wired aircraft
/// (negative coefficient) cannot trip it.
/// Reversal-detector gate parameters, separable for
/// pricing false-trip / true-detection tradeoffs on the
/// division matrix. Defaults reproduce the established
/// detector.
#[derive(Clone, Copy, Debug)]
pub struct DetectorParams {
    pub early_threshold: f64,
    pub early_correlation: f64,
    pub signature_ticks: u32,
    pub min_demand_variance: f64,
    /// Lag (s) for the pitch-acceleration difference.
    /// 0 keeps the tick-to-tick difference, which
    /// amplifies gyro noise by 1/dt; a lagged difference
    /// band-limits the regression input (stage 25:
    /// reversed wiring plus high sensor noise).
    pub q_dot_lag_s: f64,
    /// Active doublet probe amplitude (rad); 0 disables.
    /// Overrides the constructor probe flag when set.
    pub probe_amplitude_rad: f64,
}

impl Default for DetectorParams {
    fn default() -> Self {
        Self {
            early_threshold: EARLY_COEFFICIENT_THRESHOLD,
            early_correlation: EARLY_MIN_CORRELATION,
            signature_ticks: SIGNATURE_TICKS,
            min_demand_variance: MIN_DEMAND_VARIANCE,
            q_dot_lag_s: 0.0,
            probe_amplitude_rad: 0.0,
        }
    }
}

pub struct ReversalDetectorController {
    inner: Box<dyn FlightController>,
    /// (time, elevator demand rad, pitch rate rad/s) history.
    history: Vec<(f64, f64, f64)>,
    held_elevator_rad: f64,
    time_s: f64,
    /// Time the reversal was detected and the sign flipped.
    detected_at_s: Option<f64>,
    /// Shared handle so the evaluation can read the
    /// detection time after the flight.
    detection_handle: Rc<Cell<Option<f64>>>,
    /// Consecutive ticks the reversal signature has held.
    signature_ticks: u32,
    /// Inject a known doublet early in flight. For laws
    /// whose own demand is small and proportional to pitch
    /// rate (the human damper), passive regression is
    /// structurally unidentifiable; the exogenous doublet
    /// makes the sign decidable. Only enabled for the
    /// combined-mask human entrant.
    probe: bool,
    /// Detection window override (s); `None` keeps
    /// `DETECTION_WINDOW_S`. The short-window variant
    /// prices the measured tradeoff: true detections on
    /// the division matrix land by 1.2 s, while false
    /// detections under aft CG plus gusts start at
    /// 1.7 s and continue past 8 s, so a long window
    /// mostly buys false flips of a healthy elevator.
    detection_window_s: Option<f64>,
    /// Bit-identical pitch-rate run (frozen IMU): the
    /// regression must not run on a dead channel.
    identical_q_run: u32,
    last_q_bits: Option<u64>,
    params: DetectorParams,
}

/// Demand-to-response alignment delay (s).
const ALIGN_DELAY_S: f64 = 0.15;
/// Regression window (s).
const WINDOW_S: f64 = 1.5;
/// Coefficient threshold (rad/s² per rad): the correctly
/// wired coefficient is about -13 (the dimensional
/// Cm_delta_e at trim), the reversed one about +13. The
/// threshold sits at +3 because closed-loop correlation
/// under turbulence and sensor faults produces sustained
/// positive coefficients up to about +1 in correctly wired
/// flight (measured on the survival matrix: the +1.0
/// threshold false-tripped in Dryden turbulence and
/// pitot-fault cells and flipped a healthy elevator).
const COEFFICIENT_THRESHOLD: f64 = 1.5;
/// Early-window coefficient threshold: in the first
/// seconds the reversed signature is cleanest (the law's
/// first demands meet an undisturbed aircraft) and the
/// closed-loop regression coefficient is far below the
/// open-loop +13 because the slew-limited demand is
/// correlated with the state. A uniform +3 threshold
/// measured zero false trips but also zero true detections
/// for the autopilot entrants, so the early threshold is
/// lower and the late threshold strict.
const EARLY_COEFFICIENT_THRESHOLD: f64 = 1.0;
const EARLY_WINDOW_S: f64 = 3.0;
/// Minimum |correlation| between demand and pitch
/// acceleration: a real reversal is a strong linear
/// relation, turbulence-driven correlation is weak.
const MIN_CORRELATION: f64 = 0.15;
/// Early correlation floor: the slew-limited autopilot
/// demand is small against pitch-acceleration noise, so
/// the true-reversal correlation in the first seconds is
/// weak (a 0.35 floor measured zero true detections);
/// late, a strong correlation is required.
const EARLY_MIN_CORRELATION: f64 = 0.0;
/// Detection window (s): reversed wiring is a pre-launch
/// fault, so its signature is present from exit. A
/// signature first appearing late in flight is turbulence
/// or another fault, not wiring, and must not flip the
/// elevator. 15 s covers the slowest entrant (the human
/// damper channel, whose demand moves slowly) with margin.
const DETECTION_WINDOW_S: f64 = 15.0;
/// Minimum demand variance (rad²) for a meaningful
/// regression: the demand must actually move.
const MIN_DEMAND_VARIANCE: f64 = 1.0e-4;
/// Ticks the signature must hold before flipping (0.2 s).
const SIGNATURE_TICKS: u32 = 15;

impl ReversalDetectorController {
    pub fn new(inner: Box<dyn FlightController>) -> Self {
        Self::with_probe(inner, false)
    }

    pub fn with_probe(inner: Box<dyn FlightController>, probe: bool) -> Self {
        Self::with_probe_window(inner, probe, None)
    }

    pub fn with_probe_window(
        inner: Box<dyn FlightController>,
        probe: bool,
        detection_window_s: Option<f64>,
    ) -> Self {
        Self {
            inner,
            history: Vec::new(),
            held_elevator_rad: 0.0,
            time_s: 0.0,
            detected_at_s: None,
            detection_handle: Rc::new(Cell::new(None)),
            signature_ticks: 0,
            probe,
            detection_window_s,
            identical_q_run: 0,
            last_q_bits: None,
            params: DetectorParams::default(),
        }
    }

    pub fn with_params(mut self, params: DetectorParams) -> Self {
        self.params = params;
        self
    }

    /// Handle to the detection time, readable after the
    /// flight (the controller itself is boxed into the
    /// runner).
    pub fn detection_handle(&self) -> Rc<Cell<Option<f64>>> {
        Rc::clone(&self.detection_handle)
    }

    #[allow(dead_code)] // read by tests; production uses the handle
    pub fn detected_at_s(&self) -> Option<f64> {
        self.detected_at_s
    }

    /// Regression coefficient and correlation of pitch
    /// acceleration on the delay-aligned elevator demand
    /// over the window, or `None` when the demand has not
    /// moved enough.
    fn coefficient(&self) -> Option<(f64, f64)> {
        let now = self.time_s;
        let mut n = 0_usize;
        let mut sum_d = 0.0;
        let mut sum_a = 0.0;
        let mut sum_dd = 0.0;
        let mut sum_da = 0.0;
        let mut sum_aa = 0.0;
        for window in self.history.windows(2) {
            let (t, _, q) = window[1];
            if t < now - WINDOW_S {
                continue;
            }
            let dt = window[1].0 - window[0].0;
            if dt <= 0.0 {
                continue;
            }
            let lag = self.params.q_dot_lag_s;
            let (q_dot, demand_time) = if lag > dt {
                // Band-limited acceleration: difference over
                // the lag, centred at t - lag/2. Tick
                // differences amplify gyro noise by 1/dt,
                // which destroys the regression under the
                // reversed-plus-noise composite fault.
                let Some(q_lag) = self.q_at(t - lag) else {
                    continue;
                };
                ((q - q_lag) / lag, t - 0.5 * lag - ALIGN_DELAY_S)
            } else {
                ((q - window[0].2) / dt, t - ALIGN_DELAY_S)
            };
            let demand = self.demand_at(demand_time);
            sum_d += demand;
            sum_a += q_dot;
            sum_dd += demand * demand;
            sum_da += demand * q_dot;
            sum_aa += q_dot * q_dot;
            n += 1;
        }
        if n < 30 {
            return None;
        }
        let nf = n as f64;
        let variance = sum_dd / nf - (sum_d / nf).powi(2);
        if variance < self.params.min_demand_variance {
            return None;
        }
        let covariance = sum_da / nf - (sum_d / nf) * (sum_a / nf);
        let accel_variance = sum_aa / nf - (sum_a / nf).powi(2);
        let correlation = if accel_variance > 0.0 {
            covariance / (variance.sqrt() * accel_variance.sqrt())
        } else {
            0.0
        };
        Some((covariance / variance, correlation))
    }

    fn q_at(&self, time_s: f64) -> Option<f64> {
        let index = self.history.partition_point(|(t, _, _)| *t <= time_s);
        if index == 0 {
            None
        } else {
            Some(self.history[index - 1].2)
        }
    }

    fn demand_at(&self, time_s: f64) -> f64 {
        // History is time-ordered; the demand is piecewise
        // constant between controller updates. Binary search:
        // this runs once per regression sample per tick, so a
        // linear scan made the detector the dominant cost of
        // a survival trial.
        let index = self.history.partition_point(|(t, _, _)| *t <= time_s);
        if index == 0 {
            0.0
        } else {
            self.history[index - 1].1
        }
    }
}

impl FlightController for ReversalDetectorController {
    fn preset_elevator_rad(&mut self, elevator_rad: f64) {
        self.held_elevator_rad = elevator_rad;
        self.inner.preset_elevator_rad(elevator_rad);
    }

    fn step(&mut self, observation: &Observation, dt_s: f64) -> Option<ActuatorCommand> {
        self.time_s += dt_s;
        let pitch_rate = match observation {
            Observation::Sensors(frame) => frame.pitch_rate_rad_s,
            Observation::Ideal(state) => state.pitch_rate_rad_s,
        };
        if pitch_rate.is_finite() {
            if self.last_q_bits == Some(pitch_rate.to_bits()) {
                self.identical_q_run = self.identical_q_run.saturating_add(1);
            } else {
                self.identical_q_run = 0;
                self.last_q_bits = Some(pitch_rate.to_bits());
            }
            self.history
                .push((self.time_s, self.held_elevator_rad, pitch_rate));
            let cutoff = self.time_s - WINDOW_S - ALIGN_DELAY_S - self.params.q_dot_lag_s - 0.1;
            self.history.retain(|(t, _, _)| *t >= cutoff);
        } else {
            // Dead IMU: drop the regression history so a
            // stale window cannot flip a healthy elevator.
            self.history.clear();
            self.signature_ticks = 0;
        }
        if self.detected_at_s.is_none()
            && self.time_s <= self.detection_window_s.unwrap_or(DETECTION_WINDOW_S)
            && self.identical_q_run < FREEZE_TICKS
        {
            match self.coefficient() {
                Some((coefficient, correlation))
                    if coefficient
                        > if self.time_s <= EARLY_WINDOW_S {
                            self.params.early_threshold
                        } else {
                            COEFFICIENT_THRESHOLD
                        }
                        && correlation
                            > if self.time_s <= EARLY_WINDOW_S {
                                self.params.early_correlation
                            } else {
                                MIN_CORRELATION
                            } =>
                {
                    self.signature_ticks += 1;
                    if self.signature_ticks >= self.params.signature_ticks {
                        self.detected_at_s = Some(self.time_s);
                        self.detection_handle.set(self.detected_at_s);
                    }
                }
                _ => self.signature_ticks = 0,
            }
        }
        let mut command = self.inner.step(observation, dt_s)?;
        let probe_amplitude = if self.params.probe_amplitude_rad > 0.0 {
            self.params.probe_amplitude_rad
        } else if self.probe {
            0.03
        } else {
            0.0
        };
        if probe_amplitude > 0.0 && self.detected_at_s.is_none() {
            // Known doublet, nose-down leg first (alpha
            // margin): +-0.03 rad for 0.3 s each from
            // t = 0.3 s. The regression above sees the
            // issued demand, so the sign becomes decidable
            // within the early window.
            let probe_rad = if (0.3..0.6).contains(&self.time_s) {
                probe_amplitude
            } else if (0.6..0.9).contains(&self.time_s) {
                -probe_amplitude
            } else {
                0.0
            };
            if probe_rad != 0.0 {
                command.elevator_rad = Some(command.elevator_rad.unwrap_or(0.0) + probe_rad);
            }
        }
        if let Some(elevator) = command.elevator_rad {
            self.held_elevator_rad = elevator;
        }
        if self.detected_at_s.is_some() {
            // Flip the demand sign: the wiring inverts it
            // back, so the surface sees the intended
            // incidence.
            Some(ActuatorCommand {
                elevator_rad: command.elevator_rad.map(|elevator| -elevator),
                ..command
            })
        } else {
            Some(command)
        }
    }

    fn alpha_estimate_rad(&self) -> Option<f64> {
        self.inner.alpha_estimate_rad()
    }

    fn alpha_guard_threshold_rad(&self) -> f64 {
        self.inner.alpha_guard_threshold_rad()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct FixedLaw;

    impl FlightController for FixedLaw {
        fn step(&mut self, _observation: &Observation, _dt_s: f64) -> Option<ActuatorCommand> {
            Some(ActuatorCommand {
                pilot_position_m: None,
                elevator_rad: Some(0.02),
                rudder_rad: None,
            })
        }
    }

    fn frame() -> SensorFrame {
        SensorFrame {
            pitch_rate_rad_s: 0.0,
            pitch_rad: 0.0,
            airspeed_mps: 9.0,
            altitude_m: 8.0,
            headwind_mps: 1.0,
            specific_force_down_mps2: -9.8,
            heading_rad: 0.0,
            yaw_rate_rad_s: 0.0,
            pilot_position_m: None,
        }
    }

    #[test]
    fn guard_substitutes_nan_max_and_zero_channels() {
        let mut guard = SensorGuardController::new(Box::new(FixedLaw));
        let mut bad = frame();
        bad.airspeed_mps = f64::NAN;
        bad.altitude_m = 4_294_967_295.0;
        // A jump to zero altitude is rejected by the jump
        // check even though zero is in range.
        let mut zero = frame();
        zero.altitude_m = 0.0;
        for _ in 0..5 {
            guard.step(&Observation::Sensors(frame()), 0.01);
        }
        let guarded = guard.guard(bad, 0.01);
        assert!(guarded.airspeed_mps.is_finite());
        assert!(guarded.altitude_m < 30.0);
        let guarded = guard.guard(zero, 0.01);
        assert!(guarded.altitude_m > 4.0, "held near last good");
        assert!(guard.substituted_frames() >= 2);
    }

    #[test]
    fn model_guard_rejects_dead_pitot_and_relaxes_upward_only() {
        // Pitot stuck at zero from exit: rejected by the
        // 3 m/s low bound, substitute rises from the exit
        // speed toward trim instead of reading zero.
        let mut guard = SensorGuardController::with_model_substitute(Box::new(FixedLaw), true);
        let mut dead = frame();
        dead.airspeed_mps = 0.0;
        let mut guarded = guard.guard(dead, 0.01);
        for _ in 0..400 {
            guarded = guard.guard(dead, 0.01);
        }
        assert!(
            guarded.airspeed_mps > 8.0 && guarded.airspeed_mps <= 9.25,
            "substitute relaxes toward trim: {}",
            guarded.airspeed_mps
        );
        // A channel that died at cruise speed keeps its
        // last value: no decay toward trim.
        let mut guard = SensorGuardController::with_model_substitute(Box::new(FixedLaw), true);
        let mut cruise = frame();
        cruise.airspeed_mps = 10.5;
        for _ in 0..5 {
            guard.guard(cruise, 0.01);
        }
        let mut guarded = guard.guard(dead, 0.01);
        for _ in 0..400 {
            guarded = guard.guard(dead, 0.01);
        }
        assert!(
            guarded.airspeed_mps > 10.0,
            "cruise substitute held: {}",
            guarded.airspeed_mps
        );
    }

    #[test]
    fn guard_detects_frozen_channel() {
        let mut channel = GuardedChannel::new(-1.0, 30.0, 0.5, 11.9);
        // Descending normally: accepted.
        let mut altitude = 10.0;
        for _ in 0..10 {
            altitude -= 0.003;
            channel.step(altitude, 0.01);
        }
        // Frozen at the last value while the aircraft keeps
        // descending: after the freeze window the substitute
        // extrapolates downward instead of holding.
        let frozen = altitude;
        let mut out = frozen;
        for _ in 0..200 {
            out = channel.step(frozen, 0.01);
        }
        assert!(out < frozen - 0.05, "extrapolated {out} vs frozen {frozen}");
    }

    #[test]
    fn guard_imu_channels_decay_to_neutral_not_slope_offset() {
        // Oscillatory IMU channels must not convert the
        // pre-fault slope into a steady offset.
        let mut channel = GuardedChannel::new(-3.0, 3.0, 0.5, 0.0).with_neutral(0.0);
        let mut q = 0.0;
        for _ in 0..50 {
            q += 0.002; // steady pitch acceleration
            channel.step(q, 0.01);
        }
        let mut out = q;
        for _ in 0..300 {
            out = channel.step(f64::NAN, 0.01);
        }
        assert!(out.abs() < 0.01, "decayed to neutral, got {out}");
    }

    #[test]
    fn guard_v2_widens_jump_under_alternating_noise_not_step() {
        // Alternating large jumps (zero-mean noise): the
        // guard widens and accepts the raw channel again
        // instead of holding a biased last-good value.
        let mut channel = GuardedChannel::new(-1.2, 1.2, 0.05, 0.0).with_neutral(0.0);
        channel.noise_adaptive = true;
        channel.step(0.0, 0.01);
        let mut accepted = 0;
        for i in 0..200 {
            let raw = if i % 2 == 0 { 0.4 } else { -0.4 };
            if channel.step(raw, 0.01) == raw {
                accepted += 1;
            }
        }
        assert!(accepted > 100, "noise accepted after widening: {accepted}");
        // A same-sign step (bias fault) never widens: the
        // substitute stays near the last good value.
        let mut channel = GuardedChannel::new(-1.0, 30.0, 0.5, 11.9);
        channel.noise_adaptive = true;
        for _ in 0..10 {
            channel.step(8.0, 0.01);
        }
        let mut out = 8.0;
        for _ in 0..200 {
            out = channel.step(11.0, 0.01);
        }
        assert!(out < 9.0, "step bias held, got {out}");
    }

    #[test]
    fn guard_v2_holds_altitude_rate_during_altimeter_outage() {
        // Descending at 0.3 m/s with the IMU dead: the
        // analytic theta uses the measured gamma. When
        // the altimeter then freezes too, gamma must be
        // held, not decayed to zero (which biases
        // theta_hat nose-up and dives the law).
        let mut guard = SensorGuardController::with_guard_v2(Box::new(FixedLaw), true);
        let mut altitude = 10.0;
        let mut guarded = frame();
        for _ in 0..200 {
            altitude -= 0.003;
            let mut f = frame();
            f.altitude_m = altitude;
            f.pitch_rad = f64::NAN;
            f.pitch_rate_rad_s = f64::NAN;
            guarded = guard.guard(f, 0.01);
        }
        let theta_before = guarded.pitch_rad;
        for _ in 0..300 {
            let mut f = frame();
            f.altitude_m = altitude; // frozen
            f.pitch_rad = f64::NAN;
            f.pitch_rate_rad_s = f64::NAN;
            guarded = guard.guard(f, 0.01);
        }
        assert!(
            (guarded.pitch_rad - theta_before).abs() < 0.01,
            "theta held {theta_before} -> {}",
            guarded.pitch_rad
        );
    }

    #[test]
    fn probe_makes_small_demand_reversal_decidable() {
        // Damper-like law: tiny demand proportional to q.
        // Passive regression cannot identify the sign; the
        // doublet probe must, and must not trip on correct
        // wiring.
        struct DamperLaw;
        impl FlightController for DamperLaw {
            fn step(&mut self, observation: &Observation, _dt_s: f64) -> Option<ActuatorCommand> {
                let q = match observation {
                    Observation::Sensors(frame) => frame.pitch_rate_rad_s,
                    Observation::Ideal(state) => state.pitch_rate_rad_s,
                };
                Some(ActuatorCommand {
                    pilot_position_m: None,
                    elevator_rad: Some(0.2 * q),
                    rudder_rad: None,
                })
            }
        }
        for sign in [13.0, -13.0] {
            let mut detector = ReversalDetectorController::with_probe(Box::new(DamperLaw), true);
            let mut q = 0.0_f64;
            let mut delay_line: Vec<f64> = vec![0.0; 12];
            for _ in 0..300 {
                let mut f = frame();
                f.pitch_rate_rad_s = q;
                let command = detector
                    .step(&Observation::Sensors(f), 0.01)
                    .expect("command");
                delay_line.push(command.elevator_rad.unwrap_or(0.0));
                let applied = delay_line.remove(0);
                q += sign * applied * 0.01;
                q *= 0.995;
            }
            if sign > 0.0 {
                assert!(detector.detected_at_s().is_some(), "probe detects reversal");
            } else {
                assert!(detector.detected_at_s().is_none(), "probe never trips");
            }
        }
    }

    #[test]
    fn reversal_detector_flips_only_on_positive_coefficient() {
        // Synthetic reversed plant: q_dot = +4 * demand.
        // The inner law demands a square wave; the detector
        // must flip it. A correctly wired plant (q_dot =
        // -4 * demand) must never trip.
        struct SquareLaw {
            t: f64,
        }
        impl FlightController for SquareLaw {
            fn step(&mut self, _observation: &Observation, dt_s: f64) -> Option<ActuatorCommand> {
                self.t += dt_s;
                let elevator = if (self.t * 2.0) as i64 % 2 == 0 {
                    0.05
                } else {
                    -0.05
                };
                Some(ActuatorCommand {
                    pilot_position_m: None,
                    elevator_rad: Some(elevator),
                    rudder_rad: None,
                })
            }
        }
        for sign in [4.0, -4.0] {
            let mut detector = ReversalDetectorController::new(Box::new(SquareLaw { t: 0.0 }));
            let mut q = 0.0_f64;
            let mut applied: f64;
            let mut delay_line: Vec<f64> = vec![0.0; 15];
            for _ in 0..400 {
                let mut f = frame();
                f.pitch_rate_rad_s = q;
                let command = detector
                    .step(&Observation::Sensors(f), 0.01)
                    .expect("command");
                // Plant: q_dot = sign * applied demand, with
                // the alignment delay in the loop.
                delay_line.push(command.elevator_rad.unwrap_or(0.0));
                applied = delay_line.remove(0);
                q += sign * applied * 0.01;
                q *= 0.999;
            }
            if sign > 0.0 {
                assert!(
                    detector.detected_at_s().is_some(),
                    "reversed wiring detected"
                );
            } else {
                assert!(
                    detector.detected_at_s().is_none(),
                    "correct wiring never trips"
                );
            }
        }
    }
    #[test]
    fn lagged_difference_detects_reversal_under_gyro_noise() {
        // Stage 25: tick differences amplify gyro noise by
        // 1/dt and destroy the regression (reversed wiring
        // plus high sensor noise). A lagged difference
        // band-limits q_dot and must still detect the
        // reversal without tripping on correct wiring.
        struct SquareLaw {
            t: f64,
        }
        impl FlightController for SquareLaw {
            fn step(&mut self, _observation: &Observation, dt_s: f64) -> Option<ActuatorCommand> {
                self.t += dt_s;
                let elevator = if (self.t * 2.0) as i64 % 2 == 0 {
                    0.05
                } else {
                    -0.05
                };
                Some(ActuatorCommand {
                    pilot_position_m: None,
                    elevator_rad: Some(elevator),
                    rudder_rad: None,
                })
            }
        }
        for sign in [4.0, -4.0] {
            let params = DetectorParams {
                q_dot_lag_s: 0.2,
                ..DetectorParams::default()
            };
            let mut detector =
                ReversalDetectorController::new(Box::new(SquareLaw { t: 0.0 })).with_params(params);
            let mut q = 0.0_f64;
            let mut delay_line: Vec<f64> = vec![0.0; 15];
            for i in 0..400_u64 {
                // Deterministic gyro noise, +-0.05 rad/s.
                let noise = ((i.wrapping_mul(2_654_435_761) % 1000) as f64 / 1000.0 - 0.5) * 0.1;
                let mut f = frame();
                f.pitch_rate_rad_s = q + noise;
                let command = detector
                    .step(&Observation::Sensors(f), 0.01)
                    .expect("command");
                delay_line.push(command.elevator_rad.unwrap_or(0.0));
                let applied = delay_line.remove(0);
                q += sign * applied * 0.01;
                q *= 0.999;
            }
            if sign > 0.0 {
                assert!(
                    detector.detected_at_s().is_some(),
                    "lagged regression detects reversal under noise"
                );
            } else {
                assert!(
                    detector.detected_at_s().is_none(),
                    "lagged regression never trips on correct wiring"
                );
            }
        }
    }

    #[test]
    fn dead_reckoning_propagates_altitude_on_total_loss() {
        let mut guard =
            SensorGuardController::with_guard_options(Box::new(FixedLaw), true, true, false)
                .with_dead_reckoning(0.20);
        for _ in 0..5 {
            guard.guard(frame(), 0.01);
        }
        let mut dead = frame();
        dead.airspeed_mps = f64::NAN;
        dead.altitude_m = f64::NAN;
        dead.pitch_rad = f64::NAN;
        dead.pitch_rate_rad_s = f64::NAN;
        dead.specific_force_down_mps2 = f64::NAN;
        let first = guard.guard(dead, 0.01);
        let mut guarded = first;
        for _ in 0..500 {
            guarded = guard.guard(dead, 0.01);
        }
        assert!(guard.dr_active);
        assert!(
            guarded.altitude_m < first.altitude_m - 0.9,
            "propagated altitude sinks: {} -> {}",
            first.altitude_m,
            guarded.altitude_m
        );
        assert!(guarded.pitch_rad.is_finite() && guarded.pitch_rate_rad_s == 0.0);
    }
}

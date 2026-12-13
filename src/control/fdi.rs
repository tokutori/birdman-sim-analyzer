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
        }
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
        let jump_ok = match self.last_good {
            // The first sample has nothing to jump from; the
            // range check alone decides.
            None => true,
            Some(last) => (raw - last).abs() <= self.max_jump + self.slope_per_s.abs() * dt_s,
        };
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
                // the trend, not the noise.
                self.slope_per_s += 0.05 * (slope - self.slope_per_s);
            }
            self.last_good = Some(raw);
            self.rejected_for_s = 0.0;
            raw
        } else {
            self.rejected_for_s += dt_s;
            let base = self.last_good.unwrap_or(self.initial);
            // Extrapolate along the pre-fault slope, decaying
            // it so a long outage settles instead of running
            // away; clamp into the physical range.
            let extrapolated = self.slope_per_s * 2.0 * (1.0 - (-self.rejected_for_s / 2.0).exp());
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
}

impl SensorGuardController {
    pub fn new(inner: Box<dyn FlightController>) -> Self {
        Self {
            inner,
            // Ranges are the aircraft motion envelope with
            // margin: airspeed to 30 m/s, altitude to 30 m,
            // pitch rate to 3 rad/s, pitch to +-69 deg.
            airspeed: GuardedChannel::new(0.0, 30.0, 1.0, 7.6),
            altitude: GuardedChannel::new(-1.0, 30.0, 0.5, 11.9),
            pitch_rate: GuardedChannel::new(-3.0, 3.0, 0.5, 0.0),
            pitch: GuardedChannel::new(-1.2, 1.2, 0.05, 0.0),
            specific_force: GuardedChannel::new(-30.0, 10.0, 5.0, -9.81),
            headwind: GuardedChannel::new(-10.0, 15.0, 1.0, 0.0),
            substituted_frames: 0,
        }
    }

    #[allow(dead_code)] // read by tests; production reads the trial record
    pub fn substituted_frames(&self) -> u64 {
        self.substituted_frames
    }

    fn guard(&mut self, frame: SensorFrame, dt_s: f64) -> SensorFrame {
        let guarded = SensorFrame {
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
        };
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
    fn step(&mut self, observation: &Observation, dt_s: f64) -> Option<ActuatorCommand> {
        match observation {
            Observation::Sensors(frame) => {
                let guarded = self.guard(*frame, dt_s);
                self.inner.step(&Observation::Sensors(guarded), dt_s)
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
const COEFFICIENT_THRESHOLD: f64 = 3.0;
/// Minimum |correlation| between demand and pitch
/// acceleration: a real reversal is a strong linear
/// relation, turbulence-driven correlation is weak.
const MIN_CORRELATION: f64 = 0.45;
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
const SIGNATURE_TICKS: u32 = 40;

impl ReversalDetectorController {
    pub fn new(inner: Box<dyn FlightController>) -> Self {
        Self {
            inner,
            history: Vec::new(),
            held_elevator_rad: 0.0,
            time_s: 0.0,
            detected_at_s: None,
            detection_handle: Rc::new(Cell::new(None)),
            signature_ticks: 0,
        }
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
            let q_dot = (q - window[0].2) / dt;
            // Demand issued ALIGN_DELAY_S before this
            // acceleration sample.
            let demand = self.demand_at(t - ALIGN_DELAY_S);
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
        if variance < MIN_DEMAND_VARIANCE {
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
    fn step(&mut self, observation: &Observation, dt_s: f64) -> Option<ActuatorCommand> {
        self.time_s += dt_s;
        let pitch_rate = match observation {
            Observation::Sensors(frame) => frame.pitch_rate_rad_s,
            Observation::Ideal(state) => state.pitch_rate_rad_s,
        };
        if pitch_rate.is_finite() {
            self.history
                .push((self.time_s, self.held_elevator_rad, pitch_rate));
            let cutoff = self.time_s - WINDOW_S - ALIGN_DELAY_S - 0.1;
            self.history.retain(|(t, _, _)| *t >= cutoff);
        }
        if self.detected_at_s.is_none() && self.time_s <= DETECTION_WINDOW_S {
            match self.coefficient() {
                Some((coefficient, correlation))
                    if coefficient > COEFFICIENT_THRESHOLD && correlation > MIN_CORRELATION =>
                {
                    self.signature_ticks += 1;
                    if self.signature_ticks >= SIGNATURE_TICKS {
                        self.detected_at_s = Some(self.time_s);
                        self.detection_handle.set(self.detected_at_s);
                    }
                }
                _ => self.signature_ticks = 0,
            }
        }
        let command = self.inner.step(observation, dt_s)?;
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
}

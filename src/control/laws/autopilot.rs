//! Elevator-only autopilot for the real aircraft: a cascade law
//! designed for the delay and estimation errors of the stage-2/3
//! observation layers, instead of the CG state-feedback law
//! allocated to the elevator (which connects the noisy, lagged
//! altitude/sink estimate to the elevator at high gain and
//! collapses in the Monte Carlo lower tail: flare oscillation
//! and early water contact under gust plus estimator delay).
//!
//! Structure:
//! - **Outer loop (slow)**: the distance-strategy commanded-speed
//!   schedule (headwind cruise correction, ease-out flare ramp,
//!   launch ramp) plus, in the flare band, an exponential sink
//!   command. Speed and sink errors become a *pitch command*,
//!   low-passed so altitude/sink noise cannot reach the elevator
//!   at high gain.
//! - **Inner loop (fast)**: pitch-attitude / pitch-rate damper
//!   around the pitch command, with trim feedforward deflection
//!   from the nominal trim table and a command slew limit. Only
//!   the IMU channels (q, theta) enter at high gain; they are
//!   the low-latency, trustworthy measurements.
//! - **Trim-error absorption**: a low-bandwidth integral on
//!   cruise speed error, active only above the flare band, with
//!   anti-windup (conditional integration and a tight clamp).
//!   It absorbs the steady trim offset from mass / CG / tail
//!   rigging / drag manufacturing error against the nominal trim
//!   table. The bandwidth is far below the phugoid, unlike the
//!   legacy PI whose integral excited it.
//! - **Stall protection**: the alpha-proxy guard floor, with no
//!   guard release in the flare by default — the robust flare
//!   trades a little mean distance for lower-tail margin.
//!
//! The law consumes only estimated `q, theta, V, h, h_dot` and
//! the estimated headwind; it never reads true alpha.

use crate::control::ControlLaw;
use crate::control::laws::state_feedback::Schedule;
use crate::control::{
    ActuatorCommand, AirframeLimits, ELEVATOR_LIMIT_RAD, EstimatedState, TrimPoint,
    alpha_guard_floor_rad, alpha_proxy_rad, rudder_heading_hold, trim_at,
};

/// Autopilot parameters. Defaults are tuned on the stage-2
/// deterministic runs and the stage-3 Monte Carlo lower tail
/// (p5/p10 first, mean second); `--tune ap-*` overrides single
/// values for sweeps.
#[derive(Clone, Copy, Debug)]
pub struct AutopilotParams {
    /// Outer speed loop: pitch command change per m/s of speed
    /// error (rad per m/s; too slow pitches down).
    pub speed_pitch_gain_rad_per_mps: f64,
    /// Outer flare loop: pitch command change per m/s of sink
    /// excess over the exponential sink command (rad per m/s).
    pub sink_pitch_gain_rad_per_mps: f64,
    /// Pitch-command low-pass time constant (s): the barrier
    /// between the noisy outer signals and the elevator.
    pub pitch_command_tau_s: f64,
    /// Inner pitch-attitude gain (rad incidence per rad error).
    pub pitch_gain: f64,
    /// Inner pitch-rate damping (rad incidence per rad/s).
    pub pitch_rate_gain: f64,
    /// Trim feedforward: elevator incidence per metre of trim
    /// pilot-position deviation from the fixed pilot position
    /// (moment equivalence is about 0.47 rad/m).
    pub trim_feedforward_rad_per_m: f64,
    /// Trim integral rate (rad incidence per (m/s) per s of
    /// cruise speed error).
    pub trim_integral_rad_per_mps_s: f64,
    /// Trim integral clamp (rad incidence).
    pub trim_integral_limit_rad: f64,
    /// Elevator command slew limit (rad/s) inside the controller,
    /// below the servo/physics limits so the command itself is
    /// smooth under noise.
    pub command_slew_rad_s: f64,
    /// Flare commanded speed at contact (m/s). Slightly above
    /// the ideal law's 6.95 m/s: stall margin under estimation
    /// error and gusts.
    pub flare_speed_mps: f64,
    /// Exponential flare sink coefficient k (1/s) toward the
    /// floor altitude.
    pub flare_sink_rate_gain_per_s: f64,
    /// Flare floor altitude (m); the contact altitude, not below
    /// it — the robust flare does not aim under the water.
    pub flare_floor_altitude_m: f64,
    /// Altitude (m) where the flare schedule starts. 3.0 m
    /// (swept 2.0-4.0 m on the stage-3 Monte Carlo): starting
    /// the deceleration earlier gives the altitude-bias and
    /// low-lift draws room to slow down before contact —
    /// p10 155.4 -> 167.9 m and mean 296.0 -> 311.1 m at the
    /// shared guard threshold, at an ideal-observation cost
    /// (363.5 -> about 348 m with the guard below). Higher
    /// starts keep gaining mean but stall-break exceedance
    /// rises (4-5/60 at 3.5-4.0 m).
    pub flare_start_altitude_m: f64,
    /// Guard-release band (m above contact) over which the
    /// alpha guard threshold relaxes to the stall break. 0
    /// (default) keeps full stall margin to contact.
    pub alpha_guard_release_band_m: f64,
    /// Speed-floor protection: below this airspeed (m/s) in the
    /// cruise band the pitch command is driven down regardless
    /// of attitude estimate — the guard that still works when
    /// the theta bias hides a stall from the alpha proxy.
    pub speed_floor_mps: f64,
    /// Pitch-command reduction per m/s below the speed floor.
    pub speed_floor_gain_rad_per_mps: f64,
    /// Outer-loop speed-derivative damping: pitch command change
    /// per m/s² of filtered airspeed rate (rad per m/s²).
    /// Accelerating pitches the command up, so the launch dive
    /// stops at the commanded speed instead of overshooting it.
    pub speed_derivative_pitch_gain_rad_per_mps2: f64,
    /// Commanded-speed low-pass time constant in the flare band
    /// (s). The flare schedule is a steep function of altitude
    /// (about 4.5 (m/s)/m), so an unfiltered scheduled speed
    /// connects rangefinder noise straight through the trim
    /// feedforward to the elevator, bypassing the pitch-command
    /// low-pass; filtering the commanded speed in the flare as
    /// well closes that path. 0 reproduces the unfiltered form.
    pub flare_commanded_speed_tau_s: f64,
    /// Trim-feedforward low-pass time constant (s); 0 disables.
    /// Alternative barrier on the same noise path: filter only
    /// the feedforward deflection, leaving the commanded speed
    /// seen by the outer speed loop unfiltered.
    pub feedforward_tau_s: f64,
    /// Monotone flare reference altitude: after flare entry the
    /// scheduled speed reads the minimum-so-far of the
    /// low-passed altitude instead of the instantaneous
    /// altitude, so a slight balloon-up cannot command a
    /// pitch-down restoration through the steep flare schedule
    /// (the roughly 3.5 s altitude-loop oscillation). 0
    /// disables (default); 1 enables. Swept and rejected as
    /// the default: stage2 pitch rate calms to about
    /// [-1.8, +1.8] deg/s, but the ratchet pulls deeper under
    /// gust/bias draws and Monte Carlo stall-break exceedance
    /// rises to 6/60 with a lower mean.
    pub flare_monotone_altitude: f64,
    /// Alpha-proxy guard threshold (rad). The shared default
    /// 0.130 rad leaves about 1.1 deg to the stall break; the
    /// autopilot default 0.115 rad buys stall margin under
    /// gust/bias draws (with the 3.0 m flare start: Monte
    /// Carlo mean 308.6 m, p10 167.7 m, stall-break
    /// exceedance 1/60 against 2/60; 0.10 rad reaches 0/60
    /// but p10 falls to 141.9 m).
    pub alpha_guard_threshold_rad: f64,
    /// Elevator-command low-pass tau (s); 0 disables (default,
    /// established behaviour). Activity-suppression variant:
    /// filters noise-following inner-loop motion before slew.
    pub command_tau_s: f64,
    /// Energy-height-rate outer-loop gain (rad pitch command
    /// per m/s of energy-height rate error); 0 disables
    /// (default). He = h + V^2/(2g); its filtered rate is
    /// compared with `-energy_sink_command_mps`. Energy height
    /// falling faster than commanded pitches the command up
    /// (trade speed for altitude, cut sink); falling slower
    /// pitches down. This regulates total-energy decay
    /// directly instead of speed alone, so phugoid energy
    /// exchange (h <-> V) is not chased as a speed error.
    pub energy_rate_gain_rad_per_mps: f64,
    /// Commanded energy-height decay rate magnitude (m/s).
    pub energy_sink_command_mps: f64,
    /// Flare-start lead time (s); 0 disables (default). The
    /// flare schedule and flare-entry test read a lead altitude
    /// `h - max(0, sink - 0.2) * lead`, so a positive altitude
    /// estimation bias (which delays the altitude-triggered
    /// flare while the sink channel stays comparatively honest)
    /// is partly compensated by sink-based anticipation: the
    /// deceleration starts before the biased altitude reaches
    /// the flare band. The sink command itself still reads the
    /// estimated altitude.
    pub flare_lead_s: f64,
    /// Exponential-decay reference tracking rate lambda (1/s)
    /// for the inner loop; 0 disables (default, established
    /// attitude/rate form). When positive, the inner loop
    /// demands the pitch rate that makes the attitude error
    /// decay as e_dot = -lambda * e (plus the pitch-command
    /// rate feedforward below), and the elevator is
    /// `Kq * (q - q_desired)`. Intervention is continuous —
    /// unlike the exponential-envelope damper variant, whose
    /// peak capture left the loop absent while an excursion
    /// grew — so the error is always being driven along the
    /// decay reference, without a point-target overshoot.
    /// lambda = pitch_gain / pitch_rate_gain (about 0.933)
    /// with zero command feedforward reproduces the
    /// established inner loop exactly.
    pub exp_decay_lambda_per_s: f64,
    /// Pitch-command rate feedforward weight in the
    /// exponential-decay reference (1 = full: the reference
    /// rate includes the filtered pitch-command rate, so a
    /// moving command is tracked without lag error).
    pub exp_command_ff: f64,
    /// Flare-band speed floor (m/s); 0 disables (default).
    /// The cruise speed floor stops at the flare band edge,
    /// where the commanded speed itself falls toward the
    /// flare speed; a floor inside the flare instead bounds
    /// how far below the schedule a gust/bias draw may pull
    /// the airspeed before the pitch command is driven down,
    /// coordinating with the alpha guard (which a theta bias
    /// can hide a stall from).
    pub flare_speed_floor_mps: f64,
    /// Pitch-command reduction per m/s below the flare speed
    /// floor (rad per m/s).
    pub flare_speed_floor_gain_rad_per_mps: f64,
    /// Guard/speed coordination: alpha-guard threshold
    /// reduction per m/s of airspeed below the coordination
    /// reference (the flare speed floor when set, else the
    /// flare speed); 0 disables (default). Slow flight
    /// tightens the guard before the alpha proxy reaches the
    /// fixed threshold, trading a little flare depth for
    /// stall-break margin exactly in the draws that need it.
    pub guard_speed_coord_rad_per_mps: f64,
    /// Exponential-decay lambda inside the flare band (1/s);
    /// 0 keeps the cruise lambda (default). The flare is where
    /// a slow inner loop lets a gust-alpha excursion grow past
    /// the stall break before the guard floor catches it, so
    /// scheduling lambda up in the flare (blended over the
    /// 0.5 m entry band) aims to keep cruise quietness while
    /// restoring flare attitude authority.
    pub exp_decay_lambda_flare_per_s: f64,
    /// Lambda increase per m/s of airspeed below 8.5 m/s
    /// (1/s per m/s); 0 disables (default). Slow flight is
    /// where alpha margin is thin, so the decay reference
    /// stiffens exactly there instead of everywhere.
    pub exp_decay_lambda_slow_per_mps: f64,
    /// Trim disturbance-observer (DOB) limit (rad incidence);
    /// 0 disables (default, established trim integral with its
    /// 0.04 rad clamp). When positive, the trim integral state
    /// becomes a disturbance estimate with this wider clamp
    /// (the DOB variant uses 0.14 rad): an unknown composite-CG
    /// offset of +/-15 cm needs roughly +/-0.06 rad of steady
    /// elevator, beyond the established clamp, so the law
    /// otherwise flies with a permanent speed/attitude error
    /// and, aft, with the guard floor as its only protection.
    pub dob_limit_rad: f64,
    /// DOB estimation rate (rad incidence per (m/s) per s of
    /// cruise speed error), faster than the trim integral so
    /// the estimate converges inside the cruise segment.
    pub dob_rate_rad_per_mps_s: f64,
    /// Command slew ceiling (rad/s) the DOB variant relaxes
    /// toward as |disturbance estimate| grows past the
    /// established trim clamp: a large estimated trim error
    /// means the nominal model is wrong (aft CG toward static
    /// instability), where the quiet 0.10 rad/s slew is too
    /// slow to hold attitude. Relaxation is smooth in the
    /// estimate, so nominal flights keep the quiet slew.
    pub dob_slew_max_rad_s: f64,
}

impl Default for AutopilotParams {
    fn default() -> Self {
        Self {
            speed_pitch_gain_rad_per_mps: 0.025,
            sink_pitch_gain_rad_per_mps: 0.16,
            pitch_command_tau_s: 0.25,
            pitch_gain: 0.70,
            pitch_rate_gain: 0.75,
            trim_feedforward_rad_per_m: 0.55,
            trim_integral_rad_per_mps_s: 0.008,
            trim_integral_limit_rad: 0.04,
            command_slew_rad_s: 0.6,
            flare_speed_mps: 7.15,
            flare_sink_rate_gain_per_s: 0.35,
            flare_floor_altitude_m: 1.32,
            flare_start_altitude_m: 3.00,
            alpha_guard_release_band_m: 0.0,
            speed_floor_mps: 8.2,
            speed_floor_gain_rad_per_mps: 0.06,
            speed_derivative_pitch_gain_rad_per_mps2: 0.0,
            flare_commanded_speed_tau_s: 0.08,
            feedforward_tau_s: 0.0,
            flare_monotone_altitude: 0.0,
            alpha_guard_threshold_rad: 0.115,
            command_tau_s: 0.0,
            energy_rate_gain_rad_per_mps: 0.0,
            energy_sink_command_mps: 0.25,
            flare_lead_s: 0.0,
            exp_decay_lambda_per_s: 0.0,
            exp_command_ff: 1.0,
            flare_speed_floor_mps: 0.0,
            flare_speed_floor_gain_rad_per_mps: 0.06,
            guard_speed_coord_rad_per_mps: 0.0,
            exp_decay_lambda_flare_per_s: 0.0,
            exp_decay_lambda_slow_per_mps: 0.0,
            dob_limit_rad: 0.0,
            dob_rate_rad_per_mps_s: 0.012,
            dob_slew_max_rad_s: 0.35,
        }
    }
}

impl AutopilotParams {
    /// Applies one `--tune ap-*` override; false if unknown.
    pub fn apply_tune(&mut self, key: &str, value: f64) -> bool {
        match key {
            "ap-kv" => self.speed_pitch_gain_rad_per_mps = value,
            "ap-ksink" => self.sink_pitch_gain_rad_per_mps = value,
            "ap-theta-tau" => self.pitch_command_tau_s = value,
            "ap-ktheta" => self.pitch_gain = value,
            "ap-kq" => self.pitch_rate_gain = value,
            "ap-kff" => self.trim_feedforward_rad_per_m = value,
            "ap-ki" => self.trim_integral_rad_per_mps_s = value,
            "ap-slew" => self.command_slew_rad_s = value,
            "ap-flare-speed" => self.flare_speed_mps = value,
            "ap-sink-k" => self.flare_sink_rate_gain_per_s = value,
            "ap-flare-start" => self.flare_start_altitude_m = value,
            "ap-guard-release" => self.alpha_guard_release_band_m = value,
            "ap-vfloor" => self.speed_floor_mps = value,
            "ap-vfloor-gain" => self.speed_floor_gain_rad_per_mps = value,
            "ap-kdv" => self.speed_derivative_pitch_gain_rad_per_mps2 = value,
            "ap-flare-cmd-tau" => self.flare_commanded_speed_tau_s = value,
            "ap-ff-tau" => self.feedforward_tau_s = value,
            "ap-flare-monotone" => self.flare_monotone_altitude = value,
            "ap-guard-threshold" => self.alpha_guard_threshold_rad = value,
            "ap-cmd-tau" => self.command_tau_s = value.clamp(0.0, 2.0),
            "ap-energy-k" => self.energy_rate_gain_rad_per_mps = value,
            "ap-energy-sink" => self.energy_sink_command_mps = value,
            "ap-flare-lead-s" => self.flare_lead_s = value.clamp(0.0, 5.0),
            "ap-exp-lambda" => self.exp_decay_lambda_per_s = value.clamp(0.0, 5.0),
            "ap-exp-ff" => self.exp_command_ff = value.clamp(0.0, 2.0),
            "ap-flare-vfloor" => self.flare_speed_floor_mps = value.clamp(0.0, 12.0),
            "ap-flare-vfloor-gain" => {
                self.flare_speed_floor_gain_rad_per_mps = value.clamp(0.0, 0.5)
            }
            "ap-guard-vcoord" => self.guard_speed_coord_rad_per_mps = value.clamp(0.0, 0.1),
            "ap-exp-lambda-flare" => self.exp_decay_lambda_flare_per_s = value.clamp(0.0, 5.0),
            "ap-exp-lambda-slow" => self.exp_decay_lambda_slow_per_mps = value.clamp(0.0, 2.0),
            "ap-dob-limit" => self.dob_limit_rad = value.clamp(0.0, 0.19),
            "ap-dob-rate" => self.dob_rate_rad_per_mps_s = value.clamp(0.0, 0.2),
            "ap-dob-slew-max" => self.dob_slew_max_rad_s = value.clamp(0.0, 1.0),
            _ => return false,
        }
        true
    }
}

/// Cascade elevator autopilot (see module docs).
pub struct ElevatorAutopilot {
    params: AutopilotParams,
    schedule: Schedule,
    limits: AirframeLimits,
    trim_table: Vec<TrimPoint>,
    launch_heading_rad: f64,
    fixed_pilot_position_m: f64,
    /// Low-passed pitch command (rad).
    pitch_command_rad: Option<f64>,
    /// Lagged commanded speed of the launch ramp (m/s).
    ramped_commanded_speed_mps: Option<f64>,
    /// Flare phase machine (entry-step removal, as sf-v5):
    /// representative entry sink, no zero latch on a climbing
    /// entry, recapture on re-entry.
    flare: crate::control::laws::flare::FlareStateMachine,
    /// Low-bandwidth trim integral state (rad incidence).
    trim_integral_rad: f64,
    /// Previous elevator command, for the slew limit.
    previous_elevator_rad: f64,
    command_lp_rad: Option<f64>,
    previous_energy_height_m: Option<f64>,
    energy_rate_mps: f64,
    /// Previous airspeed and its filtered rate, for the outer
    /// loop's speed-derivative damping.
    previous_airspeed_mps: Option<f64>,
    airspeed_rate_mps2: f64,
    /// Whether the previous elevator output sat at a limit, for
    /// trim-integral anti-windup against output saturation.
    elevator_saturated_high: bool,
    elevator_saturated_low: bool,
    /// Low-passed trim feedforward deflection (rad).
    feedforward_rad: Option<f64>,
    /// Low-passed altitude (m) and its minimum-so-far after
    /// flare entry, for the monotone flare reference.
    filtered_altitude_m: Option<f64>,
    flare_reference_altitude_m: Option<f64>,
    /// Effective guard threshold at the most recent update
    /// (altitude-released), for guard evaluation.
    last_guard_threshold_rad: f64,
    /// Previous low-passed pitch command and its filtered
    /// rate, for the exponential-decay reference feedforward.
    previous_pitch_command_rad: Option<f64>,
    pitch_command_rate_rad_s: f64,
}

impl ElevatorAutopilot {
    pub fn new(
        trim_table: Vec<TrimPoint>,
        launch_heading_rad: f64,
        schedule: Schedule,
        fixed_pilot_position_m: f64,
        params: AutopilotParams,
    ) -> Self {
        let last_guard_threshold_rad = params.alpha_guard_threshold_rad;
        Self {
            params,
            schedule,
            limits: AirframeLimits::default(),
            trim_table,
            launch_heading_rad,
            fixed_pilot_position_m,
            pitch_command_rad: None,
            ramped_commanded_speed_mps: None,
            flare: crate::control::laws::flare::FlareStateMachine::new(),
            trim_integral_rad: 0.0,
            previous_elevator_rad: 0.0,
            command_lp_rad: None,
            previous_energy_height_m: None,
            energy_rate_mps: 0.0,
            previous_airspeed_mps: None,
            airspeed_rate_mps2: 0.0,
            elevator_saturated_high: false,
            elevator_saturated_low: false,
            feedforward_rad: None,
            filtered_altitude_m: None,
            flare_reference_altitude_m: None,
            last_guard_threshold_rad,
            previous_pitch_command_rad: None,
            pitch_command_rate_rad_s: 0.0,
        }
    }

    pub fn with_limits(mut self, limits: AirframeLimits) -> Self {
        self.limits = limits;
        self
    }

    /// Commanded airspeed: headwind-corrected cruise, ease-out
    /// flare ramp to the robust flare speed.
    fn commanded_speed_mps(&self, altitude_m: f64, headwind_mps: f64) -> f64 {
        let cruise = self.schedule.effective_cruise_speed_mps(headwind_mps);
        let start = self.params.flare_start_altitude_m;
        if altitude_m >= start {
            cruise
        } else {
            let f = ((altitude_m - self.limits.contact_altitude_m)
                / (start - self.limits.contact_altitude_m))
                .clamp(0.0, 1.0);
            let fraction = f * (2.0 - f);
            self.params.flare_speed_mps + fraction * (cruise - self.params.flare_speed_mps)
        }
    }
}

impl ControlLaw for ElevatorAutopilot {
    fn alpha_guard_threshold_rad(&self) -> f64 {
        self.last_guard_threshold_rad
    }

    fn step(&mut self, input: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        // Monotone flare reference (optional): low-pass the
        // altitude (0.3 s, so rangefinder negative spikes do not
        // latch the reference) and, once in the flare band, hold
        // its minimum-so-far as the schedule reference altitude.
        let filtered_altitude = self.filtered_altitude_m.get_or_insert(input.altitude_m);
        let alt_alpha = dt_s / (0.3 + dt_s);
        *filtered_altitude += alt_alpha * (input.altitude_m - *filtered_altitude);
        let lead_altitude_m =
            input.altitude_m - (input.sink_mps - 0.2).max(0.0) * self.params.flare_lead_s;
        let schedule_altitude_m = if self.params.flare_monotone_altitude > 0.0
            && input.altitude_m < self.params.flare_start_altitude_m + 0.5
        {
            let reference = self
                .flare_reference_altitude_m
                .get_or_insert(*filtered_altitude);
            *reference = reference.min(*filtered_altitude);
            *reference
        } else {
            lead_altitude_m
        };
        let scheduled_speed = self.commanded_speed_mps(schedule_altitude_m, input.headwind_mps);
        // Commanded-speed low-pass, continued through the flare
        // band: the launch ramp (0.3 s, as sf-v5) removes the
        // step speed error at t = 0, and keeping the filter in
        // the flare stops rangefinder noise — doubled below
        // 2.5 m and amplified by the steep flare schedule —
        // from reaching the trim feedforward unfiltered. The
        // flare schedule itself moves slowly (seconds), so the
        // lag costs no schedule tracking. The 0.08 s default is
        // swept (0 to 0.3 s): 0.3 s excites a roughly 3.5 s
        // altitude-loop oscillation through the steep schedule
        // (ideal 361.8 m, Monte Carlo mean 286.8 m), while
        // 0.08 s still cuts the 10 Hz-class rangefinder noise
        // and keeps ideal 363.5 m and Monte Carlo mean 296.0 m;
        // the lower tail is identical across the sweep.
        let tau_s = if lead_altitude_m >= self.params.flare_start_altitude_m {
            0.3
        } else {
            self.params.flare_commanded_speed_tau_s
        };
        let ramped = self
            .ramped_commanded_speed_mps
            .get_or_insert(input.airspeed_mps);
        let alpha = dt_s / (tau_s + dt_s);
        *ramped += alpha * (scheduled_speed - *ramped);
        let commanded_speed = *ramped;
        let (trim_pilot_position_m, trim_pitch_rad, _trim_alpha_rad) =
            trim_at(&self.trim_table, commanded_speed);
        let speed_error = commanded_speed - input.airspeed_mps;
        // Filtered airspeed rate for derivative damping (0.3 s
        // low-pass: pitot noise must not reach the pitch command).
        if let Some(previous) = self.previous_airspeed_mps {
            let raw_rate = (input.airspeed_mps - previous) / dt_s;
            let alpha = dt_s / (0.3 + dt_s);
            self.airspeed_rate_mps2 += alpha * (raw_rate - self.airspeed_rate_mps2);
        }
        self.previous_airspeed_mps = Some(input.airspeed_mps);

        // Outer loop: speed (and flare sink) errors to a pitch
        // command. Too slow pitches down; sinking faster than
        // the exponential flare command pitches up.
        self.flare.update(
            lead_altitude_m,
            input.sink_mps,
            self.params.flare_start_altitude_m,
            self.limits.contact_altitude_m,
            dt_s,
        );
        let in_flare = self.flare.in_flare();
        // Energy-height rate (filtered 0.5 s: altitude and
        // pitot noise must not reach the pitch command).
        let energy_height_m =
            input.altitude_m + input.airspeed_mps * input.airspeed_mps / (2.0 * 9.80665);
        if let Some(previous) = self.previous_energy_height_m {
            let raw_rate = (energy_height_m - previous) / dt_s;
            let alpha = dt_s / (0.5 + dt_s);
            self.energy_rate_mps += alpha * (raw_rate - self.energy_rate_mps);
        } else {
            self.energy_rate_mps = -self.params.energy_sink_command_mps;
        }
        self.previous_energy_height_m = Some(energy_height_m);
        let mut pitch_command_raw = trim_pitch_rad
            - self.params.speed_pitch_gain_rad_per_mps * speed_error
            + self.params.speed_derivative_pitch_gain_rad_per_mps2 * self.airspeed_rate_mps2
            - self.params.energy_rate_gain_rad_per_mps
                * (self.energy_rate_mps + self.params.energy_sink_command_mps);
        if in_flare {
            let mut sink_command_mps = (self.params.flare_sink_rate_gain_per_s
                * (input.altitude_m - self.params.flare_floor_altitude_m))
                .clamp(0.0, crate::control::laws::flare::SINK_COMMAND_MAX_MPS);
            if let Some(cap_mps) = self.flare.entry_sink_cap_mps() {
                sink_command_mps = sink_command_mps.min(cap_mps);
            }
            // Ramp the sink term in over the 0.5 m above the flare
            // start altitude instead of switching it on at the
            // band edge: a step in the pitch command at entry,
            // where the rangefinder noise also doubles, excites
            // the flare limit cycle.
            let entry = ((self.params.flare_start_altitude_m + 0.5 - lead_altitude_m) / 0.5)
                .clamp(0.0, 1.0);
            let entry_weight = entry * entry * (3.0 - 2.0 * entry);
            pitch_command_raw += entry_weight
                * self.params.sink_pitch_gain_rad_per_mps
                * (input.sink_mps - sink_command_mps);
        }
        // Speed-floor protection (cruise band): a theta bias can
        // hide a stall from both the attitude loop and the alpha
        // proxy; airspeed cannot be hidden the same way.
        if !in_flare && input.airspeed_mps < self.params.speed_floor_mps {
            pitch_command_raw -= self.params.speed_floor_gain_rad_per_mps
                * (self.params.speed_floor_mps - input.airspeed_mps);
        }
        if in_flare
            && self.params.flare_speed_floor_mps > 0.0
            && input.airspeed_mps < self.params.flare_speed_floor_mps
        {
            pitch_command_raw -= self.params.flare_speed_floor_gain_rad_per_mps
                * (self.params.flare_speed_floor_mps - input.airspeed_mps);
        }
        let pitch_command_raw = pitch_command_raw.clamp(-0.12, 0.16);
        // Pitch-command low-pass: outer-loop noise and estimation
        // steps reach the elevator only through this filter.
        let pitch_command = self.pitch_command_rad.get_or_insert(pitch_command_raw);
        let alpha = dt_s / (self.params.pitch_command_tau_s + dt_s);
        *pitch_command += alpha * (pitch_command_raw - *pitch_command);
        let pitch_command = *pitch_command;
        if let Some(previous) = self.previous_pitch_command_rad {
            let raw_rate = (pitch_command - previous) / dt_s;
            let alpha = dt_s / (0.15 + dt_s);
            self.pitch_command_rate_rad_s += alpha * (raw_rate - self.pitch_command_rate_rad_s);
        }
        self.previous_pitch_command_rad = Some(pitch_command);

        // Trim integral: cruise band only, small errors only,
        // conditional integration against saturation. With the
        // DOB enabled the same state is the disturbance
        // estimate: wider clamp, faster rate, wider error gate
        // and integration down to the flare band edge, because
        // a large unknown CG offset presents as a large speed
        // error that the established gates would refuse to
        // learn from.
        let dob = self.params.dob_limit_rad > 0.0;
        let cruise_band =
            input.altitude_m > self.params.flare_start_altitude_m + if dob { 0.0 } else { 1.0 };
        let error_gate_mps = if dob { 3.0 } else { 1.5 };
        if cruise_band && speed_error.abs() < error_gate_mps {
            let rate = if dob {
                self.params.dob_rate_rad_per_mps_s
            } else {
                self.params.trim_integral_rad_per_mps_s
            };
            let limit = if dob {
                self.params.dob_limit_rad
            } else {
                self.params.trim_integral_limit_rad
            };
            let candidate = self.trim_integral_rad + rate * speed_error * dt_s;
            let clamped = candidate.clamp(-limit, limit);
            // Anti-windup: accept the step only if it does not
            // push further into the integral clamp, and not while
            // the final elevator output is saturated in the
            // direction the integral would push it (the integral
            // adds directly to elevator incidence, so a positive
            // speed error winds it toward the high limit).
            let output_saturated = (self.elevator_saturated_high && speed_error > 0.0)
                || (self.elevator_saturated_low && speed_error < 0.0);
            if !output_saturated
                && (clamped == candidate || (candidate - clamped).signum() != speed_error.signum())
            {
                self.trim_integral_rad = clamped;
            }
        }

        // Inner loop: attitude/rate damper plus trim feedforward
        // and the absorbed trim offset.
        let feedforward_raw = self.params.trim_feedforward_rad_per_m
            * (trim_pilot_position_m - self.fixed_pilot_position_m);
        let feedforward_state = self.feedforward_rad.get_or_insert(feedforward_raw);
        let ff_alpha = dt_s / (self.params.feedforward_tau_s + dt_s);
        *feedforward_state += ff_alpha * (feedforward_raw - *feedforward_state);
        let feedforward_rad = *feedforward_state;
        let inner_rad = if self.params.exp_decay_lambda_per_s > 0.0 {
            // Exponential-decay reference: demand the pitch
            // rate that decays the attitude error as
            // e_dot = -lambda * e along the moving command.
            let error_rad = input.pitch_rad - pitch_command;
            // Lambda schedule: blend toward the flare lambda
            // over the entry band, stiffen when slow.
            let mut lambda = self.params.exp_decay_lambda_per_s;
            if self.params.exp_decay_lambda_flare_per_s > 0.0 {
                let entry = ((self.params.flare_start_altitude_m + 0.5 - lead_altitude_m) / 0.5)
                    .clamp(0.0, 1.0);
                let weight = entry * entry * (3.0 - 2.0 * entry);
                lambda += weight * (self.params.exp_decay_lambda_flare_per_s - lambda);
            }
            lambda +=
                self.params.exp_decay_lambda_slow_per_mps * (8.5 - input.airspeed_mps).max(0.0);
            let desired_rate_rad_s =
                self.params.exp_command_ff * self.pitch_command_rate_rad_s - lambda * error_rad;
            self.params.pitch_rate_gain * (input.pitch_rate_rad_s - desired_rate_rad_s)
        } else {
            self.params.pitch_gain * (input.pitch_rad - pitch_command)
                + self.params.pitch_rate_gain * input.pitch_rate_rad_s
        };
        let mut elevator_rad = feedforward_rad + self.trim_integral_rad + inner_rad;
        // Stall protection floor on the alpha proxy.
        let band = self.params.alpha_guard_release_band_m;
        let guard_threshold = if band > 0.0 {
            let fraction =
                ((self.limits.contact_altitude_m + band - input.altitude_m) / band).clamp(0.0, 1.0);
            self.params.alpha_guard_threshold_rad
                + fraction * (self.limits.stall_alpha_rad - self.params.alpha_guard_threshold_rad)
        } else {
            self.params.alpha_guard_threshold_rad
        };
        let guard_threshold = if self.params.guard_speed_coord_rad_per_mps > 0.0 {
            let reference_mps = if self.params.flare_speed_floor_mps > 0.0 {
                self.params.flare_speed_floor_mps
            } else {
                self.params.flare_speed_mps
            };
            let deficit_mps = (reference_mps - input.airspeed_mps).max(0.0);
            (guard_threshold - self.params.guard_speed_coord_rad_per_mps * deficit_mps).max(0.06)
        } else {
            guard_threshold
        };
        self.last_guard_threshold_rad = guard_threshold;
        elevator_rad = elevator_rad.max(alpha_guard_floor_rad(
            alpha_proxy_rad(input),
            guard_threshold,
        ));
        self.elevator_saturated_high = elevator_rad >= ELEVATOR_LIMIT_RAD;
        self.elevator_saturated_low = elevator_rad <= -ELEVATOR_LIMIT_RAD;
        elevator_rad = elevator_rad.clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);
        if self.params.command_tau_s > 0.0 {
            let state = self.command_lp_rad.get_or_insert(elevator_rad);
            let a = dt_s / (self.params.command_tau_s + dt_s);
            *state += a * (elevator_rad - *state);
            elevator_rad = *state;
        }
        // ActuatorCommand slew limit. DOB variant: relax the
        // slew smoothly toward the ceiling as the disturbance
        // estimate grows past the established trim clamp —
        // large estimate, wrong nominal model, attitude
        // authority before quietness.
        let slew_rad_s = if self.params.dob_limit_rad > 0.0 {
            let excess = ((self.trim_integral_rad.abs() - self.params.trim_integral_limit_rad)
                / 0.06)
                .clamp(0.0, 1.0);
            let weight = excess * excess * (3.0 - 2.0 * excess);
            self.params.command_slew_rad_s
                + weight
                    * (self.params.dob_slew_max_rad_s - self.params.command_slew_rad_s).max(0.0)
        } else {
            self.params.command_slew_rad_s
        };
        let max_step = slew_rad_s * dt_s;
        elevator_rad = self.previous_elevator_rad
            + (elevator_rad - self.previous_elevator_rad).clamp(-max_step, max_step);
        self.previous_elevator_rad = elevator_rad;

        // No demand on the CG channel: this law does not move
        // the pilot, and the runner holds the fixed position.
        ActuatorCommand {
            pilot_position_m: None,
            elevator_rad: Some(elevator_rad),
            rudder_rad: Some(rudder_heading_hold(input, self.launch_heading_rad)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::AutopilotParams;

    #[test]
    fn exp_and_flare_coordination_tune_keys_apply() {
        let mut params = AutopilotParams::default();
        assert_eq!(params.exp_decay_lambda_per_s, 0.0);
        assert_eq!(params.flare_speed_floor_mps, 0.0);
        assert_eq!(params.guard_speed_coord_rad_per_mps, 0.0);
        for (key, value) in [
            ("ap-exp-lambda", 0.7),
            ("ap-exp-ff", 0.5),
            ("ap-flare-vfloor", 8.0),
            ("ap-flare-vfloor-gain", 0.1),
            ("ap-guard-vcoord", 0.02),
            ("ap-exp-lambda-flare", 1.2),
            ("ap-exp-lambda-slow", 0.3),
        ] {
            assert!(params.apply_tune(key, value), "{key}");
        }
        assert_eq!(params.exp_decay_lambda_per_s, 0.7);
        assert_eq!(params.flare_speed_floor_mps, 8.0);
        // Clamps keep sweeps inside the designed ranges.
        assert!(params.apply_tune("ap-exp-lambda", 99.0));
        assert_eq!(params.exp_decay_lambda_per_s, 5.0);
        assert_eq!(params.dob_limit_rad, 0.0);
        assert!(params.apply_tune("ap-dob-limit", 0.14));
        assert_eq!(params.dob_limit_rad, 0.14);
    }
}

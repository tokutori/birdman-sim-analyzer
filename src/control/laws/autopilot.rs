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
    /// Excursion-relaxed slew ceiling (rad/s); 0 disables
    /// (default). In Dryden turbulence the quiet slew is the
    /// binding constraint exactly during large pitch
    /// excursions (launch gust, flare gust): a fixed
    /// 0.30 rad/s slew raised the light-turbulence pass rate
    /// 13/20 to 15/20 but tripled elevator travel. Relaxing
    /// the slew only while |pitch rate| or |attitude error|
    /// is large keeps the quiet command in ordinary flight
    /// and spends authority only on excursions.
    pub slew_relax_max_rad_s: f64,
    /// Cap on the alpha-guard elevator floor (rad incidence);
    /// 0 disables (default, established floor up to the
    /// elevator limit). At the launch the alpha proxy reads
    /// high while the sink builds (theta - gamma_air with a
    /// lagging vertical-wind estimate), and the guard floor
    /// (gain 6 per rad of excess) slams the nose down; the
    /// dive steepens the sink, the proxy stays above the
    /// threshold, and the guard keeps pushing — a positive
    /// feedback that flies the aircraft into the water at
    /// about 30 m in light Dryden turbulence. Capping the
    /// floor bounds the unload deflection the guard may
    /// demand on a proxy reading alone.
    pub guard_floor_cap_rad: f64,
    /// Pitch floor (rad) below which the alpha guard fades
    /// out; -1 disables (default). The guard exists to
    /// unload a stalled wing; once the nose is already well
    /// below the horizon the wing is unloading by attitude,
    /// and further guard deflection only steepens the dive
    /// that keeps the alpha proxy high. The fade band is
    /// 0.05 rad above the floor.
    pub guard_pitch_floor_rad: f64,
    /// Launch-phase pitch gain (rad incidence per rad error);
    /// 0 disables (default). The Dryden launch crash needs a
    /// stiff attitude loop only in the first seconds, while a
    /// permanently stiff gain (turb4, 1.3) destabilizes the
    /// aft-CG and IMU-fault (analytic-redundancy lag) axes.
    /// Scheduling the stiff gain over the launch window only
    /// aims to keep the launch recovery without paying the
    /// cruise/flare stability cost.
    pub launch_pitch_gain: f64,
    /// Launch-gain fade duration (s): full launch gain for
    /// the first 40%, smoothstep fade to the cruise gain by
    /// this time.
    pub launch_fade_s: f64,
    /// Extra pitch gain applied only on the nose-down side
    /// (attitude error below -0.02 rad, smoothstep to full at
    /// -0.08 rad); 0 disables (default). The launch crash is
    /// a nose-down excursion; aft-CG / IMU-lag oscillation is
    /// symmetric, so one-sided stiffening spends authority
    /// only where the crash lives.
    pub nosedown_pitch_gain_extra: f64,
    /// Launch-phase guard pitch floor (rad); -1 disables
    /// (default). Fades to `guard_pitch_floor_rad` with the
    /// launch weight, so the guard can release earlier at
    /// launch (turb4 used -0.03 permanently) without giving
    /// up stall protection later in the flight.
    pub guard_pitch_floor_launch_rad: f64,
    /// 1 gates the nose-down extra gain by the launch
    /// weight (launch window only); 0 (default) applies it
    /// for the whole flight. Permanent one-sided stiffening
    /// (turb6) matched turb4 on Dryden and kept aft-CG, but
    /// collapsed the IMU-fault axis: the analytic-redundancy
    /// attitude lag makes even one-sided gain destabilizing
    /// once the IMU is gone, whenever that happens.
    pub nosedown_launch_only: f64,
    /// Launch-phase pitch-rate gain (rad incidence per
    /// rad/s); 0 disables (default). The cruise rate gain is
    /// weakened in the turbulence variants so the loop does
    /// not chase gust pitch rate, but at the launch the
    /// nose-down rate build is the crash precursor, so the
    /// launch window can carry a stiffer rate gain that
    /// fades to the cruise value.
    pub launch_pitch_rate_gain: f64,
    /// MacCready speed-to-fly gain (m/s of commanded cruise
    /// speed per m/s of sustained excess energy-height decay);
    /// 0 disables (default). The survival division's
    /// composite/shear level-1 failures are sustained-downdraft
    /// realizations (seed 1009: mean vertical gust +0.24 m/s,
    /// about the nominal sink, for the whole flight; every
    /// controller lands near 125 m), where the distance-optimal
    /// speed is faster than the calm-air cruise: ground glide
    /// Vg/(sink(V)+w) peaks well above the min-sink speed once
    /// w is a few tenths. The excess decay is the slow-filtered
    /// energy-height rate beyond the commanded decay, so
    /// constant pitot/altitude biases do not corrupt it.
    pub maccready_gain: f64,
    /// Excess-decay estimate time constant (s); the 2.5 s
    /// default targets sustained downdraft, but a discrete
    /// cell is crossed in a few seconds, so a faster estimate
    /// may react inside the cell.
    pub maccready_tau_s: f64,
    /// Cap on the commanded-speed increase (m/s).
    pub maccready_cap_mps: f64,
    /// Altitude band (m) over which the term fades in above
    /// flare_start + 2 m; narrower keeps it active lower.
    pub maccready_fade_m: f64,
    /// Capture the launch heading from the first estimated
    /// frame instead of trusting the constructed nominal:
    /// 1 enables. The heading hold then keeps the actual
    /// exit heading; without it an exit-heading offset is
    /// fought by the rudder for the whole flight.
    pub capture_launch_heading: f64,
    /// Pitch-command low-pass tau inside the flare band (s);
    /// 0 keeps the cruise tau (default). The flare outer
    /// loop reads the sink estimate, whose noise the sink
    /// gain connects to the pitch command; slowing only the
    /// flare pitch command calms the float oscillation
    /// without slowing launch/gust attitude recovery.
    pub flare_pitch_command_tau_s: f64,
    /// Sink-estimate low-pass tau for the flare sink term
    /// (s); 0 disables (default). Filtering the sink input
    /// keeps the sink gain's steady authority (downdraft
    /// response) while removing estimator noise from the
    /// pitch command.
    pub flare_sink_tau_s: f64,
    /// Extra pitch-rate damping gain on the low-passed pitch
    /// rate only (rad incidence per rad/s); 0 disables
    /// (default). The plain rate gain follows estimator
    /// noise above about 0.5 Hz, so raising it to damp the
    /// phugoid band (about 0.1 Hz) re-excites the elevator
    /// at high frequency; this term adds damping where the
    /// phugoid lives and is filtered out above it. The
    /// low-pass phase lag at 0.1 Hz is about 27 deg at the
    /// default tau, so part of the term acts as attitude
    /// stiffness there.
    pub pitch_rate_lf_gain: f64,
    /// Low-pass tau (s) for the pitch-rate LF term.
    pub pitch_rate_lf_tau_s: f64,
    /// Monotone flare reference leak (m/s); 0 disables
    /// (default, strict minimum-so-far). With a leak the
    /// reference altitude may rise back toward the filtered
    /// altitude at at most this rate, so a sustained
    /// balloon-up eventually restores the pitch-down
    /// schedule response that the strict ratchet removes,
    /// while short noise excursions stay blocked.
    pub flare_monotone_leak_mps: f64,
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
            slew_relax_max_rad_s: 0.0,
            guard_floor_cap_rad: 0.0,
            guard_pitch_floor_rad: -1.0,
            launch_pitch_gain: 0.0,
            launch_fade_s: 8.0,
            nosedown_pitch_gain_extra: 0.0,
            guard_pitch_floor_launch_rad: -1.0,
            nosedown_launch_only: 0.0,
            launch_pitch_rate_gain: 0.0,
            maccready_gain: 0.0,
            maccready_tau_s: 2.5,
            maccready_cap_mps: 1.5,
            maccready_fade_m: 4.0,
            capture_launch_heading: 0.0,
            flare_pitch_command_tau_s: 0.0,
            flare_sink_tau_s: 0.0,
            pitch_rate_lf_gain: 0.0,
            pitch_rate_lf_tau_s: 0.8,
            flare_monotone_leak_mps: 0.0,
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
            "ap-slew-relax-max" => self.slew_relax_max_rad_s = value.clamp(0.0, 1.0),
            "ap-guard-floor-cap" => self.guard_floor_cap_rad = value.clamp(0.0, 0.19),
            "ap-guard-pitch-floor" => self.guard_pitch_floor_rad = value.clamp(-1.0, 0.2),
            "ap-ktheta-launch" => self.launch_pitch_gain = value.clamp(0.0, 3.0),
            "ap-launch-fade-s" => self.launch_fade_s = value.clamp(0.5, 30.0),
            "ap-ktheta-nosedown" => self.nosedown_pitch_gain_extra = value.clamp(0.0, 3.0),
            "ap-guard-pitch-floor-launch" => {
                self.guard_pitch_floor_launch_rad = value.clamp(-1.0, 0.2)
            }
            "ap-ktheta-nosedown-launch" => self.nosedown_launch_only = value.clamp(0.0, 1.0),
            "ap-kq-launch" => self.launch_pitch_rate_gain = value.clamp(0.0, 3.0),
            "ap-maccready-k" => self.maccready_gain = value.clamp(0.0, 4.0),
            "ap-maccready-tau" => self.maccready_tau_s = value.clamp(0.1, 10.0),
            "ap-maccready-cap" => self.maccready_cap_mps = value.clamp(0.0, 4.0),
            "ap-maccready-fade" => self.maccready_fade_m = value.clamp(0.1, 20.0),
            "ap-capture-heading" => self.capture_launch_heading = value.clamp(0.0, 1.0),
            "ap-theta-tau-flare" => self.flare_pitch_command_tau_s = value.clamp(0.0, 3.0),
            "ap-sink-tau" => self.flare_sink_tau_s = value.clamp(0.0, 3.0),
            "ap-kq-lf" => self.pitch_rate_lf_gain = value.clamp(0.0, 3.0),
            "ap-kq-lf-tau" => self.pitch_rate_lf_tau_s = value.clamp(0.05, 3.0),
            "ap-flare-monotone-leak" => self.flare_monotone_leak_mps = value.clamp(0.0, 1.0),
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
    heading_captured: bool,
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
    /// Whether the guard floor pushed the elevator demand
    /// up at the most recent update (binding), for guard
    /// evaluation. Recorded at the floor application,
    /// before command filtering/slew attenuate it.
    last_guard_floor_binding: bool,
    /// Previous low-passed pitch command and its filtered
    /// rate, for the exponential-decay reference feedforward.
    previous_pitch_command_rad: Option<f64>,
    pitch_command_rate_rad_s: f64,
    /// Elapsed flight time (s), for launch-phase scheduling.
    elapsed_s: f64,
    /// Slow-filtered excess energy-height decay (m/s) for the
    /// MacCready speed-to-fly term.
    maccready_excess_mps: f64,
    /// Low-passed sink estimate for the flare sink term.
    flare_sink_lp_mps: Option<f64>,
    /// Low-passed pitch rate for the LF damping term.
    pitch_rate_lp_rad_s: Option<f64>,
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
            heading_captured: false,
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
            last_guard_floor_binding: false,
            previous_pitch_command_rad: None,
            pitch_command_rate_rad_s: 0.0,
            elapsed_s: 0.0,
            maccready_excess_mps: 0.0,
            flare_sink_lp_mps: None,
            pitch_rate_lp_rad_s: None,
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
    fn preset_elevator_rad(&mut self, elevator_rad: f64) {
        self.previous_elevator_rad = elevator_rad.clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);
    }

    fn alpha_guard_threshold_rad(&self) -> f64 {
        self.last_guard_threshold_rad
    }

    fn guard_floor_binding(&self) -> bool {
        self.last_guard_floor_binding
    }

    fn step(&mut self, input: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        if self.params.capture_launch_heading > 0.0 && !self.heading_captured {
            self.launch_heading_rad = input.heading_rad;
            self.heading_captured = true;
        }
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
            if self.params.flare_monotone_leak_mps > 0.0 {
                *reference = (*reference + self.params.flare_monotone_leak_mps * dt_s)
                    .min(*filtered_altitude);
            }
            *reference
        } else {
            lead_altitude_m
        };
        let mut scheduled_speed = self.commanded_speed_mps(schedule_altitude_m, input.headwind_mps);
        // MacCready speed-to-fly: sustained excess energy decay
        // (downdraft) raises the cruise command; the flare
        // schedule is untouched.
        if self.params.maccready_gain > 0.0
            && schedule_altitude_m >= self.params.flare_start_altitude_m
        {
            // Altitude fade: speeding up low, with the flare
            // already owed, dives the remaining height away
            // (gain 2 at seed 1009: 134 m to 62 m); the term
            // only earns above the flare neighbourhood.
            let weight = ((schedule_altitude_m - (self.params.flare_start_altitude_m + 2.0))
                / self.params.maccready_fade_m)
                .clamp(0.0, 1.0);
            scheduled_speed += weight
                * (self.params.maccready_gain * self.maccready_excess_mps.clamp(0.0, 2.0))
                    .min(self.params.maccready_cap_mps);
        }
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
        // Slow excess-decay estimate for speed-to-fly (2.5 s:
        // sustained downdraft, not a single gust or the launch
        // transient). Frozen outside the cruise band so the
        // flare's own energy decay does not feed it.
        if input.altitude_m > self.params.flare_start_altitude_m + 1.0 && self.elapsed_s > 2.0 {
            let excess = -self.energy_rate_mps - self.params.energy_sink_command_mps;
            let alpha = dt_s / (self.params.maccready_tau_s + dt_s);
            self.maccready_excess_mps += alpha * (excess - self.maccready_excess_mps);
        }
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
            let sink_lp = self.flare_sink_lp_mps.get_or_insert(input.sink_mps);
            let sink_alpha = dt_s / (self.params.flare_sink_tau_s + dt_s);
            *sink_lp += sink_alpha * (input.sink_mps - *sink_lp);
            pitch_command_raw += entry_weight
                * self.params.sink_pitch_gain_rad_per_mps
                * (*sink_lp - sink_command_mps);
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
        let pitch_tau_s = if self.params.flare_pitch_command_tau_s > 0.0 {
            let entry = ((self.params.flare_start_altitude_m + 0.5 - lead_altitude_m) / 0.5)
                .clamp(0.0, 1.0);
            let weight = entry * entry * (3.0 - 2.0 * entry);
            self.params.pitch_command_tau_s
                + weight * (self.params.flare_pitch_command_tau_s - self.params.pitch_command_tau_s)
        } else {
            self.params.pitch_command_tau_s
        };
        let alpha = dt_s / (pitch_tau_s + dt_s);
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
        // Trim feedforward compensates against the pilot
        // position the observation actually reports, so a
        // measured CG offset from the built-in fixed
        // position is absorbed here instead of presenting
        // as a permanent trim error. Without a pilot-
        // position observation the fixed position stands.
        let pilot_position_m = input
            .pilot_position_m
            .unwrap_or(self.fixed_pilot_position_m);
        let feedforward_raw =
            self.params.trim_feedforward_rad_per_m * (trim_pilot_position_m - pilot_position_m);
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
            let error_rad = input.pitch_rad - pitch_command;
            let mut gain = self.params.pitch_gain;
            if self.params.launch_pitch_gain > 0.0 {
                let weight = launch_weight(self.elapsed_s, self.params.launch_fade_s);
                gain += weight * (self.params.launch_pitch_gain - gain);
            }
            if self.params.nosedown_pitch_gain_extra > 0.0 && error_rad < -0.02 {
                let f = ((-error_rad - 0.02) / 0.06).clamp(0.0, 1.0);
                let gate = if self.params.nosedown_launch_only > 0.5 {
                    launch_weight(self.elapsed_s, self.params.launch_fade_s)
                } else {
                    1.0
                };
                gain += gate * f * f * (3.0 - 2.0 * f) * self.params.nosedown_pitch_gain_extra;
            }
            let mut rate_gain = self.params.pitch_rate_gain;
            if self.params.launch_pitch_rate_gain > 0.0 {
                let weight = launch_weight(self.elapsed_s, self.params.launch_fade_s);
                rate_gain += weight * (self.params.launch_pitch_rate_gain - rate_gain);
            }
            let mut inner = gain * error_rad + rate_gain * input.pitch_rate_rad_s;
            if self.params.pitch_rate_lf_gain > 0.0 {
                let lp = self
                    .pitch_rate_lp_rad_s
                    .get_or_insert(input.pitch_rate_rad_s);
                let a = dt_s / (self.params.pitch_rate_lf_tau_s + dt_s);
                *lp += a * (input.pitch_rate_rad_s - *lp);
                inner += self.params.pitch_rate_lf_gain * *lp;
            }
            inner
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
        let mut guard_floor_rad = alpha_guard_floor_rad(alpha_proxy_rad(input), guard_threshold);
        if self.params.guard_floor_cap_rad > 0.0 {
            guard_floor_rad = guard_floor_rad.min(self.params.guard_floor_cap_rad);
        }
        let guard_pitch_floor_rad = if self.params.guard_pitch_floor_launch_rad > -0.99 {
            let weight = launch_weight(self.elapsed_s, self.params.launch_fade_s);
            self.params.guard_pitch_floor_rad
                + weight
                    * (self.params.guard_pitch_floor_launch_rad - self.params.guard_pitch_floor_rad)
        } else {
            self.params.guard_pitch_floor_rad
        };
        if guard_pitch_floor_rad > -0.99 {
            // Fade the guard out as the nose drops through
            // the pitch floor: attitude already unloads the
            // wing there, and the guard would only steepen
            // the dive that holds the alpha proxy high.
            let weight = ((input.pitch_rad - guard_pitch_floor_rad) / 0.05).clamp(0.0, 1.0);
            let weight = weight * weight * (3.0 - 2.0 * weight);
            guard_floor_rad = -ELEVATOR_LIMIT_RAD + weight * (guard_floor_rad + ELEVATOR_LIMIT_RAD);
        }
        self.last_guard_floor_binding = guard_floor_rad > elevator_rad;
        elevator_rad = elevator_rad.max(guard_floor_rad);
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
        let mut slew_rad_s = if self.params.dob_limit_rad > 0.0 {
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
        if self.params.slew_relax_max_rad_s > slew_rad_s {
            // Excursion measure: pitch rate past 0.10 rad/s
            // (about 5.7 deg/s, beyond ordinary cruise
            // oscillation) or attitude error past 0.08 rad,
            // saturating at twice either threshold.
            let excursion = (input.pitch_rate_rad_s.abs() / 0.10)
                .max((input.pitch_rad - pitch_command).abs() / 0.08);
            let excess = (excursion - 1.0).clamp(0.0, 1.0);
            let weight = excess * excess * (3.0 - 2.0 * excess);
            slew_rad_s += weight * (self.params.slew_relax_max_rad_s - slew_rad_s);
        }
        let max_step = slew_rad_s * dt_s;
        elevator_rad = self.previous_elevator_rad
            + (elevator_rad - self.previous_elevator_rad).clamp(-max_step, max_step);
        self.previous_elevator_rad = elevator_rad;

        self.elapsed_s += dt_s;
        // No demand on the CG channel: this law does not move
        // the pilot, and the runner holds the fixed position.
        ActuatorCommand {
            pilot_position_m: None,
            elevator_rad: Some(elevator_rad),
            rudder_rad: Some(rudder_heading_hold(input, self.launch_heading_rad)),
        }
    }
}

/// Launch scheduling weight: 1 for the first 40% of the
/// fade duration, smoothstep to 0 at the end.
fn launch_weight(elapsed_s: f64, fade_s: f64) -> f64 {
    let f = ((elapsed_s - 0.4 * fade_s) / (0.6 * fade_s)).clamp(0.0, 1.0);
    1.0 - f * f * (3.0 - 2.0 * f)
}

#[cfg(test)]
mod tests {
    use super::{AutopilotParams, ElevatorAutopilot};
    use crate::control::laws::state_feedback::Gains;
    use crate::control::{AlphaSource, ControlLaw, EstimatedState, TrimPoint};

    fn autopilot() -> ElevatorAutopilot {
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
        ElevatorAutopilot::new(
            trim_table,
            0.0,
            Gains::default().schedule,
            0.0,
            AutopilotParams::default(),
        )
    }

    fn state(alpha_rad: f64, pitch_rad: f64, pilot_position_m: Option<f64>) -> EstimatedState {
        EstimatedState {
            airspeed_mps: 9.25,
            altitude_m: 8.0,
            pitch_rad,
            heading_rad: 0.0,
            pitch_rate_rad_s: 0.0,
            yaw_rate_rad_s: 0.0,
            alpha_rad: Some(alpha_rad),
            alpha_source: AlphaSource::EstimatedFromTrajectory,
            sink_mps: 0.25,
            headwind_mps: 0.0,
            pilot_position_m,
        }
    }

    /// Trim feedforward compensates against the observed
    /// pilot position: a pilot 0.1 m forward of the fixed
    /// position reduces the feedforward by kff * 0.1 rad,
    /// while no observation keeps the fixed-position form.
    #[test]
    fn trim_feedforward_observes_pilot_position() {
        // dt 1 s: the command slew cannot mask the step.
        let mut fixed = autopilot();
        let baseline = fixed
            .step(&state(0.05, 0.0, None), 1.0)
            .elevator_rad
            .unwrap();
        let mut observed = autopilot();
        let compensated = observed
            .step(&state(0.05, 0.0, Some(0.1)), 1.0)
            .elevator_rad
            .unwrap();
        let expected = -AutopilotParams::default().trim_feedforward_rad_per_m * 0.1;
        assert!(
            (compensated - baseline - expected).abs() < 1e-12,
            "baseline {baseline}, compensated {compensated}"
        );
        // Observed at the fixed position: identical command.
        let mut at_fixed = autopilot();
        let same = at_fixed
            .step(&state(0.05, 0.0, Some(0.0)), 1.0)
            .elevator_rad
            .unwrap();
        assert_eq!(same, baseline);
    }

    /// Guard-floor binding is reported only when the floor
    /// actually pushes the demand up: alpha beyond the
    /// threshold with the law already commanding above the
    /// floor is exceedance, not intervention.
    #[test]
    fn guard_floor_binding_requires_the_floor_to_push() {
        // Alpha beyond threshold, pitch at command: the
        // floor is the binding term.
        let mut law = autopilot();
        law.step(&state(0.16, 0.0, None), 0.02);
        assert!(law.guard_floor_binding());
        // Alpha beyond threshold but a large nose-up pitch
        // error already commands far above the floor.
        let mut law = autopilot();
        law.step(&state(0.16, 0.5, None), 0.02);
        assert!(!law.guard_floor_binding());
        // Alpha inside the threshold: never binding.
        let mut law = autopilot();
        law.step(&state(0.05, 0.0, None), 0.02);
        assert!(!law.guard_floor_binding());
    }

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
            ("ap-guard-floor-cap", 0.05),
            ("ap-guard-pitch-floor", -0.14),
            ("ap-ktheta-launch", 1.3),
            ("ap-launch-fade-s", 8.0),
            ("ap-ktheta-nosedown", 0.6),
            ("ap-guard-pitch-floor-launch", -0.03),
            ("ap-ktheta-nosedown-launch", 1.0),
            ("ap-kq-launch", 0.75),
            ("ap-theta-tau-flare", 0.6),
            ("ap-sink-tau", 0.5),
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

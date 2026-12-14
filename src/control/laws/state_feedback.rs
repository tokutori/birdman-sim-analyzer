//! State-feedback distance-strategy law (sf-v1..sf-v5 and the
//! rejected alternatives), flown under any division mask through
//! channel allocation. Pure Rust: the only airframe quantities it
//! reads come through [`AirframeLimits`].

use crate::control::{
    ALPHA_GUARD_RAD, ActuatorCommand, AirframeLimits, AlphaSource, ELEVATOR_ALPHA_GUARD_FLOOR_GAIN,
    ELEVATOR_LIMIT_RAD, EstimatedState, PILOT_COMMAND_LIMIT_M, RUDDER_LIMIT_RAD,
    SPEED_DERIVATIVE_TAU_S, TrimPoint, wrap_pi,
};

/// Shape of the flare speed ramp as a function of the altitude
/// fraction `f` (1 at the flare start altitude, 0 at water contact).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlareShape {
    /// Linear in altitude. The initial revision; the slope
    /// discontinuity at flare entry excited a pitch-rate wave.
    Linear,
    /// Ease-out fraction `2f - f^2` (zero slope at the flare entry).
    /// Current shape: removes the entry discontinuity.
    EaseOut,
    /// Smoothstep fraction `3f^2 - 2f^3`. Rejected revision: the
    /// steeper mid-ramp slope worsened the pitch-rate wave and cut
    /// the contact alpha margin.
    Smoothstep,
}

/// How the state-feedback output is allocated between the two
/// pitch channels (CG movement and elevator). This is law
/// internals: which channels actually move is the division mask,
/// enforced by the runner — the same allocation can fly under
/// any mask, with disallowed demands overwritten.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Allocation {
    /// Speed by CG: the whole law (trim feedforward plus every
    /// feedback term) drives the pilot position; the elevator
    /// demand is the separate attitude hold (used when the mask
    /// allows the elevator, overwritten when it does not). The
    /// sf-* revisions.
    #[default]
    Cg,
    /// Speed by elevator: the pilot-position demand is the fixed
    /// [`Gains::fixed_pilot_position_m`] and the whole law, as a
    /// pilot-position-equivalent deviation from that fixing,
    /// drives the elevator incidence through
    /// [`Gains::elevator_equivalent_gain_rad_per_m`].
    Elevator,
    /// Split: the low-frequency part (trim feedforward of the
    /// speed schedule plus the proportional speed term) drives
    /// the CG, and the high-frequency part (speed derivative,
    /// pitch rate, pitch attitude and flare sink damping) drives
    /// the elevator through the equivalent gain.
    Split,
}

/// Commanded-speed schedule parameters: what speed to fly at each
/// altitude and wind, independent of how the feedback tracks it.
/// Speeds in m/s, altitudes in m.
#[derive(Clone, Copy, Debug)]
pub struct Schedule {
    /// Cruise commanded airspeed (m/s), held until the flare.
    pub cruise_speed_mps: f64,
    /// Commanded airspeed at water contact (m/s); the schedule ramps from
    /// the cruise speed down to this value over the flare height band.
    pub flare_speed_mps: f64,
    /// CG altitude (m) at which the flare ramp starts.
    pub flare_start_altitude_m: f64,
    /// Cruise-speed increase per m/s of headwind (MacCready-style
    /// ground-glide correction): the effective cruise commanded speed
    /// is `cruise_speed_mps + headwind_cruise_gain * headwind_mps`,
    /// with the headwind taken from the estimated state
    /// ([`EstimatedState::headwind_mps`]), never from the gains.
    pub headwind_cruise_gain: f64,
    /// Flare ramp shape (see [`FlareShape`]).
    pub flare_shape: FlareShape,
    /// CG altitude (m) where a pre-flare speed reduction in the
    /// ground-effect band starts; 0 disables it. Rejected revision:
    /// swept settings (start 3-5 m, target 8.6-9.2 m/s) all lost
    /// distance, kept selectable for comparison.
    pub preflare_start_altitude_m: f64,
    /// Commanded speed (m/s) the pre-flare reduction reaches at the
    /// flare start altitude.
    pub preflare_speed_mps: f64,
    /// Apply the wind cruise correction symmetrically (slow down in
    /// a tailwind). Rejected revision: tailwind deceleration lost
    /// distance, so the current law corrects headwind only.
    pub tailwind_correction: bool,
    /// Exponential-flare sink command coefficient k (1/s): in the
    /// flare band the commanded sink rate is `k * (h - h_floor)`,
    /// so altitude approaches the floor exponentially instead of
    /// following a fixed altitude ramp. 0 disables the sink command
    /// (the schedule-only flare of sf-v3 and earlier).
    pub flare_sink_rate_gain_per_s: f64,
    /// Floor altitude (m) of the exponential flare sink command.
    pub flare_floor_altitude_m: f64,
    /// Cruise-speed bonus (m/s) at high altitude, tapering to zero
    /// at the flare start altitude: descend faster where induced
    /// drag is high, decelerate only inside ground effect.
    pub high_altitude_cruise_bonus_mps: f64,
    /// Cap the exponential-flare sink command at the sink rate
    /// captured when the flare band is entered. Without the cap the
    /// command at the band entry (k * (h_entry - h_floor), clamped)
    /// is deeper than the cruise sink rate, and the sink damping
    /// term steps the pilot forward into a dive to close the gap.
    pub flare_sink_entry_cap: bool,
    /// Time constant (s) of a first-order lag on the commanded
    /// speed during the cruise phase, starting from the launch
    /// airspeed: the commanded speed ramps up to the cruise
    /// schedule instead of stepping to it at t = 0, suppressing
    /// the launch speed overshoot. 0 disables the ramp.
    pub launch_speed_ramp_tau_s: f64,
}

impl Schedule {
    /// Effective cruise commanded speed (m/s) including the headwind
    /// correction for the estimated headwind.
    pub fn effective_cruise_speed_mps(&self, headwind_mps: f64) -> f64 {
        // The correction is capped: beyond about 10.7 m/s the trim
        // alpha goes negative and the polar's glide ratio collapses
        // (measured: cruise 11.3 m/s in a 2 m/s headwind loses about
        // 80 m against cruise 10.7 m/s).
        const WIND_CRUISE_CAP_MPS: f64 = 10.7;
        let raw = self.headwind_cruise_gain * headwind_mps;
        let correction = if self.tailwind_correction {
            raw.min((WIND_CRUISE_CAP_MPS - self.cruise_speed_mps).max(0.0))
        } else {
            raw.clamp(0.0, (WIND_CRUISE_CAP_MPS - self.cruise_speed_mps).max(0.0))
        };
        self.cruise_speed_mps + correction
    }
}

/// Feedback gains: how deviations from the schedule and trim are
/// turned into a pilot-position-equivalent command.
#[derive(Clone, Copy, Debug)]
pub struct Feedback {
    /// CG speed proportional gain: metres of pilot travel per m/s of
    /// speed error (positive error = too slow = move forward).
    pub cg_proportional_m_per_mps: f64,
    /// CG speed-derivative gain: metres per (m/s²) of filtered airspeed
    /// derivative, applied with negative sign (decelerating = move
    /// forward). Phase lead against the phugoid.
    pub cg_derivative_m_per_mps2: f64,
    /// CG pitch-rate gain: metres per rad/s of pitch rate (nose rising =
    /// move forward). Phugoid damping.
    pub cg_pitch_rate_m_per_rad_s: f64,
    /// CG pitch-attitude gain: metres per rad of pitch error from the
    /// commanded speed's trim pitch (nose above trim = move forward).
    pub cg_pitch_m_per_rad: f64,
    /// CG angle-of-attack guard gain: metres of forward travel per rad of
    /// datum alpha beyond the guard threshold.
    pub cg_alpha_guard_m_per_rad: f64,
    /// Elevator pitch-attitude gain: rad of incidence per rad of pitch error.
    pub elevator_pitch_gain: f64,
    /// Elevator pitch-rate damping: rad of incidence per rad/s.
    pub elevator_rate_gain: f64,
    /// Rudder heading gain: rad of incidence per rad of heading error.
    pub rudder_heading_gain: f64,
    /// Rudder yaw-rate damping: rad of incidence per rad/s.
    pub rudder_rate_gain: f64,
    /// Sink-rate damping gain: metres of pilot travel per m/s of
    /// (commanded sink - actual sink) in the flare band. Sinking
    /// faster than commanded moves the pilot back (nose up);
    /// floating above the command moves the pilot forward. This is
    /// the damper against the ground-effect altitude bounce.
    pub sink_damping_m_per_mps: f64,
    /// Scale the flare feedback terms by `(V_ref / V)^2` (dynamic
    /// pressure normalization, `V_ref` the schedule cruise speed),
    /// keeping the damping ratio roughly constant as the flare
    /// decelerates.
    pub dynamic_pressure_normalization: bool,
    /// Subtract the steady pitch rate required by the decelerating
    /// trim (`q_ff = d(alpha_trim)/dt`) from the pitch-rate feedback,
    /// so the feedback only cancels deviations.
    pub pitch_rate_feedforward: bool,
    /// Altitude band (m above the contact altitude) over which the
    /// angle-of-attack guard threshold is released from the guard
    /// value up to the stall break. 0 keeps the guard fixed.
    pub alpha_guard_release_band_m: f64,
    /// Extra speed-derivative gain (m per m/s²) applied just after
    /// launch, decaying with a 3 s time constant, to suppress the
    /// launch speed overshoot. 0 disables it.
    pub launch_derivative_boost_m_per_mps2: f64,
    /// Alpha source the guard terms read (see
    /// [`AlphaSource`]). Set from the observation plan by the
    /// factory, never independently: realistic sensors force
    /// [`AlphaSource::EstimatedFromTrajectory`], so the guard
    /// cannot silently vanish for lack of a direct value.
    pub alpha_source: AlphaSource,
}

/// Channel allocation parameters: how the law's output is split
/// between CG movement and elevator.
#[derive(Clone, Copy, Debug)]
pub struct AllocationParams {
    /// Which allocation the law uses (see [`Allocation`]).
    pub mode: Allocation,
    /// Elevator incidence (rad) per metre of pilot-position-
    /// equivalent deviation, for the elevator-only and combined
    /// allocations. Moment equivalence at cruise: 0.1 m of pilot
    /// travel shifts the composite CG by about 0.055 m (about
    /// 56 N·m), and the elevator gives about 1190 N·m per rad, so
    /// the equivalent gain is about 0.47 rad/m before tuning.
    pub elevator_equivalent_gain_rad_per_m: f64,
    /// Pilot position (m) the elevator-speed allocation assumes
    /// fixed; the factory sets it to the exit-speed trim the
    /// flight starts from (the runner holds the same fixing when
    /// the mask disallows CG movement).
    pub fixed_pilot_position_m: f64,
    /// Fraction of the damping terms allocated to the elevator
    /// under the split allocation; the rest stays on the CG.
    pub damping_elevator_fraction: f64,
}

/// Controller parameters, split by role: the commanded-speed
/// [`Schedule`], the [`Feedback`] gains and the channel
/// [`AllocationParams`]. Construct per revision with
/// [`Gains::for_revision`]; [`Gains::default`] is the current
/// revision, matching [`StateFeedbackRevision::default`].
#[derive(Clone, Copy, Debug)]
pub struct Gains {
    pub schedule: Schedule,
    pub feedback: Feedback,
    pub allocation: AllocationParams,
}

impl Default for Gains {
    fn default() -> Self {
        Self::for_revision(StateFeedbackRevision::default())
    }
}

impl Gains {
    /// Offset (m/s) of the tuned cruise speed above the best-glide speed:
    /// commanded-speed runs shift the whole schedule by their target.
    pub const CRUISE_OFFSET_MPS: f64 = 0.10;

    /// The parameter set of one state-feedback revision.
    ///
    /// The feedback gains were tuned by random search (800 simulated
    /// CG-only flights from the Ryukai exit state, scored on distance
    /// with oscillation penalties), then rounded, and never changed
    /// afterwards; revisions differ only in the schedule and the
    /// flare/launch feedback terms. The headwind cruise correction
    /// (0.45 m/s per m/s, capped at 10.7 m/s) and the ease-out flare
    /// ramp from 2.0 m were swept after the initial tuning: the wind
    /// correction adds about 5.5 m at 2 m/s headwind and about 16 m
    /// at 4 m/s (both exit states tested), and the ease-out entry
    /// cuts the flare pitch-rate wave from +1.44/-0.48 to
    /// +0.87/-0.03 deg/s while adding about 0.8 m and lowering the
    /// contact alpha to about 8.17 deg (stall break 8.55 deg).
    /// Pre-lowering the commanded speed in the ground-effect band
    /// above the flare was also swept and lost distance at every
    /// setting, so the schedule holds cruise until the flare.
    pub fn for_revision(revision: StateFeedbackRevision) -> Self {
        // Schedule and revision-dependent feedback terms start from
        // the sf-v3 set; each revision then overrides its own.
        let mut gains = Self {
            schedule: Schedule {
                cruise_speed_mps: 9.35,
                flare_speed_mps: 6.95,
                flare_start_altitude_m: 2.00,
                headwind_cruise_gain: 0.45,
                flare_shape: FlareShape::EaseOut,
                preflare_start_altitude_m: 0.0,
                preflare_speed_mps: 0.0,
                tailwind_correction: false,
                flare_sink_rate_gain_per_s: 0.0,
                flare_floor_altitude_m: AirframeLimits::default().contact_altitude_m,
                high_altitude_cruise_bonus_mps: 0.0,
                flare_sink_entry_cap: false,
                launch_speed_ramp_tau_s: 0.0,
            },
            feedback: Feedback {
                cg_proportional_m_per_mps: 0.045,
                cg_derivative_m_per_mps2: 0.085,
                cg_pitch_rate_m_per_rad_s: 0.80,
                cg_pitch_m_per_rad: 0.07,
                cg_alpha_guard_m_per_rad: 0.30,
                elevator_pitch_gain: 0.6,
                elevator_rate_gain: 0.3,
                rudder_heading_gain: 0.6,
                rudder_rate_gain: 0.4,
                sink_damping_m_per_mps: 0.0,
                dynamic_pressure_normalization: false,
                pitch_rate_feedforward: false,
                alpha_guard_release_band_m: 0.0,
                launch_derivative_boost_m_per_mps2: 0.0,
                alpha_source: AlphaSource::Direct,
            },
            allocation: AllocationParams {
                mode: Allocation::Cg,
                elevator_equivalent_gain_rad_per_m: 0.90,
                fixed_pilot_position_m: 0.0,
                damping_elevator_fraction: 0.15,
            },
        };
        match revision {
            StateFeedbackRevision::V1Initial => {
                gains.schedule.flare_start_altitude_m = 1.85;
                gains.schedule.flare_shape = FlareShape::Linear;
                gains.schedule.headwind_cruise_gain = 0.0;
            }
            StateFeedbackRevision::V2EaseOutFlare => {
                gains.schedule.headwind_cruise_gain = 0.0;
            }
            StateFeedbackRevision::V3WindSchedule => {}
            StateFeedbackRevision::V4ExponentialFlare
            | StateFeedbackRevision::V5TransientSmoothing => {
                gains.schedule.flare_sink_rate_gain_per_s = 0.35;
                gains.schedule.flare_floor_altitude_m = 1.28;
                gains.feedback.sink_damping_m_per_mps = 0.2;
                gains.feedback.dynamic_pressure_normalization = true;
                gains.feedback.alpha_guard_release_band_m = 0.2;
                gains.feedback.launch_derivative_boost_m_per_mps2 = 0.05;
                if revision == StateFeedbackRevision::V5TransientSmoothing {
                    gains.schedule.flare_sink_entry_cap = true;
                    gains.schedule.launch_speed_ramp_tau_s = 0.3;
                }
            }
            StateFeedbackRevision::RejectedSmoothstep => {
                gains.schedule.flare_shape = FlareShape::Smoothstep;
            }
            StateFeedbackRevision::RejectedPreDeceleration => {
                gains.schedule.preflare_start_altitude_m = 4.0;
                gains.schedule.preflare_speed_mps = 8.9;
            }
            StateFeedbackRevision::RejectedTailwindCorrection => {
                gains.schedule.tailwind_correction = true;
            }
        }
        gains
    }

    /// The tuned feedback gains with the schedule shifted to a different
    /// cruise speed (flare speed capped at the cruise speed).
    pub fn with_cruise_speed(mut self, cruise_speed_mps: f64) -> Self {
        self.schedule.cruise_speed_mps = cruise_speed_mps;
        self.schedule.flare_speed_mps = self.schedule.flare_speed_mps.min(cruise_speed_mps);
        self
    }

    /// The tuned feedback gains holding one constant speed (no flare):
    /// the trim-speed run, representing the game's built-in controller.
    pub fn constant_speed(speed_mps: f64) -> Self {
        let mut gains =
            Self::for_revision(StateFeedbackRevision::V3WindSchedule).with_cruise_speed(speed_mps);
        gains.schedule.flare_speed_mps = speed_mps;
        // One constant speed means no wind correction either.
        gains.schedule.headwind_cruise_gain = 0.0;
        gains.allocation.mode = Allocation::Cg;
        gains
    }
}

/// Automatic CG + steering controller. The commanded airspeed follows the
/// schedule in [`Gains`]: cruise speed until the flare band, then a linear
/// ramp in altitude down to the flare speed at water contact.
pub struct AutoController {
    gains: Gains,
    limits: AirframeLimits,
    /// Trim table sorted by speed, for feedforward interpolation.
    trim_table: Vec<TrimPoint>,
    launch_heading_rad: f64,
    previous_airspeed_mps: Option<f64>,
    filtered_speed_derivative_mps2: f64,
    /// Elapsed time since controller creation (s), for the launch
    /// overshoot suppression decay.
    elapsed_s: f64,
    /// Previous trim alpha at the commanded speed (rad), for the
    /// pitch-rate feedforward derivative.
    previous_trim_alpha_rad: Option<f64>,
    /// Filtered trim-alpha derivative (rad/s): the steady pitch
    /// rate the decelerating flare requires.
    filtered_trim_alpha_derivative_rad_s: f64,
    /// Flare phase machine: representative entry sink and
    /// re-entry handling for the sink-command cap (see
    /// `Schedule::flare_sink_entry_cap`).
    flare: crate::control::laws::flare::FlareStateMachine,
    /// Lagged commanded speed (m/s) of the launch speed ramp (see
    /// `Schedule::launch_speed_ramp_tau_s`).
    ramped_commanded_speed_mps: Option<f64>,
    /// Effective guard threshold at the most recent update
    /// (altitude-released), for guard evaluation.
    last_guard_threshold_rad: f64,
    /// Whether the elevator guard floor pushed the demand
    /// up at the most recent update (binding), for guard
    /// evaluation. The allocated CG guard term is a
    /// separate channel and does not set this.
    last_guard_floor_binding: bool,
}

impl AutoController {
    /// Creates the controller from a trim table covering the schedule's
    /// speed range, the launch heading and explicit gains.
    pub fn with_gains(trim_table: Vec<TrimPoint>, launch_heading_rad: f64, gains: Gains) -> Self {
        Self {
            gains,
            limits: AirframeLimits::default(),
            trim_table,
            launch_heading_rad,
            previous_airspeed_mps: None,
            filtered_speed_derivative_mps2: 0.0,
            elapsed_s: 0.0,
            previous_trim_alpha_rad: None,
            filtered_trim_alpha_derivative_rad_s: 0.0,
            flare: crate::control::laws::flare::FlareStateMachine::new(),
            ramped_commanded_speed_mps: None,
            last_guard_threshold_rad: ALPHA_GUARD_RAD,
            last_guard_floor_binding: false,
        }
    }

    /// Sets the airframe limits (contact altitude, stall break,
    /// pilot travel) from the aircraft data. The default is the
    /// bundled aircraft; the runner passes the actual values so a
    /// different aircraft cannot silently desync the law.
    pub fn with_limits(mut self, limits: AirframeLimits) -> Self {
        self.limits = limits;
        self
    }

    /// Commanded airspeed at the given CG altitude and estimated
    /// headwind.
    fn commanded_speed_mps(&self, altitude_m: f64, headwind_mps: f64) -> f64 {
        let cruise = self.gains.schedule.effective_cruise_speed_mps(headwind_mps);
        let start = self.gains.schedule.flare_start_altitude_m;
        let scheduled = if altitude_m >= start || start <= self.limits.contact_altitude_m {
            // High-altitude cruise bonus tapering to zero at the
            // flare start (full bonus 5 m above it).
            let bonus_fraction = ((altitude_m - start) / 5.0).clamp(0.0, 1.0);
            cruise + self.gains.schedule.high_altitude_cruise_bonus_mps * bonus_fraction
        } else {
            let f = ((altitude_m - self.limits.contact_altitude_m)
                / (start - self.limits.contact_altitude_m))
                .clamp(0.0, 1.0);
            let fraction = match self.gains.schedule.flare_shape {
                FlareShape::Linear => f,
                FlareShape::EaseOut => f * (2.0 - f),
                FlareShape::Smoothstep => f * f * (3.0 - 2.0 * f),
            };
            self.gains.schedule.flare_speed_mps
                + fraction * (cruise - self.gains.schedule.flare_speed_mps)
        };
        // Rejected pre-flare reduction: cap the commanded speed on a
        // linear ramp from the cruise speed at the pre-flare start
        // altitude down to the pre-flare speed at the flare start.
        let preflare_start = self.gains.schedule.preflare_start_altitude_m;
        if preflare_start > start && altitude_m < preflare_start {
            let f = ((altitude_m - start) / (preflare_start - start)).clamp(0.0, 1.0);
            let cap = self.gains.schedule.preflare_speed_mps
                + f * (cruise - self.gains.schedule.preflare_speed_mps);
            return scheduled.min(cap);
        }
        scheduled
    }

    /// Feedforward trim pilot position and pitch at a commanded speed,
    /// linearly interpolated over the trim table (clamped at the ends).
    fn trim_at(&self, speed_mps: f64) -> (f64, f64, f64) {
        let table = &self.trim_table;
        if speed_mps <= table[0].speed_mps {
            return (
                table[0].pilot_position_m,
                table[0].pitch_rad,
                table[0].alpha_rad,
            );
        }
        for pair in table.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if speed_mps <= b.speed_mps {
                let f = (speed_mps - a.speed_mps) / (b.speed_mps - a.speed_mps);
                return (
                    a.pilot_position_m + f * (b.pilot_position_m - a.pilot_position_m),
                    a.pitch_rad + f * (b.pitch_rad - a.pitch_rad),
                    a.alpha_rad + f * (b.alpha_rad - a.alpha_rad),
                );
            }
        }
        let last = table[table.len() - 1];
        (last.pilot_position_m, last.pitch_rad, last.alpha_rad)
    }

    /// Effective angle-of-attack guard threshold (rad) at this
    /// altitude: released toward the stall break inside the release
    /// band above the contact altitude, when configured.
    fn alpha_guard_threshold_rad(&self, altitude_m: f64) -> f64 {
        let band = self.gains.feedback.alpha_guard_release_band_m;
        if band <= 0.0 {
            return ALPHA_GUARD_RAD;
        }
        let fraction =
            ((self.limits.contact_altitude_m + band - altitude_m) / band).clamp(0.0, 1.0);
        ALPHA_GUARD_RAD + fraction * (self.limits.stall_alpha_rad - ALPHA_GUARD_RAD)
    }

    /// Advances the controller by one physics tick (`dt_s` seconds).
    pub fn step(&mut self, sensors: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        // Filtered airspeed derivative for phase lead.
        if let Some(previous) = self.previous_airspeed_mps {
            let raw = (sensors.airspeed_mps - previous) / dt_s;
            let alpha = dt_s / (SPEED_DERIVATIVE_TAU_S + dt_s);
            self.filtered_speed_derivative_mps2 +=
                alpha * (raw - self.filtered_speed_derivative_mps2);
        }
        self.previous_airspeed_mps = Some(sensors.airspeed_mps);

        self.elapsed_s += dt_s;
        let scheduled_speed = self.commanded_speed_mps(sensors.altitude_m, sensors.headwind_mps);
        // Launch speed ramp: during the cruise phase the commanded
        // speed lags the schedule with a first-order filter starting
        // at the launch airspeed, so the speed error (and the trim
        // feedforward) build up gradually instead of stepping at
        // t = 0 and overshooting the cruise speed. The flare
        // schedule itself is followed directly.
        let commanded_speed = if self.gains.schedule.launch_speed_ramp_tau_s > 0.0
            && sensors.altitude_m >= self.gains.schedule.flare_start_altitude_m
        {
            let ramped = self
                .ramped_commanded_speed_mps
                .get_or_insert(sensors.airspeed_mps);
            let alpha = dt_s / (self.gains.schedule.launch_speed_ramp_tau_s + dt_s);
            *ramped += alpha * (scheduled_speed - *ramped);
            *ramped
        } else {
            self.ramped_commanded_speed_mps = Some(scheduled_speed);
            scheduled_speed
        };
        let (trim_pilot_position_m, trim_pitch_rad, trim_alpha_rad) = self.trim_at(commanded_speed);
        // Steady pitch-rate feedforward: as the flare schedule
        // decelerates, the 1G trim alpha rises; that required pitch
        // rate is not a deviation and is subtracted from the
        // pitch-rate feedback below.
        if let Some(previous) = self.previous_trim_alpha_rad {
            let raw = (trim_alpha_rad - previous) / dt_s;
            let alpha = dt_s / (SPEED_DERIVATIVE_TAU_S + dt_s);
            self.filtered_trim_alpha_derivative_rad_s +=
                alpha * (raw - self.filtered_trim_alpha_derivative_rad_s);
        }
        self.previous_trim_alpha_rad = Some(trim_alpha_rad);
        let pitch_rate_feedforward_rad_s = if self.gains.feedback.pitch_rate_feedforward {
            self.filtered_trim_alpha_derivative_rad_s
        } else {
            0.0
        };

        let speed_error = commanded_speed - sensors.airspeed_mps;
        let guard_threshold = self.alpha_guard_threshold_rad(sensors.altitude_m);
        self.last_guard_threshold_rad = guard_threshold;
        // Guard alpha from the plan's source. The wrapper
        // always supplies a value for that source (true alpha
        // or the estimator's alpha_hat); the fallback proxy
        // covers hand-built states only.
        let guard_alpha_rad = Some(match self.gains.feedback.alpha_source {
            AlphaSource::Direct => sensors.alpha_rad.unwrap_or_else(|| {
                crate::control::alpha_proxy_from(
                    sensors.pitch_rad,
                    sensors.sink_mps,
                    sensors.airspeed_mps,
                    0.0,
                )
            }),
            AlphaSource::EstimatedFromTrajectory => crate::control::alpha_proxy_rad(sensors),
        });
        let alpha_guard = match guard_alpha_rad {
            Some(alpha) if alpha > guard_threshold => {
                self.gains.feedback.cg_alpha_guard_m_per_rad * (alpha - guard_threshold)
            }
            _ => 0.0,
        };

        // Flare phase (Cruise/FlareEntry/Flare/Contact): the
        // entry sink cap comes from the representative sink
        // over the preceding cruise interval, is never latched
        // at zero by a climbing entry, and is recaptured on
        // re-entry after a balloon-up.
        self.flare.update(
            sensors.altitude_m,
            sensors.sink_mps,
            self.gains.schedule.flare_start_altitude_m,
            self.limits.contact_altitude_m,
            dt_s,
        );
        let in_flare = self.flare.in_flare();
        // Exponential flare: commanded sink proportional to the
        // height above the floor; the sink damping term is the
        // damper against the ground-effect altitude bounce.
        let sink_term_m = if in_flare && self.gains.feedback.sink_damping_m_per_mps != 0.0 {
            let mut sink_command_mps = (self.gains.schedule.flare_sink_rate_gain_per_s
                * (sensors.altitude_m - self.gains.schedule.flare_floor_altitude_m))
                .clamp(0.0, crate::control::laws::flare::SINK_COMMAND_MAX_MPS);
            if self.gains.schedule.flare_sink_entry_cap
                && let Some(cap_mps) = self.flare.entry_sink_cap_mps()
            {
                // Never command a deeper sink than the
                // representative cruise sink before entry: the
                // exponential command at the entry altitude is
                // deeper than cruise, and closing that gap steps
                // the pilot forward into a dive.
                sink_command_mps = sink_command_mps.min(cap_mps);
            }
            self.gains.feedback.sink_damping_m_per_mps * (sink_command_mps - sensors.sink_mps)
        } else {
            0.0
        };
        // Dynamic-pressure normalization of the flare feedback.
        let pressure_scale = if in_flare && self.gains.feedback.dynamic_pressure_normalization {
            (self.gains.schedule.cruise_speed_mps / sensors.airspeed_mps.max(1.0))
                .powi(2)
                .clamp(0.7, 1.8)
        } else {
            1.0
        };
        // Launch overshoot suppression: extra derivative gain just
        // after launch, decaying away so cruise/flare are untouched.
        let derivative_gain = self.gains.feedback.cg_derivative_m_per_mps2
            + self.gains.feedback.launch_derivative_boost_m_per_mps2
                * (-self.elapsed_s / 3.0).exp();

        // State feedback in pilot-position-equivalent metres.
        // Forward travel raises the trim speed, so: too slow,
        // decelerating, nose rising, nose above trim pitch and
        // alpha beyond the guard all command forward travel. The
        // proportional speed term is the low-frequency part; the
        // derivative, pitch-rate, pitch-attitude and sink terms
        // are the high-frequency part.
        let proportional_m =
            pressure_scale * self.gains.feedback.cg_proportional_m_per_mps * speed_error;
        let damping_m = pressure_scale
            * (-derivative_gain * self.filtered_speed_derivative_mps2
                + self.gains.feedback.cg_pitch_rate_m_per_rad_s
                    * (sensors.pitch_rate_rad_s - pitch_rate_feedforward_rad_s)
                + self.gains.feedback.cg_pitch_m_per_rad * (sensors.pitch_rad - trim_pitch_rad)
                + sink_term_m);
        // Channel allocation between CG movement and elevator.
        // Positive elevator incidence pitches the nose down, the
        // same sense as forward pilot travel, so the equivalent
        // deviation maps with a positive gain.
        let equivalent_gain = self.gains.allocation.elevator_equivalent_gain_rad_per_m;
        // ActuatorCommand clamp inside the physical travel (bundled:
        // 0.4 m travel, 0.38 m command limit).
        let pilot_command_limit_m =
            PILOT_COMMAND_LIMIT_M.min((self.limits.pilot_travel_limit_m - 0.02).max(0.0));
        let (pilot_position_m, allocated_elevator_rad) = match self.gains.allocation.mode {
            Allocation::Cg => (
                (trim_pilot_position_m + proportional_m + damping_m + alpha_guard)
                    .clamp(-pilot_command_limit_m, pilot_command_limit_m),
                None,
            ),
            Allocation::Elevator => (
                self.gains.allocation.fixed_pilot_position_m,
                Some(
                    equivalent_gain
                        * (trim_pilot_position_m - self.gains.allocation.fixed_pilot_position_m
                            + proportional_m
                            + damping_m
                            + alpha_guard),
                ),
            ),
            Allocation::Split => (
                (trim_pilot_position_m
                    + proportional_m
                    + (1.0 - self.gains.allocation.damping_elevator_fraction) * damping_m
                    + alpha_guard)
                    .clamp(-pilot_command_limit_m, pilot_command_limit_m),
                Some(equivalent_gain * self.gains.allocation.damping_elevator_fraction * damping_m),
            ),
        };

        // Elevator: the allocated feedback where the allocation
        // drives the elevator, otherwise the attitude hold with
        // rate damping (probe-verified sign: a positive incidence
        // request pitches the nose down, so the hold commands
        // incidence proportional to (pitch - trim pitch) plus
        // damping on q).
        let mut elevator_rad = allocated_elevator_rad
            .unwrap_or(
                self.gains.feedback.elevator_pitch_gain * (sensors.pitch_rad - trim_pitch_rad)
                    + self.gains.feedback.elevator_rate_gain * sensors.pitch_rate_rad_s,
            )
            .clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);
        // Angle-of-attack guard floor: beyond the guard threshold,
        // drive the elevator toward nose-down in proportion to the
        // exceedance. This is a floor on the elevator demand, on
        // top of the law's own guard term (which the allocation
        // may route to the CG): in the ideal runs it never binds,
        // but under estimator errors (real-world stage 2) removing
        // it costs about 10 m, so it is kept as independent stall
        // protection, not double counting. When the division mask
        // disallows the elevator the runner overwrites this
        // demand and only the CG guard term acts.
        self.last_guard_floor_binding = false;
        if let Some(alpha) = guard_alpha_rad
            && alpha > guard_threshold
        {
            let unload = ELEVATOR_ALPHA_GUARD_FLOOR_GAIN * (alpha - guard_threshold);
            let guard_floor_rad = unload.min(ELEVATOR_LIMIT_RAD);
            self.last_guard_floor_binding = guard_floor_rad > elevator_rad;
            elevator_rad = elevator_rad.max(guard_floor_rad);
        }

        // Rudder heading hold around the launch heading. Probe-verified
        // sign: a positive rudder incidence turns the aircraft left
        // (heading decreases), so the proportional term is negative on the
        // (target - current) error and the rate term damps positive r.
        let heading_error = wrap_pi(self.launch_heading_rad - sensors.heading_rad);
        let rudder_rad = (-self.gains.feedback.rudder_heading_gain * heading_error
            + self.gains.feedback.rudder_rate_gain * sensors.yaw_rate_rad_s)
            .clamp(-RUDDER_LIMIT_RAD, RUDDER_LIMIT_RAD);

        ActuatorCommand::all(pilot_position_m, elevator_rad, rudder_rad)
    }
}

/// One revision of the state-feedback CG law, kept selectable so the
/// same physics model and exit state can be flown under every
/// revision for comparison. The development steps were not committed
/// individually; the parameter sets below reconstruct them from the
/// work reports. The feedback gains never changed after the initial
/// random-search tuning; revisions differ only in the commanded-speed
/// schedule. Rejected alternatives are reconstructed as the current
/// parameter set plus the rejected element alone, so the comparison
/// isolates that element.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StateFeedbackRevision {
    /// Initial law: cruise 9.35 m/s constant, linear flare ramp from
    /// 1.85 m CG altitude, no wind correction. Ryukai exit CG-only
    /// 486.0 m; custom exit (8.0 m/s, 11.0 m, -5 deg, headwind 2)
    /// 360.7 m.
    V1Initial,
    /// Ease-out flare ramp from 2.00 m, still no wind correction.
    /// Cut the flare pitch-rate wave and added about 0.8 m.
    V2EaseOutFlare,
    /// V2 plus the headwind cruise correction
    /// (+0.45 m/s per m/s of headwind, capped at 10.7 m/s).
    V3WindSchedule,
    /// V3 plus the exponential-flare sink command
    /// (k = 0.35 /s toward a 1.28 m floor) with sink-rate damping
    /// (0.2 m per m/s), dynamic-pressure normalization of the flare
    /// feedback, angle-of-attack guard release over the last
    /// 0.2 m above contact, and a small launch derivative boost
    /// (0.05 m per m/s², decaying over 3 s) against the launch
    /// speed overshoot. Custom exit 369.2 m, Ryukai exit 491.2 m;
    /// the flare pitch-rate wave's negative lobe is gone
    /// (custom [+0.03, +0.92] deg/s against V3 [-0.46, +1.27]) and
    /// contact alpha rises to about 8.4 deg (stall break 8.55 deg,
    /// margin about 0.1 deg against V3's 0.37 deg). Swept and
    /// rejected on distance: pitch-rate feedforward
    /// (-0.2/-0.3 m combined), high-altitude cruise bonus (every
    /// setting lost distance), flare speed below 6.95 m/s (contact
    /// alpha beyond the stall break for at most +0.4 m), earlier
    /// flare start, and sink damping at or above 0.5 m per m/s
    /// (unstable).
    V4ExponentialFlare,
    /// Current law: V4 plus two transient fixes. The exponential
    /// flare sink command is capped at the sink rate captured at
    /// flare-band entry, removing the entry step that dove the
    /// aircraft just before the flare (custom exit x = 195-240 m:
    /// speed peak 10.35 to 10.28 m/s, q minimum -0.89 to
    /// +0.01 deg/s). The commanded speed also ramps from the
    /// launch airspeed to the cruise schedule with a 0.3 s
    /// first-order lag, removing the launch overshoot (peak
    /// 10.34 to 10.25 m/s, drag peak 28.7 to 28.2 N; larger time
    /// constants only lost distance). The smoothing costs a
    /// little distance — the dive and overshoot were slightly
    /// distance-positive energy conversions: custom exit
    /// 369.2 to 369.1 m, Ryukai exit 491.2 to 490.7 m.
    #[default]
    V5TransientSmoothing,
    /// Rejected: smoothstep flare ramp instead of ease-out.
    RejectedSmoothstep,
    /// Rejected: pre-flare speed reduction in the ground-effect
    /// band (representative swept setting: from 4.0 m down to
    /// 8.9 m/s at the flare start; every swept setting lost
    /// distance).
    RejectedPreDeceleration,
    /// Rejected: symmetric wind correction (slow down in a
    /// tailwind). Identical to V3 in a headwind by construction.
    RejectedTailwindCorrection,
}

impl StateFeedbackRevision {
    /// All revisions, oldest first, rejected alternatives last.
    pub const ALL: [Self; 8] = [
        Self::V1Initial,
        Self::V2EaseOutFlare,
        Self::V3WindSchedule,
        Self::V4ExponentialFlare,
        Self::V5TransientSmoothing,
        Self::RejectedSmoothstep,
        Self::RejectedPreDeceleration,
        Self::RejectedTailwindCorrection,
    ];

    /// The `--controller` command-line value naming this revision.
    pub const fn name(self) -> &'static str {
        match self {
            Self::V1Initial => "sf-v1-initial",
            Self::V2EaseOutFlare => "sf-v2-ease-out-flare",
            Self::V3WindSchedule => "sf-v3-wind-schedule",
            Self::V4ExponentialFlare => "sf-v4-exponential-flare",
            Self::V5TransientSmoothing => "sf-v5-transient-smoothing",
            Self::RejectedSmoothstep => "sf-rejected-smoothstep",
            Self::RejectedPreDeceleration => "sf-rejected-pre-deceleration",
            Self::RejectedTailwindCorrection => "sf-rejected-tailwind-correction",
        }
    }

    /// Parses a revision name; `state-feedback` names the current
    /// revision.
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "state-feedback" => Some(Self::default()),
            _ => Self::ALL
                .into_iter()
                .find(|revision| revision.name() == value),
        }
    }

    /// This revision's parameter set ([`Gains::for_revision`]) with
    /// the caller's cruise and flare speeds kept: commanded-speed
    /// runs shift the schedule by their target, and the real-world
    /// evaluation may override the flare speed. Every other
    /// schedule and revision-dependent feedback term comes from the
    /// revision alone, whatever the caller passed, so a revision
    /// means the same law at every call site. Caller adjustments
    /// that must survive (real-world gain scaling, guard-release
    /// suppression, alpha-free) are applied after this, by the
    /// runner.
    pub fn apply(self, gains: Gains) -> Gains {
        let mut revision_gains = Gains::for_revision(self);
        revision_gains.schedule.cruise_speed_mps = gains.schedule.cruise_speed_mps;
        revision_gains.schedule.flare_speed_mps = gains.schedule.flare_speed_mps;
        revision_gains.allocation = gains.allocation;
        revision_gains
    }
}

impl crate::control::ControlLaw for AutoController {
    fn step(&mut self, input: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        AutoController::step(self, input, dt_s)
    }

    fn alpha_guard_threshold_rad(&self) -> f64 {
        self.last_guard_threshold_rad
    }

    fn guard_floor_binding(&self) -> bool {
        self.last_guard_floor_binding
    }
}

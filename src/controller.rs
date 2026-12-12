//! External automatic controller flying the physics model through the same
//! channels the real aircraft offers, mirroring how the measured flight was
//! flown:
//!
//! - **CG movement** (pilot longitudinal position) is the primary pitch and
//!   speed channel: a state-feedback speed law around the trim pilot
//!   position of a commanded-speed schedule (cruise speed raised in a
//!   headwind for ground-glide range, flaring to a lower speed near the
//!   water with an ease-out ramp entry). The law is proportional on speed error
//!   with phase lead from the filtered speed derivative, pitch rate and
//!   pitch-attitude error, plus an angle-of-attack guard term. There is no
//!   integral term: pilot position sets the trim speed directly, so
//!   proportional feedback alone has no steady-state speed error, and the
//!   integral only added phase lag that excited the phugoid through the
//!   pilot travel speed/acceleration limits.
//! - **Elevator** (tail incidence) is available in the physics tick as an
//!   external final-angle request: a pitch-attitude hold with pitch-rate
//!   damping around the trim pitch of the commanded speed, plus an
//!   angle-of-attack guard that unloads the wing near the stall.
//! - **Rudder**: heading hold around the launch heading. In the measured
//!   flight the rudder servo channel stayed fixed within about ±0.1°, so
//!   this law is expected to stay near neutral in calm air.
//!
//! Two controller variants are kept selectable (`--controller`) so the
//! same physics model can be flown under either law for comparison:
//! [`ControllerKind::StateFeedback`] (the current distance-strategy law
//! described above, the default) and [`ControllerKind::LegacyPi`] (the
//! previous PI speed hold, preserved verbatim in gains and structure).
//! Hands-off flight (no controller) is a flight mode, not a variant.
//!
//! Sign conventions were verified against the physics model itself (see
//! `docs` in README): a forward (positive) pilot position lowers the trim
//! angle of attack and raises the trim speed; the elevator and rudder signs
//! are those measured by the `--probe` mode of this crate.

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

/// How the state-feedback output is allocated between the two pitch
/// channels (CG movement and elevator). The three control divisions
/// compared on the same physics model: CG only, elevator only, and
/// the combination.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Allocation {
    /// CG movement only: the whole law (trim feedforward plus every
    /// feedback term) drives the pilot position; the elevator
    /// output is the separate attitude hold (used by the auto mode,
    /// fixed at trim in CG-only flight). The sf-* revisions.
    #[default]
    CgOnly,
    /// Elevator only: the pilot position is fixed at
    /// [`Gains::fixed_pilot_position_m`] and the whole law, as a
    /// pilot-position-equivalent deviation from that fixing, drives
    /// the elevator incidence through
    /// [`Gains::elevator_equivalent_gain_rad_per_m`].
    ElevatorOnly,
    /// Combination: the low-frequency part (trim feedforward of
    /// the speed schedule plus the proportional speed term) drives
    /// the CG, and the high-frequency part (speed derivative,
    /// pitch rate, pitch attitude and flare sink damping) drives
    /// the elevator through the equivalent gain.
    Combined,
}

/// Controller gains and schedule parameters. Speeds in m/s, angles in rad,
/// positions in m.
#[derive(Clone, Copy, Debug)]
pub struct Gains {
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
    /// Cruise commanded airspeed (m/s), held until the flare.
    pub cruise_speed_mps: f64,
    /// Commanded airspeed at water contact (m/s); the schedule ramps from
    /// the cruise speed down to this value over the flare height band.
    pub flare_speed_mps: f64,
    /// CG altitude (m) at which the flare ramp starts.
    pub flare_start_altitude_m: f64,
    /// Uniform headwind (m/s) the schedule is flown in; set by the
    /// runner, not tuned. Positive = headwind.
    pub headwind_mps: f64,
    /// Cruise-speed increase per m/s of headwind (MacCready-style
    /// ground-glide correction): the effective cruise commanded speed
    /// is `cruise_speed_mps + headwind_cruise_gain * headwind_mps`.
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
    /// Elevator pitch-attitude gain: rad of incidence per rad of pitch error.
    pub elevator_pitch_gain: f64,
    /// Elevator pitch-rate damping: rad of incidence per rad/s.
    pub elevator_rate_gain: f64,
    /// Rudder heading gain: rad of incidence per rad of heading error.
    pub rudder_heading_gain: f64,
    /// Rudder yaw-rate damping: rad of incidence per rad/s.
    pub rudder_rate_gain: f64,
    /// Exponential-flare sink command coefficient k (1/s): in the
    /// flare band the commanded sink rate is `k * (h - h_floor)`,
    /// so altitude approaches the floor exponentially instead of
    /// following a fixed altitude ramp. 0 disables the sink command
    /// (the schedule-only flare of sf-v3 and earlier).
    pub flare_sink_rate_gain_per_s: f64,
    /// Floor altitude (m) of the exponential flare sink command.
    pub flare_floor_altitude_m: f64,
    /// Sink-rate damping gain: metres of pilot travel per m/s of
    /// (commanded sink - actual sink) in the flare band. Sinking
    /// faster than commanded moves the pilot back (nose up);
    /// floating above the command moves the pilot forward. This is
    /// the damper against the ground-effect altitude bounce.
    pub sink_damping_m_per_mps: f64,
    /// Scale the flare feedback terms by `(V_ref / V)^2` (dynamic
    /// pressure normalization), keeping the damping ratio roughly
    /// constant as the flare decelerates.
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
    /// Channel allocation between CG movement and elevator (see
    /// [`Allocation`]).
    pub allocation: Allocation,
    /// Elevator incidence (rad) per metre of pilot-position-
    /// equivalent deviation, for the elevator-only and combined
    /// allocations. Moment equivalence at cruise: 0.1 m of pilot
    /// travel shifts the composite CG by about 0.055 m (about
    /// 56 N·m), and the elevator gives about 1190 N·m per rad, so
    /// the equivalent gain is about 0.47 rad/m before tuning.
    pub elevator_equivalent_gain_rad_per_m: f64,
    /// Pilot position (m) held fixed under the elevator-only
    /// allocation; set by the runner to the exit-speed trim the
    /// other divisions start from.
    pub fixed_pilot_position_m: f64,
    /// Fraction of the damping terms allocated to the elevator
    /// under the combined allocation; the rest stays on the CG.
    pub damping_elevator_fraction: f64,
}

impl Default for Gains {
    fn default() -> Self {
        Self {
            // Feedback gains tuned by random search (800 simulated
            // CG-only flights from the Ryukai exit state, scored on
            // distance with oscillation penalties), then rounded:
            // 487 m / 53.7 s with airspeed std-dev below 0.01 m/s in
            // cruise, against 387 m / 42.0 s and 0.36 m/s for the
            // previous PI speed hold. The headwind cruise correction
            // (0.45 m/s per m/s, capped at 10.7 m/s) and the ease-out
            // flare ramp from 2.0 m were swept afterwards: the wind
            // correction adds about 5.5 m at 2 m/s headwind and about
            // 16 m at 4 m/s (both exit states tested), and the
            // ease-out entry cuts the flare pitch-rate wave from
            // +1.44/-0.48 to +0.87/-0.03 deg/s while adding about
            // 0.8 m and lowering the contact alpha to about 8.17 deg
            // (stall break 8.55 deg). Pre-lowering the commanded speed
            // in the ground-effect band above the flare was also
            // swept and lost distance at every setting, so the
            // schedule holds cruise until the flare.
            cg_proportional_m_per_mps: 0.045,
            cg_derivative_m_per_mps2: 0.085,
            cg_pitch_rate_m_per_rad_s: 0.80,
            cg_pitch_m_per_rad: 0.07,
            cg_alpha_guard_m_per_rad: 0.30,
            cruise_speed_mps: 9.35,
            flare_speed_mps: 6.95,
            flare_start_altitude_m: 2.00,
            headwind_mps: 0.0,
            headwind_cruise_gain: 0.45,
            flare_shape: FlareShape::EaseOut,
            preflare_start_altitude_m: 0.0,
            preflare_speed_mps: 0.0,
            tailwind_correction: false,
            elevator_pitch_gain: 0.6,
            elevator_rate_gain: 0.3,
            rudder_heading_gain: 0.6,
            rudder_rate_gain: 0.4,
            flare_sink_rate_gain_per_s: 0.0,
            flare_floor_altitude_m: CONTACT_ALTITUDE_M,
            sink_damping_m_per_mps: 0.0,
            dynamic_pressure_normalization: false,
            pitch_rate_feedforward: false,
            alpha_guard_release_band_m: 0.0,
            launch_derivative_boost_m_per_mps2: 0.0,
            high_altitude_cruise_bonus_mps: 0.0,
            flare_sink_entry_cap: false,
            launch_speed_ramp_tau_s: 0.0,
            allocation: Allocation::CgOnly,
            elevator_equivalent_gain_rad_per_m: 0.90,
            damping_elevator_fraction: 0.15,
            fixed_pilot_position_m: 0.0,
        }
    }
}

impl Gains {
    /// Offset (m/s) of the tuned cruise speed above the best-glide speed:
    /// commanded-speed runs shift the whole schedule by their target.
    pub const CRUISE_OFFSET_MPS: f64 = 0.10;

    /// The tuned feedback gains with the schedule shifted to a different
    /// cruise speed (flare speed capped at the cruise speed).
    pub fn with_cruise_speed(mut self, cruise_speed_mps: f64) -> Self {
        self.cruise_speed_mps = cruise_speed_mps;
        self.flare_speed_mps = self.flare_speed_mps.min(cruise_speed_mps);
        self
    }

    /// The tuned feedback gains holding one constant speed (no flare):
    /// the trim-speed run, representing the game's built-in controller.
    pub fn constant_speed(speed_mps: f64) -> Self {
        let mut gains = Self::default().with_cruise_speed(speed_mps);
        gains.flare_speed_mps = speed_mps;
        // One constant speed means no wind correction either.
        gains.headwind_cruise_gain = 0.0;
        gains.preflare_start_altitude_m = 0.0;
        gains.tailwind_correction = false;
        gains.flare_sink_rate_gain_per_s = 0.0;
        gains.sink_damping_m_per_mps = 0.0;
        gains.dynamic_pressure_normalization = false;
        gains.pitch_rate_feedforward = false;
        gains.alpha_guard_release_band_m = 0.0;
        gains.launch_derivative_boost_m_per_mps2 = 0.0;
        gains.high_altitude_cruise_bonus_mps = 0.0;
        gains.flare_sink_entry_cap = false;
        gains.launch_speed_ramp_tau_s = 0.0;
        gains.allocation = Allocation::CgOnly;
        gains
    }

    /// Effective cruise commanded speed (m/s) including the headwind
    /// correction.
    pub fn effective_cruise_speed_mps(&self) -> f64 {
        // The correction is capped: beyond about 10.7 m/s the trim
        // alpha goes negative and the polar's glide ratio collapses
        // (measured: cruise 11.3 m/s in a 2 m/s headwind loses about
        // 80 m against cruise 10.7 m/s).
        const WIND_CRUISE_CAP_MPS: f64 = 10.7;
        let raw = self.headwind_cruise_gain * self.headwind_mps;
        let correction = if self.tailwind_correction {
            raw.min((WIND_CRUISE_CAP_MPS - self.cruise_speed_mps).max(0.0))
        } else {
            raw.clamp(0.0, (WIND_CRUISE_CAP_MPS - self.cruise_speed_mps).max(0.0))
        };
        self.cruise_speed_mps + correction
    }
}

/// Sensor snapshot consumed by the controller once per physics tick.
#[derive(Clone, Copy, Debug)]
pub struct Sensors {
    /// Air-relative speed at the composite CG (m/s).
    pub airspeed_mps: f64,
    /// Composite-CG altitude above the water plane (m).
    pub altitude_m: f64,
    /// Body pitch angle (rad, nose-up positive).
    pub pitch_rad: f64,
    /// Body heading angle (rad).
    pub heading_rad: f64,
    /// Body pitch rate q (rad/s).
    pub pitch_rate_rad_s: f64,
    /// Body yaw rate r (rad/s).
    pub yaw_rate_rad_s: f64,
    /// Datum angle of attack (rad), when defined.
    pub alpha_rad: Option<f64>,
    /// Composite-CG sink rate (m/s, positive = descending).
    pub sink_mps: f64,
}

/// One tick of controller output.
#[derive(Clone, Copy, Debug)]
pub struct Command {
    /// Desired pilot (CG) position in metres, before mapping normalization.
    pub pilot_position_m: f64,
    /// Elevator incidence request (rad).
    pub elevator_rad: f64,
    /// Rudder incidence request (rad).
    pub rudder_rad: f64,
}

/// Angle-of-attack guard threshold (rad). The bundled polar stalls at
/// 0.149 rad; the guard starts unloading at 0.130 rad.
const ALPHA_GUARD_RAD: f64 = 0.130;
/// Stall-break angle of attack (rad) of the bundled polar
/// (CLMAX 1.7 at alpha = 0.14922 rad).
const ALPHA_STALL_RAD: f64 = 0.14922;
/// Elevator request clamp, inside the ±0.2 rad structural stop (rad).
const ELEVATOR_LIMIT_RAD: f64 = 0.19;
/// Rudder request clamp for the heading hold (rad). Deliberately small: the
/// measured rudder channel stayed near its neutral throughout the flight.
const RUDDER_LIMIT_RAD: f64 = 0.06;
/// Composite-CG altitude at water contact (m): the deepest contact point
/// sits 1.32 m below the datum, so the flare schedule reaches its final
/// commanded speed there.
const CONTACT_ALTITUDE_M: f64 = 1.32;
/// Time constant (s) of the airspeed-derivative low-pass filter.
const SPEED_DERIVATIVE_TAU_S: f64 = 0.30;

/// One trim-table row: commanded speed, trim pilot position, trim pitch.
#[derive(Clone, Copy, Debug)]
pub struct TrimPoint {
    pub speed_mps: f64,
    pub pilot_position_m: f64,
    pub pitch_rad: f64,
    /// Trim datum angle of attack (rad) at this speed.
    pub alpha_rad: f64,
}

/// Automatic CG + steering controller. The commanded airspeed follows the
/// schedule in [`Gains`]: cruise speed until the flare band, then a linear
/// ramp in altitude down to the flare speed at water contact.
pub struct AutoController {
    gains: Gains,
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
    /// Sink rate (m/s) captured when the flare band was entered,
    /// capping the exponential-flare sink command (see
    /// [`Gains::flare_sink_entry_cap`]).
    flare_entry_sink_mps: Option<f64>,
    /// Lagged commanded speed (m/s) of the launch speed ramp (see
    /// [`Gains::launch_speed_ramp_tau_s`]).
    ramped_commanded_speed_mps: Option<f64>,
}

impl AutoController {
    /// Creates the controller from a trim table covering the schedule's
    /// speed range, the launch heading and explicit gains.
    pub fn with_gains(trim_table: Vec<TrimPoint>, launch_heading_rad: f64, gains: Gains) -> Self {
        Self {
            gains,
            trim_table,
            launch_heading_rad,
            previous_airspeed_mps: None,
            filtered_speed_derivative_mps2: 0.0,
            elapsed_s: 0.0,
            previous_trim_alpha_rad: None,
            filtered_trim_alpha_derivative_rad_s: 0.0,
            flare_entry_sink_mps: None,
            ramped_commanded_speed_mps: None,
        }
    }

    /// Commanded airspeed at the given CG altitude.
    fn commanded_speed_mps(&self, altitude_m: f64) -> f64 {
        let cruise = self.gains.effective_cruise_speed_mps();
        let start = self.gains.flare_start_altitude_m;
        let scheduled = if altitude_m >= start || start <= CONTACT_ALTITUDE_M {
            // High-altitude cruise bonus tapering to zero at the
            // flare start (full bonus 5 m above it).
            let bonus_fraction = ((altitude_m - start) / 5.0).clamp(0.0, 1.0);
            cruise + self.gains.high_altitude_cruise_bonus_mps * bonus_fraction
        } else {
            let f =
                ((altitude_m - CONTACT_ALTITUDE_M) / (start - CONTACT_ALTITUDE_M)).clamp(0.0, 1.0);
            let fraction = match self.gains.flare_shape {
                FlareShape::Linear => f,
                FlareShape::EaseOut => f * (2.0 - f),
                FlareShape::Smoothstep => f * f * (3.0 - 2.0 * f),
            };
            self.gains.flare_speed_mps + fraction * (cruise - self.gains.flare_speed_mps)
        };
        // Rejected pre-flare reduction: cap the commanded speed on a
        // linear ramp from the cruise speed at the pre-flare start
        // altitude down to the pre-flare speed at the flare start.
        let preflare_start = self.gains.preflare_start_altitude_m;
        if preflare_start > start && altitude_m < preflare_start {
            let f = ((altitude_m - start) / (preflare_start - start)).clamp(0.0, 1.0);
            let cap = self.gains.preflare_speed_mps + f * (cruise - self.gains.preflare_speed_mps);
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
        let band = self.gains.alpha_guard_release_band_m;
        if band <= 0.0 {
            return ALPHA_GUARD_RAD;
        }
        let fraction = ((CONTACT_ALTITUDE_M + band - altitude_m) / band).clamp(0.0, 1.0);
        ALPHA_GUARD_RAD + fraction * (ALPHA_STALL_RAD - ALPHA_GUARD_RAD)
    }

    /// Advances the controller by one physics tick (`dt_s` seconds).
    pub fn step(&mut self, sensors: &Sensors, dt_s: f64) -> Command {
        // Filtered airspeed derivative for phase lead.
        if let Some(previous) = self.previous_airspeed_mps {
            let raw = (sensors.airspeed_mps - previous) / dt_s;
            let alpha = dt_s / (SPEED_DERIVATIVE_TAU_S + dt_s);
            self.filtered_speed_derivative_mps2 +=
                alpha * (raw - self.filtered_speed_derivative_mps2);
        }
        self.previous_airspeed_mps = Some(sensors.airspeed_mps);

        self.elapsed_s += dt_s;
        let scheduled_speed = self.commanded_speed_mps(sensors.altitude_m);
        // Launch speed ramp: during the cruise phase the commanded
        // speed lags the schedule with a first-order filter starting
        // at the launch airspeed, so the speed error (and the trim
        // feedforward) build up gradually instead of stepping at
        // t = 0 and overshooting the cruise speed. The flare
        // schedule itself is followed directly.
        let commanded_speed = if self.gains.launch_speed_ramp_tau_s > 0.0
            && sensors.altitude_m >= self.gains.flare_start_altitude_m
        {
            let ramped = self
                .ramped_commanded_speed_mps
                .get_or_insert(sensors.airspeed_mps);
            let alpha = dt_s / (self.gains.launch_speed_ramp_tau_s + dt_s);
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
        let pitch_rate_feedforward_rad_s = if self.gains.pitch_rate_feedforward {
            self.filtered_trim_alpha_derivative_rad_s
        } else {
            0.0
        };

        let speed_error = commanded_speed - sensors.airspeed_mps;
        let guard_threshold = self.alpha_guard_threshold_rad(sensors.altitude_m);
        let alpha_guard = match sensors.alpha_rad {
            Some(alpha) if alpha > guard_threshold => {
                self.gains.cg_alpha_guard_m_per_rad * (alpha - guard_threshold)
            }
            _ => 0.0,
        };

        // Flare band: at and below the flare start altitude (with a
        // small lead-in so the sink command connects continuously
        // to the cruise sink rate).
        let in_flare = sensors.altitude_m < self.gains.flare_start_altitude_m + 0.5;
        // Exponential flare: commanded sink proportional to the
        // height above the floor; the sink damping term is the
        // damper against the ground-effect altitude bounce.
        let sink_term_m = if in_flare && self.gains.sink_damping_m_per_mps != 0.0 {
            let mut sink_command_mps = (self.gains.flare_sink_rate_gain_per_s
                * (sensors.altitude_m - self.gains.flare_floor_altitude_m))
                .clamp(0.0, 0.35);
            if self.gains.flare_sink_entry_cap {
                // Never command a deeper sink than the cruise sink
                // rate at band entry: the exponential command at
                // the entry altitude is deeper than cruise, and
                // closing that gap steps the pilot forward into a
                // dive (speed overshoot and nose-down pitch rate
                // just before the flare).
                let entry_sink_mps = *self.flare_entry_sink_mps.get_or_insert(sensors.sink_mps);
                sink_command_mps = sink_command_mps.min(entry_sink_mps);
            }
            self.gains.sink_damping_m_per_mps * (sink_command_mps - sensors.sink_mps)
        } else {
            0.0
        };
        // Dynamic-pressure normalization of the flare feedback.
        let pressure_scale = if in_flare && self.gains.dynamic_pressure_normalization {
            (9.35 / sensors.airspeed_mps.max(1.0))
                .powi(2)
                .clamp(0.7, 1.8)
        } else {
            1.0
        };
        // Launch overshoot suppression: extra derivative gain just
        // after launch, decaying away so cruise/flare are untouched.
        let derivative_gain = self.gains.cg_derivative_m_per_mps2
            + self.gains.launch_derivative_boost_m_per_mps2 * (-self.elapsed_s / 3.0).exp();

        // State feedback in pilot-position-equivalent metres.
        // Forward travel raises the trim speed, so: too slow,
        // decelerating, nose rising, nose above trim pitch and
        // alpha beyond the guard all command forward travel. The
        // proportional speed term is the low-frequency part; the
        // derivative, pitch-rate, pitch-attitude and sink terms
        // are the high-frequency part.
        let proportional_m = pressure_scale * self.gains.cg_proportional_m_per_mps * speed_error;
        let damping_m = pressure_scale
            * (-derivative_gain * self.filtered_speed_derivative_mps2
                + self.gains.cg_pitch_rate_m_per_rad_s
                    * (sensors.pitch_rate_rad_s - pitch_rate_feedforward_rad_s)
                + self.gains.cg_pitch_m_per_rad * (sensors.pitch_rad - trim_pitch_rad)
                + sink_term_m);
        // Channel allocation between CG movement and elevator.
        // Positive elevator incidence pitches the nose down, the
        // same sense as forward pilot travel, so the equivalent
        // deviation maps with a positive gain.
        let equivalent_gain = self.gains.elevator_equivalent_gain_rad_per_m;
        let (pilot_position_m, allocated_elevator_rad) = match self.gains.allocation {
            Allocation::CgOnly => (
                (trim_pilot_position_m + proportional_m + damping_m + alpha_guard)
                    .clamp(-0.38, 0.38),
                None,
            ),
            Allocation::ElevatorOnly => (
                self.gains.fixed_pilot_position_m,
                Some(
                    equivalent_gain
                        * (trim_pilot_position_m - self.gains.fixed_pilot_position_m
                            + proportional_m
                            + damping_m
                            + alpha_guard),
                ),
            ),
            Allocation::Combined => (
                (trim_pilot_position_m
                    + proportional_m
                    + (1.0 - self.gains.damping_elevator_fraction) * damping_m
                    + alpha_guard)
                    .clamp(-0.38, 0.38),
                Some(equivalent_gain * self.gains.damping_elevator_fraction * damping_m),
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
                self.gains.elevator_pitch_gain * (sensors.pitch_rad - trim_pitch_rad)
                    + self.gains.elevator_rate_gain * sensors.pitch_rate_rad_s,
            )
            .clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);
        // Angle-of-attack guard: beyond the guard threshold, drive the
        // elevator toward nose-down in proportion to the exceedance.
        if let Some(alpha) = sensors.alpha_rad
            && alpha > guard_threshold
        {
            let unload = 6.0 * (alpha - guard_threshold);
            elevator_rad = elevator_rad.max(unload.min(ELEVATOR_LIMIT_RAD));
        }

        // Rudder heading hold around the launch heading. Probe-verified
        // sign: a positive rudder incidence turns the aircraft left
        // (heading decreases), so the proportional term is negative on the
        // (target - current) error and the rate term damps positive r.
        let heading_error = wrap_pi(self.launch_heading_rad - sensors.heading_rad);
        let rudder_rad = (-self.gains.rudder_heading_gain * heading_error
            + self.gains.rudder_rate_gain * sensors.yaw_rate_rad_s)
            .clamp(-RUDDER_LIMIT_RAD, RUDDER_LIMIT_RAD);

        Command {
            pilot_position_m,
            elevator_rad,
            rudder_rad,
        }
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
    /// Current law: V3 plus the exponential-flare sink command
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

    /// The schedule parameters of this revision applied on top of
    /// `gains` (feedback gains and cruise speed are the caller's).
    pub fn apply(self, mut gains: Gains) -> Gains {
        // Every revision before V4 (and the rejected alternatives,
        // defined as V3 plus the rejected element) flies without
        // the V4 flare/launch terms, whatever the caller passed;
        // the V5 transient terms are likewise V5-only.
        if !matches!(self, Self::V4ExponentialFlare | Self::V5TransientSmoothing) {
            gains.flare_sink_rate_gain_per_s = 0.0;
            gains.sink_damping_m_per_mps = 0.0;
            gains.dynamic_pressure_normalization = false;
            gains.pitch_rate_feedforward = false;
            gains.alpha_guard_release_band_m = 0.0;
            gains.launch_derivative_boost_m_per_mps2 = 0.0;
            gains.high_altitude_cruise_bonus_mps = 0.0;
        }
        if self != Self::V5TransientSmoothing {
            gains.flare_sink_entry_cap = false;
            gains.launch_speed_ramp_tau_s = 0.0;
        }
        match self {
            Self::V1Initial => {
                gains.flare_start_altitude_m = 1.85;
                gains.flare_shape = FlareShape::Linear;
                gains.headwind_cruise_gain = 0.0;
            }
            Self::V2EaseOutFlare => {
                gains.flare_start_altitude_m = 2.00;
                gains.flare_shape = FlareShape::EaseOut;
                gains.headwind_cruise_gain = 0.0;
            }
            Self::V3WindSchedule => {}
            Self::V4ExponentialFlare | Self::V5TransientSmoothing => {
                gains.flare_sink_rate_gain_per_s = 0.35;
                gains.flare_floor_altitude_m = 1.28;
                gains.sink_damping_m_per_mps = 0.2;
                gains.dynamic_pressure_normalization = true;
                gains.pitch_rate_feedforward = false;
                gains.alpha_guard_release_band_m = 0.2;
                gains.launch_derivative_boost_m_per_mps2 = 0.05;
                gains.high_altitude_cruise_bonus_mps = 0.0;
                if self == Self::V5TransientSmoothing {
                    gains.flare_sink_entry_cap = true;
                    gains.launch_speed_ramp_tau_s = 0.3;
                }
            }
            Self::RejectedSmoothstep => {
                gains.flare_shape = FlareShape::Smoothstep;
            }
            Self::RejectedPreDeceleration => {
                gains.preflare_start_altitude_m = 4.0;
                gains.preflare_speed_mps = 8.9;
            }
            Self::RejectedTailwindCorrection => {
                gains.tailwind_correction = true;
            }
        }
        gains
    }
}

/// Which CG speed law flies the aircraft. Both variants share the
/// elevator attitude hold and rudder heading hold; they differ only in
/// the CG channel and the commanded-speed schedule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControllerKind {
    /// State-feedback CG speed control around a commanded-speed
    /// schedule (cruise, flaring near the water), at one revision.
    StateFeedback(StateFeedbackRevision),
    /// Previous law, preserved for same-model comparison: PI speed hold
    /// at one fixed commanded airspeed around that speed's trim pilot
    /// position, with no flare schedule. Its integral term's phase lag
    /// excited the phugoid (airspeed std-dev about 0.36 m/s in cruise,
    /// 387 m from the Ryukai exit in CG-only mode, against 486 m and
    /// below 0.01 m/s for the state-feedback law).
    LegacyPi,
    /// Elevator-only division: the current state-feedback law
    /// (sf-v5 schedule and gains) allocated entirely to the
    /// elevator, pilot position fixed at the exit-speed trim.
    ElevatorOnly,
    /// Combined division: the current state-feedback law split by
    /// frequency — trim feedforward and proportional speed term
    /// on the CG, damping terms on the elevator.
    Combined,
}

impl Default for ControllerKind {
    fn default() -> Self {
        Self::StateFeedback(StateFeedbackRevision::default())
    }
}

impl ControllerKind {
    /// Parses the `--controller` command-line value: `legacy-pi`, or
    /// `state-feedback` / a state-feedback revision name.
    pub fn parse(value: &str) -> Option<Self> {
        match value {
            "legacy-pi" => Some(Self::LegacyPi),
            "elevator-only" => Some(Self::ElevatorOnly),
            "cg-plus-elevator" => Some(Self::Combined),
            _ => StateFeedbackRevision::parse(value).map(Self::StateFeedback),
        }
    }

    /// The `--controller` command-line value naming this variant.
    pub const fn name(self) -> &'static str {
        match self {
            Self::StateFeedback(revision) => revision.name(),
            Self::LegacyPi => "legacy-pi",
            Self::ElevatorOnly => "elevator-only",
            Self::Combined => "cg-plus-elevator",
        }
    }
}

/// The previous automatic controller, preserved as a selectable variant:
/// CG PI speed hold at a fixed commanded airspeed around that speed's
/// trim pilot position, plus the same elevator attitude hold (with
/// angle-of-attack guard) and rudder heading hold as the current law.
/// Gains and clamps are the original values: CG proportional
/// 0.045 m per m/s, CG integral 0.004 m per (m/s·s) with the integral
/// clamped to ±12 m, pilot position clamped to ±0.38 m.
pub struct LegacyPiController {
    target_speed_mps: f64,
    trim_pilot_position_m: f64,
    trim_pitch_rad: f64,
    launch_heading_rad: f64,
    speed_error_integral: f64,
}

impl LegacyPiController {
    /// CG speed-hold proportional gain (m of pilot travel per m/s).
    const CG_PROPORTIONAL_M_PER_MPS: f64 = 0.045;
    /// CG speed-hold integral gain (m per (m/s·s)).
    const CG_INTEGRAL_M_PER_MPS_S: f64 = 0.004;
    /// Elevator pitch-attitude gain (rad of incidence per rad).
    const ELEVATOR_PITCH_GAIN: f64 = 0.6;
    /// Elevator pitch-rate damping (rad of incidence per rad/s).
    const ELEVATOR_RATE_GAIN: f64 = 0.3;
    /// Rudder heading gain (rad of incidence per rad).
    const RUDDER_HEADING_GAIN: f64 = 0.6;
    /// Rudder yaw-rate damping (rad of incidence per rad/s).
    const RUDDER_RATE_GAIN: f64 = 0.4;

    /// Creates the controller from the trim solution at the commanded speed.
    pub fn new(
        target_speed_mps: f64,
        trim_pilot_position_m: f64,
        trim_pitch_rad: f64,
        launch_heading_rad: f64,
    ) -> Self {
        Self {
            target_speed_mps,
            trim_pilot_position_m,
            trim_pitch_rad,
            launch_heading_rad,
            speed_error_integral: 0.0,
        }
    }

    /// Advances the controller by one physics tick (`dt_s` seconds).
    pub fn step(&mut self, sensors: &Sensors, dt_s: f64) -> Command {
        // CG speed hold: feedforward trim position plus PI on speed error.
        // Positive (forward) pilot travel raises the trim speed.
        let speed_error = self.target_speed_mps - sensors.airspeed_mps;
        self.speed_error_integral =
            (self.speed_error_integral + speed_error * dt_s).clamp(-12.0, 12.0);
        let pilot_position_m = (self.trim_pilot_position_m
            + Self::CG_PROPORTIONAL_M_PER_MPS * speed_error
            + Self::CG_INTEGRAL_M_PER_MPS_S * self.speed_error_integral)
            .clamp(-0.38, 0.38);

        // Elevator attitude hold with rate damping (same law and signs
        // as the current controller).
        let mut elevator_rad = (Self::ELEVATOR_PITCH_GAIN
            * (sensors.pitch_rad - self.trim_pitch_rad)
            + Self::ELEVATOR_RATE_GAIN * sensors.pitch_rate_rad_s)
            .clamp(-ELEVATOR_LIMIT_RAD, ELEVATOR_LIMIT_RAD);
        if let Some(alpha) = sensors.alpha_rad
            && alpha > ALPHA_GUARD_RAD
        {
            let unload = 6.0 * (alpha - ALPHA_GUARD_RAD);
            elevator_rad = elevator_rad.max(unload.min(ELEVATOR_LIMIT_RAD));
        }

        // Rudder heading hold around the launch heading.
        let heading_error = wrap_pi(self.launch_heading_rad - sensors.heading_rad);
        let rudder_rad = (-Self::RUDDER_HEADING_GAIN * heading_error
            + Self::RUDDER_RATE_GAIN * sensors.yaw_rate_rad_s)
            .clamp(-RUDDER_LIMIT_RAD, RUDDER_LIMIT_RAD);

        Command {
            pilot_position_m,
            elevator_rad,
            rudder_rad,
        }
    }
}

/// Wraps an angle to [-pi, pi].
pub fn wrap_pi(angle: f64) -> f64 {
    let mut wrapped = angle % std::f64::consts::TAU;
    if wrapped > std::f64::consts::PI {
        wrapped -= std::f64::consts::TAU;
    } else if wrapped < -std::f64::consts::PI {
        wrapped += std::f64::consts::TAU;
    }
    wrapped
}

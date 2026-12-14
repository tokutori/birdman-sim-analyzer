//! Control layer: the controller contract and the laws behind it.
//!
//! The division (see [`crate::division`]) constrains only the data
//! a controller may obtain and the actuators it may move; it does
//! not reach into controller internals. Accordingly:
//!
//! - A controller receives an [`Observation`]: either the true
//!   state ([`IdealState`], including sink rate and angle of
//!   attack) or a raw [`SensorFrame`], in which sink rate and
//!   angle of attack do not exist as fields. Estimating them is
//!   the controller's own work (see [`estimator`]).
//! - A controller returns an [`ActuatorCommand`] whose channels
//!   are optional: `None` is "no demand on this channel". The
//!   runner overwrites channels the division mask disallows with
//!   fixed values unconditionally, so a law cannot move a channel
//!   outside its division even by commanding it.
//! - Laws ([`laws`]) are pure state machines from
//!   [`EstimatedState`] to [`ActuatorCommand`]; the wrappers in
//!   [`estimator`] adapt them to the observation spec. Which law
//!   flies, with what parameters and presets, is decided by the
//!   factory in `main`, never by the division or the runner.
//!
//! Pure Rust (primitive types only, no physics-crate dependency),
//! so the control layer can be lifted into a `no_std` crate for
//! the real aircraft or the simulator ABI.

pub mod estimator;
pub mod fdi;
pub mod laws;

/// How the angle of attack fed to a law's guard terms is
/// obtained. This is part of the observation contract, not a
/// law-internal switch: a law must never silently lose its
/// alpha limit because the observation stopped supplying alpha
/// while the law still expected a direct value (the former
/// `--rw-only` sensor-channel defect, where `alpha_free` stayed
/// false under realistic sensors and the guard compared
/// against `None`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AlphaSource {
    /// True datum angle of attack. Only constructible with
    /// ideal observation (see [`ObservationPlan::try_new`]).
    #[default]
    Direct,
    /// Estimated from the trajectory: pitch minus flight-path
    /// angle, with the estimator's vertical-wind correction
    /// where one runs. The only source realistic sensors can
    /// supply, and selectable under ideal observation to price
    /// the estimation alone.
    EstimatedFromTrajectory,
}

/// Estimated state consumed by a control law once per update: the
/// output of the controller's own estimation (true values under
/// ideal observation, sensor-fusion estimates otherwise). The law
/// reads nothing else about the world; in particular the headwind
/// the schedule corrects for is an estimate carried here, not a
/// gain, and `alpha_rad` is `None` whenever no angle-of-attack
/// sensor exists.
#[derive(Clone, Copy, Debug)]
pub struct EstimatedState {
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
    /// Datum angle of attack (rad) from the plan's
    /// [`AlphaSource`]: the true value under
    /// [`AlphaSource::Direct`], the trajectory estimate
    /// `alpha_hat` under
    /// [`AlphaSource::EstimatedFromTrajectory`]. Always
    /// present in a state a wrapper hands a law, so a guard
    /// term can never silently compare against `None` and
    /// vanish; `None` is reserved for hand-built states in
    /// tests that model no alpha information at all.
    pub alpha_rad: Option<f64>,
    /// Which source `alpha_rad` came from. Laws whose guard
    /// was designed around one source (the preserved legacy
    /// PI: direct only) check this instead of assuming.
    pub alpha_source: AlphaSource,
    /// Composite-CG sink rate (m/s, positive = descending),
    /// estimated where it is not directly known.
    pub sink_mps: f64,
    /// Estimated uniform headwind (m/s, positive = headwind) the
    /// cruise schedule corrects for.
    pub headwind_mps: f64,
    /// Current pilot (CG) position (m) as observed by the
    /// controller, when the observation carries it. The
    /// elevator-only autopilot's trim feedforward compensates
    /// against this actual position instead of assuming the
    /// pilot sits at the fixed position it was built with, so
    /// an unknown-but-measured CG offset is absorbed by the
    /// feedforward rather than left to the trim integral.
    /// `None` (no pilot-position observation) keeps the
    /// law's built-in fixed position.
    pub pilot_position_m: Option<f64>,
}

/// True state handed to the controller under ideal observation:
/// everything in [`EstimatedState`], known exactly.
#[derive(Clone, Copy, Debug)]
pub struct IdealState {
    pub airspeed_mps: f64,
    pub altitude_m: f64,
    pub pitch_rad: f64,
    pub heading_rad: f64,
    pub pitch_rate_rad_s: f64,
    pub yaw_rate_rad_s: f64,
    pub alpha_rad: Option<f64>,
    pub sink_mps: f64,
    pub headwind_mps: f64,
    /// True pilot (CG) position (m); see
    /// [`EstimatedState::pilot_position_m`].
    pub pilot_position_m: Option<f64>,
}

impl IdealState {
    /// Converts to the estimated state a law consumes,
    /// applying the plan's alpha source: direct keeps the
    /// true alpha, estimated replaces it with the trajectory
    /// proxy computed from the true pitch/sink/airspeed (the
    /// true alpha field is then never read by the law).
    pub fn to_estimated(self, alpha_source: AlphaSource) -> EstimatedState {
        let alpha_rad = match alpha_source {
            AlphaSource::Direct => self.alpha_rad,
            AlphaSource::EstimatedFromTrajectory => Some(alpha_proxy_from(
                self.pitch_rad,
                self.sink_mps,
                self.airspeed_mps,
                0.0,
            )),
        };
        EstimatedState {
            airspeed_mps: self.airspeed_mps,
            altitude_m: self.altitude_m,
            pitch_rad: self.pitch_rad,
            heading_rad: self.heading_rad,
            pitch_rate_rad_s: self.pitch_rate_rad_s,
            yaw_rate_rad_s: self.yaw_rate_rad_s,
            alpha_rad,
            alpha_source,
            sink_mps: self.sink_mps,
            headwind_mps: self.headwind_mps,
            pilot_position_m: self.pilot_position_m,
        }
    }
}

/// One raw sensor frame: what the real aircraft's instruments
/// report. There is deliberately no sink-rate or angle-of-attack
/// field — no sensor measures them, so they cannot leak into a
/// controller as truth; the controller's estimator derives them.
#[derive(Clone, Copy, Debug)]
pub struct SensorFrame {
    /// Gyro pitch rate q (rad/s), with bias and vibration noise.
    pub pitch_rate_rad_s: f64,
    /// Attitude pitch (rad), with bias and noise.
    pub pitch_rad: f64,
    /// Pitot airspeed (m/s), lagged, with zero drift and noise.
    pub airspeed_mps: f64,
    /// Rangefinder altitude (m), with bias, noise, spikes,
    /// dropouts and slant-range error.
    pub altitude_m: f64,
    /// Headwind estimate input (m/s): pitot airspeed minus
    /// delayed GNSS ground speed, as reported to the controller.
    pub headwind_mps: f64,
    /// Vertical specific force (m/s², down positive) from the IMU
    /// accelerometer, with bias and vibration noise.
    pub specific_force_down_mps2: f64,
    /// Heading (rad). The rudder channel is not the subject of
    /// the constraint evaluation, so heading/yaw are reported
    /// exactly, as before.
    pub heading_rad: f64,
    /// Yaw rate r (rad/s), reported exactly (see heading).
    pub yaw_rate_rad_s: f64,
    /// Pilot (CG) position (m) from the rail encoder /
    /// proprioception channel, reported exactly when the
    /// installation carries it. `None` models an aircraft
    /// with no pilot-position observation; laws then fall
    /// back to their built-in fixed position.
    pub pilot_position_m: Option<f64>,
}

/// What the division's observation spec delivers to the
/// controller each tick.
#[derive(Clone, Copy, Debug)]
pub enum Observation {
    Ideal(IdealState),
    Sensors(SensorFrame),
}

/// One controller output. Each channel is optional: `None` makes
/// no demand, and the runner holds the channel at its fixed
/// value. Channels the division mask disallows are overwritten
/// with the fixed values by the runner regardless of the demand.
#[derive(Clone, Copy, Debug, Default)]
pub struct ActuatorCommand {
    /// Desired pilot (CG) position (m).
    pub pilot_position_m: Option<f64>,
    /// Elevator incidence request (rad).
    pub elevator_rad: Option<f64>,
    /// Rudder incidence request (rad).
    pub rudder_rad: Option<f64>,
}

impl ActuatorCommand {
    /// Demand on every channel.
    pub const fn all(pilot_position_m: f64, elevator_rad: f64, rudder_rad: f64) -> Self {
        Self {
            pilot_position_m: Some(pilot_position_m),
            elevator_rad: Some(elevator_rad),
            rudder_rad: Some(rudder_rad),
        }
    }

    /// No demand on any channel.
    pub const fn none() -> Self {
        Self {
            pilot_position_m: None,
            elevator_rad: None,
            rudder_rad: None,
        }
    }
}

/// A flight controller as the runner sees it: an observation in,
/// optionally a new command out. `None` means "no new command
/// this tick" (a sampled controller between updates); the runner
/// holds the previous command through its delay queue. The
/// controller owns its estimation, sampling and law; the runner
/// owns the plant, the sensors, the actuator layer and the
/// division mask.
pub trait FlightController {
    fn step(&mut self, observation: &Observation, dt_s: f64) -> Option<ActuatorCommand>;

    /// Presets the elevator channel to a physical incidence the
    /// surface already holds before the first update (deck
    /// pre-positioning): a law with command-slew state seeds it
    /// from this value instead of neutral, so the first demand
    /// is slew-limited from the held incidence, not from zero.
    /// Default: no slew state to seed.
    fn preset_elevator_rad(&mut self, _elevator_rad: f64) {}

    /// The alpha value the law's guard terms most recently
    /// saw (rad), for evaluation only: the runner records
    /// `e_alpha = alpha_true - alpha_hat` and guard
    /// intervention/missed time from it. The runner never
    /// feeds it back into control. `None` before the first
    /// update, or for a controller with no alpha guard.
    fn alpha_estimate_rad(&self) -> Option<f64> {
        None
    }

    /// Guard threshold (rad) the alpha estimate is compared
    /// against, for the same evaluation record.
    fn alpha_guard_threshold_rad(&self) -> f64 {
        ALPHA_GUARD_RAD
    }

    /// Whether the alpha guard floor actually pushed the
    /// most recent elevator demand up (binding) at the last
    /// law update, for the same evaluation record. Threshold
    /// exceedance alone is not intervention: when the law
    /// already commands above the floor, the floor changes
    /// nothing and this stays false. Held between sampled
    /// updates, like the command itself.
    fn guard_floor_binding(&self) -> bool {
        false
    }
}

/// A control law: estimated state in, channel demand out. Pure
/// computation; observation handling and estimation live in the
/// wrappers around it, so the same law runs under ideal and
/// realistic observation unchanged.
pub trait ControlLaw {
    fn step(&mut self, state: &EstimatedState, dt_s: f64) -> ActuatorCommand;

    /// Seeds command-slew state from a pre-positioned elevator
    /// incidence; see [`FlightController::preset_elevator_rad`].
    fn preset_elevator_rad(&mut self, _elevator_rad: f64) {}

    /// This law's alpha guard threshold (rad), reported for
    /// evaluation of guard intervention/missed time.
    fn alpha_guard_threshold_rad(&self) -> f64 {
        ALPHA_GUARD_RAD
    }

    /// Whether this law's alpha guard floor bound (pushed
    /// the elevator demand up) at its most recent update;
    /// see [`FlightController::guard_floor_binding`]. Laws
    /// with no elevator guard floor report false.
    fn guard_floor_binding(&self) -> bool {
        false
    }
}

impl ControlLaw for Box<dyn ControlLaw> {
    fn step(&mut self, state: &EstimatedState, dt_s: f64) -> ActuatorCommand {
        (**self).step(state, dt_s)
    }

    fn preset_elevator_rad(&mut self, elevator_rad: f64) {
        (**self).preset_elevator_rad(elevator_rad)
    }

    fn alpha_guard_threshold_rad(&self) -> f64 {
        (**self).alpha_guard_threshold_rad()
    }

    fn guard_floor_binding(&self) -> bool {
        (**self).guard_floor_binding()
    }
}

/// Nominal (design) aircraft knowledge a controller may be built
/// with: the trim table and airframe limits of the design
/// aircraft, never of the as-built plant the runner flies. The
/// factory assembles it from the nominal aircraft data; error
/// draws perturb the plant only, so manufacturing error shows up
/// as trim error the law must absorb.
#[derive(Clone, Debug)]
pub struct NominalAircraftInfo {
    /// Trim table sorted by speed, for feedforward interpolation.
    pub trim_table: Vec<TrimPoint>,
    /// Airframe limits (contact altitude, stall break, travel).
    pub limits: AirframeLimits,
    /// Trim point at the commanded/target speed.
    pub target_trim: TrimPoint,
    /// Pilot position (m) the flight starts from: the exit-speed
    /// trim position (falling back to the target trim when the
    /// exit speed has no usable static solution). Also the fixed
    /// value the runner holds the CG channel at when the mask
    /// disallows CG movement, unless the scenario overrides it.
    pub initial_pilot_position_m: f64,
    /// Launch heading (rad) for the rudder heading hold.
    pub launch_heading_rad: f64,
}

/// Angle-of-attack guard threshold (rad). The bundled polar stalls at
/// the bundled polar stall break (see [`AirframeLimits::stall_alpha_rad`]); the guard starts unloading
/// at 0.130 rad.
pub const ALPHA_GUARD_RAD: f64 = 0.130;
/// Elevator angle-of-attack guard floor gain (rad of incidence per
/// rad of alpha beyond the threshold): an independent stall
/// protection floor on the elevator channel, deliberately much
/// stronger than the law's allocated guard term (equivalent gain
/// 0.90 rad/m times CG guard 0.30 m/rad = 0.27 rad/rad). The
/// asymmetry is measured, not accidental: in the ideal divisions
/// the floor never binds (removing it leaves elevator-only
/// 372.6 m and combined 368.9 m unchanged), while under estimator
/// errors (real-world stage 2) removing it costs about 10 m
/// (351.9 m to 341.7 m). Unifying the guard into the allocation
/// would trade that protection for channel symmetry.
pub(crate) const ELEVATOR_ALPHA_GUARD_FLOOR_GAIN: f64 = 6.0;
/// Elevator request clamp, inside the ±0.2 rad structural stop (rad).
pub(crate) const ELEVATOR_LIMIT_RAD: f64 = 0.19;
/// Rudder request clamp for the heading hold (rad). Deliberately small: the
/// measured rudder channel stayed near its neutral throughout the flight.
pub(crate) const RUDDER_LIMIT_RAD: f64 = 0.06;
/// Pilot-position command clamp (m), inside the physical travel
/// the physical travel (see [`AirframeLimits::pilot_travel_limit_m`]).
pub(crate) const PILOT_COMMAND_LIMIT_M: f64 = 0.38;
/// Time constant (s) of the airspeed-derivative low-pass filter.
pub(crate) const SPEED_DERIVATIVE_TAU_S: f64 = 0.30;

/// One trim-table row: commanded speed, trim pilot position, trim pitch.
#[derive(Clone, Copy, Debug)]
pub struct TrimPoint {
    pub speed_mps: f64,
    pub pilot_position_m: f64,
    pub pitch_rad: f64,
    /// Trim datum angle of attack (rad) at this speed.
    pub alpha_rad: f64,
}

/// Airframe limits the control law needs, supplied by the runner
/// from the aircraft data so this layer stays independent of the
/// aircraft and physics crates. The default is the bundled
/// REWRITE aircraft.
#[derive(Clone, Copy, Debug)]
pub struct AirframeLimits {
    /// Composite-CG altitude at water contact (m).
    pub contact_altitude_m: f64,
    /// Stall-break datum angle of attack (rad).
    pub stall_alpha_rad: f64,
    /// Physical pilot travel limit (m, symmetric).
    pub pilot_travel_limit_m: f64,
}

impl Default for AirframeLimits {
    fn default() -> Self {
        Self {
            contact_altitude_m: 1.32,
            stall_alpha_rad: 0.14921760787408836,
            pilot_travel_limit_m: 0.4,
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

/// Feedforward trim pilot position, pitch and alpha at a commanded
/// speed, linearly interpolated over the trim table (clamped at
/// the ends). Shared by the newer division controllers; the
/// state-feedback law keeps its own copy so its established
/// numbers cannot drift through this helper.
pub fn trim_at(table: &[TrimPoint], speed_mps: f64) -> (f64, f64, f64) {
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

/// Rudder heading hold shared by the division controllers
/// (probe-verified sign: positive rudder turns left).
pub fn rudder_heading_hold(input: &EstimatedState, launch_heading_rad: f64) -> f64 {
    let heading_error = wrap_pi(launch_heading_rad - input.heading_rad);
    (-0.6 * heading_error + 0.4 * input.yaw_rate_rad_s).clamp(-RUDDER_LIMIT_RAD, RUDDER_LIMIT_RAD)
}

/// Alpha proxy from pitch, sink rate, airspeed and the
/// estimated vertical wind (`alpha ~= theta - gamma_air`).
/// The flight-path angle must be the air-relative one: the
/// ground sink rate includes the vertical wind (down
/// positive), so the air-relative sink is
/// `sink_mps - vertical_wind_down_mps`. Ignoring the vertical
/// wind biases alpha_hat by about `w_down / V` in gusts,
/// which is exactly when the guard matters.
pub fn alpha_proxy_from(
    pitch_rad: f64,
    sink_mps: f64,
    airspeed_mps: f64,
    vertical_wind_down_mps: f64,
) -> f64 {
    let air_sink_mps = sink_mps - vertical_wind_down_mps;
    let horizontal = (airspeed_mps * airspeed_mps - air_sink_mps * air_sink_mps)
        .max(0.0)
        .sqrt();
    pitch_rad - (-air_sink_mps).atan2(horizontal.max(1.0))
}

/// Alpha proxy from an estimated state, preferring the
/// alpha the observation plan already supplied (direct or
/// the estimator's vertical-wind-corrected `alpha_hat`) and
/// falling back to the uncorrected trajectory proxy only for
/// hand-built states carrying no alpha.
pub fn alpha_proxy_rad(input: &EstimatedState) -> f64 {
    input.alpha_rad.unwrap_or_else(|| {
        alpha_proxy_from(input.pitch_rad, input.sink_mps, input.airspeed_mps, 0.0)
    })
}

/// Independent elevator stall-protection floor: beyond the guard
/// threshold the elevator request is at least the unload
/// deflection. Same floor the state-feedback law applies.
pub fn alpha_guard_floor_rad(alpha_rad: f64, threshold_rad: f64) -> f64 {
    if alpha_rad > threshold_rad {
        (ELEVATOR_ALPHA_GUARD_FLOOR_GAIN * (alpha_rad - threshold_rad)).min(ELEVATOR_LIMIT_RAD)
    } else {
        -ELEVATOR_LIMIT_RAD
    }
}

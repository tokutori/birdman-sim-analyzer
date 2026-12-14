//! Flight runner (the simulation loop): initializes the physics
//! model at the platform-exit state and flies it until water
//! contact. The runner owns the plant, the environment, the
//! sensor model, the actuator layer, the command delay queue and
//! the division mask enforcement. It does not know which control
//! law flies: the controller arrives as a
//! `Box<dyn FlightController>` assembled by the factory, receives
//! the observation the division spec allows, and its demands on
//! mask-disallowed channels are overwritten with fixed values
//! unconditionally.

use std::error::Error;

pub mod actuator;
pub mod environment;
pub mod fault;
pub mod plant;
pub mod probe;
pub mod realworld;
pub mod sensor;

pub use probe::probe_signs;

use birdman_sim_physics::{
    BodyVector, CompositeCgLaunchConditions, ControlMode, Gravity, HybridAerodynamicLoad, NedPoint,
    NedVector, PHYSICS_DT_SECONDS, PilotPositionTarget, TailFlightTickConfig, TailFlightTickInput,
    TailFlightTickOutcome, TailFlightTickState, TailIncidence, TailIncidenceRequest,
    TailPilotIntent, TailPilotPositionCommand, TailRateTarget, UnitQuaternion,
    WaterContactGeometry, WindField, advance_tail_flight_tick_with_contact,
    flight_state_from_composite_cg_launch, observe_tail_controller,
};

use crate::aircraft::{
    AIR_DENSITY_KG_M3, GRAVITY_MPS2, PILOT_TRAVEL_LIMIT_M, RewriteAircraft, contact_points,
    nominal_trim_at, nominal_try_trim_at,
};
use crate::control::{ActuatorCommand, FlightController, IdealState, Observation};
use crate::division::{Division, ObservationSpec};
use crate::sim::actuator::{ServoModel, ServoParams, TrimDrag};
use crate::sim::environment::{EnvironmentParams, GustState, Rng};
use crate::sim::fault::{FaultExposure, FaultInjector};
use crate::sim::plant::{drag_n, polar_drag_breakdown};
use crate::sim::realworld::RealWorldConfig;
use crate::sim::sensor::{
    ObservationModel, TrueState, body_to_ned_matrix, point_altitude_m, point_velocity_ned, rotate,
    specific_force_at_point,
};

/// Measured platform-exit state (TORICA 2025 flight, log t = 3.7 s):
/// airspeed about 7.6 m/s, CG altitude about 11.9 m, pitch about 0 deg.
pub const EXIT_AIRSPEED_MPS: f64 = 7.6;
/// Measured platform-exit CG altitude (m above the water plane).
pub const EXIT_ALTITUDE_M: f64 = 11.9;
/// Longest simulated flight (s); a run that has not touched water by then
/// is reported as unterminated instead of looping forever.
pub const MAX_FLIGHT_SECONDS: f64 = 150.0;

/// Tail incidence at trim (rad). The whole-aircraft static polar — and
/// therefore the `SteadyGlideTrim` solution — is defined at neutral tail
/// incidence; in the tick, incidence is a deviation from that baseline,
/// so the trim value of both surfaces' incidence is zero.
const TRIM_INCIDENCE_RAD: f64 = 0.0;

/// One recorded sample of a simulated flight, at composite-CG reference.
#[derive(Clone, Copy, Debug)]
pub struct SimSample {
    /// Time since platform exit (s).
    pub t_s: f64,
    /// Composite-CG altitude above the water plane (m).
    pub altitude_m: f64,
    /// Air-relative speed (m/s).
    pub airspeed_mps: f64,
    /// Body pitch angle (deg, nose-up positive).
    pub pitch_deg: f64,
    /// Vertical speed of the composite CG (m/s, positive = descending).
    pub sink_mps: f64,
    /// Horizontal displacement from the exit point (m): the
    /// straight-line distance, NOT the cumulative track length.
    /// This is the representative flight distance.
    pub distance_m: f64,
    /// Cumulative horizontal track length (m).
    pub track_length_m: f64,
    /// Displacement projected onto the launch heading
    /// direction (m).
    pub projected_distance_m: f64,
    /// Pilot (CG) position (m).
    pub pilot_position_m: f64,
    /// Held elevator incidence (deg).
    pub elevator_deg: f64,
    /// Held rudder incidence (deg).
    pub rudder_deg: f64,
    /// Datum angle of attack (deg).
    pub alpha_deg: f64,
    /// Aerodynamic drag (N): the component of the total aerodynamic
    /// force opposite the air-relative velocity, from the sensors'
    /// specific force (total wrench force / total mass) projected on
    /// the velocity direction (cos alpha, 0, sin alpha) in body axes;
    /// sideslip is neglected (near zero in these runs).
    pub drag_n: f64,
    /// Induced drag (N) from the whole-aircraft static polar alone:
    /// dynamic pressure at the datum air-relative speed, times the polar
    /// reference area, times the induced-drag coefficient at the datum
    /// angle of attack, scaled by the ground-effect factor derived at
    /// the main wing's quarter-chord centroid (the same derivation the
    /// hybrid load uses). Hybrid strip increments are not included, so
    /// `induced_drag_n + profile_drag_n` need not equal `drag_n`.
    pub induced_drag_n: f64,
    /// True body pitch rate q (deg/s) from the flight state, not a
    /// finite difference of the (quantized) pitch output.
    pub pitch_rate_deg_s: f64,
    /// Pilot (CG) travel velocity (m/s, positive = moving forward).
    pub pilot_velocity_mps: f64,
    /// Profile drag (N) from the whole-aircraft static polar alone:
    /// dynamic pressure times reference area times the profile-drag
    /// coefficient at the datum angle of attack. Ground effect does
    /// not scale this part.
    pub profile_drag_n: f64,
    /// Alpha value the controller's guard terms saw (deg):
    /// true alpha under direct source, alpha_hat under
    /// estimated source. Evaluation record only.
    pub alpha_hat_deg: f64,
    /// Alpha estimation error e_alpha = alpha_true - alpha_hat
    /// (deg). Evaluation only; never fed back into control.
    pub e_alpha_deg: f64,
}

/// Alpha-estimation evaluation aggregates for one flight,
/// computed by the runner from true alpha (evaluation-only
/// access) against the alpha the controller's guard saw.
#[derive(Clone, Copy, Debug, Default)]
pub struct AlphaEvaluation {
    pub samples: usize,
    pub mean_e_alpha_deg: f64,
    pub rms_e_alpha_deg: f64,
    pub max_abs_e_alpha_deg: f64,
    /// Time (s) the alpha guard floor actually pushed the
    /// elevator demand up (binding, as reported by the
    /// law): true guard intervention. Threshold exceedance
    /// while the law already commands above the floor is
    /// not intervention and is counted only in the
    /// exceedance classification below.
    pub guard_intervention_s: f64,
    /// Time (s) both true alpha and alpha_hat beyond the
    /// guard threshold (threshold classification only;
    /// the floor may or may not have bound).
    pub exceedance_both_s: f64,
    /// Time (s) true alpha beyond the threshold while
    /// alpha_hat was not: the estimate hid the exceedance.
    pub exceedance_missed_s: f64,
    /// Time (s) alpha_hat beyond the threshold while true
    /// alpha was not: a false exceedance indication.
    pub exceedance_false_s: f64,
}

/// How a simulated flight ended. The distinction matters for
/// statistics: a time-capped run is right-censored (its distance
/// so far is a lower bound, not a flight distance) and must not be
/// pooled with water-contact runs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FlightTermination {
    /// Water contact at this time (s since exit).
    WaterContact { time_s: f64 },
    /// Still flying at the time cap (s): right-censored.
    TimeLimit { time_s: f64 },
    /// Non-finite state encountered; the run is unusable.
    NumericalFailure,
    /// Stopped early at a projected-distance threshold
    /// (survival division): the pass is already decided and
    /// the recorded distance is right-censored at the
    /// threshold, not a flight distance.
    PassThreshold { time_s: f64 },
    /// Stopped early because the remaining altitude cannot
    /// carry the aircraft to the pass threshold even at a
    /// generous glide ratio (survival division): the fail
    /// is already decided and the recorded distance is a
    /// lower bound, not a flight distance.
    BelowPassPotential { time_s: f64 },
}

impl FlightTermination {
    /// Water-contact time, when contact was reached.
    pub fn contact_time_s(&self) -> Option<f64> {
        match self {
            Self::WaterContact { time_s } => Some(*time_s),
            _ => None,
        }
    }

    /// Short label for CSVs and reports.
    pub fn label(&self) -> &'static str {
        match self {
            Self::WaterContact { .. } => "water_contact",
            Self::TimeLimit { .. } => "time_limit",
            Self::NumericalFailure => "numerical_failure",
            Self::PassThreshold { .. } => "pass_threshold",
            Self::BelowPassPotential { .. } => "below_pass_potential",
        }
    }
}

/// A completed (or time-capped) simulated flight.
pub struct FlightRun {
    /// Per-tick samples, starting at the exit state (t = 0).
    pub samples: Vec<SimSample>,
    /// How the flight ended.
    pub termination: FlightTermination,
    /// Alpha estimation / guard evaluation aggregates.
    pub alpha_evaluation: AlphaEvaluation,
    /// Fault-environment exposure actually received (wind
    /// cell encounter, non-finite command holds). Zero for
    /// fault-free runs.
    pub fault_exposure: FaultExposure,
    /// Final horizontal displacement from the exit point
    /// (m), recorded whether or not per-tick samples were.
    pub final_distance_m: f64,
}

impl FlightRun {
    /// Water-contact time (s since exit), when contact was reached.
    pub fn contact_time_s(&self) -> Option<f64> {
        self.termination.contact_time_s()
    }
}

/// Initial state of a simulated flight at platform exit.
#[derive(Clone, Copy, Debug)]
pub struct ExitState {
    /// Air-relative speed at exit (m/s).
    pub airspeed_mps: f64,
    /// Composite-CG altitude above the water plane at exit (m).
    pub altitude_m: f64,
    /// Body pitch at exit (rad, nose-up positive). The velocity stays
    /// horizontal (the deck exit trajectory), so a pitched exit starts
    /// at that angle of attack — as the measured Ray exit did, with the
    /// pull-up already under way on the deck.
    pub pitch_rad: f64,
    /// Initial pitch rate q (rad/s, nose-up positive).
    pub pitch_rate_rad_s: f64,
    /// Exit heading offset (rad) from the scenario launch
    /// heading; velocity and attitude yaw together. The
    /// controller is built against the nominal heading, so
    /// a nonzero offset is unknown to it.
    pub heading_rad: f64,
}

/// The measured Ryukai exit state (see the constants above).
pub const RYUKAI_EXIT_STATE: ExitState = ExitState {
    airspeed_mps: EXIT_AIRSPEED_MPS,
    altitude_m: EXIT_ALTITUDE_M,
    pitch_rad: 0.0,
    pitch_rate_rad_s: 0.0,
    heading_rad: 0.0,
};

/// Deck run before platform exit: the aircraft accelerates
/// along the deck, constrained to the exit pitch and altitude
/// (carried / on its cart), while the controller, estimator,
/// command delay and servos already run on live observations.
/// At the end of the run the flight is released from exactly
/// the [`ExitState`] the no-deck-run flight starts from, so
/// the only difference is the controller/actuator state the
/// run produced — including any launch-phase timers the law
/// has already spent. Aerodynamic pitch response on the deck
/// is not modelled: the constraint holds pitch and altitude,
/// which is the carried-aircraft case; a free-rotation deck
/// phase would need a ground-contact model the physics crate
/// does not have.
#[derive(Clone, Copy, Debug)]
pub struct DeckRun {
    /// Run duration (s) from start to exit.
    pub duration_s: f64,
    /// Airspeed at the start of the run (m/s); the headwind
    /// alone at a standstill. Airspeed rises to the exit
    /// airspeed over the run.
    pub start_airspeed_mps: f64,
    /// Smoothstep (ease-in-out) speed profile instead of
    /// linear acceleration: zero acceleration at both ends.
    pub smoothstep: bool,
}

impl DeckRun {
    /// Airspeed at fraction `f` of the run.
    fn airspeed_mps(&self, f: f64, exit_airspeed_mps: f64) -> f64 {
        let f = f.clamp(0.0, 1.0);
        let shape = if self.smoothstep {
            f * f * (3.0 - 2.0 * f)
        } else {
            f
        };
        self.start_airspeed_mps + shape * (exit_airspeed_mps - self.start_airspeed_mps)
    }
}

/// One flight to run. The division (mask + observation spec),
/// the assembled controller, and the scenario (exit state, wind,
/// plant/actuator/sensor/environment conditions) meet only here;
/// no field names a control law or a controller parameter.
pub struct RunSpec {
    /// Actuator mask and observation spec for this flight.
    pub division: Division,
    /// The controller, assembled by the factory with its law,
    /// estimator and presets. Boxed: the runner cannot see, and
    /// must not need, which law it is.
    pub controller: Box<dyn FlightController>,
    /// Platform-exit state.
    pub exit: ExitState,
    /// Uniform headwind (m/s, positive = headwind),
    /// opposing the launch heading.
    pub headwind_mps: f64,
    /// Launch heading (rad, NED yaw of the exit direction;
    /// 0 is north, the established scenario). The exit
    /// velocity, the headwind direction, the projected
    /// distance and the GNSS heading projection all follow
    /// it; the controller's heading-hold target is set to
    /// the same value through the factory. At 0 every
    /// number reproduces the established scenario.
    pub launch_heading_rad: f64,
    /// Trim reference speed (m/s): selects the nominal trim the
    /// pilot-position mapping is centred on.
    pub target_speed_mps: f64,
    /// Pilot position (m) the flight starts from and the CG
    /// channel is held at when the mask disallows CG movement
    /// (or the law makes no CG demand). `None` is the exit-speed
    /// trim position the controlled flights start from, falling
    /// back to the target trim when the exit speed has no usable
    /// static solution; the uncontrolled comparison runs pass the
    /// target-speed trim explicitly.
    pub fixed_pilot_position_m: Option<f64>,
    /// Plant/actuator/sensor/environment conditions
    /// (`RealWorldConfig::ideal()` is the unconstrained plant).
    pub conditions: RealWorldConfig,
    /// Record per-tick samples. The survival division flies
    /// thousands of trials and needs only the final
    /// distance, termination and exposure; skipping sample
    /// recording (and the per-tick drag breakdown) is its
    /// main speed lever.
    pub record_samples: bool,
    /// Stop the flight once the projected distance reaches
    /// this threshold (m). `None` flies to water contact.
    /// The survival division sets it above its pass
    /// threshold: most passing flights are long, and their
    /// remaining float cannot un-pass them.
    pub stop_distance_m: Option<f64>,
    /// Elevator incidence (rad) the surface already holds at
    /// exit (deck pre-positioning). Seeds the physics
    /// incidence, the servo state, the held command and the
    /// law's command-slew state consistently, so the first
    /// demand is slew-limited from the held incidence rather
    /// than from neutral. 0 is the established start.
    pub initial_elevator_rad: f64,
    /// Deck run before exit; `None` starts the controller at
    /// exit, as established.
    pub deck_run: Option<DeckRun>,
}

/// Applies the additional tail (trim) drag as an aerodynamic
/// load impulse over `dt_s`: datum velocity reduced along the
/// air-relative velocity, plus the pitch angular impulse of
/// the drag force acting at the tail station (r = [-2.9, 0,
/// 0.1] m). The physics tick accepts no external force, so
/// this operator-split impulse is the closest integration
/// available; the runner applies it Strang-style, half before
/// and half after each tick, instead of the former single
/// post-tick impulse. Reconstruction preserves every part
/// of the tick state the physics API exposes for it: the
/// retained pilot demand (passed as the reconstruction
/// target, so demand and target coincide until the next
/// tick's command resolves them again) and the wing
/// bending factor (re-attached). Two parts have no public
/// restoration path in the pinned physics crate: the
/// pilot-stop latch and the internal controller history.
/// The history is inert in external mode, but the latch is
/// a certified-stop safety state, so while a stop is
/// latched the impulse is skipped rather than clearing
/// the latch by reconstruction (the drag half-impulses
/// during a stop are the smaller error). A physics-side
/// `with_flight_state` preserving the whole boundary
/// state would remove both compromises.
/// `force_trim_drag_machinery` runs the same reconstruction
/// at zero coefficient as the control.
fn apply_trim_drag_impulse(
    aircraft: &birdman_sim_physics::AircraftModel,
    state: TailFlightTickState,
    trim_drag: TrimDrag,
    wind_ned_mps: [f64; 3],
    alpha_rad: f64,
    dt_s: f64,
) -> Result<TailFlightTickState, Box<dyn Error>> {
    if state.pilot_stopping_target().is_some() {
        return Ok(state);
    }
    let flight = state.flight_state();
    let [vx, vy, vz] = flight.datum_velocity_ned().components();
    let air_velocity = [
        vx - wind_ned_mps[0],
        vy - wind_ned_mps[1],
        vz - wind_ned_mps[2],
    ];
    let airspeed = air_velocity[0]
        .hypot(air_velocity[1])
        .hypot(air_velocity[2]);
    if airspeed <= 1.0 {
        return Ok(state);
    }
    let q_pa = 0.5 * AIR_DENSITY_KG_M3 * airspeed * airspeed;
    let force_n = trim_drag.force_n(q_pa, state.incidence().elevator_rad());
    let total_mass_kg = aircraft.airframe_mass_kg() + aircraft.pilot_mass_kg();
    let delta_v = force_n / total_mass_kg * dt_s;
    // Pitch moment of the tail drag about the datum:
    // M_y = z*Fx - x*Fz with F = -D (cos alpha, 0, sin alpha)
    // at r = (-2.9, 0, 0.1) m.
    let moment_y_nm = -0.1 * force_n * alpha_rad.cos() - 2.9 * force_n * alpha_rad.sin();
    let iyy_kg_m2 =
        50.7894 + aircraft.pilot_mass_kg() * flight.pilot_position_m() * flight.pilot_position_m();
    let [omega_x, omega_y, omega_z] = flight.angular_velocity_body().components();
    let reduced = birdman_sim_physics::FlightState::try_new(
        flight.datum_position_ned(),
        NedVector::try_new(
            vx - delta_v * air_velocity[0] / airspeed,
            vy - delta_v * air_velocity[1] / airspeed,
            vz - delta_v * air_velocity[2] / airspeed,
        )?,
        flight.attitude_body_to_ned(),
        BodyVector::try_new(omega_x, omega_y + moment_y_nm / iyy_kg_m2 * dt_s, omega_z)?,
        flight.pilot_position_m(),
        flight.pilot_velocity_mps(),
    )?;
    let reconstructed = TailFlightTickState::try_new(
        aircraft,
        state.tick_index(),
        reduced,
        state.incidence(),
        state.pilot_position_demand(),
    )?;
    Ok(match state.wing_bending_factor() {
        Some(factor) => reconstructed.with_wing_bending_factor(factor),
        None => reconstructed,
    })
}

/// Runs one flight from its [`RunSpec`].
pub fn run_flight(spec: RunSpec) -> Result<FlightRun, Box<dyn Error>> {
    let RunSpec {
        division,
        mut controller,
        exit,
        headwind_mps,
        launch_heading_rad,
        target_speed_mps,
        fixed_pilot_position_m,
        conditions,
        record_samples,
        stop_distance_m,
        initial_elevator_rad,
        deck_run,
    } = spec;
    // Plant vs controller knowledge: the physics flies the
    // variations-applied aircraft, but the trim references (the
    // mapping neutral, the fixed pilot position) come from the
    // nominal design aircraft, as does every trim reference the
    // factory built the controller from. A controller that knew
    // the as-built mass/CG/drag trim table would erase exactly
    // the design/manufacturing error the evaluation prices.
    // Fault spec (250 m survival division): extreme CG
    // offset joins the plant variations, gust/shear scaling
    // joins the environment. `FaultSpec::NONE` leaves both
    // untouched, so established results reproduce.
    let fault = conditions.fault;
    let mut variations = conditions.variations;
    variations.cg_offset_m += fault.cg_offset_m;
    variations.apply_offset(&fault.airframe);
    let mut environment = conditions.environment;
    if fault.gust_scale > 0.0 {
        environment.gust_sigma_mps = EnvironmentParams::STAGE3.gust_sigma_mps * fault.gust_scale;
        environment.vertical_gust_sigma_mps =
            EnvironmentParams::STAGE3.vertical_gust_sigma_mps * fault.gust_scale;
    }
    if fault.dryden_w20_mps > 0.0 {
        environment.dryden_w20_mps = fault.dryden_w20_mps;
    }
    if fault.shear_surface_fraction < 1.0 {
        environment.shear_surface_fraction = fault.shear_surface_fraction;
        if environment.shear_reference_height_m <= 0.0 {
            environment.shear_reference_height_m =
                EnvironmentParams::STAGE3.shear_reference_height_m;
        }
    }
    let rewrite = RewriteAircraft::with_variations(&variations);
    let aircraft = rewrite.aircraft();
    let surfaces = rewrite.surfaces();
    let model = rewrite.model(&surfaces);
    // Launch heading unit vector (NED horizontal): the
    // exit direction the headwind opposes.
    let heading_dir = [launch_heading_rad.cos(), launch_heading_rad.sin()];
    let mut load = HybridAerodynamicLoad::try_new(
        model,
        AIR_DENSITY_KG_M3,
        WindField::uniform(NedVector::try_new(
            -headwind_mps * heading_dir[0],
            -headwind_mps * heading_dir[1],
            0.0,
        )?),
    )?;

    let trim = nominal_trim_at(target_speed_mps);
    // The exit speed sits close to the stall, so its static
    // solution may not exist or may demand a pilot position
    // outside the physical travel; then the flight starts from
    // the target trim position.
    let initial_pilot_position_m = fixed_pilot_position_m.unwrap_or_else(|| {
        nominal_try_trim_at(exit.airspeed_mps)
            .map(|exit_trim| exit_trim.pilot_position_m())
            .filter(|position| (-PILOT_TRAVEL_LIMIT_M..=PILOT_TRAVEL_LIMIT_M).contains(position))
            .unwrap_or_else(|| trim.pilot_position_m())
    });
    let mapping =
        birdman_sim_physics::TailPilotPositionMapping::try_new(&aircraft, trim.pilot_position_m())?;

    // Arbitrary in-flight initialization: the physics crate converts
    // composite-CG launch conditions into the datum-based flight state, so
    // the measured exit state can be set directly.
    // Yaw (launch heading plus exit offset) composed with
    // pitch: q = q_yaw * q_pitch. At heading 0 this is
    // exactly the established pitch-only quaternion.
    let total_heading_rad = launch_heading_rad + exit.heading_rad;
    let (cy, sy) = (
        (total_heading_rad / 2.0).cos(),
        (total_heading_rad / 2.0).sin(),
    );
    let (cp, sp) = ((exit.pitch_rad / 2.0).cos(), (exit.pitch_rad / 2.0).sin());
    let orientation = UnitQuaternion::try_new(cy * cp, -sy * sp, cy * sp, cp * sy)?;
    let launch = CompositeCgLaunchConditions::try_new(
        NedPoint::try_new(0.0, 0.0, -exit.altitude_m)?,
        // Ground velocity: exit airspeed along the actual
        // exit heading, less the headwind along the course.
        NedVector::try_new(
            exit.airspeed_mps * total_heading_rad.cos() - headwind_mps * heading_dir[0],
            exit.airspeed_mps * total_heading_rad.sin() - headwind_mps * heading_dir[1],
            0.0,
        )?,
        orientation,
        BodyVector::try_new(0.0, exit.pitch_rate_rad_s, 0.0)?,
        initial_pilot_position_m,
        0.0,
    )?;
    let flight_state = flight_state_from_composite_cg_launch(&aircraft, launch)?;
    let mut state = TailFlightTickState::try_new(
        &aircraft,
        0,
        flight_state,
        TailIncidence::try_new(initial_elevator_rad, 0.0)?,
        PilotPositionTarget::try_new(&aircraft, initial_pilot_position_m)?,
    )?;
    let config = TailFlightTickConfig::external(
        ControlMode::Automatic,
        mapping,
        Gravity::try_new(GRAVITY_MPS2)?,
    );
    let points = contact_points();
    let geometry = WaterContactGeometry::try_new(&points)?;

    // Interface/actuator layer state: sensor model, servos, gust
    // process, delayed command queue.
    let mut rng = Rng::new(conditions.seed);
    let mut observation_model = ObservationModel::new(
        conditions.observation,
        conditions.seed,
        conditions.installation,
    );
    let mut elevator_servo = ServoModel::with_initial(
        ServoParams {
            tau_s: conditions.elevator_servo_tau_s,
            angle_limit_rad: conditions.elevator_angle_limit_rad,
            backlash_rad: ServoParams::ELEVATOR.backlash_rad * conditions.backlash_scale,
            ..ServoParams::ELEVATOR
        },
        initial_elevator_rad,
    );
    let mut rudder_servo = ServoModel::new(ServoParams {
        backlash_rad: ServoParams::RUDDER.backlash_rad * conditions.backlash_scale,
        ..ServoParams::RUDDER
    });
    let mut gust = GustState::default();
    let mut fault_injector = FaultInjector::new(fault, conditions.seed);
    let mut fault_exposure = FaultExposure::default();
    let mut cell_origin_x_m: Option<f64> = None;
    let mut cell_vertical_wind_mps: f64;
    // Delayed commands are released by integer tick, not by a
    // floating-point time comparison: `now + delay <= later_now`
    // can miss by one ulp and hold a command a whole tick (10 ms)
    // longer than the configured delay.
    let mut command_queue: std::collections::VecDeque<(u64, ActuatorCommand)> =
        std::collections::VecDeque::new();
    controller.preset_elevator_rad(initial_elevator_rad);
    let mut held_command = ActuatorCommand {
        elevator_rad: Some(initial_elevator_rad),
        ..ActuatorCommand::none()
    };
    let mut effective_headwind_mps = headwind_mps;
    // Dryden shaping filters need the flight speed and the
    // span (q_g averaging lag); speed is the previous tick's
    // telemetry, span the polar reference span.
    let span_m = rewrite.polar().reference().span_meters();
    let mut current_airspeed_mps = exit.airspeed_mps;
    // Previous body angular velocity, for the IMU mounting
    // tangential term (angular acceleration by difference).
    let mut previous_angular_velocity_body: Option<[f64; 3]> = None;
    // Previous pilot travel velocity, for the IMU moving-CG
    // relative-acceleration term (by difference, as above).
    let mut previous_pilot_velocity_mps: Option<f64> = None;
    let mut alpha_eval_count = 0_usize;
    let mut alpha_eval_sum_e = 0.0;
    let mut alpha_eval_sum_e2 = 0.0;
    let mut alpha_eval_max_abs_e = 0.0_f64;
    let mut alpha_eval_intervention_s = 0.0;
    let mut alpha_eval_exceedance_both_s = 0.0;
    let mut alpha_eval_exceedance_missed_s = 0.0;
    let mut alpha_eval_exceedance_false_s = 0.0;

    // Deck run: controller, estimator, delay queue and servos
    // run while the aircraft is constrained to the exit pitch
    // and altitude and accelerates to the exit airspeed. The
    // flight state itself is untouched; only the
    // controller/actuator state carries into the release, and
    // the physics incidence at release is the applied servo
    // incidence the run ended with. Fault injection and gusts
    // start at exit, as established.
    if let Some(deck) = deck_run {
        let deck_ticks = (deck.duration_s / PHYSICS_DT_SECONDS).round() as i64;
        let delay_ticks = (conditions.command_delay_s / PHYSICS_DT_SECONDS).round() as i64;
        let mut deck_queue: std::collections::VecDeque<(i64, ActuatorCommand)> =
            std::collections::VecDeque::new();
        let mut applied_elevator_rad = initial_elevator_rad;
        let mut applied_rudder_rad = 0.0;
        for i in 0..deck_ticks {
            // Tick index relative to exit: -deck_ticks .. -1.
            let tick = i - deck_ticks;
            let fraction = (i + 1) as f64 / deck_ticks.max(1) as f64;
            let airspeed_mps = deck.airspeed_mps(fraction, exit.airspeed_mps);
            let observation = match division.observation.spec() {
                ObservationSpec::Ideal => Observation::Ideal(IdealState {
                    airspeed_mps,
                    altitude_m: exit.altitude_m,
                    pitch_rad: exit.pitch_rad,
                    heading_rad: total_heading_rad,
                    pitch_rate_rad_s: 0.0,
                    yaw_rate_rad_s: 0.0,
                    // Horizontal velocity on the deck: the
                    // flight-path angle is zero, so alpha is
                    // the deck pitch.
                    alpha_rad: Some(exit.pitch_rad),
                    sink_mps: 0.0,
                    headwind_mps,
                    pilot_position_m: Some(initial_pilot_position_m),
                }),
                ObservationSpec::RealisticSensors => {
                    let truth = TrueState {
                        airspeed_mps,
                        altitude_m: exit.altitude_m,
                        slant_range_m: exit.altitude_m / exit.pitch_rad.cos().max(0.5),
                        pitch_rad: exit.pitch_rad,
                        pitch_rate_rad_s: 0.0,
                        gnss_ground_speed_mps: airspeed_mps - headwind_mps,
                        pilot_position_m: initial_pilot_position_m,
                        // Constrained on the deck: the normal
                        // force carries the weight.
                        specific_force_down_mps2: -GRAVITY_MPS2 * exit.pitch_rad.cos(),
                        heading_rad: total_heading_rad,
                        yaw_rate_rad_s: 0.0,
                    };
                    Observation::Sensors(observation_model.measure(
                        &truth,
                        PHYSICS_DT_SECONDS,
                        &mut rng,
                    ))
                }
            };
            if let Some(command) = controller.step(&observation, PHYSICS_DT_SECONDS) {
                deck_queue.push_back((tick + delay_ticks, command));
            }
            while deck_queue
                .front()
                .is_some_and(|(release_tick, _)| *release_tick <= tick)
            {
                held_command = deck_queue.pop_front().expect("front checked").1;
            }
            let mask = division.mask;
            let elevator_demand_rad = if mask.allow_elevator {
                held_command.elevator_rad.unwrap_or(initial_elevator_rad)
            } else {
                initial_elevator_rad
            };
            let rudder_demand_rad = if mask.allow_rudder {
                held_command.rudder_rad.unwrap_or(0.0)
            } else {
                0.0
            };
            if elevator_demand_rad.is_finite() && rudder_demand_rad.is_finite() {
                if conditions.servo {
                    applied_elevator_rad =
                        elevator_servo.step(elevator_demand_rad, PHYSICS_DT_SECONDS);
                    applied_rudder_rad = rudder_servo.step(rudder_demand_rad, PHYSICS_DT_SECONDS);
                } else {
                    applied_elevator_rad = elevator_demand_rad;
                    applied_rudder_rad = rudder_demand_rad;
                }
            }
        }
        // Pending delayed commands carry over the release.
        for (release_tick, command) in deck_queue {
            command_queue.push_back((release_tick.max(0) as u64, command));
        }
        state = TailFlightTickState::try_new(
            &aircraft,
            0,
            state.flight_state(),
            TailIncidence::try_new(applied_elevator_rad, applied_rudder_rad)?,
            PilotPositionTarget::try_new(&aircraft, initial_pilot_position_m)?,
        )?;
    }

    let max_ticks = (MAX_FLIGHT_SECONDS / PHYSICS_DT_SECONDS) as u64;
    let mut samples = Vec::new();
    let mut origin: Option<[f64; 2]> = None;
    let mut previous_cg: Option<[f64; 2]> = None;
    let mut track_length_m = 0.0_f64;
    let mut final_distance_m = 0.0_f64;
    let mut termination = FlightTermination::TimeLimit {
        time_s: MAX_FLIGHT_SECONDS,
    };

    loop {
        // Composite-CG altitude for the shear factor, derived
        // from the state before the load is rebuilt. The
        // rotation and CG offset are reused by the sensor
        // observation below (same tick state), instead of
        // recomputing them there.
        let (cg_altitude_m, cg_x_m, rotation, _cg_frd_m, datum_altitude_m) = {
            let flight_state = state.flight_state();
            let datum_position = flight_state.datum_position_ned().components();
            let datum_altitude_m = -datum_position[2];
            let rotation = body_to_ned_matrix(flight_state.attitude_body_to_ned().components());
            let cg_frd_m = aircraft
                .composite_center_of_mass(flight_state.pilot_position_m())
                .map(|offset| offset.components())
                .unwrap_or([0.0; 3]);
            let cg_offset_ned = rotate(&rotation, cg_frd_m);
            (
                datum_altitude_m - cg_offset_ned[2],
                datum_position[0] + cg_offset_ned[0],
                rotation,
                cg_frd_m,
                datum_altitude_m,
            )
        };
        // Distance-triggered local wind cell: guaranteed
        // encounter by construction, exposure logged.
        cell_vertical_wind_mps = match fault.wind_cell {
            Some(cell) => {
                let origin_x = *cell_origin_x_m.get_or_insert(cg_x_m);
                let wind = cell.vertical_wind_mps(cg_x_m - origin_x);
                fault_exposure.cell_max_abs_wind_mps =
                    fault_exposure.cell_max_abs_wind_mps.max(wind.abs());
                fault_exposure.cell_integral_abs_wind_m += wind.abs() * PHYSICS_DT_SECONDS;
                if wind != 0.0 {
                    fault_exposure.cell_time_s += PHYSICS_DT_SECONDS;
                }
                wind
            }
            None => 0.0,
        };
        // Environment layer first: wind shear and gusts
        // rebuild the aerodynamic load before anything reads
        // it, so the recorded sample, the controller
        // observation and the physics advance of this tick all
        // see the same wind field. (Formerly the sample was
        // recorded under the previous tick's load while
        // observation/advance used the new one.) The shear is a linear gradient field matched
        // to the shear factor at the CG altitude; gusts shift the
        // reference wind.
        if !environment.is_calm() || fault.wind_cell.is_some() {
            gust.step(
                &environment,
                PHYSICS_DT_SECONDS,
                current_airspeed_mps,
                cg_altitude_m,
                span_m,
                &mut rng,
            );
            let shear = environment.shear_factor(cg_altitude_m);
            effective_headwind_mps = headwind_mps * shear + gust.headwind_mps;
            let slope = if environment.shear_surface_fraction < 1.0 {
                headwind_mps * (1.0 - environment.shear_surface_fraction)
                    / environment.shear_reference_height_m
            } else {
                0.0
            };
            // Wind NED: north = -(headwind at height), down =
            // vertical gust. d(wind_north)/d(down) = +slope because
            // the headwind weakens as height (=-down) decreases.
            // The Dryden equivalent pitch-rate gust q_g enters
            // as d(wind_down)/d(north): flying north at V, the
            // spatial gradient is the temporal derivative the
            // q_g filter represents, divided by V.
            // The reference point is the aircraft CG, not the
            // origin: the gradient terms multiply the
            // displacement from the reference, so an origin
            // reference would add q_g * (distance flown) to
            // the vertical wind at the aircraft — metres per
            // second of spurious up/down-draft growing with
            // distance, an energy source that let Dryden
            // flights climb past 100 m and tumble-soar
            // thousands of metres.
            let reference = NedPoint::try_new(cg_x_m, 0.0, -cg_altitude_m)?;
            let wind = WindField::linear_gradient(
                reference,
                NedVector::try_new(
                    -effective_headwind_mps * heading_dir[0],
                    -effective_headwind_mps * heading_dir[1],
                    gust.vertical_mps + cell_vertical_wind_mps,
                )?,
                [
                    [0.0, 0.0, slope * heading_dir[0]],
                    [0.0, 0.0, slope * heading_dir[1]],
                    [
                        gust.pitch_rate_rad_s * heading_dir[0],
                        gust.pitch_rate_rad_s * heading_dir[1],
                        0.0,
                    ],
                ],
            )?;
            load = HybridAerodynamicLoad::try_new(model, AIR_DENSITY_KG_M3, wind)?;
        }

        let sensors = observe_tail_controller(&aircraft, state, &load)?;
        let telemetry = sensors.telemetry;
        current_airspeed_mps = telemetry.airspeed_mps;
        let cg = telemetry.composite_cg_position_ned_m.components();
        let origin = *origin.get_or_insert([cg[0], cg[1]]);
        let tick = state.tick_index();
        if let Some(previous) = previous_cg {
            track_length_m += (cg[0] - previous[0]).hypot(cg[1] - previous[1]);
        }
        previous_cg = Some([cg[0], cg[1]]);
        if !telemetry.altitude_m.is_finite() || !telemetry.airspeed_mps.is_finite() {
            termination = FlightTermination::NumericalFailure;
            break;
        }
        final_distance_m = (cg[0] - origin[0]).hypot(cg[1] - origin[1]);
        if record_samples {
            let (induced_drag_n, profile_drag_n) = polar_drag_breakdown(
                &rewrite,
                &surfaces,
                state,
                &sensors,
                [
                    -effective_headwind_mps * heading_dir[0],
                    -effective_headwind_mps * heading_dir[1],
                    gust.vertical_mps + cell_vertical_wind_mps,
                ],
            );
            samples.push(SimSample {
                t_s: tick as f64 * PHYSICS_DT_SECONDS,
                altitude_m: telemetry.altitude_m,
                airspeed_mps: telemetry.airspeed_mps,
                pitch_deg: telemetry.pitch_rad.to_degrees(),
                sink_mps: sensors.composite_cg_velocity_ned_mps.components()[2],
                distance_m: (cg[0] - origin[0]).hypot(cg[1] - origin[1]),
                track_length_m,
                projected_distance_m: (cg[0] - origin[0]) * heading_dir[0]
                    + (cg[1] - origin[1]) * heading_dir[1],
                pilot_position_m: state.flight_state().pilot_position_m(),
                elevator_deg: state.incidence().elevator_rad().to_degrees(),
                rudder_deg: state.incidence().rudder_rad().to_degrees(),
                alpha_deg: sensors.datum_alpha_rad.map_or(f64::NAN, f64::to_degrees),
                drag_n: drag_n(&aircraft, &sensors)
                    + TrimDrag {
                        k_tail: conditions.trim_drag_k_tail,
                        ..TrimDrag::DEFAULT
                    }
                    .force_n(
                        0.5 * AIR_DENSITY_KG_M3 * telemetry.airspeed_mps * telemetry.airspeed_mps,
                        state.incidence().elevator_rad(),
                    ),
                induced_drag_n,
                profile_drag_n,
                pitch_rate_deg_s: state.flight_state().angular_velocity_body().components()[1]
                    .to_degrees(),
                pilot_velocity_mps: state.flight_state().pilot_velocity_mps(),
                alpha_hat_deg: f64::NAN,
                e_alpha_deg: f64::NAN,
            });
        }
        if let Some(stop_distance_m) = stop_distance_m {
            let projected_m =
                (cg[0] - origin[0]) * heading_dir[0] + (cg[1] - origin[1]) * heading_dir[1];
            if projected_m >= stop_distance_m {
                termination = FlightTermination::PassThreshold {
                    time_s: tick as f64 * PHYSICS_DT_SECONDS,
                };
                break;
            }
            // Early fail: below 6 m altitude, even a glide
            // ratio of 45 (above this aircraft's best 39)
            // cannot reach the pass distance (the stop
            // threshold sits 5 m above it). The remaining
            // float of a failing flight is the expensive
            // tail of the survival matrix.
            if telemetry.altitude_m < 6.0
                && projected_m + telemetry.altitude_m.max(0.0) * 45.0 < stop_distance_m - 5.0
            {
                termination = FlightTermination::BelowPassPotential {
                    time_s: tick as f64 * PHYSICS_DT_SECONDS,
                };
                break;
            }
        }
        if tick >= max_ticks {
            break;
        }

        let body = state.flight_state().angular_velocity_body().components();

        // Observation: exactly what the division spec allows.
        let observation = match division.observation.spec() {
            ObservationSpec::Ideal => Observation::Ideal(IdealState {
                airspeed_mps: telemetry.airspeed_mps,
                altitude_m: telemetry.altitude_m,
                pitch_rad: telemetry.pitch_rad,
                heading_rad: telemetry.heading_rad,
                pitch_rate_rad_s: body[1],
                yaw_rate_rad_s: body[2],
                alpha_rad: sensors.datum_alpha_rad,
                sink_mps: sensors.composite_cg_velocity_ned_mps.components()[2],
                // The pre-launch headwind measurement; ideal
                // observation of the aircraft state does not
                // reveal the gust field.
                headwind_mps,
                pilot_position_m: Some(state.flight_state().pilot_position_m()),
            }),
            ObservationSpec::RealisticSensors => {
                // Fixed-point sensor truth: every quantity is
                // taken at its mounting point, not at the
                // moving composite CG.
                let flight_state = state.flight_state();
                let datum_velocity_ned = flight_state.datum_velocity_ned().components();
                let installation = conditions.installation;
                // Wind at a point altitude: shear factor at
                // that height plus the gust state (the load's
                // field, sampled at the sensor point).
                let wind_ned_at = |altitude_m: f64| -> [f64; 3] {
                    if environment.is_calm() && fault.wind_cell.is_none() {
                        [
                            -headwind_mps * heading_dir[0],
                            -headwind_mps * heading_dir[1],
                            0.0,
                        ]
                    } else {
                        let headwind_at_mps =
                            headwind_mps * environment.shear_factor(altitude_m) + gust.headwind_mps;
                        [
                            -headwind_at_mps * heading_dir[0],
                            -headwind_at_mps * heading_dir[1],
                            gust.vertical_mps + cell_vertical_wind_mps,
                        ]
                    }
                };
                let pitot_altitude_m =
                    point_altitude_m(datum_altitude_m, &rotation, installation.pitot_frd_m);
                let pitot_velocity_ned = point_velocity_ned(
                    datum_velocity_ned,
                    &rotation,
                    body,
                    installation.pitot_frd_m,
                );
                let pitot_wind_ned = wind_ned_at(pitot_altitude_m);
                let pitot_airspeed_mps = (0..3)
                    .map(|i| (pitot_velocity_ned[i] - pitot_wind_ned[i]).powi(2))
                    .sum::<f64>()
                    .sqrt();
                let gnss_velocity_ned = point_velocity_ned(
                    datum_velocity_ned,
                    &rotation,
                    body,
                    installation.gnss_frd_m,
                );
                let rangefinder_altitude_m =
                    point_altitude_m(datum_altitude_m, &rotation, installation.rangefinder_frd_m);
                // Slant range along the body down axis to the
                // water plane.
                let body_down_component = rotate(&rotation, [0.0, 0.0, 1.0])[2].max(0.5);
                let angular_acceleration_body =
                    previous_angular_velocity_body.map_or([0.0; 3], |previous| {
                        std::array::from_fn(|i| (body[i] - previous[i]) / PHYSICS_DT_SECONDS)
                    });
                let cg_frd_m = aircraft
                    .composite_center_of_mass(flight_state.pilot_position_m())
                    .map(|offset| offset.components())
                    .unwrap_or([0.0; 3]);
                // Moving-CG transport terms: the composite CG
                // travels inside the airframe at the pilot
                // mass fraction of the pilot travel velocity
                // (body x), with the relative acceleration by
                // difference of the travel velocity.
                let pilot_velocity_mps = flight_state.pilot_velocity_mps();
                let pilot_acceleration_mps2 = previous_pilot_velocity_mps.map_or(0.0, |previous| {
                    (pilot_velocity_mps - previous) / PHYSICS_DT_SECONDS
                });
                previous_pilot_velocity_mps = Some(pilot_velocity_mps);
                let pilot_mass_fraction = aircraft.pilot_mass_kg()
                    / (aircraft.airframe_mass_kg() + aircraft.pilot_mass_kg());
                let imu_specific_force_body = specific_force_at_point(
                    sensors.specific_force_frd_mps2.components(),
                    body,
                    angular_acceleration_body,
                    installation.imu_frd_m,
                    cg_frd_m,
                    [pilot_mass_fraction * pilot_velocity_mps, 0.0, 0.0],
                    [pilot_mass_fraction * pilot_acceleration_mps2, 0.0, 0.0],
                );
                let truth = TrueState {
                    airspeed_mps: pitot_airspeed_mps,
                    altitude_m: rangefinder_altitude_m,
                    slant_range_m: rangefinder_altitude_m / body_down_component,
                    pitch_rad: telemetry.pitch_rad,
                    pitch_rate_rad_s: body[1],
                    // GNSS ground velocity at its antenna
                    // point, projected on the launch heading;
                    // the observation model differences the
                    // current pitot airspeed against this
                    // component delayed by the GNSS delay.
                    gnss_ground_speed_mps: gnss_velocity_ned[0] * heading_dir[0]
                        + gnss_velocity_ned[1] * heading_dir[1],
                    pilot_position_m: flight_state.pilot_position_m(),
                    specific_force_down_mps2: rotate(&rotation, imu_specific_force_body)[2],
                    heading_rad: telemetry.heading_rad,
                    yaw_rate_rad_s: body[2],
                };
                previous_angular_velocity_body = Some(body);
                let frame = observation_model.measure(&truth, PHYSICS_DT_SECONDS, &mut rng);
                Observation::Sensors(fault_injector.apply_sensor_faults(
                    frame,
                    state.tick_index() as f64 * PHYSICS_DT_SECONDS,
                    PHYSICS_DT_SECONDS,
                ))
            }
        };
        let command = controller.step(&observation, PHYSICS_DT_SECONDS);
        // Alpha evaluation record (evaluation only): pair this
        // tick's true alpha with the alpha the guard saw.
        // Skipped when samples are not recorded (survival
        // trials): the aggregates feed no survival output.
        if record_samples
            && let (Some(true_alpha), Some(hat)) =
                (sensors.datum_alpha_rad, controller.alpha_estimate_rad())
        {
            if let Some(sample) = samples.last_mut() {
                sample.alpha_hat_deg = hat.to_degrees();
                sample.e_alpha_deg = (true_alpha - hat).to_degrees();
            }
            let threshold = controller.alpha_guard_threshold_rad();
            alpha_eval_count += 1;
            let e_deg = (true_alpha - hat).to_degrees();
            alpha_eval_sum_e += e_deg;
            alpha_eval_sum_e2 += e_deg * e_deg;
            alpha_eval_max_abs_e = alpha_eval_max_abs_e.max(e_deg.abs());
            // Intervention is the floor binding, as the law
            // reports it; the threshold classification is
            // recorded separately under its own name.
            if controller.guard_floor_binding() {
                alpha_eval_intervention_s += PHYSICS_DT_SECONDS;
            }
            match (true_alpha > threshold, hat > threshold) {
                (true, true) => alpha_eval_exceedance_both_s += PHYSICS_DT_SECONDS,
                (true, false) => alpha_eval_exceedance_missed_s += PHYSICS_DT_SECONDS,
                (false, true) => alpha_eval_exceedance_false_s += PHYSICS_DT_SECONDS,
                (false, false) => {}
            }
        }
        if let Some(command) = command {
            let delay_ticks = (conditions.command_delay_s / PHYSICS_DT_SECONDS).round() as u64;
            command_queue.push_back((tick + delay_ticks, command));
        }
        while command_queue
            .front()
            .is_some_and(|(release_tick, _)| *release_tick <= tick)
        {
            held_command = command_queue.pop_front().expect("front checked").1;
        }

        // Division mask enforcement: a disallowed channel is
        // overwritten with its fixed value unconditionally,
        // whatever the law demanded; an allowed channel with no
        // demand holds its fixed value too.
        let mask = division.mask;
        let pilot_position_m = if mask.allow_cg {
            held_command
                .pilot_position_m
                .unwrap_or(initial_pilot_position_m)
        } else {
            initial_pilot_position_m
        };
        let elevator_demand_rad = if mask.allow_elevator {
            held_command.elevator_rad.unwrap_or(initial_elevator_rad)
        } else {
            initial_elevator_rad
        };
        let rudder_demand_rad = if mask.allow_rudder {
            held_command.rudder_rad.unwrap_or(0.0)
        } else {
            0.0
        };
        // Servo-driver failsafe: a non-finite demand (the
        // unvalidated-NaN path from a corrupted sensor frame)
        // holds the channel at its fixed value instead of
        // poisoning the physics state. Counted in the fault
        // exposure; fault-free controllers never trigger it.
        let mut sanitize = |demand: f64, fixed: f64| {
            if demand.is_finite() {
                demand
            } else {
                fault_exposure.nonfinite_command_ticks += 1;
                fixed
            }
        };
        let pilot_position_m = sanitize(pilot_position_m, initial_pilot_position_m);
        let elevator_demand_rad = sanitize(elevator_demand_rad, initial_elevator_rad);
        let rudder_demand_rad = sanitize(rudder_demand_rad, 0.0);
        // Actuator fault: reversed wiring / gain loss act on
        // the demand, the stuck surface on the applied
        // incidence.
        let tick_time_s = tick as f64 * PHYSICS_DT_SECONDS;
        let elevator_demand_rad =
            fault_injector.transform_elevator_demand(elevator_demand_rad, tick_time_s);
        let (elevator_rad, rudder_rad) = if conditions.servo {
            (
                elevator_servo.step(elevator_demand_rad, PHYSICS_DT_SECONDS),
                rudder_servo.step(rudder_demand_rad, PHYSICS_DT_SECONDS),
            )
        } else {
            (elevator_demand_rad, rudder_demand_rad)
        };
        let elevator_rad = fault_injector.apply_stuck(elevator_rad, tick_time_s);
        // Tail rigging offset (manufacturing error): the physical
        // surface sits this far from the servo zero, so it adds to
        // every applied elevator incidence — including the fixed
        // trim incidence of the CG-only / uncontrolled divisions —
        // and the controller does not know it.
        // Tail effectiveness stress: the physical surface
        // incidence deviation is scaled plant-side, which is
        // the Cm_delta_e mis-estimation the law cannot see
        // (scaling the hybrid tail efficiency alone barely
        // moves the strip lift increment). Neutral at 1.0.
        let elevator_rad = TRIM_INCIDENCE_RAD
            + variations.tail_effectiveness_scale * (elevator_rad - TRIM_INCIDENCE_RAD)
            + variations.tail_incidence_offset_rad;
        let pilot_target = PilotPositionTarget::try_new(&aircraft, pilot_position_m)?;
        let intent = mapping.normalized_target(pilot_target)?;
        let input = TailFlightTickInput::new(
            TailPilotIntent::try_new(0.0, 0.0)?,
            TailRateTarget::try_new(0.0, 0.0)?,
            TailPilotPositionCommand::Set(intent),
        )
        .with_external_request(TailIncidenceRequest::try_new(elevator_rad, rudder_rad)?);

        // Additional tail drag as an aerodynamic load,
        // Strang-split around the physics tick (half impulse
        // before, half after).
        let trim_drag_active =
            conditions.trim_drag_k_tail > 0.0 || conditions.force_trim_drag_machinery;
        let trim_drag = TrimDrag {
            k_tail: conditions.trim_drag_k_tail,
            ..TrimDrag::DEFAULT
        };
        let wind_ned_mps = [
            -effective_headwind_mps * heading_dir[0],
            -effective_headwind_mps * heading_dir[1],
            gust.vertical_mps + cell_vertical_wind_mps,
        ];
        if trim_drag_active {
            state = apply_trim_drag_impulse(
                &aircraft,
                state,
                trim_drag,
                wind_ned_mps,
                sensors.datum_alpha_rad.unwrap_or(0.0),
                0.5 * PHYSICS_DT_SECONDS,
            )?;
        }
        match advance_tail_flight_tick_with_contact(
            &aircraft, state, config, input, &load, geometry,
        )? {
            TailFlightTickOutcome::Advanced(next) => {
                state = next;
                if trim_drag_active {
                    state = apply_trim_drag_impulse(
                        &aircraft,
                        state,
                        trim_drag,
                        wind_ned_mps,
                        sensors.datum_alpha_rad.unwrap_or(0.0),
                        0.5 * PHYSICS_DT_SECONDS,
                    )?;
                }
            }
            TailFlightTickOutcome::WaterContact(sample) => {
                let t_contact =
                    (sample.interval_start_tick() as f64 + sample.fraction()) * PHYSICS_DT_SECONDS;
                termination = FlightTermination::WaterContact { time_s: t_contact };
                // Publish the terminal sample at the contact instant.
                let terminal = TailFlightTickState::try_new(
                    &aircraft,
                    sample.interval_start_tick(),
                    sample.flight_state(),
                    sample.incidence(),
                    sample.pilot_position_target(),
                )?;
                let sensors = observe_tail_controller(&aircraft, terminal, &load)?;
                let telemetry = sensors.telemetry;
                let cg = telemetry.composite_cg_position_ned_m.components();
                final_distance_m = (cg[0] - origin[0]).hypot(cg[1] - origin[1]);
                if record_samples {
                    let (induced_drag_n, profile_drag_n) = polar_drag_breakdown(
                        &rewrite,
                        &surfaces,
                        terminal,
                        &sensors,
                        [
                            -effective_headwind_mps * heading_dir[0],
                            -effective_headwind_mps * heading_dir[1],
                            gust.vertical_mps + cell_vertical_wind_mps,
                        ],
                    );
                    samples.push(SimSample {
                        t_s: t_contact,
                        altitude_m: telemetry.altitude_m,
                        airspeed_mps: telemetry.airspeed_mps,
                        pitch_deg: telemetry.pitch_rad.to_degrees(),
                        sink_mps: sensors.composite_cg_velocity_ned_mps.components()[2],
                        distance_m: (cg[0] - origin[0]).hypot(cg[1] - origin[1]),
                        track_length_m: track_length_m
                            + previous_cg.map_or(0.0, |previous| {
                                (cg[0] - previous[0]).hypot(cg[1] - previous[1])
                            }),
                        projected_distance_m: (cg[0] - origin[0]) * heading_dir[0]
                            + (cg[1] - origin[1]) * heading_dir[1],
                        pilot_position_m: terminal.flight_state().pilot_position_m(),
                        elevator_deg: terminal.incidence().elevator_rad().to_degrees(),
                        rudder_deg: terminal.incidence().rudder_rad().to_degrees(),
                        alpha_deg: sensors.datum_alpha_rad.map_or(f64::NAN, f64::to_degrees),
                        drag_n: drag_n(&aircraft, &sensors)
                            + TrimDrag {
                                k_tail: conditions.trim_drag_k_tail,
                                ..TrimDrag::DEFAULT
                            }
                            .force_n(
                                0.5 * AIR_DENSITY_KG_M3
                                    * telemetry.airspeed_mps
                                    * telemetry.airspeed_mps,
                                // Terminal incidence at the contact
                                // instant, matching the elevator
                                // angle this sample reports.
                                terminal.incidence().elevator_rad(),
                            ),
                        induced_drag_n,
                        profile_drag_n,
                        pitch_rate_deg_s: terminal
                            .flight_state()
                            .angular_velocity_body()
                            .components()[1]
                            .to_degrees(),
                        pilot_velocity_mps: terminal.flight_state().pilot_velocity_mps(),
                        // No controller update happens at the
                        // contact instant, so there is no alpha_hat
                        // contemporaneous with this sample; pairing
                        // the held estimate with terminal true alpha
                        // would misstate e_alpha.
                        alpha_hat_deg: f64::NAN,
                        e_alpha_deg: f64::NAN,
                    });
                }
                break;
            }
        }
    }

    let alpha_evaluation = AlphaEvaluation {
        samples: alpha_eval_count,
        mean_e_alpha_deg: if alpha_eval_count > 0 {
            alpha_eval_sum_e / alpha_eval_count as f64
        } else {
            f64::NAN
        },
        rms_e_alpha_deg: if alpha_eval_count > 0 {
            (alpha_eval_sum_e2 / alpha_eval_count as f64).sqrt()
        } else {
            f64::NAN
        },
        max_abs_e_alpha_deg: alpha_eval_max_abs_e,
        guard_intervention_s: alpha_eval_intervention_s,
        exceedance_both_s: alpha_eval_exceedance_both_s,
        exceedance_missed_s: alpha_eval_exceedance_missed_s,
        exceedance_false_s: alpha_eval_exceedance_false_s,
    };
    Ok(FlightRun {
        samples,
        termination,
        alpha_evaluation,
        fault_exposure,
        final_distance_m,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::Observation;
    use crate::division::{ActuatorMask, ObservationPlan};

    /// A law demanding every channel hard over, to prove the
    /// runner mask — not the law — decides what moves.
    struct FullDemand;

    impl FlightController for FullDemand {
        fn step(&mut self, _observation: &Observation, _dt_s: f64) -> Option<ActuatorCommand> {
            Some(ActuatorCommand::all(0.38, 0.19, 0.06))
        }
    }

    #[test]
    fn mask_overwrites_disallowed_channels() {
        let run = run_flight(RunSpec {
            division: Division::new(ActuatorMask::CG_ONLY, ObservationPlan::ideal_direct()),
            controller: Box::new(FullDemand),
            exit: RYUKAI_EXIT_STATE,
            headwind_mps: 0.0,
            launch_heading_rad: 0.0,
            target_speed_mps: 9.25,
            fixed_pilot_position_m: None,
            conditions: RealWorldConfig::ideal(),
            record_samples: true,
            stop_distance_m: None,
            initial_elevator_rad: 0.0,
            deck_run: None,
        })
        .expect("flight runs");
        assert!(run.samples.len() > 100);
        for sample in &run.samples[1..] {
            assert_eq!(
                sample.elevator_deg, 0.0,
                "elevator moved under CG-only mask"
            );
            assert_eq!(sample.rudder_deg, 0.0, "rudder moved under CG-only mask");
        }
        // The allowed CG channel did move toward the demand.
        assert!(
            run.samples.iter().any(|s| s.pilot_position_m > 0.1),
            "pilot position never followed the allowed demand"
        );
    }

    #[test]
    fn uncontrolled_mask_fixes_every_channel() {
        let run = run_flight(RunSpec {
            division: Division::new(ActuatorMask::UNCONTROLLED, ObservationPlan::ideal_direct()),
            controller: Box::new(FullDemand),
            exit: RYUKAI_EXIT_STATE,
            headwind_mps: 0.0,
            launch_heading_rad: 0.0,
            target_speed_mps: 9.25,
            fixed_pilot_position_m: None,
            conditions: RealWorldConfig::ideal(),
            record_samples: true,
            stop_distance_m: None,
            initial_elevator_rad: 0.0,
            deck_run: None,
        })
        .expect("flight runs");
        let pilot = run.samples[0].pilot_position_m;
        for sample in &run.samples {
            assert_eq!(sample.pilot_position_m, pilot);
            assert_eq!(sample.elevator_deg, 0.0);
            assert_eq!(sample.rudder_deg, 0.0);
        }
    }

    #[test]
    fn dryden_gradient_reference_does_not_inject_energy_with_distance() {
        // Regression: the linear-gradient wind field was
        // referenced to the origin, so the Dryden q_g term
        // added q_g * (distance flown) to the vertical wind
        // at the aircraft. Flights climbed past 100 m and
        // tumble-soared thousands of metres in half-light
        // turbulence. The reference is the CG; a hands-off
        // flight in light Dryden turbulence stays a glide.
        let mut conditions = RealWorldConfig::stage2();
        conditions.seed = 1007;
        conditions.fault.dryden_w20_mps = 15.0 * 0.514_444;
        let run = run_flight(RunSpec {
            division: Division::new(ActuatorMask::UNCONTROLLED, ObservationPlan::ideal_direct()),
            controller: Box::new(FullDemand),
            exit: RYUKAI_EXIT_STATE,
            headwind_mps: 1.0,
            launch_heading_rad: 0.0,
            target_speed_mps: 9.25,
            fixed_pilot_position_m: None,
            conditions,
            record_samples: true,
            stop_distance_m: None,
            initial_elevator_rad: 0.0,
            deck_run: None,
        })
        .expect("flight runs");
        let max_altitude_m = run
            .samples
            .iter()
            .map(|s| s.altitude_m)
            .fold(f64::MIN, f64::max);
        assert!(
            max_altitude_m < 30.0,
            "climbed to {max_altitude_m} m in light Dryden turbulence"
        );
        assert!(
            run.final_distance_m < 800.0,
            "flew {} m hands-off in light Dryden turbulence",
            run.final_distance_m
        );
    }

    #[test]
    fn initial_elevator_preset_is_the_held_incidence() {
        // Pre-positioned surface: sample 0 holds the preset,
        // and under the uncontrolled mask it stays there (the
        // fixed channel value is the preset, not neutral).
        let preset_rad = 1.5_f64.to_radians();
        let run = run_flight(RunSpec {
            division: Division::new(ActuatorMask::UNCONTROLLED, ObservationPlan::ideal_direct()),
            controller: Box::new(FullDemand),
            exit: RYUKAI_EXIT_STATE,
            headwind_mps: 0.0,
            launch_heading_rad: 0.0,
            target_speed_mps: 9.25,
            fixed_pilot_position_m: None,
            conditions: RealWorldConfig::ideal(),
            record_samples: true,
            stop_distance_m: None,
            initial_elevator_rad: preset_rad,
            deck_run: None,
        })
        .expect("flight runs");
        for sample in &run.samples {
            assert!(
                (sample.elevator_deg - 1.5).abs() < 1e-9,
                "elevator left the preset: {}",
                sample.elevator_deg
            );
        }
    }

    #[test]
    fn deck_run_releases_with_the_applied_incidence() {
        // The controller runs during the deck acceleration;
        // the release sample holds whatever incidence the
        // servo ended the run with, and the flight completes.
        let run = run_flight(RunSpec {
            division: Division::new(ActuatorMask::ELEVATOR_ONLY, ObservationPlan::ideal_direct()),
            controller: Box::new(FullDemand),
            exit: RYUKAI_EXIT_STATE,
            headwind_mps: 1.0,
            launch_heading_rad: 0.0,
            target_speed_mps: 9.25,
            fixed_pilot_position_m: None,
            conditions: RealWorldConfig::ideal(),
            record_samples: true,
            stop_distance_m: None,
            initial_elevator_rad: 0.0,
            deck_run: Some(DeckRun {
                duration_s: 3.0,
                start_airspeed_mps: 1.0,
                smoothstep: false,
            }),
        })
        .expect("flight runs");
        assert!(run.samples.len() > 100);
        assert!(
            run.samples[0].elevator_deg > 5.0,
            "deck demand never reached the surface: {}",
            run.samples[0].elevator_deg
        );
        assert_eq!(run.samples[0].t_s, 0.0);
        assert!((run.samples[0].airspeed_mps - RYUKAI_EXIT_STATE.airspeed_mps).abs() < 0.01);
    }

    #[test]
    fn termination_labels_distinguish_censoring() {
        assert_eq!(
            FlightTermination::WaterContact { time_s: 40.0 }.contact_time_s(),
            Some(40.0)
        );
        let capped = FlightTermination::TimeLimit { time_s: 150.0 };
        assert_eq!(capped.contact_time_s(), None);
        assert_eq!(capped.label(), "time_limit");
        assert_eq!(
            FlightTermination::NumericalFailure.label(),
            "numerical_failure"
        );
    }
}

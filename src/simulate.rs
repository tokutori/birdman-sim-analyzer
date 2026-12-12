//! Flight runner: initializes the physics model at the measured
//! platform-exit state and flies it with the external automatic controller
//! until water contact.

use std::error::Error;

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
};
use crate::controller::{
    Allocation, AutoController, Command, ControllerKind, Gains, LegacyPiController, Sensors,
    StateFeedbackRevision, TrimPoint,
};
use crate::realworld::{
    Estimator, GustState, ObservationModel, RealWorldConfig, Rng, ServoModel, ServoParams,
    TrimDrag, TrueState,
};

/// Measured platform-exit state (TORICA 2025 flight, log t = 3.7 s):
/// airspeed about 7.6 m/s, CG altitude about 11.9 m, pitch about 0 deg.
pub const EXIT_AIRSPEED_MPS: f64 = 7.6;
/// Measured platform-exit CG altitude (m above the water plane).
pub const EXIT_ALTITUDE_M: f64 = 11.9;
/// Longest simulated flight (s); a run that has not touched water by then
/// is reported as unterminated instead of looping forever.
pub const MAX_FLIGHT_SECONDS: f64 = 150.0;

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
    /// Horizontal distance from the exit point (m).
    pub distance_m: f64,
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
}

/// A completed (or time-capped) simulated flight.
pub struct FlightRun {
    /// Per-tick samples, starting at the exit state (t = 0).
    pub samples: Vec<SimSample>,
    /// Water-contact time (s since exit), when contact was reached.
    pub contact_time_s: Option<f64>,
}

/// How a simulated flight is controlled after initialization at the
/// measured exit state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlightMode {
    /// Full automatic controller: CG speed hold, elevator attitude hold
    /// with its angle-of-attack guard, and rudder heading hold.
    Auto,
    /// CG state-feedback speed law only, with the same gains and schedule
    /// as [`FlightMode::Auto`]: the tail incidence is fixed at its trim value
    /// for the whole flight (no elevator control, no attitude hold, no
    /// guard unloading from the controller) and the rudder stays neutral.
    /// This mirrors the real aircraft, whose pitch control is weight
    /// shift alone.
    CgOnly,
    /// Hands-off: pilot position and tail incidence are fixed at the trim
    /// values solved for the target speed, and no control update is made
    /// after t = 0. The rudder stays neutral.
    HandsOff,
    /// Hands-off from the exit state: like [`FlightMode::HandsOff`], but
    /// the pilot position is fixed at the exit-speed trim position the
    /// controlled modes start from, so a custom-exit comparison differs
    /// from the controlled revisions only by the absence of control.
    HandsOffFromExit,
    /// Elevator-only division: pilot position fixed at the
    /// exit-speed trim, the whole state-feedback law allocated to
    /// the elevator; rudder heading hold as in [`FlightMode::Auto`].
    ElevatorOnly,
    /// Combined division: CG movement and elevator share the
    /// state-feedback law by frequency; rudder heading hold as in
    /// [`FlightMode::Auto`].
    Combined,
}

/// Tail incidence at trim (rad). The whole-aircraft static polar — and
/// therefore the `SteadyGlideTrim` solution — is defined at neutral tail
/// incidence; in the tick, incidence is a deviation from that baseline,
/// so the trim value of both surfaces' incidence is zero.
const TRIM_INCIDENCE_RAD: f64 = 0.0;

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
}

/// The measured Ryukai exit state (see the constants above).
pub const RYUKAI_EXIT_STATE: ExitState = ExitState {
    airspeed_mps: EXIT_AIRSPEED_MPS,
    altitude_m: EXIT_ALTITUDE_M,
    pitch_rad: 0.0,
};

/// Flies the rebuilt aircraft from the measured Ryukai exit state,
/// holding `target_speed_mps` under the given control mode. In
/// [`FlightMode::HandsOff`] the target speed only selects which trim
/// solution the fixed pilot position and incidence come from.
pub fn run_flight_mode(
    target_speed_mps: f64,
    mode: FlightMode,
) -> Result<FlightRun, Box<dyn Error>> {
    run_flight_mode_from(target_speed_mps, mode, RYUKAI_EXIT_STATE)
}

/// Flies the rebuilt aircraft from an arbitrary measured exit state,
/// holding `target_speed_mps` under the given control mode.
pub fn run_flight_mode_from(
    target_speed_mps: f64,
    mode: FlightMode,
    exit: ExitState,
) -> Result<FlightRun, Box<dyn Error>> {
    let gains = Gains::default().with_cruise_speed(target_speed_mps + Gains::CRUISE_OFFSET_MPS);
    run_flight_mode_gains(target_speed_mps, mode, exit, gains, 0.0)
}

/// Flies from an arbitrary exit state in a uniform headwind (exit
/// airspeed as given; initial ground speed is the exit airspeed minus
/// `headwind_mps`) with an explicit controller
/// variant, so the same exit state and physics model can be flown
/// under either CG speed law for comparison. The legacy PI variant
/// holds `target_speed_mps` itself (no cruise offset, no flare
/// schedule), as it did originally.
pub fn run_flight_mode_from_headwind_controller(
    target_speed_mps: f64,
    mode: FlightMode,
    exit: ExitState,
    headwind_mps: f64,
    controller_kind: ControllerKind,
) -> Result<FlightRun, Box<dyn Error>> {
    let gains = Gains::default().with_cruise_speed(target_speed_mps + Gains::CRUISE_OFFSET_MPS);
    run_flight_mode_gains_controller(
        target_speed_mps,
        mode,
        exit,
        gains,
        headwind_mps,
        controller_kind,
    )
}

/// As [`run_flight_mode_from`] with explicit controller gains; the cruise
/// commanded speed in the gains overrides `target_speed_mps` for the
/// controller schedule (the target still selects trim references).
pub fn run_flight_mode_gains(
    target_speed_mps: f64,
    mode: FlightMode,
    exit: ExitState,
    gains: Gains,
    headwind_mps: f64,
) -> Result<FlightRun, Box<dyn Error>> {
    run_flight_mode_gains_controller(
        target_speed_mps,
        mode,
        exit,
        gains,
        headwind_mps,
        ControllerKind::default(),
    )
}

/// As [`run_flight_mode_gains`] with an explicit controller variant.
/// `gains` apply to the state-feedback variant; the legacy PI variant
/// uses its preserved original gains and holds `target_speed_mps`.
pub fn run_flight_mode_gains_controller(
    target_speed_mps: f64,
    mode: FlightMode,
    exit: ExitState,
    gains: Gains,
    headwind_mps: f64,
    controller_kind: ControllerKind,
) -> Result<FlightRun, Box<dyn Error>> {
    run_flight_realworld(
        target_speed_mps,
        mode,
        exit,
        gains,
        headwind_mps,
        controller_kind,
        None,
    )
}

/// As [`run_flight_mode_gains_controller`] with the real-world
/// constraint layers (actuator, observation, estimator, environment)
/// of [`crate::realworld`] inserted between the physics model and
/// the controller. `None` is the established ideal loop, unchanged.
#[allow(clippy::too_many_arguments)]
pub fn run_flight_realworld(
    target_speed_mps: f64,
    mode: FlightMode,
    exit: ExitState,
    gains: Gains,
    headwind_mps: f64,
    controller_kind: ControllerKind,
    realworld: Option<RealWorldConfig>,
) -> Result<FlightRun, Box<dyn Error>> {
    // FlightMode and ControllerKind must agree on the division:
    // silently flying a mismatched pair (elevator-only law under
    // CgOnly mode, whose runner discards the elevator channel, or
    // a CG law under ElevatorOnly mode) produces a flight that is
    // neither division while wearing its label.
    let compatible = matches!(
        (mode, controller_kind),
        (FlightMode::HandsOff | FlightMode::HandsOffFromExit, _)
            | (
                FlightMode::Auto | FlightMode::CgOnly,
                ControllerKind::StateFeedback(_) | ControllerKind::LegacyPi
            )
            | (FlightMode::ElevatorOnly, ControllerKind::ElevatorOnly)
            | (FlightMode::Combined, ControllerKind::Combined)
    );
    if !compatible {
        return Err(format!(
            "flight mode {mode:?} does not match controller {}",
            controller_kind.name()
        )
        .into());
    }
    let rewrite = match &realworld {
        Some(config) => RewriteAircraft::with_variations(&config.variations),
        None => RewriteAircraft::new(),
    };
    let aircraft = rewrite.aircraft();
    let surfaces = rewrite.surfaces();
    let model = rewrite.model(&surfaces);
    let mut load = HybridAerodynamicLoad::try_new(
        model,
        AIR_DENSITY_KG_M3,
        WindField::uniform(NedVector::try_new(-headwind_mps, 0.0, 0.0)?),
    )?;

    // Trim references: at the commanded speed (controller feedforward and
    // pilot-position mapping neutral) and at the exit speed (initial pilot
    // position, so the flight starts near longitudinal trim for its speed).
    // The exit speed sits close to the stall, so its static solution may
    // not exist or may demand a pilot position outside the physical travel;
    // in that case the flight starts from the commanded-speed trim position.
    let trim = rewrite.trim_at(target_speed_mps);
    // Hands-off fixes the pilot at the target speed's trim position from
    // t = 0; the controlled modes start at the exit speed's trim position
    // (falling back to the target trim when the exit speed has no usable
    // static solution), as the established auto runs do.
    let initial_pilot_position_m = match mode {
        FlightMode::HandsOff => trim.pilot_position_m(),
        FlightMode::Auto
        | FlightMode::CgOnly
        | FlightMode::HandsOffFromExit
        | FlightMode::ElevatorOnly
        | FlightMode::Combined => rewrite
            .try_trim_at(exit.airspeed_mps)
            .map(|exit_trim| exit_trim.pilot_position_m())
            .filter(|position| (-PILOT_TRAVEL_LIMIT_M..=PILOT_TRAVEL_LIMIT_M).contains(position))
            .unwrap_or_else(|| trim.pilot_position_m()),
    };
    let mapping =
        birdman_sim_physics::TailPilotPositionMapping::try_new(&aircraft, trim.pilot_position_m())?;

    // Arbitrary in-flight initialization: the physics crate converts
    // composite-CG launch conditions into the datum-based flight state, so
    // the measured exit state can be set directly.
    let orientation = if exit.pitch_rad == 0.0 {
        UnitQuaternion::IDENTITY
    } else {
        UnitQuaternion::try_new(
            (exit.pitch_rad / 2.0).cos(),
            0.0,
            (exit.pitch_rad / 2.0).sin(),
            0.0,
        )?
    };
    let launch = CompositeCgLaunchConditions::try_new(
        NedPoint::try_new(0.0, 0.0, -exit.altitude_m)?,
        // Ground velocity: exit airspeed less the headwind, horizontal.
        NedVector::try_new(exit.airspeed_mps - headwind_mps, 0.0, 0.0)?,
        orientation,
        BodyVector::zero(),
        initial_pilot_position_m,
        0.0,
    )?;
    let flight_state = flight_state_from_composite_cg_launch(&aircraft, launch)?;
    let mut state = TailFlightTickState::try_new(
        &aircraft,
        0,
        flight_state,
        TailIncidence::neutral(),
        PilotPositionTarget::try_new(&aircraft, initial_pilot_position_m)?,
    )?;
    let config = TailFlightTickConfig::external(
        ControlMode::Automatic,
        mapping,
        Gravity::try_new(GRAVITY_MPS2)?,
    );
    let points = contact_points();
    let geometry = WaterContactGeometry::try_new(&points)?;

    let trim_table: Vec<TrimPoint> = [7.2, 7.6, 8.0, 8.6, 9.25, 10.0, 10.6, 11.2]
        .iter()
        .filter_map(|&speed| {
            rewrite.try_trim_at(speed).map(|t| TrimPoint {
                speed_mps: speed,
                pilot_position_m: t.pilot_position_m(),
                pitch_rad: t.theta_rad(),
                alpha_rad: t.alpha_rad(),
            })
        })
        .collect();
    // Real-world adjustments apply on top of the revision's
    // parameter set, never underneath it: revision.apply rebuilds
    // the schedule and revision-dependent feedback terms, so
    // tweaks applied before it (gain scaling of the sink damping,
    // guard-release suppression) would be silently overwritten.
    let apply_realworld_tweaks = |mut gains: Gains| {
        if let Some(config) = &realworld {
            gains.feedback.alpha_free = config.alpha_free;
            gains.feedback.cg_derivative_m_per_mps2 *= config.gain_scale;
            gains.feedback.cg_pitch_rate_m_per_rad_s *= config.gain_scale;
            gains.feedback.sink_damping_m_per_mps *= config.gain_scale;
            gains.allocation.elevator_equivalent_gain_rad_per_m *= config.gain_scale;
            if config.flare_speed_override_mps > 0.0 {
                gains.schedule.flare_speed_mps = config.flare_speed_override_mps;
            }
            if !config.alpha_guard_release {
                gains.feedback.alpha_guard_release_band_m = 0.0;
            }
        }
        gains
    };
    let mut controller = match mode {
        FlightMode::HandsOff | FlightMode::HandsOffFromExit => None,
        FlightMode::Auto | FlightMode::CgOnly | FlightMode::ElevatorOnly | FlightMode::Combined => {
            Some(match controller_kind {
                ControllerKind::StateFeedback(revision) => {
                    ActiveController::StateFeedback(Box::new(AutoController::with_gains(
                        trim_table,
                        0.0,
                        apply_realworld_tweaks(revision.apply(gains)),
                    )))
                }
                ControllerKind::LegacyPi => ActiveController::LegacyPi(LegacyPiController::new(
                    target_speed_mps,
                    trim.pilot_position_m(),
                    trim.theta_rad(),
                    0.0,
                )),
                // The elevator-only and combined divisions fly the
                // current state-feedback law with its output allocated
                // to the elevator (entirely, or the damping terms).
                ControllerKind::ElevatorOnly | ControllerKind::Combined => {
                    let mut gains = StateFeedbackRevision::default().apply(gains);
                    gains.allocation.mode = match controller_kind {
                        ControllerKind::ElevatorOnly => Allocation::ElevatorOnly,
                        _ => Allocation::Combined,
                    };
                    gains.allocation.fixed_pilot_position_m = initial_pilot_position_m;
                    ActiveController::StateFeedback(Box::new(AutoController::with_gains(
                        trim_table,
                        0.0,
                        apply_realworld_tweaks(gains),
                    )))
                }
            })
        }
    };

    // Real-world constraint layer state (inert when `realworld` is
    // None): observation model, estimator, servos, gust process,
    // sampled/delayed command queue.
    let mut rw_rng = Rng::new(realworld.map_or(1, |config| config.seed));
    let mut rw_observation = realworld.map(|config| ObservationModel::new(config.observation));
    let mut rw_estimator = Estimator::new();
    let mut rw_elevator_servo = ServoModel::new(ServoParams::ELEVATOR);
    let mut rw_rudder_servo = ServoModel::new(ServoParams::RUDDER);
    let mut rw_gust = GustState::default();
    let mut rw_command_queue: Vec<(f64, Command)> = Vec::new();
    let mut rw_held_command: Option<Command> = None;
    let mut rw_next_sample_s = 0.0;
    let mut rw_effective_headwind_mps = headwind_mps;

    let max_ticks = (MAX_FLIGHT_SECONDS / PHYSICS_DT_SECONDS) as u64;
    let mut samples = Vec::new();
    let mut origin: Option<[f64; 2]> = None;
    let mut contact_time_s = None;

    loop {
        let sensors = observe_tail_controller(&aircraft, state, &load)?;
        let telemetry = sensors.telemetry;
        let cg = telemetry.composite_cg_position_ned_m.components();
        let origin = *origin.get_or_insert([cg[0], cg[1]]);
        let tick = state.tick_index();
        let (induced_drag_n, profile_drag_n) = polar_drag_breakdown(
            &rewrite,
            &surfaces,
            state,
            &sensors,
            rw_effective_headwind_mps,
        );
        samples.push(SimSample {
            t_s: tick as f64 * PHYSICS_DT_SECONDS,
            altitude_m: telemetry.altitude_m,
            airspeed_mps: telemetry.airspeed_mps,
            pitch_deg: telemetry.pitch_rad.to_degrees(),
            sink_mps: sensors.composite_cg_velocity_ned_mps.components()[2],
            distance_m: (cg[0] - origin[0]).hypot(cg[1] - origin[1]),
            pilot_position_m: state.flight_state().pilot_position_m(),
            elevator_deg: state.incidence().elevator_rad().to_degrees(),
            rudder_deg: state.incidence().rudder_rad().to_degrees(),
            alpha_deg: sensors.datum_alpha_rad.map_or(f64::NAN, f64::to_degrees),
            drag_n: drag_n(&aircraft, &sensors),
            induced_drag_n,
            profile_drag_n,
            pitch_rate_deg_s: state.flight_state().angular_velocity_body().components()[1]
                .to_degrees(),
            pilot_velocity_mps: state.flight_state().pilot_velocity_mps(),
        });
        if tick >= max_ticks {
            break;
        }

        let body = state.flight_state().angular_velocity_body().components();
        // Environment layer: wind shear (headwind weakening toward
        // the water) and gusts rebuild the aerodynamic load for
        // this tick. The shear is a linear gradient field matched
        // to the shear factor at the CG altitude; gusts shift the
        // reference wind.
        if let Some(config) = &realworld
            && !config.environment.is_calm()
        {
            rw_gust.step(&config.environment, PHYSICS_DT_SECONDS, &mut rw_rng);
            let shear = config.environment.shear_factor(telemetry.altitude_m);
            rw_effective_headwind_mps = headwind_mps * shear + rw_gust.headwind_mps;
            let slope = if config.environment.shear_surface_fraction < 1.0 {
                headwind_mps * (1.0 - config.environment.shear_surface_fraction)
                    / config.environment.shear_reference_height_m
            } else {
                0.0
            };
            // Wind NED: north = -(headwind at height), down =
            // vertical gust. d(wind_north)/d(down) = +slope because
            // the headwind weakens as height (=-down) decreases.
            let reference = NedPoint::try_new(0.0, 0.0, -telemetry.altitude_m)?;
            let wind = WindField::linear_gradient(
                reference,
                NedVector::try_new(-rw_effective_headwind_mps, 0.0, rw_gust.vertical_mps)?,
                [[0.0, 0.0, slope], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            )?;
            load = HybridAerodynamicLoad::try_new(model, AIR_DENSITY_KG_M3, wind)?;
        }
        // Per-mode command: Auto uses every channel of the controller;
        // CgOnly keeps only its CG control output and fixes the tail at
        // the trim incidence with a neutral rudder; HandsOff issues no
        // control update at all and holds the trim pilot position.
        // With a real-world config the controller instead consumes
        // the estimated state at the sampled period, its command
        // passes the lumped delay and the servo layer.
        let (pilot_position_m, elevator_rad, rudder_rad) = if let Some(config) = &realworld {
            let truth = TrueState {
                airspeed_mps: telemetry.airspeed_mps,
                altitude_m: telemetry.altitude_m,
                pitch_rad: telemetry.pitch_rad,
                pitch_rate_rad_s: body[1],
                sink_mps: sensors.composite_cg_velocity_ned_mps.components()[2],
                headwind_mps: rw_effective_headwind_mps,
            };
            let measurements = rw_observation
                .as_mut()
                .expect("observation model exists with a real-world config")
                .measure(&truth, PHYSICS_DT_SECONDS, &mut rw_rng);
            let estimate = if config.estimator {
                rw_estimator.step(&measurements, PHYSICS_DT_SECONDS)
            } else {
                crate::realworld::Estimate {
                    pitch_rate_rad_s: measurements.pitch_rate_rad_s,
                    pitch_rad: measurements.pitch_rad,
                    airspeed_mps: measurements.airspeed_mps,
                    altitude_m: measurements.altitude_m,
                    sink_mps: truth.sink_mps,
                    headwind_mps: measurements.headwind_mps,
                }
            };
            let now_s = tick as f64 * PHYSICS_DT_SECONDS;
            let sample_due = config.sample_period_s <= 0.0 || now_s >= rw_next_sample_s - 1e-9;
            if let Some(controller) = &mut controller
                && sample_due
            {
                rw_next_sample_s = now_s + config.sample_period_s.max(PHYSICS_DT_SECONDS);
                let command = controller.step(
                    &Sensors {
                        airspeed_mps: estimate.airspeed_mps,
                        altitude_m: estimate.altitude_m,
                        pitch_rad: estimate.pitch_rad,
                        // Heading/yaw stay true: the rudder channel
                        // is not the subject of the constraint
                        // evaluation.
                        heading_rad: telemetry.heading_rad,
                        pitch_rate_rad_s: estimate.pitch_rate_rad_s,
                        yaw_rate_rad_s: body[2],
                        alpha_rad: if config.alpha_free {
                            None
                        } else {
                            sensors.datum_alpha_rad
                        },
                        sink_mps: estimate.sink_mps,
                        // The schedule corrects for the estimated
                        // headwind; without the estimator layer the
                        // true wind is the estimate, as before.
                        headwind_mps: if config.estimator {
                            estimate.headwind_mps
                        } else {
                            headwind_mps
                        },
                    },
                    config.sample_period_s.max(PHYSICS_DT_SECONDS),
                );
                rw_command_queue.push((now_s + config.command_delay_s, command));
            }
            while rw_command_queue
                .first()
                .is_some_and(|(release_s, _)| *release_s <= now_s)
            {
                rw_held_command = Some(rw_command_queue.remove(0).1);
            }
            let held = rw_held_command.unwrap_or(Command {
                pilot_position_m: initial_pilot_position_m,
                elevator_rad: TRIM_INCIDENCE_RAD,
                rudder_rad: 0.0,
            });
            let (elevator_rad, rudder_rad) = if config.servo {
                (
                    rw_elevator_servo.step(held.elevator_rad, PHYSICS_DT_SECONDS),
                    rw_rudder_servo.step(held.rudder_rad, PHYSICS_DT_SECONDS),
                )
            } else {
                (held.elevator_rad, held.rudder_rad)
            };
            match mode {
                FlightMode::Auto | FlightMode::ElevatorOnly | FlightMode::Combined => {
                    (held.pilot_position_m, elevator_rad, rudder_rad)
                }
                FlightMode::CgOnly | FlightMode::HandsOff | FlightMode::HandsOffFromExit => {
                    (held.pilot_position_m, TRIM_INCIDENCE_RAD, 0.0)
                }
            }
        } else {
            match &mut controller {
                Some(controller) => {
                    let command = controller.step(
                        &Sensors {
                            airspeed_mps: telemetry.airspeed_mps,
                            altitude_m: telemetry.altitude_m,
                            pitch_rad: telemetry.pitch_rad,
                            heading_rad: telemetry.heading_rad,
                            pitch_rate_rad_s: body[1],
                            yaw_rate_rad_s: body[2],
                            alpha_rad: sensors.datum_alpha_rad,
                            sink_mps: sensors.composite_cg_velocity_ned_mps.components()[2],
                            headwind_mps,
                        },
                        PHYSICS_DT_SECONDS,
                    );
                    match mode {
                        FlightMode::Auto | FlightMode::ElevatorOnly | FlightMode::Combined => (
                            command.pilot_position_m,
                            command.elevator_rad,
                            command.rudder_rad,
                        ),
                        FlightMode::CgOnly
                        | FlightMode::HandsOff
                        | FlightMode::HandsOffFromExit => {
                            (command.pilot_position_m, TRIM_INCIDENCE_RAD, 0.0)
                        }
                    }
                }
                None => (
                    match mode {
                        FlightMode::HandsOffFromExit => initial_pilot_position_m,
                        _ => trim.pilot_position_m(),
                    },
                    TRIM_INCIDENCE_RAD,
                    0.0,
                ),
            }
        };
        let pilot_target = PilotPositionTarget::try_new(&aircraft, pilot_position_m)?;
        let intent = mapping.normalized_target(pilot_target)?;
        let input = TailFlightTickInput::new(
            TailPilotIntent::try_new(0.0, 0.0)?,
            TailRateTarget::try_new(0.0, 0.0)?,
            TailPilotPositionCommand::Set(intent),
        )
        .with_external_request(TailIncidenceRequest::try_new(elevator_rad, rudder_rad)?);

        match advance_tail_flight_tick_with_contact(
            &aircraft, state, config, input, &load, geometry,
        )? {
            TailFlightTickOutcome::Advanced(next) => {
                state = next;
                // Elevator trim drag (actuator layer): the physics
                // tick accepts no external force, so the extra drag
                // is applied as a velocity impulse between ticks,
                // reconstructing the tick state with the datum
                // velocity reduced along the air-relative velocity.
                // Reconstruction resets the pilot-stop latch and the
                // internal controller history (inert in external
                // mode); `force_trim_drag_machinery` runs the same
                // reconstruction at zero coefficient as the control.
                if let Some(rw) = &realworld
                    && (rw.trim_drag_k_tail > 0.0 || rw.force_trim_drag_machinery)
                {
                    let trim_drag = TrimDrag {
                        k_tail: rw.trim_drag_k_tail,
                        ..TrimDrag::DEFAULT
                    };
                    let flight = state.flight_state();
                    let [vx, vy, vz] = flight.datum_velocity_ned().components();
                    let air_velocity = [
                        vx + rw_effective_headwind_mps,
                        vy,
                        vz - rw_gust.vertical_mps,
                    ];
                    let airspeed = air_velocity[0]
                        .hypot(air_velocity[1])
                        .hypot(air_velocity[2]);
                    if airspeed > 1.0 {
                        let q_pa = 0.5 * AIR_DENSITY_KG_M3 * airspeed * airspeed;
                        let force_n = trim_drag.force_n(q_pa, state.incidence().elevator_rad());
                        let total_mass_kg = aircraft.airframe_mass_kg() + aircraft.pilot_mass_kg();
                        let delta_v = force_n / total_mass_kg * PHYSICS_DT_SECONDS;
                        let reduced = birdman_sim_physics::FlightState::try_new(
                            flight.datum_position_ned(),
                            NedVector::try_new(
                                vx - delta_v * air_velocity[0] / airspeed,
                                vy - delta_v * air_velocity[1] / airspeed,
                                vz - delta_v * air_velocity[2] / airspeed,
                            )?,
                            flight.attitude_body_to_ned(),
                            flight.angular_velocity_body(),
                            flight.pilot_position_m(),
                            flight.pilot_velocity_mps(),
                        )?;
                        state = TailFlightTickState::try_new(
                            &aircraft,
                            state.tick_index(),
                            reduced,
                            state.incidence(),
                            PilotPositionTarget::try_new(&aircraft, pilot_position_m)?,
                        )?;
                    }
                }
            }
            TailFlightTickOutcome::WaterContact(sample) => {
                let t_contact =
                    (sample.interval_start_tick() as f64 + sample.fraction()) * PHYSICS_DT_SECONDS;
                contact_time_s = Some(t_contact);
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
                let (induced_drag_n, profile_drag_n) = polar_drag_breakdown(
                    &rewrite,
                    &surfaces,
                    terminal,
                    &sensors,
                    rw_effective_headwind_mps,
                );
                samples.push(SimSample {
                    t_s: t_contact,
                    altitude_m: telemetry.altitude_m,
                    airspeed_mps: telemetry.airspeed_mps,
                    pitch_deg: telemetry.pitch_rad.to_degrees(),
                    sink_mps: sensors.composite_cg_velocity_ned_mps.components()[2],
                    distance_m: (cg[0] - origin[0]).hypot(cg[1] - origin[1]),
                    pilot_position_m: terminal.flight_state().pilot_position_m(),
                    elevator_deg: terminal.incidence().elevator_rad().to_degrees(),
                    rudder_deg: terminal.incidence().rudder_rad().to_degrees(),
                    alpha_deg: sensors.datum_alpha_rad.map_or(f64::NAN, f64::to_degrees),
                    drag_n: drag_n(&aircraft, &sensors),
                    induced_drag_n,
                    profile_drag_n,
                    pitch_rate_deg_s: terminal.flight_state().angular_velocity_body().components()
                        [1]
                    .to_degrees(),
                    pilot_velocity_mps: terminal.flight_state().pilot_velocity_mps(),
                });
                break;
            }
        }
    }

    Ok(FlightRun {
        samples,
        contact_time_s,
    })
}

/// Aerodynamic drag (N) from the controller sensors: specific force
/// (total aerodynamic wrench force over total mass, body FRD) scaled
/// back to force and projected opposite the air-relative velocity
/// direction (cos alpha, 0, sin alpha); sideslip neglected.
fn drag_n(
    aircraft: &birdman_sim_physics::AircraftModel,
    sensors: &birdman_sim_physics::TailControllerSensors,
) -> f64 {
    let total_mass_kg = aircraft.airframe_mass_kg() + aircraft.pilot_mass_kg();
    let [fx, _fy, fz] = sensors.specific_force_frd_mps2.components();
    let Some(alpha) = sensors.datum_alpha_rad else {
        return f64::NAN;
    };
    -(fx * alpha.cos() + fz * alpha.sin()) * total_mass_kg
}

/// Induced/profile drag split (N) from the whole-aircraft static polar
/// alone, at the datum angle of attack and datum air-relative speed:
/// `q S CDi` with the ground-effect factor applied to the induced part
/// only, and `q S CDv` unscaled. The ground-effect factor is derived
/// exactly as the hybrid load derives it (height of the main wing's
/// quarter-chord centroid above the water plane, polar reference span).
/// The bundled polar has no height levels, so the free-air coefficients
/// at the datum alpha are the ones the static load uses. Returns NaNs
/// when the datum flow angle is undefined.
fn polar_drag_breakdown(
    rewrite: &RewriteAircraft,
    surfaces: &[birdman_sim_physics::HybridSurface<'_>; 3],
    state: TailFlightTickState,
    sensors: &birdman_sim_physics::TailControllerSensors,
    headwind_mps: f64,
) -> (f64, f64) {
    let Some(alpha) = sensors.datum_alpha_rad else {
        return (f64::NAN, f64::NAN);
    };
    let polar = rewrite.polar();
    let Ok(coefficients) = polar.coefficients_at(alpha) else {
        return (f64::NAN, f64::NAN);
    };
    let flight_state = state.flight_state();
    let Ok(ground_effect) = polar.ground_effect_at(
        &flight_state,
        surfaces[0].geometry().quarter_chord_centroid(),
    ) else {
        return (f64::NAN, f64::NAN);
    };
    // Datum air-relative speed: ground velocity less the uniform wind
    // (-headwind, 0, 0) in NED.
    let [vx, vy, vz] = flight_state.datum_velocity_ned().components();
    let datum_speed_mps = (vx + headwind_mps).hypot(vy).hypot(vz);
    let dynamic_pressure_area = 0.5
        * AIR_DENSITY_KG_M3
        * datum_speed_mps
        * datum_speed_mps
        * polar.reference().area_square_meters();
    (
        dynamic_pressure_area * coefficients.induced_drag() * ground_effect.factor(),
        dynamic_pressure_area * coefficients.profile_drag(),
    )
}

/// The selected controller variant, stepped uniformly by the runner.
enum ActiveController {
    StateFeedback(Box<AutoController>),
    LegacyPi(LegacyPiController),
}

impl ActiveController {
    fn step(&mut self, sensors: &Sensors, dt_s: f64) -> crate::controller::Command {
        match self {
            Self::StateFeedback(controller) => controller.step(sensors, dt_s),
            Self::LegacyPi(controller) => controller.step(sensors, dt_s),
        }
    }
}

/// Development probe (not part of the comparison pipeline): prints the trim
/// solutions and measures the response signs of the elevator, rudder and CG
/// channels directly against the physics model, so the controller's sign
/// conventions rest on the model rather than on convention guesses.
pub fn probe_signs() -> Result<(), Box<dyn Error>> {
    use birdman_sim_physics::{FlightState, TailPilotPositionMapping};

    let rewrite = RewriteAircraft::new();
    let aircraft = rewrite.aircraft();
    for speed in [EXIT_AIRSPEED_MPS, 8.25, 9.25, 10.6] {
        let trim = rewrite.trim_at(speed);
        println!(
            "trim @ {speed:.2} m/s: alpha {:+.4} rad, theta {:+.4} rad, gamma {:+.4} rad, pilot {:+.4} m",
            trim.alpha_rad(),
            trim.theta_rad(),
            trim.gamma_rad(),
            trim.pilot_position_m()
        );
    }
    let surfaces = rewrite.surfaces();
    let model = rewrite.model(&surfaces);
    let load = HybridAerodynamicLoad::try_new(
        model,
        AIR_DENSITY_KG_M3,
        WindField::uniform(NedVector::zero()),
    )?;
    let trim = rewrite.trim_at(9.25);
    let mapping = TailPilotPositionMapping::try_new(&aircraft, trim.pilot_position_m())?;
    let config = TailFlightTickConfig::external(
        ControlMode::Automatic,
        mapping,
        Gravity::try_new(GRAVITY_MPS2)?,
    );

    // Datum state at the 9.25 m/s trim (datum ≈ CG at this precision).
    let gamma = trim.gamma_rad();
    let theta = trim.theta_rad();
    let initial = TailFlightTickState::try_new(
        &aircraft,
        0,
        FlightState::try_new(
            NedPoint::try_new(0.0, 0.0, -11.0)?,
            NedVector::try_new(9.25 * gamma.cos(), 0.0, -9.25 * gamma.sin())?,
            UnitQuaternion::try_new((theta / 2.0).cos(), 0.0, (theta / 2.0).sin(), 0.0)?,
            BodyVector::zero(),
            trim.pilot_position_m(),
            0.0,
        )?,
        TailIncidence::neutral(),
        PilotPositionTarget::try_new(&aircraft, trim.pilot_position_m())?,
    )?;

    let run_fixed = |elevator: f64,
                     rudder: f64,
                     pilot_m: f64,
                     seconds: f64|
     -> Result<(f64, f64, f64), Box<dyn Error>> {
        let mut state = initial;
        let target = PilotPositionTarget::try_new(&aircraft, pilot_m)?;
        let intent = mapping.normalized_target(target)?;
        let ticks = (seconds / PHYSICS_DT_SECONDS) as u64;
        for _ in 0..ticks {
            let input = TailFlightTickInput::new(
                TailPilotIntent::try_new(0.0, 0.0)?,
                TailRateTarget::try_new(0.0, 0.0)?,
                TailPilotPositionCommand::Set(intent),
            )
            .with_external_request(TailIncidenceRequest::try_new(elevator, rudder)?);
            state = birdman_sim_physics::advance_tail_flight_tick(
                &aircraft, state, config, input, &load,
            )?;
        }
        let sensors = observe_tail_controller(&aircraft, state, &load)?;
        Ok((
            sensors.telemetry.pitch_rad,
            sensors.telemetry.heading_rad,
            sensors.telemetry.airspeed_mps,
        ))
    };

    let (pitch0, heading0, speed0) = run_fixed(0.0, 0.0, trim.pilot_position_m(), 3.0)?;
    println!(
        "baseline 3 s: pitch {pitch0:+.4} rad, heading {heading0:+.4} rad, speed {speed0:.3} m/s"
    );
    let (pitch_up, _, _) = run_fixed(0.04, 0.0, trim.pilot_position_m(), 3.0)?;
    let (pitch_dn, _, _) = run_fixed(-0.04, 0.0, trim.pilot_position_m(), 3.0)?;
    println!(
        "elevator +0.04 rad -> pitch {:+.4} rad; elevator -0.04 rad -> pitch {:+.4} rad (baseline {:+.4})",
        pitch_up, pitch_dn, pitch0
    );
    let (_, heading_r, _) = run_fixed(0.0, 0.05, trim.pilot_position_m(), 5.0)?;
    println!(
        "rudder +0.05 rad -> heading {:+.4} rad after 5 s (baseline {:+.4})",
        heading_r, heading0
    );
    let (_, _, speed_fwd) = run_fixed(0.0, 0.0, trim.pilot_position_m() + 0.10, 20.0)?;
    let (_, _, speed_aft) = run_fixed(0.0, 0.0, trim.pilot_position_m() - 0.10, 20.0)?;
    println!(
        "pilot +0.10 m (forward) -> speed {speed_fwd:.3} m/s; pilot -0.10 m -> speed {speed_aft:.3} m/s (trim 9.25)",
    );
    Ok(())
}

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
};
use crate::control::{ActuatorCommand, FlightController, IdealState, Observation};
use crate::division::{Division, ObservationSpec};
use crate::sim::actuator::{ServoModel, ServoParams, TrimDrag};
use crate::sim::environment::{GustState, Rng};
use crate::sim::plant::{drag_n, polar_drag_breakdown};
use crate::sim::realworld::RealWorldConfig;
use crate::sim::sensor::{ObservationModel, TrueState};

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
    /// Displacement projected onto the initial flight direction
    /// (north, +x) (m).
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
        }
    }
}

/// A completed (or time-capped) simulated flight.
pub struct FlightRun {
    /// Per-tick samples, starting at the exit state (t = 0).
    pub samples: Vec<SimSample>,
    /// How the flight ended.
    pub termination: FlightTermination,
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
}

/// The measured Ryukai exit state (see the constants above).
pub const RYUKAI_EXIT_STATE: ExitState = ExitState {
    airspeed_mps: EXIT_AIRSPEED_MPS,
    altitude_m: EXIT_ALTITUDE_M,
    pitch_rad: 0.0,
};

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
    /// Uniform headwind (m/s, positive = headwind).
    pub headwind_mps: f64,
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
}

/// Runs one flight from its [`RunSpec`].
pub fn run_flight(spec: RunSpec) -> Result<FlightRun, Box<dyn Error>> {
    let RunSpec {
        division,
        mut controller,
        exit,
        headwind_mps,
        target_speed_mps,
        fixed_pilot_position_m,
        conditions,
    } = spec;
    // Plant vs controller knowledge: the physics flies the
    // variations-applied aircraft, but the trim references (the
    // mapping neutral, the fixed pilot position) come from the
    // nominal design aircraft, as does every trim reference the
    // factory built the controller from. A controller that knew
    // the as-built mass/CG/drag trim table would erase exactly
    // the design/manufacturing error the evaluation prices.
    let rewrite = RewriteAircraft::with_variations(&conditions.variations);
    let nominal = RewriteAircraft::new();
    let aircraft = rewrite.aircraft();
    let surfaces = rewrite.surfaces();
    let model = rewrite.model(&surfaces);
    let mut load = HybridAerodynamicLoad::try_new(
        model,
        AIR_DENSITY_KG_M3,
        WindField::uniform(NedVector::try_new(-headwind_mps, 0.0, 0.0)?),
    )?;

    let trim = nominal.trim_at(target_speed_mps);
    // The exit speed sits close to the stall, so its static
    // solution may not exist or may demand a pilot position
    // outside the physical travel; then the flight starts from
    // the target trim position.
    let initial_pilot_position_m = fixed_pilot_position_m.unwrap_or_else(|| {
        nominal
            .try_trim_at(exit.airspeed_mps)
            .map(|exit_trim| exit_trim.pilot_position_m())
            .filter(|position| (-PILOT_TRAVEL_LIMIT_M..=PILOT_TRAVEL_LIMIT_M).contains(position))
            .unwrap_or_else(|| trim.pilot_position_m())
    });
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

    // Interface/actuator layer state: sensor model, servos, gust
    // process, delayed command queue.
    let mut rng = Rng::new(conditions.seed);
    let mut observation_model = ObservationModel::new(conditions.observation, conditions.seed);
    let mut elevator_servo = ServoModel::new(ServoParams {
        backlash_rad: ServoParams::ELEVATOR.backlash_rad * conditions.backlash_scale,
        ..ServoParams::ELEVATOR
    });
    let mut rudder_servo = ServoModel::new(ServoParams {
        backlash_rad: ServoParams::RUDDER.backlash_rad * conditions.backlash_scale,
        ..ServoParams::RUDDER
    });
    let mut gust = GustState::default();
    // Delayed commands are released by integer tick, not by a
    // floating-point time comparison: `now + delay <= later_now`
    // can miss by one ulp and hold a command a whole tick (10 ms)
    // longer than the configured delay.
    let mut command_queue: Vec<(u64, ActuatorCommand)> = Vec::new();
    let mut held_command = ActuatorCommand::none();
    let mut effective_headwind_mps = headwind_mps;

    let max_ticks = (MAX_FLIGHT_SECONDS / PHYSICS_DT_SECONDS) as u64;
    let mut samples = Vec::new();
    let mut origin: Option<[f64; 2]> = None;
    let mut previous_cg: Option<[f64; 2]> = None;
    let mut track_length_m = 0.0_f64;
    let mut termination = FlightTermination::TimeLimit {
        time_s: MAX_FLIGHT_SECONDS,
    };

    loop {
        let sensors = observe_tail_controller(&aircraft, state, &load)?;
        let telemetry = sensors.telemetry;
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
        let (induced_drag_n, profile_drag_n) =
            polar_drag_breakdown(&rewrite, &surfaces, state, &sensors, effective_headwind_mps);
        samples.push(SimSample {
            t_s: tick as f64 * PHYSICS_DT_SECONDS,
            altitude_m: telemetry.altitude_m,
            airspeed_mps: telemetry.airspeed_mps,
            pitch_deg: telemetry.pitch_rad.to_degrees(),
            sink_mps: sensors.composite_cg_velocity_ned_mps.components()[2],
            distance_m: (cg[0] - origin[0]).hypot(cg[1] - origin[1]),
            track_length_m,
            projected_distance_m: cg[0] - origin[0],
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
        if !conditions.environment.is_calm() {
            gust.step(&conditions.environment, PHYSICS_DT_SECONDS, &mut rng);
            let shear = conditions.environment.shear_factor(telemetry.altitude_m);
            effective_headwind_mps = headwind_mps * shear + gust.headwind_mps;
            let slope = if conditions.environment.shear_surface_fraction < 1.0 {
                headwind_mps * (1.0 - conditions.environment.shear_surface_fraction)
                    / conditions.environment.shear_reference_height_m
            } else {
                0.0
            };
            // Wind NED: north = -(headwind at height), down =
            // vertical gust. d(wind_north)/d(down) = +slope because
            // the headwind weakens as height (=-down) decreases.
            let reference = NedPoint::try_new(0.0, 0.0, -telemetry.altitude_m)?;
            let wind = WindField::linear_gradient(
                reference,
                NedVector::try_new(-effective_headwind_mps, 0.0, gust.vertical_mps)?,
                [[0.0, 0.0, slope], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            )?;
            load = HybridAerodynamicLoad::try_new(model, AIR_DENSITY_KG_M3, wind)?;
        }

        // Observation: exactly what the division spec allows.
        let observation = match division.observation {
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
            }),
            ObservationSpec::RealisticSensors => {
                let truth = TrueState {
                    airspeed_mps: telemetry.airspeed_mps,
                    altitude_m: telemetry.altitude_m,
                    pitch_rad: telemetry.pitch_rad,
                    pitch_rate_rad_s: body[1],
                    headwind_mps: effective_headwind_mps,
                    // Vertical specific force (down positive) from
                    // the body FRD specific force rotated by pitch
                    // (roll is near zero in these longitudinal
                    // runs): what the IMU accelerometer measures.
                    specific_force_down_mps2: {
                        let [fx, _fy, fz] = sensors.specific_force_frd_mps2.components();
                        -fx * telemetry.pitch_rad.sin() + fz * telemetry.pitch_rad.cos()
                    },
                    heading_rad: telemetry.heading_rad,
                    yaw_rate_rad_s: body[2],
                };
                Observation::Sensors(observation_model.measure(
                    &truth,
                    PHYSICS_DT_SECONDS,
                    &mut rng,
                ))
            }
        };
        if let Some(command) = controller.step(&observation, PHYSICS_DT_SECONDS) {
            let delay_ticks = (conditions.command_delay_s / PHYSICS_DT_SECONDS).round() as u64;
            command_queue.push((tick + delay_ticks, command));
        }
        while command_queue
            .first()
            .is_some_and(|(release_tick, _)| *release_tick <= tick)
        {
            held_command = command_queue.remove(0).1;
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
            held_command.elevator_rad.unwrap_or(TRIM_INCIDENCE_RAD)
        } else {
            TRIM_INCIDENCE_RAD
        };
        let rudder_demand_rad = if mask.allow_rudder {
            held_command.rudder_rad.unwrap_or(0.0)
        } else {
            0.0
        };
        let (elevator_rad, rudder_rad) = if conditions.servo {
            (
                elevator_servo.step(elevator_demand_rad, PHYSICS_DT_SECONDS),
                rudder_servo.step(rudder_demand_rad, PHYSICS_DT_SECONDS),
            )
        } else {
            (elevator_demand_rad, rudder_demand_rad)
        };
        // Tail rigging offset (manufacturing error): the physical
        // surface sits this far from the servo zero, so it adds to
        // every applied elevator incidence — including the fixed
        // trim incidence of the CG-only / uncontrolled divisions —
        // and the controller does not know it.
        let elevator_rad = elevator_rad + conditions.variations.tail_incidence_offset_rad;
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
                if conditions.trim_drag_k_tail > 0.0 || conditions.force_trim_drag_machinery {
                    let trim_drag = TrimDrag {
                        k_tail: conditions.trim_drag_k_tail,
                        ..TrimDrag::DEFAULT
                    };
                    let flight = state.flight_state();
                    let [vx, vy, vz] = flight.datum_velocity_ned().components();
                    let air_velocity = [vx + effective_headwind_mps, vy, vz - gust.vertical_mps];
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
                let (induced_drag_n, profile_drag_n) = polar_drag_breakdown(
                    &rewrite,
                    &surfaces,
                    terminal,
                    &sensors,
                    effective_headwind_mps,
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
                    projected_distance_m: cg[0] - origin[0],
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
        termination,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::Observation;
    use crate::division::{ActuatorMask, ObservationSpec};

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
            division: Division::new(ActuatorMask::CG_ONLY, ObservationSpec::Ideal),
            controller: Box::new(FullDemand),
            exit: RYUKAI_EXIT_STATE,
            headwind_mps: 0.0,
            target_speed_mps: 9.25,
            fixed_pilot_position_m: None,
            conditions: RealWorldConfig::ideal(),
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
            division: Division::new(ActuatorMask::UNCONTROLLED, ObservationSpec::Ideal),
            controller: Box::new(FullDemand),
            exit: RYUKAI_EXIT_STATE,
            headwind_mps: 0.0,
            target_speed_mps: 9.25,
            fixed_pilot_position_m: None,
            conditions: RealWorldConfig::ideal(),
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

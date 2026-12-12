//! Sign-convention probe: measures the elevator, rudder and CG
//! response signs directly against the physics model.

use std::error::Error;

use birdman_sim_physics::{
    BodyVector, ControlMode, Gravity, HybridAerodynamicLoad, NedPoint, NedVector,
    PHYSICS_DT_SECONDS, PilotPositionTarget, TailFlightTickConfig, TailFlightTickInput,
    TailFlightTickState, TailIncidence, TailIncidenceRequest, TailPilotIntent,
    TailPilotPositionCommand, TailRateTarget, UnitQuaternion, WindField, observe_tail_controller,
};

use crate::aircraft::{AIR_DENSITY_KG_M3, GRAVITY_MPS2, RewriteAircraft};
use crate::sim::EXIT_AIRSPEED_MPS;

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

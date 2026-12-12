//! Plant-side derived quantities for the flight record: drag
//! totals and the induced/profile split, computed from the true
//! state for analysis only (never fed to the controller).

use birdman_sim_physics::{HybridSurface, TailControllerSensors, TailFlightTickState};

use crate::aircraft::{AIR_DENSITY_KG_M3, RewriteAircraft};

/// Aerodynamic drag (N) from the controller sensors: specific force
/// (total aerodynamic wrench force over total mass, body FRD) scaled
/// back to force and projected opposite the air-relative velocity
/// direction (cos alpha, 0, sin alpha); sideslip neglected.
pub fn drag_n(
    aircraft: &birdman_sim_physics::AircraftModel,
    sensors: &TailControllerSensors,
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
pub fn polar_drag_breakdown(
    rewrite: &RewriteAircraft,
    surfaces: &[HybridSurface<'_>; 3],
    state: TailFlightTickState,
    sensors: &TailControllerSensors,
    wind_ned_mps: [f64; 3],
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
    // Datum air-relative speed: ground velocity less the
    // wind vector (shear/gust field at the CG) in NED.
    let [vx, vy, vz] = flight_state.datum_velocity_ned().components();
    let datum_speed_mps = (vx - wind_ned_mps[0])
        .hypot(vy - wind_ned_mps[1])
        .hypot(vz - wind_ned_mps[2]);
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

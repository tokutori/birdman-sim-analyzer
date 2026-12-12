# 物理 crate 公開 API の境界所見

## Boundary findings (what the physics public API allowed and blocked)

Allowed:

- **Arbitrary in-flight initialization.** `CompositeCgLaunchConditions` +
  `flight_state_from_composite_cg_launch` set position, velocity, attitude,
  angular velocity and pilot state at the composite CG, so the measured
  exit state initializes the flight directly.
- **Direct tail-incidence input.** `TailFlightTickConfig::external` plus a
  per-tick `TailIncidenceRequest` drive elevator and rudder as final
  angles; the tick applies the aircraft's structural stops and slew and
  reports the admitted update. One consequence: in external mode the
  built-in profile's angle-of-attack guard does not act — protection is
  the external program's own responsibility (this analyzer implements its
  own guard in the controller).
- **Pilot position as a first-class tick input**, via the normalized
  Set/Hold command through a `TailPilotPositionMapping` sealed at a trim
  position.
- **Truth sensors for control.** `observe_tail_controller` exposes CG
  telemetry (altitude, airspeed, AoA/sideslip, pitch, heading), datum
  angle of attack, CG velocity and specific force at the tick boundary.
- **Fractional water contact** via `advance_tail_flight_tick_with_contact`
  with a caller-supplied `WaterContactGeometry`.

Blocked or missing:

1. **No aircraft data ships with the physics crate.** Its `test_aircraft`
   fixture is `#[cfg(test)]`-only, and the bundled REWRITE aircraft exists
   only as a document in the game repository's format/content crates. The
   analyzer therefore transcribes the document values
   (`../src/aircraft_data.rs`) and re-implements the game's surface
   preparation (strip partition by `strip_fractions`, per-strip frames
   from the quarter-chord line) against the public API. Drift between the
   game document and this transcription would silently change results;
   the mitigation in place is a cross-check — the probe's trim solve
   reproduces the game document's verified trim at 10.6 m/s (alpha
   0.0083 rad, pilot position −0.0113 m). A physics-side aircraft
   definition format, or publishing the fixture, would remove this gap.
2. **No contact shape.** The physics accepts arbitrary body points for
   water contact but provides no aircraft shape; the game's samples come
   from its structural shape code. The analyzer approximates the shape
   with the document's cockpit-station undersides plus beam, wing and tail
   extremities (deepest point 1.32 m below the datum, matching the game's
   contact datum height); wing-bending deformation is not applied.
3. **Trim-solver bracketing near the stall.** At 7.6 m/s the resultant
   force residual peaks inside a wide alpha interval (at the stall knot),
   so `SteadyGlideTrim` returns `NotBracketed`; a stall-capped bracket
   finds the pre-stall root. Minor, but it means "trim at exit speed"
   needs care in any consumer.

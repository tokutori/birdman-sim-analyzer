# birdman-sim-analyzer

Evaluation harness for [`birdman-sim-physics`](https://github.com/tokutori/birdman-sim-physics):
scripts and small tools that inspect the physics crate's behaviour and compare it
against real aircraft-design tools and measured flight data.

**Purpose: evaluation. This repository is not a blocking gate.** Findings are
reported so the physics model can be improved; nothing here vetoes a change in
the physics crate or in the simulator.

The analyzer depends **only** on `birdman-sim-physics`. It deliberately does
not depend on any `pr-simulator-game-1` crate: whatever cannot be built from
the physics crate's public API is itself an analyzer finding (see
"Boundary findings").

## Versioning and pinning policy

- The physics crate is a git dependency pinned to an exact revision in
  `Cargo.toml` (`rev = "296bff4a1a31f1d699ca78375c19591d4dadbb93"`, crate
  version 0.2.0, `PHYSICS_MODEL_VERSION` 11). Consumers never track a branch
  or a tag; the pin is advanced deliberately, in its own commit, after
  re-running the comparisons.
- Two versions matter when reading any result: the physics crate version
  (public API) and `PHYSICS_MODEL_VERSION` (the physical equations and
  integration semantics). A result is reproducible only with both recorded;
  the comparison outputs below were produced at crate 0.2.0 /
  `PHYSICS_MODEL_VERSION` 11.
- This crate's own version is independent and carries no compatibility
  promise; it is a tool, not a library.

## Data policy

TORICA's measured data is **not** stored in this repository — no TORICA
CSVs, logs, or derived copies of their raw data are committed here. The
analyzer acquires the data from TORICA's own repositories
(`torica-org/25th_Analysis`) into a cache directory **outside** this tree:

```sh
scripts/fetch-torica-data.sh            # clones/pulls into ~/workspace/torica-logs
# or: scripts/fetch-torica-data.sh /path/to/cache
```

The comparison tool reads the log from that cache, selected by
`--data-dir <dir>` or the `TORICA_DATA_DIR` environment variable (default
`~/workspace/torica-logs`). Only our own generated outputs (charts, metrics,
simulated-flight CSVs) live under `results/`.

## Running the flight-log comparison

```sh
scripts/fetch-torica-data.sh            # once, and to update the data
cargo run --release                     # both commanded speeds, calm air
cargo run --release -- --data-dir /path/to/cache --out-dir results
cargo run --release -- --probe          # trim solutions + control-sign probe
cargo run --release -- --hands-off --cg-only
                                        # extra configurations (below) and
                                        # the transient section in metrics.md
cargo test                              # end-to-end smoke tests (synthetic data)
```

The comparison aligns every series at platform exit (measured log
t = 3.7 s, identified from the ultrasonic altitude jump, the airspeed
integral and the onboard flight-phase transition) and writes:

- `results/flight-log-comparison-auto.png` — altitude and airspeed overlay,
  measured vs the two auto-controlled runs;
- `results/metrics.md` — the metrics table (definitions in `src/metrics.rs`);
- `results/sim-auto-best-glide.csv`, `results/sim-auto-trim.csv` —
  per-tick simulated series.

With `--hands-off` and/or `--cg-only` the run adds the configurations of
the follow-up below (`results/sim-hands-off-best-glide.csv`,
`results/sim-hands-off-trim.csv`, `results/sim-cg-only.csv`) and appends
a transient section — dip-and-recovery and phugoid-band oscillation for
every series, with a data-generated verdict — to `results/metrics.md`.
With both flags it also writes `results/ryukai-control-modes.png`: the
measured flight against the three 9.25 m/s configurations (auto,
hands-off, CG-only), the chart form of that follow-up.

### Second test: the 24th-generation Ray flight

```sh
scripts/extract-ray-log.py                 # Ray xlsx -> aligned CSV in the cache
cargo run --release -- \
  --log-file ~/workspace/torica-logs/ray-aligned.csv \
  --exit-speed 7.13 --exit-altitude 12.57 --exit-pitch-deg 13.4 \
  --also-target-speed 9.25
```

The `--log-file` mode compares one external aligned measured log
against CG-only simulations initialized at that log's exit state. It
writes the simulated series (`results/sim-cg-only-logfile.csv`,
`results/sim-cg-only-logfile-alt.csv`), merges its section into
`results/metrics.md` (marked block, replaced on re-runs) and writes
`results/ray-comparison.png` — measured Ray against both CG-only runs.
The aligned measured CSV itself stays in the data cache, per the data
policy above; only the chart and the simulated series are outputs.

## The automatic controller

The simulated flights are flown by an external automatic controller
(`src/controller.rs`) through the physics tick's external control mode,
using only the channels the real aircraft has:

- **CG movement** (pilot longitudinal position) — the primary pitch/speed
  channel, as on the real aircraft: a PI speed-hold law around the trim
  pilot position solved for the commanded airspeed, converted each tick to
  the tick's normalized position command. The physics enforces the pilot's
  physical travel, speed (0.3 m/s) and acceleration (0.8 m/s²) limits.
- **Elevator** (tail incidence) — a direct final-angle request each tick:
  pitch-attitude hold around the commanded speed's trim pitch with
  pitch-rate damping, plus an angle-of-attack guard that unloads the wing
  from 0.130 rad (the polar stalls at 0.149 rad). The airframe's structural
  stops (±0.2 rad) and slew limit (1.0 rad/s) are applied by the physics.
- **Rudder** — heading hold around the launch heading with yaw-rate
  damping, clamped to ±0.06 rad. In the measured flight the rudder servo
  channel stayed fixed within about ±0.1°, and in calm air this law stays
  near neutral as well.

Sign conventions were not assumed: `--probe` measures the response of each
channel against the physics model (positive elevator incidence pitches the
nose down; positive rudder incidence turns left; forward pilot travel
raises the trim speed).

Flight profile: initialize at the measured platform-exit state (airspeed
7.6 m/s, CG altitude 11.9 m, level pitch, pilot at the 7.6 m/s trim
position), accelerate and settle onto the commanded speed, hold it, and
ride the ground effect to water contact. Calm air. Two commanded speeds
are compared: 9.25 m/s (the aircraft's best-glide speed) and 10.60 m/s
(the document trim speed the game's built-in controller holds).

## Results (2026-12-02, physics rev 296bff4a)

| Metric | Measured (TORICA 25th, Ryukai) | Sim auto @ 9.25 m/s | Sim auto @ 10.60 m/s |
|---|---|---|---|
| Flight time | 54.43 s | 42.00 s | 28.72 s |
| Distance | 468.85 m | 388.68 m | 303.06 m |
| Exit altitude | 12.19 m | 11.90 m | 11.90 m |
| Transient altitude loss (first 8 s) | 5.76 m | 3.30 m | 5.11 m |
| Dip minimum at | 3.25 s | 8.00 s (window end) | 8.00 s (window end) |
| Recovery (+1.0 m above dip min) | 4.57 s | none | none |
| Steady speed 10–30 s | 9.85 m/s | 9.29 m/s | 10.70 m/s |
| Steady sink 10–30 s | 0.25 m/s | 0.23 m/s | 0.27 m/s |
| Float duration < 1.5 m | 11.10 s | 1.16 s | 0.78 s |
| Float sink | 0.07 m/s | 0.16 m/s | 0.22 m/s |

Reading of the results:

- **Speed choice is visible in the analyzer itself.** Commanding the
  best-glide speed instead of trim adds 13.3 s and 85.6 m. The effect is
  larger than the free-air polar estimate (+7.2 s) because the trim run
  also pays a deeper acceleration transient from the 7.6 m/s exit.
- **Steady glide agrees with the measurement.** At matched speed the
  model's sink (0.23 m/s at 9.29 m/s) sits within 0.02 m/s of the measured
  0.25 m/s at 9.85 m/s; the controller holds the commanded speeds to
  within 0.1 m/s.
- **No dip-and-recovery event.** The measured flight dips 5.76 m and
  recovers after an aggressive pull-up (pitch peaked at +13.3°); the
  auto-controlled flights descend monotonically into the glide (their
  "minimum" is the window end). The model's launch transient is gentler
  than the real one. The follow-up below shows this absence is the
  controller's doing, not the bare model's.
- **The ground-effect float is much weaker in the model.** Measured float
  sink is 0.07 m/s for 11.1 s; the model reaches only 0.16 m/s for 1.2 s.
  This reproduces, through the physics crate's public API alone, the
  ground-effect shortfall identified earlier from the game side.

Altitude references differ by series (measured: onboard estimate at the
airdata station, first aligned sample 12.19 m against a smoothed estimate
of about 11.9 m; simulated: composite CG), so absolute altitudes are
compared as behaviour, not as identical geometric quantities.

### Follow-up (2026-12-02): hands-off and CG-only control

Question: is the missing dip-and-recovery (and the missing airspeed
oscillation) a property of the bare model, or is the full controller
suppressing dynamics the model actually has? Three extra configurations
from the same exit state answer it (full table in `results/metrics.md`):

| Configuration | Dip | Recovery | Oscillation (5–30 s) |
|---|---|---|---|
| Hands-off, 9.25 m/s trim fixing | 3.63 m at 5.23 s | partial (+0.34 m by 7.3 s) | period 10.9 s, amplitude 0.18 m/s |
| Hands-off, 10.60 m/s trim fixing | 6.66 m at 5.68 s | yes, at 7.70 s | period 10.9 s, amplitude 0.55 m/s |
| CG-only control @ 9.25 m/s | 3.61 m at 3.61 s | yes, at 5.19 s (+1.31 m by 7.3 s) | period 6.7 s, amplitude 0.66 m/s |

- **The dip-and-recovery is controller suppression.** With the elevator
  channel removed — frozen at trim hands-off, or absent under CG-only
  control, which is how the real aircraft is actually flown — the event
  returns. The CG-only run is closest to the measured shape (minimum at
  3.61 s against 3.25 s; recovery at 5.19 s against 4.57 s), though its
  dip is shallower (3.61 m against 5.76 m). The full controller's
  elevator attitude hold irons the transient out.
- **The bare model does oscillate, but not with the measured phugoid.**
  Uncontrolled, the model's airspeed oscillation has periods of
  6.7–10.9 s and amplitudes up to 0.66 m/s, against the measured
  4.5–4.9 s and 0.18 m/s (same detector). The full controller damps this
  oscillation below detection. So the model carries a longer-period,
  larger longitudinal oscillation of its own; matching the measured
  phugoid's period and size remains a model question, separate from the
  controller.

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
   (`src/aircraft_data.rs`) and re-implements the game's surface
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

## Layout

- `src/aircraft.rs` — REWRITE aircraft reconstruction from the public API.
- `src/aircraft_data.rs` — transcribed document values (provenance noted
  in the file header).
- `src/controller.rs` — the automatic CG + steering controller.
- `src/simulate.rs` — flight runner and the `--probe` sign/trim probe.
- `src/measured.rs` — measured-log loading and platform-exit alignment.
- `src/metrics.rs` — shared metric definitions.
- `src/chart.rs` — overlay chart rendering.
- `scripts/fetch-torica-data.sh` — data fetch into the external cache.
- `scripts/extract-ray-log.py` — Ray flight extraction (xlsx in the
  cache to an aligned CSV in the cache).
- `results/` — generated outputs of the current comparison.

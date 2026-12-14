# 制御則の設計詳細と改訂履歴

現行 README から移設した詳細記録である。代表数値の要約は [../README.md](../README.md) を参照する。

## The automatic controller

The simulated flights are flown by an external automatic controller
(`../src/control/`) through the physics tick's external control mode,
using only the channels the real aircraft has:

- **CG movement** (pilot longitudinal position) — the primary pitch/speed
  channel, as on the real aircraft: a state-feedback speed law around the
  trim pilot position of a commanded-speed schedule. The schedule holds a
  cruise speed (9.35 m/s in calm air, just above best glide; raised by
  0.45 m/s per m/s of headwind, capped at 10.7 m/s, for ground-glide
  range) and flares to 6.95 m/s over the last 2.0 m of CG altitude with
  an ease-out ramp entry, trading kinetic energy for float distance in
  ground effect. The wind correction adds about 5.5 m at 2 m/s headwind
  and about 16 m at 4 m/s in CG-only flight from either tested exit
  state; lowering the commanded speed in the ground-effect band above
  the flare was swept and lost distance at every setting, so cruise is
  held until the flare. The ease-out entry cuts the flare pitch-rate
  wave from +1.44/−0.48 to +0.87/−0.03 deg/s and lowers the contact
  angle of attack to about 8.17° (stall break 8.55°). The feedback is proportional on speed error
  with phase lead from the filtered speed derivative, pitch rate and
  pitch-attitude error, plus an angle-of-attack guard term; there is no
  integral term (pilot position sets the trim speed directly, so
  proportional feedback has no steady-state error, and the previous PI
  law's integral excited the phugoid through the pilot travel limits:
  cruise airspeed std-dev 0.36 m/s, now below 0.01 m/s). Gains and
  schedule were tuned by random search over simulated CG-only flights
  scored on distance with oscillation penalties. The physics enforces the
  pilot's physical travel, speed (0.3 m/s) and acceleration (0.8 m/s²)
  limits; the commanded position reverses direction only twice in the
  CG-only flight, so the physics' pilot-stop latch on target reversal
  barely engages.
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
position), accelerate and settle onto the schedule's cruise speed, hold
it, then flare in ground effect to water contact. Calm air. Two runs are
compared: the distance strategy above (cruise 9.35 m/s with flare) and a
constant 10.60 m/s hold (the document trim speed the game's built-in
controller holds, no flare).

### Controller variants (same-model comparison)

Controllers are not replaced destructively: every law is kept as a
selectable variant so the same physics model and exit state can be
flown under any of them. `--controller` selects the law;
`--division` selects the actuator mask (which channels may move) and
`--sensors` / `--realworld` the observation condition — three
orthogonal axes. A division constrains only the data the controller
may obtain and the actuators it may move; it does not reach into
controller internals, and any law may fly under any mask (the runner
overwrites disallowed channels with fixed values). Each law has a
home mask used when `--division` is not given, and `--division`
without `--controller` selects the established law for that mask.

- `state-feedback` (default) — the distance-strategy law above:
  state-feedback CG speed control around a cruise-plus-flare schedule.
  Its development revisions are kept selectable by name (the steps
  were not committed individually; the parameter sets reconstruct
  them from the work reports, and rejected alternatives are the
  current set plus the rejected element alone). Feedback gains never
  changed; revisions differ only in the commanded-speed schedule:
  - `sf-v1-initial` — cruise 9.35 m/s constant, linear flare ramp
    from 1.85 m, no wind correction (custom exit below: 360.7 m).
  - `sf-v2-ease-out-flare` — ease-out flare ramp from 2.00 m, no
    wind correction (361.5 m).
  - `sf-v3-wind-schedule` — V2 plus headwind cruise
    correction +0.45 m/s per m/s, capped at 10.7 m/s (366.3 m).
  - `sf-v4-exponential-flare` — V3 plus an
    exponential-flare sink command (commanded sink
    0.35 /s × height above a 1.28 m floor) with sink-rate damping,
    dynamic-pressure normalization of the flare feedback,
    angle-of-attack guard release over the last 0.2 m above
    contact, and a small launch derivative boost against the
    launch speed overshoot (369.2 m custom exit, 491.2 m Ryukai
    exit; flare pitch-rate wave's negative lobe removed, contact
    alpha about 8.4 deg, margin about 0.1 deg to the 8.55 deg
    stall break). Swept and rejected on distance: pitch-rate
    feedforward, high-altitude cruise bonus, flare speed below
    6.95 m/s, earlier flare start, sink damping ≥ 0.5 (unstable).
  - `sf-v5-transient-smoothing` — current: V4 plus two transient
    fixes. The flare sink command is capped at the sink rate
    captured at flare-band entry, removing the entry dive
    (custom exit speed peak 10.35 → 10.28 m/s, q minimum
    −0.89 → +0.01 deg/s), and the commanded speed ramps from the
    launch airspeed with a 0.3 s first-order lag, removing the
    launch overshoot (peak 10.34 → 10.25 m/s, drag peak
    28.7 → 28.2 N). The smoothing costs a little distance
    (369.1 m custom exit, 490.7 m Ryukai exit).
  - `sf-rejected-smoothstep` — smoothstep flare ramp (365.0 m,
    contact alpha 8.55 deg, at the stall break).
  - `sf-rejected-pre-deceleration` — pre-flare speed reduction in
    the ground-effect band, representative setting 4.0 m to
    8.9 m/s (357.3 m).
  - `sf-rejected-tailwind-correction` — symmetric wind correction;
    identical to V3 in a headwind, and in a 2 m/s tailwind it loses
    about 22 m against V3 (543.8 m vs 565.6 m).
- `legacy-pi` — the previous law, preserved with its original gains and
  clamps: PI speed hold (proportional 0.045 m per m/s, integral
  0.004 m per (m/s·s), integral clamped to ±12 m, pilot position
  clamped to ±0.38 m) at one fixed commanded airspeed around that
  speed's trim pilot position, with no flare schedule. From the Ryukai
  exit state in CG-only mode it reproduces the pre-improvement figures
  exactly: 387.4 m, 41.96 s, cruise airspeed std-dev 0.355 m/s
  (state-feedback sf-v5: 490.7 m).

Reproduction — same exit condition, both variants:

```sh
cargo run --release -- --custom-exit --exit-speed 8.0 --exit-altitude 11.0 \
  --exit-pitch-deg -5 --headwind 2 --controller state-feedback \
  --out-dir results-compare/state-feedback
cargo run --release -- --custom-exit --exit-speed 8.0 --exit-altitude 11.0 \
  --exit-pitch-deg -5 --headwind 2 --controller legacy-pi \
  --out-dir results-compare/legacy-pi
# state-feedback (sf-v5): 369.1 m; legacy-pi: 293.4 m / 40.56 s
cargo run --release -- --custom-exit --hands-off --exit-speed 8.0 \
  --exit-altitude 11.0 --exit-pitch-deg -5 --headwind 2 \
  --out-dir results-compare/hands-off
# hands-off: 294.2 m / 48.28 s, max |q| 3.30 deg/s
```

`--custom-exit --hands-off` is the uncontrolled baseline for the same
comparison: pilot position and tail incidence stay fixed at the
exit-speed trim the controlled revisions start from, so the initial
state matches and only the control is absent. It writes
`sim-hands-off-custom.csv`.

Control divisions are actuator masks, not laws. The established
allocations of the sf-v5 law between the pitch channels are
selectable as laws (rudder heading hold is common to the elevator
masks):

- CG only (`state-feedback` / `sf-*`, home mask `cg-only`): the
  whole law drives pilot movement, tail fixed at trim by the mask.
  Custom exit 369.1 m (sf-v5), Ryukai exit 490.7 m.
- `elevator-only`: pilot fixed at the exit-speed trim, the whole
  law drives the elevator through an equivalent gain of
  0.90 rad per metre of pilot-equivalent deviation (moment
  equivalence is about 0.47 rad/m; the sweep optimum is higher —
  the elevator's faster response is worth more than moment
  equivalence). Custom exit 372.6 m, Ryukai exit 489.9 m,
  max |q| about 2.2 / 0.9 deg/s. Writes
  `sim-elevator-only-custom.csv`.
- `cg-plus-elevator`: frequency split — trim feedforward and the
  proportional speed term on the CG, 15% of the damping terms
  (speed derivative, pitch rate, pitch attitude, flare sink
  damping) on the elevator at the same equivalent gain. Larger
  elevator shares lost distance at every setting swept.
  Custom exit 368.9 m, Ryukai exit 490.6 m. Writes
  `sim-cg-plus-elevator-custom.csv`.

The pre-existing auto mode (CG full law plus a separate elevator
attitude hold plus rudder, Ryukai exit 483.3 m with sf-v5 gains)
is the sf-v5 law under the `combined` mask (`--division auto`);
its elevator holds attitude around trim pitch independently of
the CG law, which fights the CG channel. It is not the combined
allocation above, which splits one law's terms between the
channels with no double-counting.

Newer laws, by division and purpose (2026-12-12; custom / Ryukai
exit, ideal / stage2 / stage3):

- `elevator-autopilot` (elevator-only, real aircraft): a cascade
  law designed for estimator delay instead of the CG law allocated
  to the elevator. Outer loop: commanded-speed schedule and
  exponential flare sink command become a low-passed pitch
  command, so the noisy altitude/sink estimate never reaches the
  elevator at high gain. Inner loop: pitch-attitude/pitch-rate
  damper with trim feedforward and a command slew limit. A
  low-bandwidth trim integral (cruise band only, anti-windup)
  absorbs steady trim error from mass/CG/rigging/drag against the
  nominal trim table; a speed-floor guard drives the pitch
  command down below 8.2 m/s in cruise, covering the stall a
  theta bias hides from the alpha proxy; the alpha-proxy guard
  has no flare release (robust flare: lower tail before mean).
  It defaults to the vertical-acceleration fusion estimator
  (`--estimator vertical`; see below). Ideal 348.2 m,
  stage2 345.8 m, stage3 313.9 m (custom exit, current after
  the 2026-12-12 external-review fixes; the earlier
  363.5 / 349.6 / 315.3 m form is `--tune ap-flare-start=2.0
  --tune ap-guard-threshold=0.130`). Lower-tail retune
  (2026-12-12): decomposing the Monte Carlo worst runs
  (p10 and below; `--mc-save-runs` saves their waveforms)
  showed the trigger is not flare oscillation but a fast,
  low-alpha descent that never slows down — correlation of
  distance with the draws is lift scale +0.38 and altitude
  bias -0.24, and the worst runs enter the flare band at
  10 m/s or more with the altitude estimate biased high, so
  the steep schedule starts decelerating too late and
  contact happens at 8.5-9.6 m/s. Starting the flare
  schedule at 3.0 m instead of 2.0 m (swept 2.5-4.0 m)
  gives those draws room to slow down: mean 296.0 ->
  311.1 m, p10 155.4 -> 167.9 m, at stall-break exceedance
  2/60 (3.5-4.0 m gains more mean but exceedance rises to
  4-5/60). Lowering the alpha-proxy guard threshold to
  0.115 rad (`--tune ap-guard-threshold`) then halves
  exceedance to 1/60: final Monte Carlo mean 308.6 m,
  p50 313.9, p10 167.7, p5 120.8, min 87.0. The cost is
  ideal-observation distance (363.5 -> 348.2 m; stage2
  349.6 -> 346.5 m) — the robust form trades the ideal
  ceiling for the lower tail, as intended. The remaining
  minimum (run 22, 86-87 m under every setting swept) is a
  gust-scale +2.2 sigma draw with pitch rate beyond
  +/-10 deg/s from 2 s in; no gain change recovered it.
  The flare sink term ramps in over the 0.5 m above the flare
  start and its gain is 0.16 rad per m/s (swept: lower gains
  calm the flare pitch-rate limit cycle and cut stall
  exceedance, at some Monte Carlo mean cost; estimator BETA
  and speed-derivative damping sweeps did not help). The
  commanded-speed low-pass continues through the flare
  band instead of releasing at the flare start: unfiltered, the
  steep altitude schedule connected rangefinder noise straight
  through the trim feedforward to the elevator (flare-band
  pitch rate beyond 225 m [-3.21, +2.95] deg/s at stage2).
  Its time constant is swept (`--tune ap-flare-cmd-tau`, 0 to
  0.3 s): 0.3 s calms the high-frequency pitch rate
  ([-1.82, +2.72] deg/s, stage2 353.0 m on the default seed)
  but the added phase lag excites a roughly 3.5 s
  altitude-loop oscillation through the steep schedule (ideal
  361.8 m, smoothed sink-rate peak-to-peak 0.125 m/s beyond
  240 m, Monte Carlo mean 286.8 m / p50 286.1). The 0.08 s
  default still cuts the 10 Hz-class rangefinder noise while
  the 0.28 Hz phase lag falls to about a quarter: ideal
  363.5 m, sink peak-to-peak 0.083 m/s, stage2 349.6 m
  (six-seed mean 349.2 m, ahead of 0.3 s at 347.3 m; the
  single-seed 353.0 m was seed-specific), Monte Carlo mean
  296.0 m / p50 299.5. The lower tail (p10 155.4, p5 121.4,
  min 86.4) is identical across the whole sweep; stall-break
  exceedance is 2/60 at 0.08 s against 1/60 at 0.3 s.
  Filtering only the feedforward (`--tune ap-ff-tau`) was
  weaker on both counts and is left off. A monotone flare
  reference (`--tune ap-flare-monotone=1`: scheduled speed
  from the minimum-so-far of the 0.3 s low-passed altitude
  after flare entry) calms stage2 pitch rate to about
  [-1.8, +1.8] deg/s and gains ideal distance (363.9 m), but
  the ratchet pulls deeper under gust/bias draws: Monte Carlo
  mean 288.2 m, p10 152.0, stall exceedance 6/60. It is left
  off by default. Monte Carlo
  (60 runs, stage-3 draws, robust retune above; figures in
  this paragraph are the pre-review-fix measurement, kept as
  history — current after the 2026-12-12 external-review
  fixes: mean 307.8 m, p50 311.9, p10 175.1, p5 156.2,
  stall-break exceedance 4/60): custom
  mean 308.6 m, p50 313.9, p10 167.7, p5 120.8, min 87.0,
  stall-break exceedance 1/60 — against the allocated
  law's 285.4 / 285.3 / 129.5 / 107.7 / 79.0 / 1. Ryukai mean 399.6, p10 212.8, p5 157.0 (allocated:
  396.0 / 202.1 / 156.7). Error sensitivity (custom, design-exact
  benchmark 317.9 m): worst single-item loss is profile drag
  -17.9 m at +2 sigma and altitude bias -16.0 m; command delay
  costs only -1.4 m and tail rigging / CG offset under 1.5 m
  (trim integral absorption), against -40.6 / -33.5 / -33.6 m
  for the allocated law. The remaining Monte Carlo tail is
  early-flight collapse under combined gust + bias draws, not
  flare oscillation.
- `elevator-ideal-tuned` (elevator-only, ideal observation): the
  allocated law with elevator-specific gains from a
  coordinate-descent sweep on both exits, max alpha constrained
  to 8.50 deg (unconstrained sweeps buy ~6 m more by contacting
  beyond the 8.55 deg stall break). Equivalent gain 0.80 rad/m,
  sink damping x4, pitch-rate x0.25, pitch x0.2, flare speed
  7.0 m/s. Ideal 373.9 / 491.2 m — the theoretical ceiling is
  only ~1.3 m past the CG gains carried over. Under stage2 it
  collapses (217.7 m): it is a yardstick, not a flight law.
- `cg-human` (CG-only, human pilot): sf-v5 through a pilot model
  — 0.30 s reaction delay, 0.25 s decision refresh, altitude /
  airspeed perception quantization 0.25 m / 0.5 m/s, stepped
  body movement (0.02 m steps at 0.10 m/s). Ideal 276.2 /
  393.7 m, stage3 268.0 / 361.2 m; Monte Carlo custom mean
  229.9, p10 111.0, p5 98.1, stall exceedance 18/60 (sf-v5
  ideal-law reference: mean 252.1, p10 137.8, 7/60). Human
  limits cost about 90 m of the CG-only distance; slower body
  movement (0.05 m/s) recovers part of it (288.4 / 422.8 m
  ideal), faster movement loses more — guidance for the pilot
  is small, slow shifts, started early.
- `cg-human-tuned` (CG-only, human pilot, delay-retuned): the
  same pilot model with the inner gains scaled to 0.4, a 0.01 m
  position deadband and 0.05 m/s body movement. Ideal custom
  297.2 m — the low-gain, slow-shift form recovers about 21 m
  of the direct sf-v5 pilot model's PIO loss. Its flare still
  balloons (altitude bounce to about 2.6 m, pitch rate
  [-7.11, +5.18] deg/s beyond 240 m): raising the flare start
  altitude to 2.5-4.0 m (`--tune human-flare-start`) loses
  distance monotonically (284.3 to 273.3 m), and a time-based
  flare ramp (`--tune human-flare-ramp`, synthetic altitude
  descending by time after the trigger) gains distance only
  through a deep-stall float (314.7 m at an 8 s ramp with max
  alpha 13.6 deg, far beyond the 8.55 deg stall break; a
  stronger alpha guard does not recover it through the
  reaction delay and body-shift rate limit). Both are left as
  experiment overrides, off by default: at human perception
  and movement rates the altitude-based flare balloon is the
  honest reference, and its cost is part of the human limit.
  Reference only (defaults unchanged): raising the time-ramp
  floor (`--tune human-flare-floor`) stops the ramp at a
  higher target speed and avoids the stall — at an 8 s ramp,
  floor 1.45 m gives 345.4 m with max alpha 6.89 deg (contact
  7.86 m/s), floor 1.50 m gives 332.0 m / 5.30 deg, floor
  1.55 m gives 300.8 m / 5.96 deg. The 1.45 m form is a
  no-stall human-speed reference, not the default law.
- `combined-separated` (combined, fully separated roles): CG
  flies the sf-v5 trim/speed law; the elevator is only a
  high-pass pitch-rate damper (gain 0.6 rad per rad/s, 1.0 s
  corner) plus the alpha-proxy stall guard, with no steady trim
  to fight the CG channel or pay trim drag. Ideal 365.7 m,
  stage2 313.2 m (custom exit, current after the
  2026-12-12 external-review fixes; the pre-fix measurement
  was ideal 365.6 / 485.7 m, stage2 327.7 / 461.0 m,
  stage3 267.9 / 363.3 m, Monte Carlo custom mean 269.1,
  p10 126.9, p5 107.9, exceedance 3/60 — kept as history);
  current Monte Carlo custom mean 267.1, p10 148.3. Better than the frequency-split allocation
  under delay (stage2 303.8 m, MC mean 270.5 / p10 137.2) on
  stage2 distance, still behind elevator-only in the tail: the
  delayed CG channel is the weak element in every combined
  form.

Each run writes `sim-cg-only-custom.csv` under its `--out-dir`, including
`alpha_deg`, `drag_n` (total aerodynamic drag from the wrench
projection) and `induced_drag_n` / `profile_drag_n` (the static polar's
induced/profile split at the datum angle of attack, ground-effect
factor applied to the induced part only).

### Tail profile-drag sensitivity (elevator vs CG)

The physics tail proxy carries tail induced drag and the
main-wing lift change, but tail profile drag is constant
with deflection. The analyzer-side term
`delta_cd_tail = k * delta_e^2` (`--trim-drag-k`, stage-1
base, custom exit) prices the missing part: k = 0 / 0.6
(nominal) / 1.2 / 2.4 gives elevator-autopilot
351.4 / 351.0 / 350.6 / 349.8 m, elevator-only
373.8 / 373.3 / 372.8 / 371.8 m, and sf-v5 (CG-only)
369.1 m at every k. Even at four times the nominal
coefficient the elevator laws lose under 2 m and the
elevator-vs-CG ordering and gaps do not change materially;
the simplification is safe at the deflection ranges these
laws use.

## Layout

A division constrains only the data a controller may obtain and
the actuators it may move. The four axes — division, control
law, observation condition, scenario — are separate types and
meet only in `sim::RunSpec`, which receives the controller as a
`Box<dyn FlightController>` assembled by the factory.

- `../src/division.rs` — `Division` = `ActuatorMask`
  (allow_cg / allow_elevator / allow_rudder) + `ObservationSpec`
  (Ideal / RealisticSensors), and nothing else; no reference to
  any law.
- `../src/control/` — pure-Rust control layer (no physics-crate
  dependency; primitive types only, liftable into a `no_std`
  crate): `mod.rs` (the `FlightController` / `ControlLaw`
  traits, `Observation` = `Ideal(IdealState)` /
  `Sensors(SensorFrame)` — the frame has no sink-rate or alpha
  field — `ActuatorCommand` with optional channels,
  `NominalAircraftInfo`), `estimator/` (legacy complementary
  and vertical-fusion estimators, sampled-update wrapper),
  `laws/` (state-feedback revisions, legacy PI, cascade
  autopilot, human pilot model, separated combined, NoOp; no
  division-named folders).
- `../src/factory.rs` — the law catalogue (`--controller` names,
  home masks), controller presets (`ControllerOptions`:
  estimator, sample period, alpha-free, gain scale, flare
  override, guard release), `--tune` experiment overrides, and
  nominal-aircraft info assembly. The one place that knows
  which law flies.
- `../src/sim/` — the runner loop (`mod.rs`: plant, delay queue,
  mask enforcement — disallowed channels overwritten with fixed
  values unconditionally), `plant.rs` (drag record quantities),
  `actuator.rs` (servo limits, trim drag), `sensor.rs` (sensor
  error model), `environment.rs` (shear, gusts, RNG),
  `realworld.rs` (plant/actuator/sensor/environment presets and
  the error model — no controller parameters), `probe.rs`.
- `../src/aircraft/` — REWRITE aircraft reconstruction from the
  public API (`mod.rs`) and transcribed document values
  (`data.rs`, provenance noted in the file header). Airframe
  constants (contact altitude, stall break, pilot travel) live
  here and reach the control layer as `AirframeLimits` inside
  `NominalAircraftInfo`.
- `../src/analysis/` — measured-log loading, shared metric
  definitions, overlay chart rendering.
- `../src/main.rs` — CLI parsing and scenario dispatch.

CLI axes are orthogonal in `--custom-exit` mode:
`--division cg-only|elevator-only|combined|hands-off|auto`
(mask only; `auto` is the combined mask), `--controller <law>`
(any law under any mask), and `--sensors ideal|realistic`
(observation spec; `--realworld` presets remain for finer
control of plant conditions). Defaults fill only what is left
open: a division without a controller selects the established
law for that mask, a controller without a division flies its
home mask.

- `../results/` — generated outputs of the current comparison.

### Human CG + elevator pitch-rate damper (2026-12-12)

Three configurations, custom exit (8.0 m/s, 11.0 m, -5 deg,
headwind 2 m/s). A: cg-human-tuned, elevator neutral fixed
(CG-only mask). B: human CG + `delta_e = Kq * q`, Kq = 0.1 /
0.2 s. C: human CG + high-pass q (tau 1 s) + P, same gains.
The damper reads estimated q directly (no pilot delay) and
replaces the inner elevator demand. Servo backlash half-width
is 0.5 deg: from neutral the surface does not move until
|delta_e| exceeds it, i.e. |q| above 4.98 deg/s at Kq = 0.1
and 2.49 deg/s at Kq = 0.2. `--backlash-scale 0` is the
no-play comparison.

| config | ideal [m] | stage1 play / no-play [m] | stage2 play / no-play [m] | MC60 mean / p10 play [m] | MC60 mean / p10 no-play [m] | MC stall exceedance play / no-play |
|---|---:|---:|---:|---:|---:|---:|
| A human only | 296.7 | 296.7 / 296.7 | 248.9 / 248.9 | 239.7 / 115.8 | 239.7 / 115.8 | 5/60 / 5/60 |
| B Kq=0.1 | 278.8 | 297.0 / 276.1 | 248.9 / 278.6 | 241.0 / 116.8 | 247.2 / 123.5 | 4/60 / 2/60 |
| B Kq=0.2 | 285.3 | 259.0 / 289.3 | 277.8 / 287.2 | 246.3 / 120.3 | 247.8 / 122.5 | 2/60 / 4/60 |
| C Kq=0.1 hp1s | 267.9 | 296.7 / 225.7 | 248.9 / 265.8 | 240.4 / 116.8 | 236.1 / 117.8 | 6/60 / 6/60 |
| C Kq=0.2 hp1s | 239.7 | 251.5 / 274.4 | 248.1 / 234.7 | 243.1 / 120.4 | 226.0 / 118.8 | 6/60 / 10/60 |

MC60 is the training seed set, stage-3 draws; stall
exceedance Wilson 95% intervals are in the run output (e.g.
B Kq=0.2 play 2/60 = 3.3% [0.9%, 11.4%]).

Findings:

- At Kq = 0.1 the damper is mostly inside the backlash
  deadband: stage2 is bit-identical to A (q stays under
  3.9 deg/s, delta_e under 0.39 deg), and stage1 play
  (297.0 m) is better than no-play (276.1 m) precisely
  because the play disables a damper that hurts this law.
  Any real installation at this gain needs the play taken
  out or the gain raised past the deadband.
- B Kq = 0.2 is the only form that helps where it matters:
  stage2 248.9 -> 277.8 m with play (287.2 m no-play), MC60
  mean +6.6 m and p10 +4.5 m over A, stall exceedance
  5/60 -> 2/60. In ideal observation it still costs
  296.7 -> 285.3 m.
- The high-pass form (C) is worse than raw q at both gains
  in ideal, stage2 no-play and MC60 no-play, and raises
  stall exceedance. The 1 s high-pass phase at the
  oscillation frequency does not separate "intentional"
  from "oscillatory" pitch rate for this aircraft/law pair.
- Flare interference is real for the raw form: ideal
  max alpha falls 5.91 -> 4.70 deg (B Kq=0.2) and contact
  alpha 3.14 -> 2.62 deg, time below 2.5 m 12.8 -> 11.6 s —
  the damper opposes the intentional pull-up peaks even
  though its mean flare deflection is near zero. Cruise
  q RMS falls 1.31 -> 0.83 deg/s (ideal) and 1.45 -> 1.13
  (stage2), which is the benefit being bought. In stage2
  the same interference nets positive because A's flare
  collapses (contact alpha 1.05 deg, 6.2 s below 2.5 m)
  while B Kq=0.2 keeps 2.28 deg and 9.6 s.

### Elevator activity and high-frequency metrics (2026-12-13)

Distance alone rewards laws that buy metres with constant
fine surface motion. Every custom-exit run and Monte Carlo
run now also records elevator activity, computed on the
held surface incidence after the actuator model
(`src/analysis/elevator_activity.rs`):

- total travel `sum |delta[i+1] - delta[i]|` (deg);
- surface-rate RMS (deg/s), max |delta| (deg), and sign
  reversals of the surface increment;
- high-frequency RMS of pitch rate q and of elevator
  incidence above 0.5 Hz (one-pole high-pass; the phugoid
  band near 0.1 Hz is attenuated, chattering and
  noise-following pass). The requirement is that the
  control itself does not excite high-frequency oscillation
  while it damps the low-frequency band;
- composite `distance - k * total_travel` for
  k = 0.01 / 0.05 / 0.1 / 0.5 m/deg, as a sensitivity.

Custom exit, ideal / stage2 single runs (travel in deg,
q/elevator HF RMS in deg/s / deg):

| config | ideal dist / travel / qHF / elHF | stage2 dist / travel / qHF / elHF |
|---|---|---|
| hands-off | 294.2 / 0.0 / 0.195 / 0.000 | 294.2 / 0.0 / 0.195 / 0.000 |
| human only | 296.7 / 0.0 / 0.634 / 0.000 | 248.9 / 0.0 / 0.551 / 0.000 |
| damper B Kq=0.2 (old) | 285.3 / 6.6 / 0.353 / 0.070 | 277.8 / 1.0 / 0.517 / 0.031 |
| damper, step comp (pre-fix, archived) | 292.1 / 567.3 / 0.282 / 0.198 | 254.1 / 6.1 / 0.365 / 0.069 |
| damper, smooth comp + flare scale (fixed) | 282.3 / 8.1 / 0.367 / 0.089 | 276.1 / 2.5 / 0.427 / 0.062 |
| fixed + command slew 2 deg/s | 283.1 / 7.9 / 0.397 / 0.079 | 294.8 / 1.9 / 0.452 / 0.040 |
| smooth human tau0.5 + fixed | 271.1 / 7.6 / 0.338 / 0.094 | 275.9 / 3.2 / 0.452 / 0.061 |
| combined-separated | 365.7 / 9.3 / 0.150 / 0.100 | 313.2 / 51.4 / 1.097 / 0.402 |
| elevator-autopilot | 348.2 / 9.2 / 0.291 / 0.102 | 345.8 / 68.7 / 0.644 / 0.404 |

The pre-fix step compensation is the cautionary case: in
ideal observation it travelled 567 deg with 1070 sign
reversals (rate RMS 28.7 deg/s) — PWM-like dithering across
the linkage play — for 292.1 m. The smooth compensation
cut travel to 8.1 deg and elevator HF RMS from 0.198 to
0.089 deg. Note the stage2 single-seed ordering of laws
inverts against Monte Carlo means; single runs are not
used for selection below.

Monte Carlo 60 (stage-3 draws, training seeds; mean travel
and HF RMS over runs):

| config | mean / p10 [m] | stall | travel mean [deg] | qHF / elHF |
|---|---|---|---|---|
| human only | 239.7 / 115.8 | 5/60 | 0.3 | 0.870 / 0.024 |
| damper B Kq=0.2 (old) | 246.3 / 120.3 | 2/60 | 3.4 | 0.766 / 0.062 |
| fixed damper | 254.1 / 132.4 | 5/60 | 9.2 | 0.689 / 0.119 |
| fixed + slew 2 deg/s | 252.1 / 131.9 | 3/60 | 7.2 | 0.733 / 0.110 |
| fixed + slew 1.5 deg/s | 254.8 / 128.1 | 6/60 | 6.6 | 0.765 / 0.104 |
| fixed + slew 2, comp 0.25 deg | 253.4 / 126.8 | 6/60 | 4.7 | 0.765 / 0.081 |
| fixed + hold 0.1 s + slew 2 | 253.6 / 132.2 | 4/60 | 7.1 | 0.745 / 0.110 |
| smooth human + fixed | 247.5 / 120.2 | 3/60 | 7.5 | 0.579 / 0.104 |
| combined-separated | 267.1 / 148.3 | 2/60 | 73.6 | 1.432 / 0.586 |
| elevator-autopilot | 307.8 / 175.1 | 4/60 | 167.7 | 1.749 / 0.792 |

Command shaping variants (`--tune damper-cmd-*`, all
default off so established numbers are unchanged):
deadband and quantization *increased* travel and reversals
(step on/off at the threshold), minimum hold alone helped
single runs but raised ideal travel, and the slew limit
was the only shaping that reduced travel, rate RMS and
elevator HF RMS together. Validation seeds confirm the
ordering (fixed 253.5 / p10 170.2, slew 2: 257.6 / 171.8,
slew 2 + comp 0.25: 255.5 / 172.5, travel 4.7 deg); test
seeds: fixed 276.8 / 163.3, slew 2: 276.0 / 163.9,
slew 2 + comp 0.25: 272.2 / 162.8 with stall 4/60 and
travel 4.7 deg. The slew-limited damper is therefore
Pareto-equal in distance and strictly quieter; it remains
a tune variant until adopted as default.

Exponential-envelope (tolerance tube) mode
(`--tune damper-exp-lambda`, `--tune damper-exp-band-deg-s`):
the reference pitch rate is captured at each peak and
decays as `dq_ref/dt = -lambda q_ref`; the damper
intervenes only outside the tube, with command
`Kq * (q - q_ref)` beyond the band, so onset is continuous
and convergence toward the envelope is monotone without
overshoot. In single runs the best form (lambda 0.3,
Kq 0.5, band 0.2 deg/s) reached 287.5 m ideal at 5.5 deg
travel, but Monte Carlo collapsed (mean 160.0 m, stall
16/60; milder lambda 0.05-0.1 forms 200-201 m): peak
capture is fragile under gust/sensor variation, and
half-cycle-only intervention does not hold the phugoid
band under stage-3 draws. The mode is preserved as a
selectable variant, not adopted. All variants above remain
selectable by name/tune; none was deleted.

### Activity suppression follow-up (2026-12-13)

New tune axes, all default-off so established numbers are
unchanged: `ap-cmd-tau` (autopilot elevator-command low-pass),
`sep-slew-deg-s` / `sep-cmd-tau` (combined-separated command
shaping), `damper-exp-robust` / `damper-exp-hold-s` (robust
envelope peak capture). Monte Carlo 60, training seeds:

| config | mean / p10 [m] | stall | travel [deg] | qHF / elHF |
|---|---|---|---|---|
| autopilot base (slew 0.6 rad/s) | 307.8 / 175.1 | 4/60 | 167.7 | 1.749 / 0.792 |
| autopilot slew 0.15 rad/s | 313.7 / 182.2 | 4/60 | 56.8 | 0.932 / 0.364 |
| autopilot slew 0.1 rad/s | 311.5 / 174.1 | 3/60 | 37.8 | 0.882 / 0.319 |
| autopilot slew 0.05 rad/s | 295.2 / 153.1 | 0/60 | 23.5 | 0.847 / 0.277 |
| combined base | 267.1 / 148.3 | 2/60 | 73.6 | 1.432 / 0.586 |
| combined kq 0.45, hp-tau 0.5 | 256.3 / 140.9 | 3/60 | 49.0 | 1.759 / 0.425 |
| damper slew 2 (reference) | 252.1 / 131.9 | 3/60 | 7.2 | 0.733 / 0.110 |
| damper slew 2, flare-scale 0.5 | 255.6 / 131.7 | 5/60 | 7.5 | 0.736 / 0.112 |
| exp-envelope robust hold 0.05 | 206.3 / 108.3 | 13/60 | 14.9 | 0.879 / 0.185 |

The autopilot's 0.6 rad/s command slew was effectively no
limit; 0.1-0.15 rad/s is Pareto-better (mean and p10 held or
improved, travel cut by 66-77%, HF roughly halved). Validation
/ test seeds at slew 0.1: 319.7 / p10 212.9, travel 37.1 and
347.9 / 218.0, travel 41.8. Command low-pass on top of slew
did not help (travel and qHF rose). For combined-separated,
command slew/low-pass add phase lag to a channel whose value
is phase: stage2 distance fell 313.2 -> 284.6 m at slew
2 deg/s and qHF doubled; only gain/hp retune (kq 0.45,
hp-tau 0.5) cut travel (73.6 -> 49.0) at a mean cost of
about 11 m, validation 258.3 / 177.1, test 287.8 / 176.8.

Exponential envelope: robust capture (sustained exceedance
beyond band + 20% for hold time before recapture) improved
Monte Carlo mean 160.0 -> 206.3 m but stall exceedance
stayed 13/60 and ideal-observation travel rose sharply.
The collapse is structural: intervention begins only after
decay already lags the envelope, so under gust draws the
damper is absent during the excursion growth that sets up
the stall, and delayed recapture then commands late and
large. Not adopted; preserved as a selectable variant.

Damper sweep around slew 2: flare-scale 0.5 gave the best
training mean (255.6) at equal travel; validation
259.6 / 172.8, test 276.9 / 164.0, comparable to slew 2
alone (257.6 / 171.8, 276.0 / 163.9) with stall 3-5/60.
No Pareto improvement beyond noise; defaults unchanged.

### Slew variants, cruise-only human smoothing, energy outer loop (2026-12-13)

`elevator-autopilot-slew010` / `-slew015` are now named
variants (command slew 0.10 / 0.15 rad/s; base 0.6).
Custom-exit single runs (dist / travel / qHF / elHF):
stage1 slew010 351.0 / 4.7 / 0.231 / 0.070, slew015
351.0 / 5.0 / 0.245 / 0.073 (base 351.0 / 6.5);
stage2 347.6 / 17.2 / 0.403 / 0.159 and
347.7 / 27.7 / 0.440 / 0.186 (base 345.8 / 68.7);
stage3 317.0 / 23.5 and 316.7 / 31.8 (base 316.3 / 51.5).
Ryukai exit (7.6 m/s, 11.9 m): ideal 461.4 m for all;
stage2 base 455.2 / 68.3, slew010 459.0 / 16.4,
slew015 458.2 / 30.6. Monte Carlo 60 mean / p10 / stall /
travel / qHF / elHF — training: slew010 311.5 / 174.1 /
3 / 37.8 / 0.882 / 0.319, slew015 313.7 / 182.2 / 4 /
56.8 / 0.932 / 0.364; validation: 319.7 / 212.9 / 6 /
37.1 and 320.5 / 215.8 / 5 / 57.2; test: 347.9 / 218.0 /
7 / 41.8 and 348.1 / 217.6 / 8 / 58.9. Slew015 holds the
best mean/p10, slew010 the least activity; both dominate
the base on activity and HF at equal-or-better distance.

Cruise-only human smoothing (`human-command-tau` with
`human-command-release-alt`): the command lag fades to
zero through the 1 m band above the release altitude, so
the flare pull is not delayed. With the slew-2 damper,
training MC: tau 0.3 / release 3.0 m gives 252.0 /
p10 130.3 / stall 2 / travel 6.4 / qHF 0.674 / elHF
0.100 against 252.1 / 131.9 / 3 / 7.2 / 0.733 / 0.110
unsmoothed; validation 253.2 / 177.5 / 4 / 6.2. Stronger
smoothing trades tail for quiet (tau 0.5: 252.3 / 128.8 /
4 / 6.0; tau 1.0: 253.1 / 118.6 / 8 / 5.3). Cruise-only
release removes the earlier all-altitude smoothing loss
(247.5 mean) while keeping the HF reduction.

Energy-height outer loop (`elevator-energy`, slew 0.10
plus `ap-energy-k` on filtered He-rate error,
He = h + V^2/(2g)): single runs improve slightly with k
(ideal 348.2 -> 349.4 m at k 0.08, stage2 qHF
0.403 -> 0.368 at k 0.04), but Monte Carlo does not beat
slew010: k 0.04 training 312.2 / 172.9 / 2 / travel 45.5,
validation 320.8 / 210.4 / 7 / 44.9, test 344.1 / 216.7 /
8 / 49.0 — mean held, p10 and activity worse. Preserved
as a selectable variant, not adopted over slew010/015.

### Worst-case classification and flare redundancy (2026-12-13)

Monte Carlo worst cases (training, slew010/slew015) classify
as: (1) launch-gust excursion (run 45: 28.5 m at slew010,
rescued to 130 m at slew015 — command bandwidth, not flare);
(2) compound sensor/drag draws (run 49: altitude bias
+1.69 sigma, command delay +2.48 sigma, profile drag
+1.91 sigma, 123 m); (3) CG-offset / pitot-bias / wind
draws (runs 22, 9, 29, 40, 0 at 139-174 m). Worst-12 mean
z-scores differ most in accel bias (-0.72), stall-alpha
draw (+0.80), wind initial error (+0.38) and CG offset
(+0.34); altitude bias alone is not the dominant tail
driver. Stall-break exceedances (3/60 slew010, 4/60
slew015) occur mostly in long flights (280-402 m), not in
the distance tail.

Countermeasures on slew010 (training MC60 mean / p10 /
stall / travel / qHF / elHF; base 311.5 / 174.1 / 3 /
37.8 / 0.882 / 0.319): flare start 3.5 m gives
317.5 / 181.0 / 4 / 39.8 / 0.863 / 0.315, plus speed floor
8.6 m/s gives 317.9 / 181.0 / 2 / 41.0 / 0.882 / 0.321;
flare start 4.0 m 319.1 / 179.6 / 5; speed floor alone is
inert (311.6 / 174.6); flare speed 7.4 m/s trades distance
for stall (309.8 / 173.9 / 1); guard threshold 0.10 rad
reaches stall 0 at 303.6 / 168.3. New sink-anticipatory
flare lead (`ap-flare-lead-s`, default 0: schedule reads
`h - max(0, sink-0.2)*lead`) at lead 1 s gives
312.0 / 180.9 / 3 but travel 43.5 and qHF 1.002; lead
2-3 s gains mean (319.5-320.2) with stall 5-6, travel
50.7-56.1 and qHF 1.145-1.266 — the sink channel's noise
reaches the schedule. Lead is preserved as a tune variant,
not adopted: it buys tail with activity and HF, against
the activity objective.

Seed separation for flare35+vfloor86: validation
320.4 / 215.1 / 7 / 38.7 against base 319.7 / 212.9 / 6 /
37.1; test 348.9 / 217.9 / 9 / 42.0 against base
347.9 / 218.0 / 7 / 41.8. The training p10 gain does not
replicate and stall worsens; not adopted as default,
preserved as a tune recipe. Adding flare speed 7.4
restores stall (training 1, validation 5, test 7) at
316.1 / 174.3, 317.2 / 211.8, 346.9 / 217.9 — the
stall-leaning alternative. Slew015+flare35+vfloor86 has
the best test mean (355.1) but stall 11/60 and travel
59.9; rejected on stall/activity.

Cruise-only human smoothing grid (slew-2 damper, training):
tau 0.2-0.45 x release 2.5-3.5 m all sit at mean
251.9-255.0, p10 128.3-130.8, travel 5.9-6.6,
qHF 0.661-0.698 against unsmoothed 252.1 / 131.9 / 7.2 /
0.733. Tau 0.3 / release 3.0 (252.0 / 130.3 / stall 2 /
6.4 / 0.674 / 0.100) on validation 253.2 / 177.5 / 4 /
6.2 / 0.720 and test 274.7 / 164.3 / 6 / 6.4 / 0.688
against unsmoothed 257.6 / 171.8 / 6 / 6.9 / 0.773 and
276.0 / 163.9 / 6 / 7.0 / 0.741: p10 held or improved,
activity and HF down, mean -1 to -4 m. This is the
quiet-leaning human configuration; defaults unchanged.

### Exponential-decay inner loop, flare coordination, damper Pareto (2026-12-13)

Inner-loop exponential-decay reference tracking
(`ap-exp-lambda`, `ap-exp-ff`; default off): the elevator
demands the pitch rate that decays the attitude error as
e_dot = -lambda*e, continuously — no peak capture, so the
envelope variant's absent-intervention failure does not
apply. Lambda = 0.933 with ff 0 reproduces slew010 exactly
(stage2 347.6 m, travel 17.2 deg). Command-rate feedforward
ff 1 is rejected: pitch-command noise differentiates into
the elevator (travel 66-70 deg, qHF 1.8-2.1). At ff 0,
training MC60 (mean / p10 / stall / travel / qHF / elHF;
slew010 base 311.5 / 174.1 / 3 / 37.8 / 0.882 / 0.319):
lambda 0.5 gives 302.3 / 172.2 / 1 / 24.5 / 0.685 / 0.229,
lambda 0.6 gives 311.6 / 176.4 / 1 / 27.7 / 0.713 / 0.245,
lambda 0.7 gives 310.3 / 175.6 / 2 / 31.0 / 0.760 / 0.267,
lambda 0.8 gives 311.5 / 175.0 / 2 / 33.8 / 0.810 / 0.289.
Seed separation tempers lambda 0.6: validation
311.7 / 210.8 / 4 / 26.2 / 0.671 against base
319.7 / 212.9 / 6 / 37.1 / 0.839, test 341.2 / 220.5 / 10 /
28.5 / 0.661 against 347.9 / 218.0 / 7 / 41.8 / 0.848 —
travel and HF fall about 30% / 20% in every set and p10
holds, but mean falls 5-8 m and test stall rises. Lambda
0.7 is milder (validation 315.5 / 213.2 / 5, test
340.3 / 220.1 / 7). Preserved by name as
`elevator-autopilot-exp06`, the quiet variant; not the
default.

Flare guard/speed-floor coordination (`ap-flare-vfloor`,
`ap-flare-vfloor-gain`, `ap-guard-vcoord`; default off) is
inert at floors 7.6-8.0 m/s and costs mean at 8.4 m/s
(310.6): flare airspeed rarely falls below the floor, and
stall exceedances are gust-alpha events in long flights,
not slow-flight events. The effective stall lever remains
the guard threshold itself: 0.105 rad gives training
307.7 / 174.3 / 0, validation 316.2 / 214.1 / 1, test
342.9 / 218.1 / 6 against base stall 3 / 6 / 7, at about
4-5 m of mean. Combining exp06 with guard 0.105 restores
stall (2 / 6 validation/test) but mean falls further
(310.6 / 336.8). Flare speed 7.0 m/s raises training p10
to 182.1 with stall 4; with exp06, 311.9 / 177.3 / 2
training, stall 5 / 10 validation/test. No combination
dominates; guard 0.105 is the stall-leaning recipe.

Damper + cruise-only human smoothing Pareto (base: slew
2 deg/s, tau 0.3, release 3.0 m; training 252.0 / 130.3 /
2 / 6.4 / 0.674 / 0.100, stage2 287.5 m): no single-axis
move dominates. Kq 0.15 quiets stage2 (qHF 0.359) at
similar MC; tau 0.45 gives 252.1 / 129.0 / 4 / 6.0 /
0.662 training and validation 252.9 / 173.6 / 6, test
274.1 / 163.7 / 6 — quieter, p10 slightly down. Flare
scale 0.5 gives training 253.1 / 130.5 / 4, validation
257.5 / 177.5 / 5, test 274.7 / 164.0 / 6 — mean up,
stall up. The base configuration remains the balanced
quiet-leaning human setup; defaults unchanged.

### Lambda schedule, guard intermediates, current best set (2026-12-13)

Test-set stall classification for exp06 (10/60) against
slew010 (7/60), same draws: about half the exceedances are
shared gust/CG-offset events (deeper, max alpha mean
9.3 deg, shorter flights); the exp06-only exceedances are
marginal (max alpha 8.6-9.1 deg) in long flights
(286-436 m) with low stall-alpha / CLmax draws — the slow
inner loop lets a near-limit alpha drift over the break
late in the flare, rather than a gust event it fails to
catch. That points at flare-band authority, not cruise
gain.

Lambda scheduling (`ap-exp-lambda-flare`,
`ap-exp-lambda-slow`; default off): raising lambda only in
the flare band (smoothstep blend over the entry band)
halves test stall at flare lambda 0.93 (10 -> 5) and holds
mean/p10, but travel returns to slew010 levels
(28.5 -> 36.4 deg, qHF 0.661 -> 0.824): most of exp06's
activity saving was in the flare band itself. Flare lambda
0.75 is the intermediate: training 311.1 / 176.2 / 1 /
31.3, validation 313.7 / 210.3 / 3 / 29.8, test
339.1 / 221.0 / 7 / 32.1 / qHF 0.730 — stall back to the
slew010 level with travel still about 20% below it.
Speed-scheduled lambda (`ap-exp-lambda-slow`, stiffening
below 8.5 m/s) is inert on stall (test 10) at 0.2 and 0.4:
the marginal exceedances are alpha-margin events, not
slow-flight events.

Guard intermediates on exp06: 0.110 rad gives training
307.3 / 170.9 / 1, validation 312.0 / 211.1 / 3, test
339.5 / 220.5 / 6 / travel 28.8 — most of the 0.105 stall
benefit (test 6) without its test p10 loss (220.5 vs
204.5). Combining flare lambda 0.75-0.8 with guard 0.110
keeps test stall 6 and p10 221.0 at travel 32-34, but
training mean falls to 306.3; no combination dominates
exp06+g0.110 on quietness or flare-lambda-0.75 on mean.

Current best set (MC60 mean / p10 / stall / travel,
training / validation / test; defaults unchanged, all
preserved by name or tune recipe):

| variant | training | validation | test |
|---|---|---|---|
| slew015 (distance) | 313.7/182.2/4/56.8 | 320.5/215.8/-/— | 348.1/217.6/-/— |
| slew010 (balanced) | 311.5/174.1/3/37.8 | 319.7/212.9/6/37.1 | 347.9/218.0/7/41.8 |
| exp06 (quiet) | 311.6/176.4/1/27.7 | 311.7/210.8/4/26.2 | 341.2/220.5/10/28.5 |
| exp06+flareλ0.75 | 311.1/176.2/1/31.3 | 313.7/210.3/3/29.8 | 339.1/221.0/7/32.1 |
| exp06+g0.110 (stall-leaning quiet) | 307.3/170.9/1/27.6 | 312.0/211.1/3/27.5 | 339.5/220.5/6/28.8 |
| slew010+g0.105 (stall-leaning) | 307.7/174.3/0/— | 316.2/214.1/1/36.6 | 342.9/218.1/6/40.4 |
| human smooth+damper slew2 (human quiet) | 252.0/130.3/2/6.4 | 253.2/177.5/4/6.2 | 274.7/164.3/6/6.4 |

Named variants formalized (2026-12-13):
`elevator-autopilot-exp06-flare075` (flare lambda 0.75)
and `elevator-autopilot-exp06-g0110` (guard 0.110 rad);
defaults unchanged. Single-run confirmation, custom exit
(distance m / elevator travel deg):

| variant | ideal | stage1 | stage2 | stage3 | Ryukai ideal | Ryukai stage2 |
|---|---|---|---|---|---|---|
| slew010 | 348.2/6.2 | 351.0/4.7 | 347.6/17.2 | 317.0/23.5 | 461.4/4.7 | 459.0/16.4 |
| exp06 | 348.4/5.7 | 351.6/3.7 | 348.3/9.2 | 315.3/14.6 | 460.8/4.4 | 459.7/11.6 |
| exp06-flare075 | 348.6/5.7 | 351.5/3.7 | 347.3/10.7 | 316.1/18.8 | 461.0/4.4 | 458.4/15.1 |
| exp06-g0110 | 345.1/5.7 | 348.6/3.7 | 348.5/9.5 | 314.8/13.8 | 456.3/6.0 | 459.1/12.6 |

MC60 seed-separated values are in the best-set table
above; the named forms reproduce the tune recipes.

### Robustness extension (2026-12-13): existing-CLI axes, stress axes, unknown CG

Custom exit (8.0 m/s, 11.0 m, -5 deg, headwind 2 m/s),
stage3 MC60 training unless noted; mean / p10 / stall
exceedance / travel / qHF. Full tables:
`~/workspace/flight-graphs/robustness-stage1-20261213/`,
`robustness-stage2-20261213/`, `cg-sweep-20261213/`.

**Stage 1 (existing CLI, 5 laws).** The only collapse is
the low-speed nose-up exit (6.5 m/s, pitch +8 deg): stall
exceedance 60/60 for every law; slew010/015 mean
33.6/34.4 m, p10 16.2/15.0 m (bimodal), while CG-channel
laws partly recover (human+damper 197.1/86.5,
combined-separated 204.9/32.0, cg-human-tuned 153.5/26.1).
Headwind is monotone (no collapse; low headwind raises
human-law stall counts to 15-17/60). Backlash x3 costs
slew010 mean -10.8 / p10 -21.4 m; trim-drag k 2.4 is
inert. MC120 LHS validation: p10 equal or better, stall
rate 5.8-6.7%. Error sensitivity: autopilot losses are
small and monotone (largest profile drag +2 sigma, about
-10 m); human/combined rows are single-seed mode switches
and do not rank items.

**Stage 2 (stress axes, slew010 / human+damper /
combined-separated).** Mean distance never collapses;
collapse appears in p10, stall and activity.
combined-separated is the most fragile: command delay
200 ms mean -44.0, travel 328.5 deg, qHF 5.669 (collapse
already at 120 ms); pitot scale 0.9 mean -42.1; exit
randomization (speed sigma 1.0, pitch sigma 3.0) p10
-46.6, stall 16/60 for all three laws. slew010 holds
distance best but pitot scale 1.1 explodes stall
3 -> 21/60 while mean rises (a stall collapse that looks
like improvement in the mean), and exit randomization
costs p10 -41.9. Human+damper is delay-insensitive but
stall-fragile (sigma-scale 2.0: 19/60; aft CG -0.05 m:
19/60). Sigma-scale alone: mean unchanged, p10 down
(slew010 2.0: -29.9). Inert axes: pitch inertia +/-30%,
servo tau to 0.20 s, elevator limit 6 deg, altitude
dropout 0.3. Tail effectiveness (incidence-gain wiring):
distance holds 0.6-1.4, activity scales with gain
(slew010 travel 20.3 deg at 0.6 to 83.4 at 1.4).

**Unknown CG (`--cg-offset-m`, airframe COM offset;
composite shift is 47/104 of it; negative = aft).**
Deterministic stage2 sweep -15..+15 cm: hands-off
collapses aft (20.8 m at -15 cm) and forward (41.8 m at
+15 cm); cg-human-tuned survives aft by pilot travel
(178-312 m) and decays forward (110.9 m at +15 cm);
slew010 holds the whole range (327.3-349.4 m).
`elevator-autopilot-dob` (trim disturbance observer,
clamp 0.14 rad, rate 0.012, slew relaxation toward
0.35 rad/s as the estimate grows) flattens the map
further aft (342.5 m at -15 cm against slew010 339.5)
at a small forward cost (329.4 against 327.3 at +15 cm
deterministic; MC60 mean 298.3 against 283.6). MC60:
aft stall exceedance falls with the DOB (-15 cm:
19 -> 13/60; -10 cm: 10 -> 7/60), forward mean rises
(+15 cm: +14.7 m), travel rises (59.8/70.3 deg at the
extremes against 41.1/48.6). Nominal MC60 is unchanged
within noise (310.2/172.2/3 against 311.5/174.1/3).
For a record attempt with CG not known exactly, the DOB
variant is the distance-remaining choice; slew010 stays
the quiet balanced default.

### Verified-defect fixes (2026-12-13, control/evaluation side)

- **Guard intervention accounting.** `guard_intervention_s`
  counts only time the alpha guard floor actually pushed
  the elevator demand up (binding, reported by the law at
  the floor application). The threshold classification is
  recorded separately as `exceedance_both_s` /
  `exceedance_missed_s` / `exceedance_false_s`; labels in
  the custom-exit and Monte Carlo summaries follow.
  Example (Ryukai exit, elevator-autopilot): ideal
  intervention 1.75 s against exceedance-both 1.81 s;
  stage2 intervention 1.56 s against exceedance-both
  0.12 s (the floor mostly binds on false exceedance).
- **Damper zero gain.** Backlash compensation is not
  emitted at zero desired incidence (`f64::signum(0.0)`
  is 1.0, so a zero-gain damper formerly emitted the full
  play compensation as a standing deflection). kq = 0 is
  now a true control.
- **Exponential envelope re-excitation.** Inside the
  magnitude tube (`|q| <= |q_ref| + band`, decaying at
  least as fast as the reference, including through zero)
  the excess is zero; the signed excess there formerly
  commanded the rate back up toward the envelope.
- **Damper hold + slew.** The hold clock runs only while
  the issued command sits at the accepted target, so a
  slew transition cannot consume the hold: the final
  value dwells the full `cmd_hold_s` after arrival before
  a new value is accepted. With no hold configured the
  target tracks continuously (slew-only shaping
  unchanged).
- **Autopilot fixed-CG premise relaxed.** The observation
  carries `pilot_position_m` (ideal state and the sensor
  frame's rail-encoder channel; `None` keeps the built-in
  fixed position). The trim feedforward compensates
  against the observed position, so a measured CG offset
  is absorbed by the feedforward instead of presenting as
  a permanent trim error. At the nominal fixed position
  commands are identical.
- **Launch heading scenario input.** `--launch-heading-deg`
  (custom-exit; `RunSpec::launch_heading_rad` /
  `BuildSpec::launch_heading_rad`) sets the exit direction:
  exit velocity, headwind direction, shear gradient,
  projected distance, GNSS heading projection and the
  heading-hold target all follow it. Default 0 deg
  reproduces the established numbers exactly; a 90 deg
  stage2 autopilot run reproduces the 0 deg distance
  (455.3 m) with the projection along the new heading.

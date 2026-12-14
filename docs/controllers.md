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

### Quiet division stage 24 (2026-12-14): command slew on exp06-g0110

Custom exit, MC60, mean / p10 / stall / travel / qHF.
Current-code baseline exp06-g0110: training
310.4 / 176.0 / 1 / 28.6 / 0.741, validation
311.9 / 211.0 / 3 / 28.4 / 0.710, test
339.9 / 220.5 / 6 / 29.0 / 0.680.

Candidates on exp06-g0110 (training): energy-k 0.04
306.4 / 170.4 / 2 / 32.4 / 0.775 (rejected: louder);
lambda 0.55 308.6 / 174.8 / 1 / 27.2 / 0.725 (mild
trade); flare lambda 0.68 309.3 / 176.7 / 1 / 30.2 /
0.773 (rejected); ktheta 0.75 identical to baseline
(exp-decay inner loop overrides pitch gain); slew
0.06 303.4 / 172.1 / 1 / 18.7 / 0.636 (mean cost
7 m); **slew 0.08 309.5 / 176.0 / 1 / 23.6 / 0.692**.

Slew 0.08 seed separation: validation
312.0 / 210.4 / 5 / 22.7 / 0.669, test
337.9 / 221.1 / 6 / 24.1 / 0.651. Travel falls about
17-20% and qHF about 4-7% in every set at equal p10;
mean within 2 m; stall equal except validation
3 -> 5/60. Formalized by name as
`elevator-autopilot-exp06-g0110-slew008`, the quiet
variant; defaults unchanged, existing variants
preserved.

### Quiet division stage 26 (2026-12-15): chasing turb181

The quiet lineage kept its exp06 inner loop (lambda 0.6,
guard 0.110 rad, slew 0.08 rad/s) and transplanted only
outer-loop and protection traits from the turb lineage,
behind the same FDI wrapper as turb124 with
launch-heading capture. Custom exit (8.0 m/s, 11.0 m,
-5 deg, headwind 2 m/s), ideal / stage2 single runs:

| variant | ideal dist/travel | stage2 dist/travel | cruise airspeed std ideal/stage2 |
|---|---|---|---|
| exp06-g0110-slew008 (base) | 345.1 m / 5.5 deg | 349.1 m / 9.5 deg | 0.458 / 0.321 m/s |
| quiet1: cruise 8.7 + protection | 340.4 m / 6.2 deg | 348.4 m / 6.9 deg | 0.111 / 0.081 m/s |
| quiet5: quiet1 + MacCready/ksink/energy | 341.7 m / 6.2 deg | 338.8 m / 9.1 deg | 0.096 / 0.076 m/s |
| turb181 (rival) | 343.6 m / 10.4 deg | 348.2 m / 23.8 deg | — |

Mechanism: the exp06 default cruise 9.35 m/s leaves a
phugoid (cruise airspeed std 0.46 m/s ideal, the
altitude/airspeed oscillation visible in graphs despite
low elevator HF); cruise 8.7 m/s damps it (std
0.11 m/s) at about 5 m of ideal distance. The protection
transplant (excursion-relaxed slew 0.3, speed-floor gain
0.12, guard floor cap 0.03 rad, guard pitch floor
-0.14 rad, launch nose-down stiffening) recovers the
stage2 distance to 348.4 m, above turb181, at 29% of
its elevator travel; qHF 0.255 against 0.623 deg/s.
Cruise 8.5 damps further (std 0.047) but costs another
2 m; 8.9 reopens the phugoid (std 0.201). Energy,
MacCready, ksink, lambda 0.7, flare lambda 0.75 and
slew 0.10 additions on quiet1 all lower the stage2
distance and are preserved as quiet2/quiet3/quiet5
survival entrants, not adopted as the quiet headline.

MC60 stage3 training: quiet1 mean 313.1 m, p10
167.1 m, stall 5/60, travel 20.9 deg, qHF 0.541;
quiet5 311.3 / 166.2 / 2 / 29.7 / 0.638; turb181
314.3 / 166.1 / 9 (travel not recorded in stage 25);
base slew008 309.5 / 176.0 / 1 / 23.6.

Formalized by name as
`elevator-autopilot-exp06-g0110-slew008-cruise87`
(quiet1 recipe; named form reproduces the tune recipe
exactly in ideal and stage2 single runs). Defaults
unchanged, existing variants preserved.
### Distance division: cruise 8.5 variant (2026-12-14)

Custom exit (8.0 m/s, 11.0 m, -5 deg, headwind 2 m/s),
MC60 mean / p10 / stall exceedance / travel. Candidates on
slew015 (training): energy-k 0.04 + ktheta 0.75 (the
turb155 tune) 316.3 / 171.7 / 3 / 67.1; cruise speed
8.5 m/s 316.8 / 172.2 / 3 / 52.5; both combined
317.0 / 170.8 / 6 / 63.2; base slew015 re-measured
313.6 / 173.9 / 3 / 55.8. Cruise 8.5 was confirmed on
the held-out seed sets: validation 329.2 / 195.9 / 10 /
54.8 against base 320.0 / 215.6 / 7 / 57.3; test
351.6 / 201.9 / 11 / 53.5 against base 349.0 / 217.6 /
8 / 58.4. Mean rises on all three seed sets
(+3.2 / +9.2 / +2.6 m) and travel falls, but p10 falls
on validation/test and stall exceedance rises there:
a mean-leaning trade, not a dominance. Formalized as
the named variant `elevator-autopilot-slew015-cruise85`
(distance-division mean candidate); slew015 remains the
tail-safer distance form. The energy/ktheta additions
buy mean with travel and stall and are not adopted here.

### Distance division: turb-element transplant (2026-12-15)

The 250 m division (turb) elements were transplanted onto
the distance form one at a time and in combination.
Screening is custom exit (8.0 m/s, 11.0 m, -5 deg,
headwind 2 m/s), MC30 training, mean / p10 / stall
exceedance / travel; base cruise85 is
303.5 / 172.2 / 3 / 47.5. Single elements are mostly
inert: launch pack 303.4, vfloor gain 303.4, slew-relax
303.4, MacCready 304.0, ksink 304.1 (travel 55.7),
energy-k + ktheta 304.5 (travel 57.3), kq 0.35
304.4 (travel 35.8), guard pack (guard floor cap
0.03 rad + guard pitch floor -0.14 rad) 305.9 / 173.1 /
3 / 40.5. The full turb84 tune without the FDI wrapper
is 312.4 / 175.0 / 5 / 47.3 and the full turb170 tune
310.7 / 172.2 / 5 / 58.5: the gain is in the
combination, not in any single element. Guard pack +
kq is 311.6 / 172.8 / 4 / 32.3; adding ksink 0.24 +
MacCready 2.0 is 312.4 / 174.6 / 4 / 44.9 at cruise
8.5 and 316.9 / 176.7 / 4 / 48.2 at cruise 8.7
(cruise 8.9 falls back to 309.0 mean with p10 178.6;
guard+kq alone peaks at cruise 8.5). Setting ksink to
0 inside the full tune collapses the mean to 297.9
(travel 18.2): the sink term carries much of the
combination gain.

Confirmed at MC60 on all three seed sets against
cruise85 (training 316.8 / 172.2 / 3 / 52.5,
validation 329.2 / 195.9 / 10 / 54.8, test
351.6 / 201.9 / 11 / 53.5):

- `elevator-autopilot-slew015-guardkq-cruise87`
  (guard pack + kq 0.35 + ksink 0.24 + MacCready 2.0 +
  cruise 8.7): training 327.2 / 176.7 / 7 / 47.6,
  validation 340.9 / 215.9 / 10 / 51.3, test
  370.1 / 226.0 / 17 / 52.0. Mean +10.4 / +11.7 /
  +18.5 m and p10 up on every seed set; stall
  exceedance rises on training/test. The new
  distance-division mean form.
- `elevator-autopilot-slew015-guardkq-cruise85`
  (guard pack + kq 0.35 + cruise 8.5): training
  323.3 / 172.8 / 8 / 33.0, validation
  339.6 / 212.4 / 12 / 35.0, test
  368.4 / 220.1 / 18 / 35.9. Mean +6.5 / +10.4 /
  +16.8 m with travel about 15 deg below cruise85:
  the quieter transplant, preserved beside the
  cruise87 form. slew015 and cruise85 remain
  selectable; neither is replaced.
### Distance lineage vs turb181: cruise87-slew009 (2026-12-15)

The distance lineage was pushed to catch turb181 (stage
25) without adopting its FDI wrapper. Screening on the
custom exit (8.0 m/s, 11.0 m, -5 deg, headwind 2 m/s)
priced cruise speed, slew, energy-k, ktheta, ksink,
MacCready, vfloor, guard and flare smoothing on
slew015/cruise85. ksink and energy-k buy ideal distance
but cost stage2 travel; the winning axis is cruise speed
up plus command slew down. Formalized as
`elevator-autopilot-cruise87-slew009` (cruise 8.7 m/s,
slew 0.09 rad/s); all earlier variants are preserved.

Same-condition comparison (distance / travel / q HF):

| form | ideal | stage2 | MC60 training mean/p10/stall/travel |
|---|---|---|---|
| slew015 | 348.2 / 6.9 / 0.274 | 347.8 / 26.6 / 0.434 | 313.6 / 173.9 / 3 / 55.8 |
| cruise85 | 342.8 / 6.3 / 0.249 | 346.3 / 21.4 / 0.332 | 316.8 / 172.2 / 3 / 52.5 |
| turb181 (tune, no FDI) | 343.6 / 10.4 / 0.474 | 348.2 / 23.8 / 0.623 | 314.3 / 166.1 / 9 / - |
| cruise87-slew009 | 344.4 / 5.8 / 0.240 | 350.8 / 11.0 / 0.258 | 317.7 / 176.1 / 4 / 33.2 |

Validation MC60 for cruise87-slew009: mean 327.6 m,
stall 11/60, travel 34.4 deg, against cruise85
329.2 / 195.9 / 10 / 54.8. The mean edge over cruise85
does not reproduce on validation; the travel reduction
(-37%) and the stage2 distance/quiet lead over turb181
do. Survival-250 L90 remains turb181's ground: without
the FDI wrapper this lineage does not contest fault
axes. The contest is therefore split - distance/quiet
here, fault robustness in the turb lineage.
### Quiet division stage 25 (2026-12-15): turb transplants on slew008

Custom exit, MC60, mean / p10 / stall / travel / qHF.
Baseline slew008: training 309.5 / 176.0 / 1 / 23.6 /
0.692, validation 312.0 / 210.4 / 5 / 22.7 / 0.669,
test 337.9 / 221.1 / 6 / 24.1 / 0.651. Each turb170
element was transplanted singly (training): cruise
8.5 m/s 300.4 / 166.2 / 8 / 23.3 / 0.731 (rejected:
stall collapse under the slow exp inner loop);
MacCready k 2.0 310.4 / 176.6 / 1 / 24.2 / 0.699
(mild mean gain, louder); ksink 0.24 309.2 / 176.4 /
1 / 27.8 / 0.782 (rejected: louder); vfloor gain 0.12
309.3 / 176.1 / 1 / 23.9 / 0.700 (inert); guard-floor
cap 0.03 + pitch floor -0.14 310.3 / 171.9 / 1 /
21.7 / 0.596 (quieter, mean up); nosedown/launch
gains 307.9 / 171.9 / 1 / 21.9 / 0.605 (quieter,
mean down); kq 0.35 290.9 / 154.1 / 4 / 12.7 / 0.671
(rejected: the exp loop already sets the rate demand);
slew relax 0.3 308.5 / 171.9 / 1 / 25.9 / 0.707
(rejected: louder); DOB limit 0.14 292.5 / 154.8 /
4 / 28.1 / 0.871 (rejected). Energy-k and ktheta
were already priced at stage 24 (louder / inert).

Guard-cap tightening: soft (0.05 / -0.10) 307.9 /
171.9 / 1 / 22.2 / 0.612; hard (0.02 / -0.18) 311.6 /
171.9 / 1 / 21.2 / 0.586; harder (0.01 / -0.22)
312.6 / 172.0 / 2 / 21.2 / 0.581. Adding MacCready
to hard: 312.1 / 172.4 / 1 / 21.8 / 0.595 training,
but test p10 falls to 207.1 with stall 9, so
MacCready is not carried. Intermediate cap
(0.025 / -0.16): 311.2 / 171.9 / 1 / 21.5 / 0.590,
311.5 / 210.1 / 4 / 21.1 / 0.623, 342.7 / 221.1 /
8 / 23.6 / 0.628 — no advantage over hard.

Hard guard cap seed separation: validation 312.0 /
210.1 / 4 / 21.0 / 0.620, test 343.6 / 221.1 / 9 /
23.4 / 0.625. Mean is equal or higher in every set
and travel / qHF fall about 3-10% / 4-15% in every
set; the costs are training p10 -4.1 m and test
stall 6 -> 9/60. Formalized by name as
`elevator-autopilot-exp06-g0110-slew008-guard02`,
the quiet variant; slew008 and all earlier variants
preserved, defaults unchanged. Data:
`~/workspace/flight-graphs/quiet25-20261215/`.
### Stage 24: distance and quiet divisions re-evaluated (2026-12-14)

Custom exit (8.0 m/s, 11.0 m, -5 deg, headwind 2 m/s),
stage3 Monte Carlo 60; mean / p10 [m] / stall exceedance /
mean elevator travel [deg]. Baselines re-measured at
`93e948f` (after the verified-defect fixes, so they differ
from the README table, which predates them): distance
champion slew015 training 313.6 / 173.9 / 3 / 55.8
(documented 313.7 / 182.2 / 4 / 56.8), quiet exp06-g0110
training 310.4 / 176.0 / 1 / 28.6 (documented
307.3 / 170.9 / 1 / 27.6). All comparisons below are
against the re-measured baselines within the same seed set.

Distance candidates on slew015 (training):

| candidate | mean / p10 / stall / travel |
|---|---|
| slew015 (base) | 313.6 / 173.9 / 3 / 55.8 |
| slew 0.125 | 312.1 / 173.4 / 3 / 45.7 |
| slew 0.20 | 313.3 / 174.7 / 3 / 71.9 |
| exp lambda 0.8, ff 0 | 314.7 / 175.1 / 3 / 48.8 |
| exp lambda 0.7, ff 0 | 311.3 / 175.5 / 2 / 43.4 |
| flare start 3.25 m | 314.9 / 173.8 / 3 / 57.6 |
| flare speed 7.0 m/s | 317.1 / 182.3 / 5 / 57.0 |
| slew-relax max 0.30 | 316.1 / 173.5 / 3 / 58.3 |
| MacCready k 1.0 | 313.6 / 174.1 / 3 / 56.4 |
| guard 0.120 rad | 316.8 / 174.0 / 3 / 56.1 |
| exp lambda 0.8 + flare speed 7.0 | 314.7 / 175.2 / 3 / 49.2 |
| flare speed 7.0 + guard 0.110 | 314.0 / 182.2 / 4 / 56.5 |
| flare speed 7.0 + flare start 3.25 | 315.2 / 181.7 / 5 / 57.9 |

Per-run diffs against the base show the training mean
gains of flare speed 7.0, slew-relax and guard 0.120 are
dominated by one long-flight draw (run 19: 497.6 m base,
652-654 m under those candidates, +2.6 m of mean from a
single run). Flare speed 7.0 also gains broadly (9 runs
up > 0.5 m, 1 down; p10 +8.4 m), so it and the
exp-lambda-0.8 combination (Pareto on all four training
metrics) went to seed separation:

| variant | training | validation | test |
|---|---|---|---|
| slew015 | 313.6/173.9/3/55.8 | 320.0/215.6/7/57.3 | 349.0/217.6/8/58.4 |
| slew015 + flare speed 7.0 | 317.1/182.3/5/57.0 | 324.2/216.9/8/58.6 | 349.0/217.6/8/58.7 |
| slew015 + exp lambda 0.8 + flare speed 7.0 | 314.7/175.2/3/49.2 | 319.2/215.3/8/48.4 | 347.7/219.9/9/52.7 |

The flare-speed training p10 gain does not replicate
(+1.3 m validation, 0 test) and stall worsens in
training/validation (+2/+1) for a test mean gain of
zero; not adopted as the distance champion, preserved as
a tune recipe (`--tune ap-flare-speed=7.0` on slew015).
The exp-lambda combination is distance-neutral
(mean +1.1 / -0.8 / -1.3 m) with travel down 6-9 deg in
every set and stall +1 in validation/test: a balanced
recipe, not a distance update. **slew015 remains the
distance champion.**

Quiet candidates on exp06-g0110 (training; qHF is the
> 0.5 Hz pitch-rate RMS [deg/s]):

| candidate | mean / p10 / stall / travel / qHF |
|---|---|
| exp06-g0110 (base) | 310.4 / 176.0 / 1 / 28.6 / 0.741 |
| lambda 0.55 | 308.6 / 174.8 / 1 / 27.2 / 0.725 |
| lambda 0.65 | 310.0 / 175.8 / 1 / 29.7 / 0.757 |
| flare lambda 0.68 | 309.3 / 176.7 / 1 / 30.2 / 0.773 |
| slew 0.08 | 309.5 / 176.0 / 1 / 23.6 / 0.692 |
| guard 0.1125 | 310.5 / 176.4 / 1 / 27.9 / 0.732 |
| theta tau 0.35 s | 310.3 / 175.4 / 1 / 26.5 / 0.718 |
| kq 0.65 | 310.3 / 174.7 / 1 / 23.1 / 0.708 |
| flare speed 7.3 m/s | 308.7 / 175.9 / 1 / 27.9 / 0.735 |
| slew 0.08 + kq 0.65 | 308.7 / 174.9 / 1 / 19.7 / 0.663 |
| slew 0.08 + guard 0.1125 | 309.8 / 176.4 / 1 / 23.4 / 0.684 |
| kq 0.65 + guard 0.1125 | 311.0 / 174.9 / 1 / 23.2 / 0.699 |
| slew 0.08 + kq 0.65 + guard 0.1125 | 310.4 / 174.9 / 1 / 19.8 / 0.655 |

Seed separation for the two quiet finalists:

| variant | training | validation | test |
|---|---|---|---|
| exp06-g0110 | 310.4/176.0/1/28.6 | 311.9/211.0/3/28.4 | 339.9/220.5/6/29.0 |
| slew 0.08 + guard 0.1125 | 309.8/176.4/1/23.4 | 312.0/211.4/5/22.5 | 339.4/221.1/6/24.1 |
| slew 0.08 + kq 0.65 + guard 0.1125 | 310.4/174.9/1/19.8 | 310.8/209.8/4/19.0 | 337.4/207.0/8/20.0 |

The triple combination cuts travel 31% but test p10
falls 13.5 m and stall rises in validation/test
(+1/+2); it is an ultra-quiet trade, preserved as a tune
recipe, not the quiet champion. Slew 0.08 + guard 0.1125
holds mean (-0.6 / +0.1 / -0.5 m), improves p10 in all
three sets (+0.4 / +0.4 / +0.6 m) and cuts travel about
18% (qHF -7%) in every set, at a validation stall cost
of 5/60 against 3/60 (training/test equal; 12/180
against 10/180 overall). That is a quiet-division
update: formalized by name as
`elevator-autopilot-exp06-slew008-g01125` (exp lambda
0.6, ff 0, command slew 0.08 rad/s, guard 0.1125 rad).
exp06-g0110 and all other established variants are
preserved unchanged; defaults are unchanged.
### Human CG + damper: time-ramp flare frontier (2026-12-14)

The quiet human configuration (cruise-only smoothing
tau 0.3 s / release 3.0 m, damper command slew 2 deg/s)
was re-measured after the 2026-12-12 defect fixes, and
the time-based flare ramp (`human-flare-ramp` /
`human-flare-floor`, formerly a reference-only override
on `cg-human-tuned`) was priced on top of it. Custom
exit, stage-3 Monte Carlo; screening MC30 training,
confirmation MC60 on all three seed sets. Data:
`~/workspace/flight-graphs/cg-human-damper-20261214b/`.

Screening (MC30 training, mean / p10 / stall exceedance;
base 246.4 / 131.0 / 1): ramp 8 s to floor 1.45 m gains
mean +15.2 m and p10 +10.4 m but stall exceedance rises
to 7/30 — the slow float is bought past the stall break,
the same failure the floor was raised against on
`cg-human-tuned`. The frontier is the floor: 1.55-1.60 m
gives 257.4-257.8 / 141.4 / 3, floor 1.70 m gives
248.8 / 131.0 / 1. Alpha-guard scale x3-x5 trims one
exceedance at about 1 m of mean (guard scale alone,
without the ramp, is inert: bit-identical to base).
Human gain 0.3 / 0.5, body rate 0.04 / 0.07 m/s and
deadband 0.02 m do not dominate base (deadband 0.02 is
the quiet/stall-leaning point: 241.0 / 129.0 / 0, travel
5.3 deg, qHF 0.629 against base 5.7 / 0.684).

Confirmation (MC60, mean / p10 / stall / travel):

| config | training | validation | test |
|---|---|---|---|
| base (slew2 + smoothing) | 256.3/131.0/3/6.4 | 256.1/176.6/4/6.0 | 275.5/174.2/4/6.3 |
| ramp10 floor1.60 guardx3 | 264.4/131.0/3/6.5 | 256.3/167.5/6/6.1 | 279.3/174.2/4/6.4 |
| ramp8 floor1.60 guardx5 | 266.0/141.4/4/6.6 | 257.7/167.6/6/6.1 | 281.7/174.2/5/6.5 |

The ramp raises mean on every seed set (+0.2 to
+9.7 m) at equal activity and HF, but p10 does not
replicate outside training and total stall exceedance
rises (base 11/180, ramp10 13/180, ramp8-guard5
15/180). It is therefore formalized as the named
distance-leaning variant `cg-human-damper-ramp10`
(smoothing + slew 2 deg/s + ramp 10 s to floor 1.60 m
+ alpha-guard x3 preset; `--tune` overrides still
win), not as a default change: `cg-human-damper`
defaults and every earlier variant remain selectable
unchanged. Low floors (1.45-1.50 m) are rejected on
stall exceedance despite the largest mean gain.

### Human CG + damper chasing turb (`cg-human-damper-chase`, 2026-12-15)

The CG lineage was improved by transplanting turb
elements into `cg-human-damper-ramp10`, pricing each on
custom exit, stage3 Monte Carlo (screening MC30
training; base ramp10 255.4 / 131.0 / 1, mean / p10 /
stall exceedance). The largest single transplant is the
turb cruise schedule: `sf-cruise-speed=8.5` alone gives
271.9 / 164.1 but stall exceedance 9/30 — the slower
cruise flies at higher alpha and gusts cross the break.
Flare speed 7.5, human gain 0.25 and alpha-guard x10
each help; stronger damper gain (kq 0.35-0.5) hurts.
Damper assist terms were added (`damper-assist-*`,
default off, existing variants unchanged): speed and
sink assist are positive feedback through the delayed
human loop and are rejected (mean 218-244, stall
22/30); a guard-capped alpha assist (gain 0.5, cap
0.03 rad, pitch-floor fade, the turb3 guard transplant)
and a small attitude assist (gain 0.05) recover stall
margin (theta 0.1 alone: stall 0/30 at mean 268.0).
Vertical-fusion estimator (the autopilot preset) also
helps this lineage.

Adopted preset `cg-human-damper-chase`: ramp10 recipe
plus cruise 8.5, flare speed 7.5, human gain 0.25,
alpha-guard x10, assist alpha 0.5, assist theta 0.05,
vertical estimator; `--tune` overrides still win, and
the named variant reproduces the tune recipe exactly
(MC30 274.5 / 142.5 / 2, travel 7.1 deg, qHF 0.621).
Confirmation MC60 (mean / p10 / stall / travel):

| config | training | validation | test |
|---|---|---|---|
| ramp10 | 264.4/131.0/3/6.5 | 256.3/167.5/6/6.1 | 279.3/174.2/4/6.4 |
| chase | 287.6/142.5/8/7.5 | 286.2/173.3/10/7.2 | 311.3/192.7/8/7.0 |

Mean rises +23 to +32 m and p10 rises on every seed
set, at roughly equal elevator travel and qHF
(0.62-0.67 deg/s); stall exceedance rises (26/180
against 13/180) and remains the price. Against
turb181 (MC60 training mean 314.3, p10 166.1, stall
9/60, travel 23.8 deg) the CG lineage still trails by
about 27 m mean and 24 m p10, with one third of the
elevator travel: it has closed roughly half the gap
from ramp10, not caught up. Data:
`~/workspace/flight-graphs/cg-chase-20261215/`.
### Human CG + damper: turb-line transplants (2026-12-15)

Elements that carried the turb line (cruise-speed
settling, sink damping, damper gain, exponential-decay
target) were transplanted onto `cg-human-damper-ramp10`
and priced at custom exit, stage-3 Monte Carlo,
MC30 training (mean / p10 / stall exceedance / travel;
base ramp10 recipe 255.4 / 131.0 / 1 / 5.8). Data:
`~/workspace/flight-graphs/cg-turb-transplant-20261215/`.

Cruise speed is the live axis, as in turb84: 8.5 m/s
gives 271.9 / 164.1 / 9 / 7.6 and 9.0 m/s gives
265.5 / 143.6 / 4 / 6.8, while 9.5 m/s falls below
base (249.4 / 125.4 / 2). The mean and p10 gains are
bought with stall exceedance in the slow float;
raising the flare floor to 1.70 m at cruise 9.0
halves it (263.4 / 143.6 / 2 / 6.7), and alpha-guard
x6 is inert (266.3 / 143.5 / 4). Sink-damping scale
x2 / x0.5 (245.7 / 251.5), damper kq 0.35 (turb
ap-kq; 250.7, travel 8.0, qHF 0.666) and the
exponential-envelope damper lambda 0.6 (242.6,
travel 0.3, qHF 0.801) do not transfer.

Confirmation MC30: cruise90 + floor1.70 against base
is validation 263.6 / 198.6 / 2 against
256.5 / 187.0 / 1, test 302.2 / 165.1 / 4 against
287.8 / 165.1 / 2; training 263.4 / 143.6 / 2
against 255.4 / 131.0 / 1. Mean rises on all three
seed sets (+7 to +14 m), p10 rises or holds, stall
exceedance rises by 1-2 per 30. It is
formalized as `cg-human-damper-ramp10-cruise90`
(ramp10 preset + cruise 9.0 m/s + floor 1.70 m;
`--tune` overrides still win). Earlier variants are
unchanged.
## Scheduler pilot (`cg-human-damper-step`, 2026-12-15)

The pilot does not fly pitch by feedback at all. Following a
schedule only, the pilot holds the cruise trim CG position
fixed for the whole cruise and moves smoothly and
monotonically, at a slow body rate, to the flare position
once the perceived altitude falls below the flare trigger
(latched; ballooning back above the trigger does not reverse
the movement). The launch pull-up is the same monotone
movement from the exit trim position to the cruise position.
There is no CG feedback path, so the pilot cannot oscillate
the CG; oscillatory damping is the automatic elevator
damper's alone (quiet preset, command slew 2 deg/s).
Scheduled positions come from the nominal trim table at the
inner schedule's cruise and flare speeds; tune keys
`human-step-mode`, `human-step-cruise-offset`,
`human-step-flare-offset`, `human-flare-trigger`,
`human-rate` adjust them.

Screening (custom exit, stage3, MC30 training) against the
feedback reference (cruise smoothing tau 0.3 s / release
3.0 m, damper slew 2 deg/s: mean 246.4 m, p10 131.0 m,
stall exceedance 1/30, q HF RMS 0.684 deg/s):

- Bare step to the full flare trim at 0.05 m/s, trigger
  2.0 m: mean 262.0, p10 140.8, stall 14/30, qHF 0.635.
  The held flare trim balloons and stalls (single stage2
  flight: alpha peak 13.9 deg in the float, contact sink
  0.92 m/s); earlier triggers (2.5-4.0 m) raise p10 but
  stall exceedance reaches 24-26/30.
- Flare position forward of trim and slower monotone
  movement both help: offset +0.05 m gives stall 5/30;
  rate 0.01-0.02 m/s lowers qHF to 0.47-0.57.
- Cruise-position offsets of either sign degrade the mean
  by 26-34 m; the scheduled cruise trim is the right fixed
  point. Removing the damper costs stall margin (21/30).

Adopted preset: rate 0.015 m/s, trigger 2.5 m, flare offset
+0.03 m. Confirmation MC60, all seed sets (mean / p10 /
stall / elevator travel / qHF):

| seed set | step preset | feedback reference |
|---|---|---|
| training | 290.9 / 147.2 / 21 / 4.6 / 0.523 | 256.3 / 131.0 / 3 / 6.4 / - |
| validation | 281.4 / 184.2 / 20 / 4.0 / 0.514 | 256.1 / 176.6 / 4 / 6.0 / - |
| test | 316.7 / 180.3 / 14 / 4.1 / 0.500 | 275.5 / 174.2 / 4 / 6.3 / - |

The scheduler wins mean (+25 to +41 m), p10, elevator
travel and HF pitch rate on every seed set, and loses stall
margin decisively (55/180 against 11/180): with no feedback
the flare float cannot be corrected, so alpha exceedance in
the float is the price. It is a distance-and-quiet variant,
not a stall-safe replacement; `cg-human-damper` remains the
reference where stall margin decides. Data:
`~/workspace/flight-graphs/cg-step-20261215/`.
### Cross-division adaptation matrix (2026-12-15)

Each division's winning elements transplanted into the
other divisions, MC60 custom-exit stage3, mean / p10 /
stall exceedance / elevator travel / qHF. Training unless
noted; data `~/workspace/flight-graphs/cross-division-20261215/`.
Bases: distance slew015 313.6/173.9/3/55.8/0.919, quiet
exp06-g0110 310.4/176.0/1/28.6/0.741, CG cg-human-damper
smooth (tau 0.3, release 3.0, damper slew 2) 256.3/131.0/
3/6.4/0.688.

- **turb170 law package** (cruise 8.5, MacCready 2.0,
  ksink 0.24, energy-k 0.04, ktheta 0.75, kq 0.35, guard
  floors, nosedown launch gains; FDI wrapper excluded)
  into distance: 323.2/172.0/11/59.5/1.234 — mean +9.6 m
  bought with stall 3->11 and qHF up. Into quiet:
  306.2/165.9/14/11.8/0.483 — travel and qHF roughly
  halved, mean -4.2, stall 1->14. Decomposition: removing
  MacCready changes nothing (quiet 310.6/16 stall,
  distance 322.4/12); removing cruise 8.5 restores stall
  (quiet 293.7/4, travel 13.7) at mean -16.7. The slow
  cruise schedule is the active ingredient both ways: it
  quiets and stretches the flight, and the long slow
  flights cross the stall break. Not adopted as a package
  in either division; the cruise-speed axis itself is the
  transferable element (see CG below).
- **Quiet elements into distance:** exp lambda 0.6 +
  guard 0.110 on slew015 is destructive (296.0/156.8/1/
  105.0/2.419): the exponential-decay inner loop is not
  separable from its slew 0.10 pairing. Slew 0.08 alone:
  311.5/172.9/1/32.0/0.825 training, validation
  315.6/214.1/4/29.6 against base 320.0/215.6/7/57.3,
  test 338.5/219.7/5/32.6 against 349.0/217.6/8/58.4 —
  travel halved and stall down in every seed set, mean
  -2 to -10 m. A quiet-leaning distance trade, preserved
  as a tune recipe.
- **Distance bandwidth into quiet:** slew 0.15
  (307.1/171.8/1/37.8/0.812) and flare lambda 0.93
  (308.7/176.7/2/35.8/0.886) both cost mean and
  activity; the quiet division's authority limit is
  load-bearing, not slack.
- **Turb cruise schedule into CG:** `sf-cruise-speed`
  9.0 gives 269.0/143.1/6/7.1/0.675 training,
  261.6/175.8/9 validation, 297.6/177.9/9 test against
  base 256.3/131.0/3, 256.1/176.6/4, 275.5/174.2/4 —
  mean up in all seed sets (+12.7/+5.5/+22.1), p10 up
  training/test, stall roughly doubled. Cruise 8.5 is
  stronger and worse (283.5/164.1/18); 9.2 is milder
  (259.2/135.5/6). Alpha-guard scale 3 does not recover
  the stall count (cruise 9.0: 268.7/6; 8.5: 283.2/17):
  the exceedances are schedule-driven slow-flight alpha,
  not guard-authority events. Preserved as a tune recipe;
  adoption needs a stall-side countermeasure that works
  on the schedule itself.
- **CG human smoothing into autopilot:** command tau
  0.3 costs distance (307.4/168.9/1/39.6/1.192) and
  quiet (294.5/157.7/1/21.9/0.873) mean and raises qHF;
  the human channel's smoothing does not transfer to the
  elevator command path.

Summary: elements transfer as trades, not as free wins.
The cruise-speed schedule is the strongest cross-division
lever (distance mean, quiet activity, CG mean/p10) and
its cost is uniformly stall exceedance in long slow
flights; slew limiting transfers distance->quiet as
activity halving at small mean cost; inner-loop shape
(exp lambda) and command smoothing do not transfer
across their home pairings. Defaults unchanged; all
variants preserved as tune recipes above.
## Flare-vibration screening (2026-12-15, stage25 parallel)

Custom-exit, stage3 realistic, MC20 training, slew015 base with tune
overrides. Flare band is altitude < 4.5 m; metrics are mean distance,
p10, flare pitch-rate RMS, and flare elevator travel.

| candidate | mean [m] | p10 [m] | flare q RMS [deg/s] | flare elevator travel [deg] |
|---|---:|---:|---:|---:|
| base slew015 (ap-ksink 0.24) | 434.1 | 203.0 | 1.354 | 37.8 |
| ap-ksink=0.12 | 450.8 | 215.1 | 1.242 | 32.4 |
| ap-ksink=0.06 | 435.9 | 213.9 | 1.190 | 21.1 |

Halving the flare sink gain improves mean, p10, and both vibration
metrics in this screening; quartering it cuts flare elevator travel
by 44% at equal mean. Ideal-observation calm flight is already quiet
(flare q RMS 0.34 deg/s for turb170), so the vibration is a
realistic-sensor effect entering through the sink-estimate channel.
Screening only (MC20, one seed set); confirm on MC60 all seed sets
and the 250 m axes before adopting. Existing variants unchanged.

### Cross-division tournament (2026-12-15, integration)

Parallel branches were integrated preserving every
variant; stage numbers were made unique in
docs/survival-250.md (flare turb191-200 = stage 27,
band-limited detector turb210-216 = stage 28, quiet
chase quiet1-9 = stage 29, initial elevator / deck
run = stage 30). No candidate names collided.

Final comparison, same conditions for all: survival-250
all 44 axes (test seed, 10 candidates; training and
validation for the top six), custom-exit stage3 MC60
(training and test), and quiet metrics from a stage2
single run including 0.05-0.5 Hz band RMS of altitude,
airspeed and sink rate (the low-frequency phugoid the
HF metrics miss) plus flare-band travel and q RMS.
MC60 mean / p10 / stall, travel; stage2 distance /
travel / qHF / airspeed band RMS:

| candidate | MC training | MC test | stage2 |
|---|---|---|---|
| turb170 | 323.7/172.2/11, 60.8 | 367.8/218.3/15, 66.3 | 346.2/35.9/0.698/0.052 |
| turb181 | 314.3/166.1/9, 57.0 | 365.5/222.2/11, 67.7 | 348.2/23.8/0.623/0.063 |
| turb199 | 319.2/172.1/12, 30.4 | 355.0/218.8/17, 33.9 | 347.7/16.4/0.559/0.052 |
| turb212 | law = turb170 | law = turb170 | law = turb170 |
| quiet1-cruise87 | 313.1/167.1/5, 20.9 | 348.0/215.6/9, 22.3 | 348.4/6.9/0.255/0.051 |
| cruise87-slew009 | 317.7/176.1/4, 33.2 | 354.9/218.7/11, 35.7 | 350.8/11.0/0.258/0.014 |
| guardkq-cruise87 | 327.2/176.7/7, 47.6 | 370.1/226.0/17, 52.0 | 349.1/28.9/0.500/0.035 |
| guard02 | 311.6/171.9/1, 21.2 | 343.6/221.1/9, 23.4 | 349.4/7.5/0.275/0.196 |
| cg-chase | 287.6/142.5/8, 7.5 | 311.3/192.7/8, 7.0 | 308.4/1.2/0.344/0.039 |
| cg-step | 290.9/147.2/21, 4.6 | 316.7/180.3/14, 4.1 | 297.0/0.4/0.210/0.080 |

Division verdicts. Distance: guardkq-cruise87 wins
mean and p10 on both seed sets; the price is stall
exceedance (17/60 test) and travel. Quiet:
cruise87-slew009 wins the low-frequency band by a
factor of about four (airspeed band 0.014 m/s against
0.051-0.063 for turb/quiet1) at travel 11.0 deg;
quiet1 wins elevator travel (6.9 deg) and flare travel
(4.7 deg). guard02 exposes the metric gap: travel and
qHF are low but the airspeed band is 0.196 m/s, the
9.35 m/s cruise phugoid. CG: cg-chase wins its division
on distance; cg-step is quietest in travel but stall
exceedance 21/60 training rejects it as a headline.
250 m division: turb212 (see docs/survival-250.md
stage 31). Overall balanced candidate: turb212 for
robustness, with quiet1 as the quiet balanced rival;
no single candidate wins every division. Data:
`~/workspace/flight-graphs/tournament-20261215/` and
`tournament-20261215-final-comparison-v2.png`;
genealogy `controller-phylogeny-20261215e.md`.

### All-panel vibration: cruise87-slew009-flare (2026-12-15, stage 32)

The quiet metric covered elevator travel and q HF only;
the user required vibration reduction on every panel
(altitude, airspeed, pitch, alpha, sink, elevator).
Metric: band RMS 0.05-0.5 Hz and >0.5 Hz per channel
(altitude, airspeed, pitch, q, alpha, sink, elevator,
drag, energy height), t >= 5 s, ideal + stage2
custom-exit, composite = geometric mean ratio against
turb170. About 50 candidates were priced (turb199
flare package, slew tightening, cruise speed, ksink,
sink/theta/command tau, kq, ktheta, energy-k,
MacCready, and transplants onto cruise87-slew009 and
guardkq-cruise87). Findings: the turb199 flare package
(ksink 0.12, monotone flare, flare pitch tau 0.6 s)
cuts stage2 HF band RMS to about 0.06-0.10 of turb170
on every channel, at the price of LF sink/airspeed
band rising to about 1.2-1.3; keeping ksink 0.24 with
sink tau does not recover it (composite worse).
quiet1 is worst on LF altitude/airspeed/sink
(1.3-1.9 of turb170) despite low travel, confirming
the metric gap. Best composite forms: turb199+kq0.55
(0.520), cruise87-slew009+flare+kq0.45 (0.521),
guardkq+flare (0.532); turb199 alone 0.538,
cruise87-slew009 0.690, quiet1 0.817, turb170 1.000.

Named form `elevator-autopilot-cruise87-slew009-flare`
(cruise 8.7 m/s, slew 0.09 rad/s, ksink 0.12, monotone
flare, flare pitch tau 0.6 s, kq 0.45; tune overrides
apply) reproduces the recipe exactly: ideal 344.4 m /
travel 6.3 deg, stage2 350.8 m / travel 6.2 deg /
qHF 0.267 deg/s, against turb170 stage2 346.2 m /
35.8 deg and quiet1 348.4 m / 6.9 deg. MC30 stage3
training: mean 291.1 m, p10 175.5 m, stall exceedance
3/30, travel 16.6 deg, qHF 0.582 deg/s, against
turb199 305.1 / 172.1 / 7/30 / 28.3 deg / 0.735 and
guardkq+flare 292.7 / 166.0 / 3/30 / 17.6 deg. The
price against turb199 is MC mean; the gain is travel,
HF and stall margin. Existing controllers are
unchanged. Data: `~/workspace/flight-graphs/allpanel-20261215/`
(sweep.py, sweep1.json, mc-*.log,
allpanel-standard10-20261215b.png).

### Low-frequency damping: cruise87-slew009-flare05-kt08-kdv001 (2026-12-15, stage 33)

The user observed that the stage-32 form's vibration
had shifted to the low-frequency side. Quantified with
band RMS (LF 0.05-0.5 Hz, HF 0.5-5 Hz, linear detrend,
cruise window t >= 5 s and altitude > 3.5 m, flare
window altitude <= 3.5 m; 12 channels including pitch
angle, pitch rate and pitch acceleration): the main
scene is the stage2 flare, where HF fell to about
0.03-0.07 of turb170 while LF rose to a median 1.11 of
turb170 and 1.35 of cruise87-slew009 (pitch LF 2.37x,
sink LF 1.99x against cruise87-slew009), so the shift
is mostly the HF removal with a real LF increase on
top. Stage2 cruise LF also rose against
cruise87-slew009 (median 2.26x) but stayed below
turb170 (0.90x). Ablation attributes the cruise rise
mainly to the pitch-rate gain cut 0.75 -> 0.45 and the
flare rise to the flare package (ksink 0.12, monotone
schedule, flare pitch tau 0.6 s phase lag).

About 70 candidates were priced (kv, kdv, energy-k,
ksink/sink-tau, pitch-command tau, ktheta, kq, slew,
exp-lambda, MacCready, trim integral, cruise speed,
plus two new tune terms: `ap-kq-lf`/`ap-kq-lf-tau`,
extra damping on the low-passed pitch rate only, and
`ap-flare-monotone-leak`, a leak on the monotone flare
reference; both default off and reproduce the previous
behaviour exactly). Raising kv, energy-k, ksink or
exp-lambda did not damp the LF band; kdv and ktheta
did, at HF/travel cost, and kdv alone cost Monte Carlo
mean.

Named form
`elevator-autopilot-cruise87-slew009-flare05-kt08-kdv001`
(stage-32 form with pitch gain 0.80, speed-derivative
gain 0.01, flare pitch tau 0.5 s; tune overrides
apply). Stage2 band RMS against the stage-32 form,
geometric mean over 12 channels: cruise LF 0.59, flare
LF 0.69, HF 1.30 (still about a third of turb170);
ideal cruise LF 0.60, flare LF 0.96. Stage2 single
flight 349.3 m / travel 7.1 deg against 350.8 m /
6.2 deg. MC60 stage3 training: mean 310.0 m, p10
175.3 m, stall exceedance 6/60, travel 21.5 deg, qHF
0.687 deg/s, against the stage-32 form 309.6 / 175.4 /
5/60 / 18.0 / 0.631. The price is travel, HF and one
stall-exceedance run; distance and p10 are unchanged.
Survival spot check (10 runs/cell, training,
slow-launch / cg-aft / dryden-turbulence / sensor-noise
/ composite-chaos): L90 2/2/2/3/0, identical to the
stage-32 form and below turb212 (6/4/2/4/0) on
slow-launch and cg-aft; the LF change does not worsen
the weak axes, and does not fix them either. Both
forms are registered as survival entrants behind the
fdi2 wrapper. Existing controllers are unchanged.
Data: `~/workspace/flight-graphs/lowfreq-20261215/`
(sweep_lf.py, sweep_lf.json, analyze_lowfreq.py,
results.json, tables.md, mc*.log, survival-spot/,
lowfreq-standard12-compare-20261215a.png,
lowfreq-standard12-lf1-only-20261215a.png). The plot
standard form is now 12 panels (pitch angle and pitch
acceleration added).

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
cargo run --release -- --custom-exit --exit-speed 8.0 --exit-altitude 11.0 \
  --exit-pitch-deg -5 --headwind 2   # one CG-only flight, no measured data
                                        # extra configurations (below) and
                                        # the transient section in metrics.md
cargo test                              # end-to-end smoke tests (synthetic data)
```

The comparison aligns every series at platform exit (measured log
t = 3.7 s, identified from the ultrasonic altitude jump, the airspeed
integral and the onboard flight-phase transition) and writes:

- `results/flight-log-comparison-auto.png` — altitude and airspeed overlay,
  measured vs the two auto-controlled runs;
- `results/metrics.md` — the metrics table (definitions in `src/analysis/metrics.rs`);
- `results/sim-auto-best-glide.csv`, `results/sim-auto-trim.csv` —
  per-tick simulated series.

With `--hands-off` and/or `--cg-only` the run adds the configurations of
the follow-up below (`results/sim-hands-off-best-glide.csv`,
`results/sim-hands-off-trim.csv`, `results/sim-cg-only.csv`) and appends
a transient section — dip-and-recovery and phugoid-band oscillation for
every series, with a data-generated verdict — to `results/metrics.md`.
With both flags it also writes `results/ryukai-control-modes.png`: the
measured flight against the three best-glide configurations (auto,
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
`results/logfile-comparison.png`. The mode is generic: it reports
computed values and differences only, attaches no flight-specific
history, and generates no causal verdict — an output difference
under different pilot input, initial angular velocity, wind, sensor
response and possibly airframe does not identify a model error on
its own. The aligned measured CSV itself stays in the data cache,
per the data policy above; only the chart and the simulated series
are outputs. Its distance column is a cumulative track length;
displacement and projection are reported as n/a for such logs,
never substituted.

## The automatic controller

The simulated flights are flown by an external automatic controller
(`src/control/`) through the physics tick's external control mode,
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
  stage2 346.5 m, stage3 313.9 m (custom exit; the earlier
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
  (60 runs, stage-3 draws, robust retune above): custom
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
  to fight the CG channel or pay trim drag. Ideal 365.6 /
  485.7 m, stage2 327.7 / 461.0 m, stage3 267.9 / 363.3 m;
  Monte Carlo custom mean 269.1, p10 126.9, p5 107.9,
  exceedance 3/60. Better than the frequency-split allocation
  under delay (stage2 303.8 m, MC mean 270.5 / p10 137.2) on
  stage2 distance, still behind elevator-only in the tail: the
  delayed CG channel is the weak element in every combined
  form.

Each run writes `sim-cg-only-custom.csv` under its `--out-dir`, including
`alpha_deg`, `drag_n` (total aerodynamic drag from the wrench
projection) and `induced_drag_n` / `profile_drag_n` (the static polar's
induced/profile split at the datum angle of attack, ground-effect
factor applied to the induced part only).

### Human pilot guidance (CG-only, from cg-human-tuned)

Yardsticks at the custom exit, ideal observation: sf-v5
(ideal law, no human limits) 369.1 m, contact 7.45 m/s at
alpha 8.40 deg; cg-human (sf-v5 through the pilot model
unchanged) 276.2 m; cg-human-tuned 297.2 m. Guidance that
survives the 0.30 s reaction delay, 0.25 s decision refresh
and 0.25 m altitude perception step:

- Cruise: small, slow shifts, started early. The tuned
  form moves at 0.05 m/s with gains scaled to 0.4 and a
  0.01 m deadband; doubling the shift rate to 0.10 m/s
  loses about 23 m (274.6 m) to pilot-induced oscillation,
  and full gains lose about 5 m (292.1 m). Do not chase
  each perceived altitude step.
- Flare: do not pull to the stall. The altitude-based
  flare from 2.0 m balloons under human perception and
  contact happens fast (9.11 m/s, alpha 3.19 deg,
  297.2 m). A slow time-based pull that stops at a floor
  equivalent to 1.45 m — target speed held near 7.9 m/s,
  alpha about 6.9 deg, about 1.7 deg short of the stall
  break — reaches 345.4 m with no stall. Pulling through
  to the 1.32 m contact floor deep-stalls (alpha 13.6 deg).
  The reproducible procedure is a gradual pull over
  roughly 8 s from about 2 m, stopping well short of the
  stall, accepting the higher contact speed.
- The remaining gap to sf-v5 (about 24 m from the
  floor-stopped form) is the human limit itself: reaction
  delay and shift rate, not procedure.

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

### Real-world constraint layers (actuator / observation / estimator)

The divisions above fly on true state with zero delay.
`--realworld <preset>` selects the plant/actuator/sensor/
environment conditions and pairs them with the realistic-sensors
observation spec and the controller's estimator preset. The
estimator and the 50 Hz sampled update are controller internals
(`src/control/estimator/`), as are the alpha-free form, gain
scale, flare-speed override and guard-release switch
(`--rw-gain-scale`, `--rw-flare-speed`, `--rw-no-guard-release`
are controller-preset overrides despite the historical prefix);
none of them are plant conditions or division properties. Under
realistic sensors the controller receives a raw sensor frame
with no sink-rate or angle-of-attack field, so those quantities
exist only as its own estimates. The physics crate is unchanged.
Presets (custom-exit mode; `--rw-seed` sets the noise seed):

- `ideal` — pass-through observation, no actuator constraints.
  Reproduces the divisions exactly (elevator-only custom exit
  372.6 m), proving the layers are inert when off.
- `stage1` — actuator layer only, ideal observation: servo
  first-order lag (tau 0.06 s), rate limit 2.5 rad/s (the physics
  tick already slew-limits incidence at 1.0 rad/s, so this is not
  binding), angle limit, 0.5 deg linkage backlash, and elevator
  trim drag `delta_cd_tail = k_tail * delta_e^2` with
  `k_tail = 0.6` (the physics tail proxy already carries tail
  zero-lift and lift-induced drag; the missing part is profile
  growth with deflection, about 0.70 N at 0.1 rad in cruise).
  The drag is applied as a velocity impulse between ticks.
  Elevator-only: 373.3 m custom exit / 486.7 m Ryukai exit
  (ideal 372.6 / 489.9 m). Trim-drag sensitivity
  (`--trim-drag-k` 0 / 0.3 / 0.6 / 1.2): 373.8 / 373.6 / 373.3 /
  372.8 m custom exit — the servo lag costs nothing net (it lets
  the flare pull slightly deeper, contact alpha 8.56 deg), and
  trim drag costs about 0.5 m at the nominal coefficient.
  Combined: 367.5 / 487.3 m (ideal 368.9 / 490.6 m).
- `stage2` — stage 1 plus observation errors, estimator, 50 Hz
  controller sampling, 60 ms lumped command delay, and the
  alpha-free law: the guard terms use the proxy
  `alpha ~= theta - gamma` from estimated pitch, sink and
  airspeed, since alpha is not directly measurable. Sensors:
  IMU gyro bias 0.002 rad/s + vibration noise, attitude bias
  0.005 rad; pitot zero drift 0.15 m/s, noise 0.08 m/s, lag
  0.25 s; rangefinder altitude bias 0.05 m, noise 0.03 m (doubled
  below 2.5 m), spikes, 2% dropouts, slant error `h / cos(theta)`;
  headwind from GNSS with 0.3 s delay and 1 s estimate lag.
  Estimator (controller-internal, `--estimator`): the legacy
  complementary filter (gyro integration corrected to measured
  attitude, low-passed q/V, spike-gated complementary altitude
  with filtered-derivative sink) with 0.10 s forward prediction
  compensating the loop delay — without prediction the flare
  pitch loop oscillates under estimator lag. The alternative
  `vertical` estimator fuses the IMU vertical specific force
  (alpha-beta / steady-state Kalman form) so sink changes appear
  within a tick instead of after the differentiation lag; the
  rangefinder only bounds drift. With the allocated law it is
  slightly worse (custom stage2 339.7 m — the law was tuned
  around the lag); the cascade autopilot defaults to it.
  Elevator-only: 352.2 m custom / 466.7 m Ryukai exit, about
  21 m behind stage 1; contact alpha 6.51 / 6.97 deg (margin
  about 2.0 deg to the 8.55 deg stall break, against about
  0.0 deg at stage 1 — the loss is flare energy left unused,
  not stall). Combined: 303.8 / 422.3 m — the CG channel under
  estimator lag and delay loses far more than the elevator
  channel.
- `stage3` — stage 2 plus environment: wind shear (headwind
  weakening to 55% at the surface, linear in height) and
  Ornstein-Uhlenbeck gusts (horizontal sigma 0.4 m/s, vertical
  0.25 m/s). Deterministic seed 1: elevator-only 317.5 m custom
  / 375.5 m Ryukai exit (Ryukai exit is calm, so this is gust
  loss alone); combined 304.7 / 368.2 m.

One-at-a-time sensitivity (`--rw-only <channel>`, stage-1 base,
elevator-only, custom / Ryukai exit): altitude 350.8 / 469.6 m
(-22.5 / -17.1 m — the dominant channel, through the sink-rate
estimate feeding flare damping), IMU 366.3 / 491.7 m, wind
371.8 / 486.8 m, airspeed 374.9 / 492.5 m, delay+sampling
375.4 / 486.7 m, alpha-free law alone 373.3 / 486.7 m (identical
to stage 1 — the alpha proxy costs nothing). Single-seed noise
realizations move individual channels by a few metres; the
altitude dominance is the robust conclusion. The rangefinder and
its sink-rate estimation are where cost and filtering effort
belong.

Monte Carlo (`--monte-carlo N`, error draws around the inherited
base config — preset, `--rw-gain-scale`, `--rw-flare-speed`,
`--rw-no-guard-release`, `--trim-drag-k` and `--rw-seed` all carry
into the draws; without an explicit real-world option the base is
stage 3). The controller's trim table and fixed pilot position are
always built from the nominal design aircraft, while the plant
flies the drawn aircraft, so the draws price design /
manufacturing / measurement error against the design-exact
benchmark. Error items are truncated-normal (+/-3 sigma) unless
asymmetric: pilot mass sigma 1.75 kg, CG offset 0.0125 m, tail
rigging offset 0.4 deg (plant-side elevator incidence offset),
profile-drag scale mean 1.05 / sigma 5% (as-built drag degrades
asymmetrically; -1 sigma is the design aircraft), induced-drag
scale sigma 5%, lift scale sigma 3%, altitude bias sigma 0.075 m,
pitot bias 0.15 m/s, attitude bias 0.4 deg, gyro bias
0.0017 rad/s, initial wind error 0.25 m/s, and lognormal scales
for noise strength, command delay, backlash and gust strength,
plus shear fraction sigma 0.075. `--monte-carlo-lhs` samples the
same items by Latin hypercube. Elevator-only custom exit, 60
runs: mean 285.4 m, p50 285.3 m, p10 129.5 m, p5 107.7 m, min
79.0 m (LHS: mean 285.8 m, p10 165.5 m, p5 129.2 m, min
101.2 m). The previous uniform-draw summary (mean 290.2 m, p10
184.5 m, min 102.0 m) is superseded: the nominal-trim separation
and the wider, asymmetric error set deepen the lower tail. Max
alpha exceeds the stall break in 1 of 60 runs; the dominant
failure remains flare oscillation and early contact under gusts
plus estimator lag, not stall. As tuned, the law is not yet
robust enough for the real aircraft; the margin to determine is
flare damping under delay, not stall margin.

One-at-a-time error sensitivity (`--error-sensitivity`, each item
at +/-1/2 sigma alone against the design-exact benchmark,
elevator-only custom exit, benchmark 319.1 m): the largest worst
losses are profile drag (-41.7 m at +2 sigma), command delay
(-40.6 m), altitude bias (-38.7 m), lift scale (-36.6 m at
-2 sigma), CG offset (-33.6 m), tail rigging (-33.5 m) and pitot
bias (-33.4 m); shear, induced drag, gusts, mass, gyro bias,
noise, wind error, attitude bias and backlash are all under
4 m. Several items show a cliff (a ~35 m step between adjacent
sigma points): single-seed gust realization plus flare
oscillation onset, so the ranking of the cliff items is
seed-sensitive while their grouping at the top is the robust
conclusion. Manufacturing/calibration priority: profile drag
(surface finish), loop delay, rangefinder bias, lift/stall
margin, CG placement, tail rigging, pitot zero.

## Results (regenerated 2026-12-12, physics rev 296bff4a, distance-strategy controller)

Regeneration: `cargo run --release -- --hands-off --cg-only`, then
the `--log-file` command above for the log-file section. The table
below is copied from the regenerated `results/metrics.md`, which
also records provenance (analyzer commit, physics rev and
`PHYSICS_MODEL_VERSION`, measured-input hash, CLI args) and the
measured log's input accounting (valid/skipped rows, max gap).
Re-copy this table whenever `results/metrics.md` is regenerated;
do not edit either by hand.

Distance has three independent definitions and they must not be
mixed: **displacement** (straight-line, origin to end), **track
length** (cumulative path length, never smaller than displacement
for the same path) and **projected** (displacement along the
initial flight direction). The measured flight's GPS track length
is 468.85 m against a displacement of 428.05 m — a 40.80 m
definition difference (turning and GPS noise included, not yet
decomposed). Earlier comparisons set the measured track length
against simulated displacement; corrected to displacement on both
sides, the auto distance-strategy run exceeds the measured flight
by 55.24 m (+12.9%), not the ~2% the mixed definitions suggested.
On track length both sides the difference is 14.44 m (+3.1%).
Which definition a competition score uses must be settled before
either number is read as model accuracy.

| Metric | Measured (TORICA 25th, Ryukai) | Sim auto, distance strategy | Sim auto @ 10.60 m/s |
|---|---|---|---|
| Flight time | 54.43 s | 53.35 s | 29.52 s |
| Distance, displacement | 428.05 m | 483.29 m | 307.26 m |
| Distance, track length | 468.85 m | 483.29 m | 307.26 m |
| Distance, projected | 402.26 m | 483.29 m | 307.26 m |
| Exit altitude | 12.19 m | 11.90 m | 11.90 m |
| Transient altitude loss (first 8 s) | 5.76 m | 3.33 m | 4.84 m |
| Dip minimum at | 3.25 s | 8.00 s | 8.00 s |
| Recovery (+1.0 m above dip min) | 4.57 s | none | none |
| Steady speed 10–30 s | 9.85 m/s | 9.36 m/s | 10.63 m/s |
| Steady sink 10–30 s | 0.25 m/s | 0.23 m/s | 0.27 m/s |
| Float duration < 1.5 m | 11.10 s | 7.68 s | 0.77 s |
| Float sink | 0.07 m/s | 0.02 m/s | 0.22 m/s |

Reading of the results:

- **Distance is controller-limited in simulation; the measured
  comparison depends on the distance definition** (above). The
  distance strategy (cruise just above best glide, flare to
  near-stall speed in ground effect) reaches 483 m displacement
  auto / 491 m CG-only, against 389 m for the previous PI speed
  hold at 9.25 m/s. Most of the gain is the flare: decelerating in
  ground effect stretches the sub-1.5 m float to 7.7 s at
  0.02 m/s sink. The constant 10.60 m/s hold still shows the
  speed-choice cost (307 m).
- **Steady glide agrees with the measurement.** At matched speed the
  model's sink (0.23 m/s at 9.36 m/s) sits within 0.02 m/s of the measured
  0.25 m/s at 9.85 m/s.
- **No dip-and-recovery event in the controlled runs.** The measured
  flight dips 5.76 m and recovers; the controlled flights descend
  monotonically into the glide (their "minimum" is the window end,
  and the recovery gain by 7.3 s is 0.00 m under the corrected
  definition). The distance-optimal law accelerates smoothly and
  does not reproduce the measured transient shape; the follow-up
  below separates that from the bare model's behaviour.
- **The float gap was largely a control gap.** With a flare the model's
  float sink (0.02 m/s) is below the measured 0.07 m/s; the remaining
  duration difference (7.7 s against 11.1 s) sits in the altitude
  reference (composite CG against onboard estimate) and the narrow
  sub-1.5 m band above the 1.32 m contact altitude.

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
| CG-only, distance strategy | 3.36 m at 8.00 s (window end) | none | below threshold |

- **The dip-and-recovery is controller suppression.** The event appears
  only without active pitch control (hands-off at the 10.60 m/s fixing).
  Both active laws — elevator attitude hold and the CG state-feedback
  law — iron the transient out; the previous PI CG law, whose phase lag
  excited the phugoid, accidentally reproduced the measured shape
  (minimum at 3.61 s, recovery at 5.19 s) at the cost of a 0.66 m/s
  oscillation and 99 m of distance.
- **The bare model does oscillate, but not with the measured phugoid.**
  Uncontrolled, the model's airspeed oscillation has a period of 10.9 s
  and amplitude up to 0.55 m/s, against the measured 4.5–4.9 s and
  0.18 m/s (same detector). Either active law damps it below the detector threshold (reported as below threshold, not as zero amplitude).
  Matching the measured phugoid's period and size remains a model
  question, separate from the controller.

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

A division constrains only the data a controller may obtain and
the actuators it may move. The four axes — division, control
law, observation condition, scenario — are separate types and
meet only in `sim::RunSpec`, which receives the controller as a
`Box<dyn FlightController>` assembled by the factory.

- `src/division.rs` — `Division` = `ActuatorMask`
  (allow_cg / allow_elevator / allow_rudder) + `ObservationSpec`
  (Ideal / RealisticSensors), and nothing else; no reference to
  any law.
- `src/control/` — pure-Rust control layer (no physics-crate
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
- `src/factory.rs` — the law catalogue (`--controller` names,
  home masks), controller presets (`ControllerOptions`:
  estimator, sample period, alpha-free, gain scale, flare
  override, guard release), `--tune` experiment overrides, and
  nominal-aircraft info assembly. The one place that knows
  which law flies.
- `src/sim/` — the runner loop (`mod.rs`: plant, delay queue,
  mask enforcement — disallowed channels overwritten with fixed
  values unconditionally), `plant.rs` (drag record quantities),
  `actuator.rs` (servo limits, trim drag), `sensor.rs` (sensor
  error model), `environment.rs` (shear, gusts, RNG),
  `realworld.rs` (plant/actuator/sensor/environment presets and
  the error model — no controller parameters), `probe.rs`.
- `src/aircraft/` — REWRITE aircraft reconstruction from the
  public API (`mod.rs`) and transcribed document values
  (`data.rs`, provenance noted in the file header). Airframe
  constants (contact altitude, stall break, pilot travel) live
  here and reach the control layer as `AirframeLimits` inside
  `NominalAircraftInfo`.
- `src/analysis/` — measured-log loading, shared metric
  definitions, overlay chart rendering.
- `src/main.rs` — CLI parsing and scenario dispatch.

CLI axes are orthogonal in `--custom-exit` mode:
`--division cg-only|elevator-only|combined|hands-off|auto`
(mask only; `auto` is the combined mask), `--controller <law>`
(any law under any mask), and `--sensors ideal|realistic`
(observation spec; `--realworld` presets remain for finer
control of plant conditions). Defaults fill only what is left
open: a division without a controller selects the established
law for that mask, a controller without a division flies its
home mask.

- `results/` — generated outputs of the current comparison.

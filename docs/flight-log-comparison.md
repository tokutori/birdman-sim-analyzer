# 実測ログ比較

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

- `../results/flight-log-comparison-auto.png` — altitude and airspeed overlay,
  measured vs the two auto-controlled runs;
- `../results/metrics.md` — the metrics table (definitions in `../src/analysis/metrics.rs`);
- `../results/sim-auto-best-glide.csv`, `../results/sim-auto-trim.csv` —
  per-tick simulated series.

With `--hands-off` and/or `--cg-only` the run adds the configurations of
the follow-up below (`../results/sim-hands-off-best-glide.csv`,
`../results/sim-hands-off-trim.csv`, `../results/sim-cg-only.csv`) and appends
a transient section — dip-and-recovery and phugoid-band oscillation for
every series, ending with a factual summary generated from the computed
values (no causal verdict is generated) — to `../results/metrics.md`.
The transient and log-file tables report two oscillation estimators
side by side on the same 5–30 s airspeed window: the extrema-based
phugoid detector (period, amplitude) and a damped-oscillation fit
`V(t) = V0 + a*tau + A exp(-lambda tau) cos(omega tau + phi)`
(`../src/analysis/damped_oscillation.rs`), which additionally
estimates the decay rate `lambda`. The fit uses the detector's
noise floor (amplitude below 0.04 m/s is "below threshold"); on a
settling transient it can report a strongly damped fit where the
detector reports below threshold, and that disagreement is left
visible rather than reconciled.
With both flags it also writes `../results/ryukai-control-modes.png`: the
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
writes the simulated series (`../results/sim-cg-only-logfile.csv`,
`../results/sim-cg-only-logfile-alt.csv`), merges its section into
`../results/metrics.md` (marked block, replaced on re-runs) and writes
`../results/logfile-comparison.png`. The mode is generic: it reports
computed values and differences only, attaches no flight-specific
history, and generates no causal verdict — an output difference
under different pilot input, initial angular velocity, wind, sensor
response and possibly airframe does not identify a model error on
its own. The aligned measured CSV itself stays in the data cache,
per the data policy above; only the chart and the simulated series
are outputs. Its distance column is a cumulative track length;
displacement and projection are reported as n/a for such logs,
never substituted.

## Results (regenerated 2026-12-12, physics rev 850f9a16, distance-strategy controller)

Regeneration: `cargo run --release -- --hands-off --cg-only`, then
the `--log-file` command above for the log-file section. The table
below is copied from the regenerated `../results/metrics.md`, which
also records provenance (analyzer commit, physics rev and
`PHYSICS_MODEL_VERSION`, measured-input hash, CLI args) and the
measured log's input accounting (valid/skipped rows, max gap).
Re-copy this table whenever `../results/metrics.md` is regenerated;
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
from the same exit state answer it (full table in `../results/metrics.md`):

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
  question, separate from the controller. Derivative
  mis-identification does not explain it: no single stability
  derivative, no physically correlated group, and no combination
  inside a factor-two box reaches the measured period
  ([derivative-sensitivity.md](derivative-sensitivity.md)).

### External review (2026-12-14): energy height, pitch sign, ground effect

An external review of the comparison was verified against the log
(`2025FlightLog.csv`, 1,043 samples) and the claims below hold.

- **Sink alone misreads the float.** The late segment decelerates
  while holding altitude, spending kinetic energy. Energy height
  H = h + V^2/(2g) separates drag loss from speed-height exchange:
  over 42-55 s (log time) the measured sink is 0.089 m/s but the
  H decay is 0.187 m/s, against a cruise H decay of 0.225 m/s
  (11-30 s). The float-to-cruise ratio is 34% by sink alone and
  71% by energy height. The comparator now reports steady and
  float energy-height decay beside sink (`src/analysis/metrics.rs`);
  read the float through the energy decay, not the sink.
- **`bno_pitch` sign is inverted relative to `data_air_bno_pitch`.**
  Their correlation is -0.984, and the flight-path-angle
  correlation flips sign between them (smoothing-dependent
  magnitude, stable sign). Do not read `bno_pitch` positive as
  nose-up. This comparator does not consume either pitch channel;
  any future use must fix the frame first.
- **The headwind estimate (~1.06 m/s) is withheld.** The wind
  estimate depends on the attitude coordinate transform that the
  sign problem touches, so the value is not used as evidence until
  the sensor frames are settled.
- **Ground-effect strengthening is retracted as a conclusion.**
  With the energy accounting above, most of the late-flight
  altitude holding is deceleration, and the altitude references
  still differ between series (onboard estimate, where `true_alt`
  and `urm_alt` coincide after 20 s, against composite CG with a
  1.32 m contact altitude). There is currently no basis for
  changing the ground-effect coefficient; comparison method and
  altitude-reference settlement come first.

# 実機制約モデル

### Real-world constraint layers (actuator / observation / estimator)

> 数値の履歴について: 本節前段（External-review fixes 節より前）の
> 数値は 2026-12-12 の外部レビュー修正（センサ取付位置、フレア
> 状態機械、鉛直風推定等）より前の測定であり、履歴として残す。
> 現行の代表値は README の表と External-review fixes 節が正である。
> 例えば combined-separated stage2 は前段の 327.7 m ではなく
> 現行 313.2 m、elevator-autopilot の MC60 は平均 307.8 m・
> p10 175.1 m・失速超過 4/60 である。

The divisions above fly on true state with zero delay.
`--realworld <preset>` selects the plant/actuator/sensor/
environment conditions and pairs them with the realistic-sensors
observation spec and the controller's estimator preset. The
estimator and the 50 Hz sampled update are controller internals
(`../src/control/estimator/`), as are the alpha-free form, gain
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

### External-review fixes (2026-12-12)

Seven review findings were fixed in stages; existing control
laws are preserved (no retune), and every representative
number that moved is recorded with its reason in the commit
messages. Physics is unchanged.

1. **Single-channel sensitivity (`--rw-only`)** priced sensor
   channels against ideal observation at 100 Hz with direct
   alpha — and, through a wiring defect (`alpha_free` false
   while alpha was `None`), with no alpha guard at all. The
   observation spec and alpha source are now one validated
   type (`ObservationPlan`): realistic sensors with direct
   alpha is unrepresentable, and the estimator always supplies
   `alpha_hat`. Channels are priced against a fixed nominal
   base (stage-1 plant, zero-error realistic sensors, 50 Hz,
   the law's estimator, estimated alpha); alpha-free is priced
   against alpha-direct at the same sampled update.
   Elevator-only custom exit: nominal base 373.5 m, altitude
   alone 350.9 m (**-22.6 m attribution**), delay 356.8 m
   (-16.7 m), IMU (now including the accelerometer) 366.5 m
   (-7.0 m), airspeed 373.8 m, wind 373.0 m, alpha-free
   identical to alpha-direct (372.7 m). The altitude channel
   remains dominant; delay is second once the estimator is
   held fixed.
2. **Flare entry sink** was a single sample latched forever
   (zero if entry happened while climbing). A shared
   Cruise/FlareEntry/Flare/Contact state machine now captures
   the representative sink over the preceding cruise interval,
   never latches zero, and recaptures on re-entry.
   Combined-separated stage2 moved 327.7 -> 313.2 m (its CG
   flare leaned on a high single-sample entry estimate);
   elevator-only stage2 352.2 -> 352.0 m at that stage.
3. **Sensor installation points** are fixed airframe points
   (`SensorInstallation`): pitot nose boom [1.40, 0, 0.85],
   IMU main beam [0.10, 0, 0.70], rangefinder underside
   [0.30, 0, 1.28], GNSS [-0.30, 0, 0.55] m FRD from datum.
   The pitot reads airspeed at its point (wind sampled at
   that height), not at the moving composite CG; the IMU
   specific force includes tangential and centripetal
   mounting terms; the rangefinder measures slant range from
   its point and is referred to the datum with known geometry
   and measured pitch; headwind input is pitot airspeed minus
   GNSS-antenna ground velocity north. The estimator
   compensates the known pitot rotational component and IMU
   mounting terms — without pitot compensation, flare pitch
   oscillation feeds the airspeed derivative and
   elevator-only stage2 falls to about 320 m.
4. **Alpha estimation error** `e_alpha = alpha_true -
   alpha_hat` is recorded per sample and aggregated (mean /
   rms / max, guard intervention / missed / false time);
   true alpha is accessed only by that evaluation record.
   The estimator estimates vertical wind from the cruise
   residual against trim-alpha-predicted air sink (3 s,
   frozen in the flare) and corrects the flight-path angle.
   Stage2 mean e_alpha: autopilot -0.331 -> +0.062 deg,
   elevator-only -0.315 -> -0.013 deg; rms about 0.9-1.0 deg
   stage2, 1.4-1.5 deg stage3.
5. **Linearization** (`--linearize [--target-speed V]`):
   CL_alpha/Cm_alpha/CD_alpha by central differentiation of
   the static polar; CL_q/Cm_q/Cm_alpha_dot/Cm_delta_e from
   tail strip relations with assumptions printed. At
   9.25 m/s: CL_alpha +6.136, Cm_alpha -0.765, CL_q +2.271,
   Cm_q -8.071, Cm_alpha_dot -0.960, Cm_delta_e -1.135 /rad.
   Short period 2.29 s (damping 0.905); phugoid 9.58 s and
   damped (lambda -0.104 +/- 0.656i, damping ratio 0.157),
   consistent with the hands-off simulation's 10.9 s
   oscillation and far from the measured 4.5 s. (An earlier
   assembly omitted the gravity terms in the alpha column —
   d(-g sin gamma)/d alpha = +g cos gamma and
   d(g cos gamma / V)/d alpha = +g sin gamma / V with
   gamma = theta - alpha — and reported the phugoid as
   9.64 s and slightly unstable; that instability was an
   artifact of the missing terms.) The identification sensitivity
   of that phugoid period to the six derivatives is in
   [derivative-sensitivity.md](derivative-sensitivity.md)
   (`--derivative-sensitivity`): realistic derivative error cannot
   explain the measured 4.5 s.
6. **Seed sets**: `--seed-set training|validation|test`
   (bases 1000 / 100000 / 200000, disjoint). Tuning used
   training; test is reserved for final representative
   evaluation. Stall exceedance prints a Wilson 95% interval.
7. **Miscellaneous**: wind field updates before sample /
   observation / advance of a tick (same field for all
   three); accelerometer bias is nominal-zero in
   `nominal_errors` and a Monte Carlo item (sigma
   0.03 m/s2); noise scale covers accelerometer noise;
   additional tail drag is Strang-split around the tick with
   its tail-station pitch moment and included in recorded
   total drag; stall alpha (sigma 0.5 deg) and CLmax (sigma
   3%) are separate Monte Carlo parameters, exceedance
   judged against each draw's own stall break.

### Stress axes (`--stress key=value`, 2026-12-13)

The 19 Monte Carlo error items leave several plant axes fixed
that a tail-dependent law leans on. `--stress` adds
deterministic degradation on top of the draws (single runs
included); every default is neutral, so representative
numbers are unchanged without it. Plant: `tail-effectiveness`
(0.1..=1.4, scales the applied elevator incidence deviation
plant-side — the Cm_delta_e proxy, since scaling the hybrid
tail efficiency alone barely moves the strip lift increment —
plus the tail efficiency; the controller trim table stays
nominal),
`pitch-inertia-scale` (Iyy), `cg-offset-m` (added to the drawn
CG item). Actuator/interface: `servo-tau-s` (nominal 0.06),
`command-delay-ms` (nominal 60; the draw still scales it
lognormally), `elevator-limit-deg` (nominal about 10.9).
Sensor degradation: `pitot-scale` (multiplicative calibration
error), `altitude-dropout-prob` (nominal 0.02),
`airspeed-lag-tau-s` (nominal 0.25). Monte Carlo level:
`sigma-scale` widens all 19 items (truncation widens with
them), `exit-speed-sigma` / `exit-pitch-sigma-deg` randomize
the exit state per run (truncated, disjoint seed stream; the
controller still builds against the nominal exit). Tolerance
curves over these axes are recorded in
[controllers.md](controllers.md).

### Verified-defect fixes (2026-12-13, sensor/actuator side)

- **IMU fixed-point force transport terms.** The specific
  force at the fixed IMU point now subtracts the moving-CG
  transport terms `-2 omega x v_rel - a_rel` (Coriolis and
  relative acceleration of the composite CG travelling
  inside the airframe with pilot motion; `v_rel` is the
  pilot mass fraction of pilot travel velocity along body
  x, `a_rel` its difference). Pilot velocity/acceleration
  are passed explicitly; with the pilot fixed both terms
  vanish.
- **GNSS/pitot timing.** The headwind input is the current
  pitot airspeed minus the GNSS ground-speed component
  (projected on the launch heading) through the GNSS delay
  line. Formerly the whole pitot-minus-GNSS difference was
  delayed, which also delayed every airspeed change into
  the wind estimate.
- **Trim-drag reconstruction state preservation.** The
  operator-split impulse reconstruction preserves the
  retained pilot demand and re-attaches the wing bending
  factor. The pinned physics crate exposes no restoration
  path for the pilot-stop latch or the internal controller
  history (inert in external mode); while a stop is
  latched the impulse is skipped rather than clearing the
  certified-stop latch by reconstruction. A physics-side
  whole-boundary `with_flight_state` would remove the
  compromise. The water-contact sample's trim-drag term
  now uses the terminal incidence, matching the elevator
  angle the sample reports.

Representative stage2 numbers move accordingly (custom
exit 8.0 m/s / 11.0 m / -5 deg / headwind 2 unless noted):
elevator-only 344.4 -> 332.7 m, elevator-autopilot
345.8 -> 345.7 m; Ryukai-exit stage2: elevator-autopilot
455.2 -> 455.3 m, combined-separated 444.1 -> 465.5 m,
cg-human-damper 418.3 m unchanged, exp06 459.7 -> 459.1 m.
Ideal-observation numbers are unchanged.

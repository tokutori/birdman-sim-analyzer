# 実機制約モデル

### Real-world constraint layers (actuator / observation / estimator)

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

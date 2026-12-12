# Flight-log comparison metrics (t = 0 at platform exit)

Definitions: see `src/analysis/metrics.rs`. Altitude references differ by series (measured: onboard estimate; simulated: composite CG). Distance is reported under three independent definitions (displacement, cumulative track length, projection on the initial flight direction); compare only like with like.

| Metric | Measured (TORICA 25th, Ryukai) | Simulated, auto CG+steering, distance strategy | Simulated, auto CG+steering @ 10.60 m/s |
|---|---|---|---|
| Flight time | 54.43 s | 53.35 s | 29.52 s |
| Distance, displacement | 428.05 m | 483.30 m | 307.26 m |
| Distance, track length | 468.85 m | 483.30 m | 307.26 m |
| Distance, projected | 402.26 m | 483.30 m | 307.26 m |
| Exit altitude | 12.19 m | 11.90 m | 11.90 m |
| Transient altitude loss (first 8 s) | 5.76 m | 3.33 m | 4.84 m |
| Dip minimum at | 3.25 s | 8.00 s | 8.00 s |
| Recovery (+1.0 m above dip min) | 4.57 s | n/a | n/a |
| Steady speed 10-30 s | 9.85 m/s | 9.36 m/s | 10.63 m/s |
| Steady sink 10-30 s | 0.25 m/s | 0.23 m/s | 0.27 m/s |
| Float duration < 1.5 m | 11.10 s | 7.68 s | 0.77 s |
| Float sink | 0.07 m/s | 0.02 m/s | 0.22 m/s |

Provenance: analyzer commit 1ff08c057d329ff45974a7cc111511b8be144fc1; physics rev 850f9a1614dc894b771909ec3bda22e4520a464f (crate 0.3.0, PHYSICS_MODEL_VERSION 12); CLI args: --hands-off --cg-only; measured input /home/hatch/workspace/torica-logs/25th_Analysis/getWindVector/src/2025FlightLog.csv fnv1a64:6fb2878a97df04dc (290213 bytes)
Measured log input: 975 valid samples, 0 skipped rows, max gap 0.16 s, span 54.37 s.

## Hands-off and CG-only runs: is the missing dip-and-recovery controller suppression?

Same exit state and definitions as above. The hands-off runs fix the pilot position and the tail incidence at the trim solution of the named speed (trim incidence is neutral: the static polar is defined at zero incidence) and make no control update after t = 0. The CG-only run keeps the auto controller's CG state-feedback law and distance speed schedule but fixes the tail at the trim incidence and the rudder at neutral, mirroring the real aircraft's weight-shift-only pitch control. Phugoid figures come from the detrended airspeed in [5, 30] s (see `src/analysis/metrics.rs`).

| Metric | Measured (TORICA 25th, Ryukai) | Simulated, auto CG+steering, distance strategy | Simulated, auto CG+steering @ 10.60 m/s | Simulated, hands-off @ 9.25 m/s trim fixing | Simulated, hands-off @ 10.60 m/s trim fixing | Simulated, CG-only control, distance strategy |
|---|---|---|---|---|---|---|
| Flight time | 54.43 s | 53.35 s | 29.52 s | 42.14 s | 27.06 s | 54.33 s |
| Distance, displacement | 428.05 m | 483.30 m | 307.26 m | 390.53 m | 286.51 m | 490.69 m |
| Distance, track length | 468.85 m | 483.30 m | 307.26 m | 390.53 m | 286.51 m | 490.69 m |
| Distance, projected | 402.26 m | 483.30 m | 307.26 m | 390.53 m | 286.51 m | 490.69 m |
| Transient altitude loss (first 8 s) | 5.76 m | 3.33 m | 4.84 m | 3.63 m | 6.66 m | 3.36 m |
| Dip minimum at | 3.25 s | 8.00 s | 8.00 s | 5.23 s | 5.68 s | 8.00 s |
| Recovery (+1.0 m above dip min) | 4.57 s | none | none | none | 7.70 s | none |
| Altitude at 7.3 s | 9.02 m | 8.75 m | 7.27 m | 8.61 m | 5.95 m | 8.71 m |
| Gain above dip min by 7.3 s | 2.59 m | 0.00 m | 0.00 m | 0.34 m | 0.71 m | 0.00 m |
| Phugoid period (5-30 s) | 4.54 s | below threshold | below threshold | 10.87 s | 10.91 s | below threshold |
| Phugoid amplitude (5-30 s) | 0.18 m/s | below threshold | below threshold | 0.18 m/s | 0.55 m/s | below threshold |
| Steady speed 10-30 s | 9.85 m/s | 9.36 m/s | 10.63 m/s | 9.24 m/s | 10.53 m/s | 9.35 m/s |
| Steady sink 10-30 s | 0.25 m/s | 0.23 m/s | 0.27 m/s | 0.23 m/s | 0.30 m/s | 0.23 m/s |

Summary (values only; no causal attribution is generated):

- Recovery event (+1.0 m above the dip minimum) present in: Measured (TORICA 25th, Ryukai); Simulated, hands-off @ 10.60 m/s trim fixing.
- Measured (TORICA 25th, Ryukai): dip 5.76 m at 3.25 s, gain by 7.3 s +2.59 m, oscillation (5-30 s) detected, period 4.54 s, amplitude 0.18 m/s.
- Simulated, auto CG+steering, distance strategy: dip 3.33 m at 8.00 s, gain by 7.3 s +0.00 m, oscillation (5-30 s) below threshold.
- Simulated, auto CG+steering @ 10.60 m/s: dip 4.84 m at 8.00 s, gain by 7.3 s +0.00 m, oscillation (5-30 s) below threshold.
- Simulated, hands-off @ 9.25 m/s trim fixing: dip 3.63 m at 5.23 s, gain by 7.3 s +0.34 m, oscillation (5-30 s) detected, period 10.87 s, amplitude 0.18 m/s.
- Simulated, hands-off @ 10.60 m/s trim fixing: dip 6.66 m at 5.68 s, gain by 7.3 s +0.71 m, oscillation (5-30 s) detected, period 10.91 s, amplitude 0.55 m/s.
- Simulated, CG-only control, distance strategy: dip 3.36 m at 8.00 s, gain by 7.3 s +0.00 m, oscillation (5-30 s) below threshold.

<!-- log-file-section:start -->
## Log-file comparison: measured log vs CG-only simulation

Exit state: airspeed 7.13 m/s, altitude 12.57 m, pitch +13.4 deg (velocity horizontal). Measured log input: 581 valid samples, 0 skipped rows, max gap 0.22 s, span 37.52 s.

Provenance: analyzer commit 1ff08c057d329ff45974a7cc111511b8be144fc1; physics rev 850f9a1614dc894b771909ec3bda22e4520a464f (crate 0.3.0, PHYSICS_MODEL_VERSION 12); CLI args: --log-file /home/hatch/workspace/torica-logs/ray-aligned.csv --exit-speed 7.13 --exit-altitude 12.57 --exit-pitch-deg 13.4 --also-target-speed 9.25; measured input /home/hatch/workspace/torica-logs/ray-aligned.csv fnv1a64:e78526637b6c5344 (14899 bytes)

| Metric | Measured (aligned log) | Simulated, CG-only @ 8.30 m/s (matched) | Simulated, CG-only @ 9.25 m/s |
|---|---|---|---|
| Flight time | 37.52 s | 53.97 s | 53.19 s |
| Distance, displacement | n/a | 447.07 m | 479.82 m |
| Distance, track length | 309.20 m | 447.07 m | 479.82 m |
| Distance, projected | n/a | 447.07 m | 479.82 m |
| Exit altitude | 12.57 m | 12.57 m | 12.57 m |
| Transient altitude loss (first 8 s) | 10.39 m | 3.43 m | 4.29 m |
| Dip minimum at | 4.03 s | 8.00 s | 8.00 s |
| Recovery (+1.0 m above dip min) | 5.21 s | none | none |
| Altitude at 7.3 s | 5.20 m | 9.33 m | 8.48 m |
| Gain above dip min by 7.3 s | 3.01 m | 0.05 m | 0.00 m |
| Phugoid period (5-30 s) | 4.44 s | below threshold | below threshold |
| Phugoid amplitude (5-30 s) | 0.13 m/s | below threshold | below threshold |
| Steady speed 10-30 s | 8.30 m/s | 8.40 m/s | 9.35 m/s |
| Steady sink 10-30 s | 0.17 m/s | 0.22 m/s | 0.23 m/s |
| Float duration < 1.5 m | 17.48 s | 5.44 s | 8.55 s |
| Float sink | 0.03 m/s | 0.03 m/s | 0.02 m/s |

Dip-depth difference (measured minus simulated CG-only): 6.96 m (measured 10.39 m, simulated 3.43 m). This is a difference of outputs under different pilot input history, initial angular velocity, wind, altitude-sensor response and possibly airframe; it does not by itself identify which of those, or the aerodynamic model, accounts for it.
<!-- log-file-section:end -->


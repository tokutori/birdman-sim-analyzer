# Flight-log comparison metrics (t = 0 at platform exit)

Definitions: see `src/metrics.rs`. Altitude references differ by series (measured: onboard estimate; simulated: composite CG).

| Metric | Measured (TORICA 25th, Ryukai) | Simulated, auto CG+steering @ 9.25 m/s | Simulated, auto CG+steering @ 10.60 m/s |
|---|---|---|---|
| Flight time | 54.43 s | 42.00 s | 28.72 s |
| Distance | 468.85 m | 388.68 m | 303.06 m |
| Exit altitude | 12.19 m | 11.90 m | 11.90 m |
| Transient altitude loss (first 8 s) | 5.76 m | 3.30 m | 5.11 m |
| Dip minimum at | 3.25 s | 8.00 s | 8.00 s |
| Recovery (+1.0 m above dip min) | 4.57 s | n/a | n/a |
| Steady speed 10-30 s | 9.85 m/s | 9.29 m/s | 10.70 m/s |
| Steady sink 10-30 s | 0.25 m/s | 0.23 m/s | 0.27 m/s |
| Float duration < 1.5 m | 11.10 s | 1.16 s | 0.78 s |
| Float sink | 0.07 m/s | 0.16 m/s | 0.22 m/s |

## Hands-off and CG-only runs: is the missing dip-and-recovery controller suppression?

Same exit state and definitions as above. The hands-off runs fix the pilot position and the tail incidence at the trim solution of the named speed (trim incidence is neutral: the static polar is defined at zero incidence) and make no control update after t = 0. The CG-only run keeps the auto controller's CG speed-hold PI at 9.25 m/s but fixes the tail at the trim incidence and the rudder at neutral, mirroring the real aircraft's weight-shift-only pitch control. Phugoid figures come from the detrended airspeed in [5, 30] s (see `src/metrics.rs`).

| Metric | Measured (TORICA 25th, Ryukai) | Simulated, auto CG+steering @ 9.25 m/s | Simulated, auto CG+steering @ 10.60 m/s | Simulated, hands-off @ 9.25 m/s trim fixing | Simulated, hands-off @ 10.60 m/s trim fixing | Simulated, CG-only control @ 9.25 m/s |
|---|---|---|---|---|---|---|
| Flight time | 54.43 s | 42.00 s | 28.72 s | 42.14 s | 27.06 s | 41.96 s |
| Distance | 468.85 m | 388.68 m | 303.06 m | 390.53 m | 286.51 m | 387.35 m |
| Transient altitude loss (first 8 s) | 5.76 m | 3.30 m | 5.11 m | 3.63 m | 6.66 m | 3.61 m |
| Dip minimum at | 3.25 s | 8.00 s | 8.00 s | 5.23 s | 5.68 s | 3.61 s |
| Recovery (+1.0 m above dip min) | 4.57 s | none | none | none | 7.70 s | 5.19 s |
| Altitude at 7.3 s | 9.02 m | 8.75 m | 6.95 m | 8.61 m | 5.95 m | 9.60 m |
| Gain above dip min by 7.3 s | 2.59 m | 0.16 m | 0.16 m | 0.34 m | 0.71 m | 1.31 m |
| Phugoid period (5-30 s) | 4.54 s | none detected | none detected | 10.87 s | 10.91 s | 6.69 s |
| Phugoid amplitude (5-30 s) | 0.18 m/s | none detected | none detected | 0.18 m/s | 0.55 m/s | 0.66 m/s |
| Steady speed 10-30 s | 9.85 m/s | 9.29 m/s | 10.70 m/s | 9.24 m/s | 10.53 m/s | 9.25 m/s |
| Steady sink 10-30 s | 0.25 m/s | 0.23 m/s | 0.27 m/s | 0.23 m/s | 0.30 m/s | 0.22 m/s |

Verdict:

- Dip-and-recovery: the recovery event the auto runs lack appears without elevator control (Simulated, hands-off @ 10.60 m/s trim fixing; Simulated, CG-only control @ 9.25 m/s). Removing the elevator channel restores the event, so its absence under the full controller is controller suppression: the elevator attitude hold (and its guard) irons out a transient the bare dynamics do produce. Depths and timings differ per configuration (see the table): the CG-only dip (3.61 m, minimum at 3.61 s) is shallower than the measured one (5.76 m, minimum at 3.25 s) but close in timing, while the hands-off dip at the 10.60 m/s fixing is deeper (6.66 m, minimum at 5.68 s). A further configuration shows the same shape below the +1.0 m threshold (partial recovery): Simulated, hands-off @ 9.25 m/s trim fixing (+0.34 m by 7.3 s).
- Longitudinal oscillation: the uncontrolled configurations oscillate and the auto runs damp that to half or less, so the bare model does oscillate and the full controller suppresses it — but the model's oscillation is not the measured phugoid: its periods are 6.7-10.9 s (measured about 4.9 s) and its amplitude reaches 0.66 m/s (measured 0.1-0.2 m/s). The model carries a longer-period, larger longitudinal oscillation of its own.

<!-- ray-second-test:start -->
## Second test: 24th-generation Ray flight, CG-only control

Purpose: the first test (Ryukai, above) left the simulator's CG-only dip shallower than measured (3.61 m against 5.76 m). This section runs the same CG-only comparison against a second measured flight — the 24th-generation aircraft "Ray" (2024), from `25th_Analysis/FlightLogs/2024_Ray.xlsx`, extracted by `scripts/extract-ray-log.py` — to check whether that shortfall is systematic.

Reservations:

- Ray's log has no AoA/AoS channels, so no wind estimation is possible. The air is treated as calm; any measured ground/air difference cannot be separated.
- No design parameter set for Ray exists in torica-org, so the physics side remains the REWRITE-derived aircraft of the first test. This is a cross-airframe test of the transient behaviour class, not a matched-airframe validation.
- Altitude is the team's own fused estimate (Sheet2's offset variant: Sheet1's lake-relative pressure altitude + 2.107 m, reading ~0 at water contact), centred-moving-averaged over 0.5 s against the pressure column's +-1 m sample noise. GPS altitude was checked and rejected (step-wise updates; it reads below water level mid-flight). The underside ultrasonic range corroborates the dip shape (valid echoes of 2.0-3.2 m at the dip) but saturates above 10 m, so it cannot arbitrate the absolute level; the pressure series reads 1.4-2.0 m below the ultrasonic range in the low float, an unresolved reference difference that cancels in the dip depth.

Platform exit, identified from the log's own channels: file t = 3.12 +- 0.2 s. The ultrasonic range sits at deck distance (0.79 m falling to 0.28 m along the sloped deck) and jumps to its 10 m saturation between file t = 3.089 and 3.145 (midpoint 3.117); the GPS track reaches the 10 m deck length at file t = 3.03; the airspeed integral reaches 10 m at file t = 2.24 raw and 2.75 with the stationary SDP reading (1.20 m/s) removed — the weakest channel, as the SDP reads airflow before the aircraft moves; the longitudinal accel mean changes from -0.76 m/s^2 in the second before the jump to +0.53 m/s^2 in the second after. Exit state: airspeed 7.13 m/s, altitude 12.57 m, pitch +13.4 deg (the pull-up was already under way on the deck; the measured pitch maximum after exit is +17.1 deg at +0.94 s). The simulation is initialized at that state, velocity horizontal, so it starts at the measured angle of attack. The primary CG-only target is the measured flight's own steady speed (the [10, 30] s window mean below).

| Metric | Measured (TORICA 24th, Ray) | Simulated, CG-only @ 8.30 m/s (matched) | Simulated, CG-only @ 9.25 m/s |
|---|---|---|---|
| Flight time | 37.52 s | 16.07 s | 41.56 s |
| Distance | 309.20 m | 133.41 m | 382.62 m |
| Exit altitude | 12.57 m | 12.57 m | 12.57 m |
| Transient altitude loss (first 8 s) | 10.39 m | 5.68 m | 4.98 m |
| Dip minimum at | 4.03 s | 7.35 s | 3.01 s |
| Recovery (+1.0 m above dip min) | 5.21 s | 8.28 s | 4.08 s |
| Altitude at 7.3 s | 5.20 m | 6.89 m | 9.60 m |
| Gain above dip min by 7.3 s | 3.01 m | 0.00 m | 2.01 m |
| Phugoid period (5-30 s) | 4.44 s | 4.97 s | 6.77 s |
| Phugoid amplitude (5-30 s) | 0.13 m/s | 2.18 m/s | 1.10 m/s |
| Steady speed 10-30 s | 8.30 m/s | 8.50 m/s | 9.21 m/s |
| Steady sink 10-30 s | 0.17 m/s | 0.27 m/s | 0.24 m/s |
| Float duration < 1.5 m | 17.48 s | 0.00 s | 0.37 s |
| Float sink | 0.03 m/s | n/a | 0.49 m/s |

Dip-depth shortfall of the CG-only simulation, both tests:

| Test | Measured dip | Simulated CG-only dip | Shortfall |
|---|---|---|---|
| Ryukai (25th, matched airframe family) | 5.76 m | 3.61 m | 2.15 m |
| Ray (24th, cross-airframe) | 10.39 m | 5.68 m | 4.71 m |

Verdict: the shortfall is systematic. On both measured flights the CG-only simulation's dip is shallower than the measured dip — by 2.15 m on Ryukai and by 4.71 m on Ray — although the two flights differ in generation, exit speed and dip size. Under CG-only control the model does not convert as much height into the launch transient as the real aircraft do; the deficit sits in the bare longitudinal dynamics at the low-speed, high-incidence exit condition (Ray exits at 7.13 m/s with the pull-up already at +13.4 deg), not in one flight's data or in the elevator channel, which this control mode does not use. Note on the primary run: at the matched target the simulation contacts water at 16.07 s without sustaining the measured flight's long float, so its dip minimum is the opening of a terminal descent rather than a recovered transient. The second, higher-target run sustains the flight (41.56 s, 382.6 m) and shows a shortfall of 5.41 m on the same definition.
<!-- ray-second-test:end -->

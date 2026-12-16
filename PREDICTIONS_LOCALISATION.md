# Lidar localisation: predictions before building

Written 2026-12-15, after the observability check (`observability.py`) and before
any filter code, recording or closed-loop run. Simulation only.

## Setup, fixed now

- **Sensors the estimator may read** (as amended after the first scores, see
  below: roll and pitch now come from the true orientation): the simulator's 2-D lidar (1080 beams,
  4.7 rad, 30 m, 0.01 m noise, mounted 0.1125 m ahead of the chassis origin); the
  car's gyro yaw rate; mean wheel speed x wheel radius (includes wheel slip); the
  steering and speed commands. Never the true pose or true velocity.
- **Odometry noise added by me** (MuJoCo's sensors are noise-free). Default:
  gyro white noise 0.005 rad/s per 20 ms sample, constant gyro bias 0.003 rad/s,
  wheel-speed scale error +1%, wheel-speed noise 0.02 m/s. Sweep offline: bias
  0, 0.003, 0.01 rad/s; scale error 0, 1%, 3%. These are assumptions, not values
  from a datasheet.
- **Idealisations:** the map is the simulator's own obstacle map, so map and
  sensor model are exact (an upper bound on real performance). The start pose is
  known: this is pose tracking, not global localisation.
- **Method:** particle filter, 500 particles, 90 beams subsampled from 1080,
  ray-cast against the same distance table so no-return beams count as
  evidence. Low-variance resampling when the effective sample size falls below
  half.
- **Baselines:** every filter result is scored against the true pose and against
  dead reckoning (gyro + wheel speed only), with along-track and lateral error
  reported separately.

## Observability (measured, not predicted)

Shift the car 0.10 m along, 0.10 m across or 1 degree in heading and count beams
that change by more than 0.03 m:

| Circuit | Beams returning (median) | Positions with no information | Longest blind stretch |
|---|---|---|---|
| Bristol | 21% | 10 to 15% | 4.0 m |
| Red Bull Ring | 6% | 15% | 30.5 m |
| Spa | 28% | 3% | 11.0 m |

## Predictions

Offline: laps recorded with the MPC driving on the true pose (stock cap, 6.0
m/s^2, racing line, on all three circuits; plus Red Bull Ring at the 8 m/s cap).

| # | Prediction | Refuted if |
|---|---|---|
| L1 | Dead reckoning alone ends one lap of Red Bull Ring more than 2 m from the truth (default noise). | 2 m or less |
| L2 | Filter, default noise: 99th-percentile lateral error under 0.10 m on Bristol and Spa. | 0.10 m or more on either |
| L3 | Filter on Red Bull Ring: maximum lateral error above 0.15 m, and it occurs inside a blind stretch. | 0.15 m or less, or the maximum is outside every blind stretch |
| L4 | On every circuit the filter's along-track error (99th percentile) is larger than its lateral error. | lateral larger anywhere |
| L5 | Filter update: median under 5 ms, 99th percentile under 20 ms on this Mac's CPU. | either bound exceeded |

Closed loop: MPC on the estimated pose (its speed input from the estimate too),
Red Bull Ring, 8 m/s cap, lead speed rule, racing line. True-pose reference at
6.0 m/s^2: 59.00 s, peak line error 0.123 m.

| # | Prediction | Refuted if |
|---|---|---|
| L6 | At 6.0 the lap is clean and within 1% of the true-pose lap time; peak true line error rises by less than 0.15 m. | off track, slower by 1% or more, or error rises by 0.15 m or more |
| L7 | On the grid 6.0, 7.0, 8.5, the highest clean limit on the estimated pose is 7.0 or lower (true pose: at least 8.5). | clean at 8.5 |

## Setup change made after the first scores

The first recordings integrated only the gyro axis normal to the car's floor. The
first Bristol scores came back with both dead reckoning and the filter 8 to 16 m
off; those rows were deleted and the cause found. On Bristol's banked turns that
axis sees only part of the turn about the vertical. The yaw
rate is now the 3-axis gyro projected onto the vertical, using the true roll and
pitch: a third idealisation (an IMU attitude filter estimates roll and pitch well;
yaw it cannot). Integrated heading then matches the truth to 0.4% over 20 s on
Bristol. All results below use this. Predictions unchanged.

## Outcome (2026-12-15)

Filter exactly as specified above. One recording per circuit, MPC driving on the
true pose. Errors in the line frame at the true position, from 1 s on.

| Recording | Method | Lateral p99 / max (m) | Along p99 / max (m) | After one lap (m) | Update ms median / p99 |
|---|---|---|---|---|---|
| Bristol, 5 m/s | dead reckoning | 0.79 / 0.82 | 1.27 / 1.28 | 0.71 | |
| Bristol, 5 m/s | particle filter | 0.058 / 0.061 | 0.21 / 0.27 | 0.05 | 16.7 / 20.0 |
| Red Bull Ring, 5 m/s | dead reckoning | 30.1 / 31.1 | 37.0 / 39.4 | 13.9 | |
| Red Bull Ring, 5 m/s | particle filter | 1.03 / 1.10 | 0.56 / 0.60 | 0.52 | 67.4 / 79.6 |
| Red Bull Ring, 8 m/s | dead reckoning | 17.0 / 17.7 | 21.4 / 23.0 | 6.82 | |
| Red Bull Ring, 8 m/s | particle filter | 2.11 / 2.15 | 1.87 / 2.16 | 0.30 | 44.6 / 53.5 |
| Spa, 5 m/s | dead reckoning | 94.0 / 103 | 71.7 / 74.7 | 41.1 | |
| Spa, 5 m/s | particle filter | 0.39 / 0.44 | 0.43 / 0.51 | 0.15 | 113.6 / 134.8 |

Noise sweep, Red Bull Ring at 8 m/s, error after one lap. Dead reckoning: 2.1 m
with no added noise (wheel slip and the simulator's own sensor timing alone), 6.8 m at
the default bias, 28.5 m at 0.01 rad/s. Particle filter: 0.30 m at the default,
0.40 m at 3% scale error, 24.2 m at 0.01 rad/s bias (it loses track).

Closed loop, Red Bull Ring, 8 m/s cap: at 6.0, 7.0 and 8.5 the car hits a wall at
the first corner (s = 44 m, t = 6.4 s) with the estimate 1.5 m off, after the
launch down the blind start straight. In the offline recording, integrated
wheel speed over-reads true distance by 0.90 m in the first 4 s with no added
noise (wheel slip) and by 1.17 m with the 1% scale error, against a filter
along-track error of 1.16 m at 4 s.

| # | Verdict | Evidence |
|---|---|---|
| L1 | Supported | dead reckoning 6.82 m (8 m/s) and 13.9 m (5 m/s) from the truth after one lap |
| L2 | Refuted | Bristol 0.058 m, but Spa 0.39 m |
| L3 | Refuted | the maximum (1.10 and 2.15 m) is not inside a blind stretch: the error grows there (about 22 mm per 0.2 s) and decays about ten times more slowly after, so it peaks just after one |
| L4 | Refuted | Red Bull Ring lateral is larger (2.11 against 1.87 m at 8 m/s; 1.03 against 0.56 at 5 m/s) |
| L5 | Refuted as first scored; **supported after correction** | first scored: median 16.7 to 113.6 ms. Those times included a 45 ms re-read of the recording per step (scoring-script bug, found during v2). Re-timed: median 2.7 to 3.7 ms, p99 6.7 to 10.8 ms on Bristol, Red Bull Ring 8 m/s and Spa |
| L6 | Refuted | collision at the first corner at every limit |
| L7 | Supported, trivially | no limit gives a clean lap |

## Reading (post hoc)

- The lidar is worth 10 to 100 times less error than odometry alone, but on
  these open circuits the filter as specified is not good enough to drive on.
- Diagnosis on the 8 m/s recording (`diagnose_filter.py`, first 40 s, every
  0.5 s): where the error exceeds 0.5 m (72 samples), the truth is a median 39
  cloud standard deviations from the estimate (cloud sd 0.005 to 0.09 m against
  errors near 1 m), and the scan scores the true pose above the estimate in 63
  of 72, by a median 14.5 in tempered log-likelihood. The beam model
  discriminates; no particle is near the truth. The motion noise is independent
  per step, while slip, scale error and gyro bias are correlated, so the cloud
  stays narrow while the estimate drifts.
- The pre-registered limits stay as written. Fixes are a new step with new
  predictions.

## Limits

- One noise seed and one filter seed per recording for the table above; two more
  seeds on Bristol and Red Bull Ring at 8 m/s are reported below.
- Closed loop waited for each filter update. (This note first said updates took
  45 to 110 ms; that was the timing bug corrected under L5. Real updates take
  under one 20 ms control period.)
- Every closed-loop run ended 6.4 s in, during the standing start; L6 and L7 say
  nothing about localisation at racing speed.
- The corridor unit test was changed after it first failed: its path ran through a
  wall (my test bug). In the same edit the run was halved to 600 steps and the two
  dead-reckoning drift thresholds were loosened to fit the shorter run (0.5 to
  0.1 m sideways, 1.0 to 0.5 m along); the filter's own thresholds (0.05 and
  0.15 m) were not changed.

## Seeds

Particle filter, default noise, seeds 0 / 1 / 2 (noise and filter):

| Recording | Lateral p99 (m) | Along p99 (m) | After one lap (m) |
|---|---|---|---|
| Bristol | 0.058 / 0.082 / 0.046 | 0.21 / 0.19 / 0.22 | 0.05 / 0.02 / 0.01 |
| Red Bull Ring, 8 m/s | 2.11 / 1.68 / 1.64 | 1.87 / 1.44 / 1.50 | 0.30 / 0.33 / 0.30 |

No verdict changes: Bristol stays under 0.10 m sideways on every seed, and on Red
Bull Ring lateral exceeds along-track on every seed.

## Next (to be registered before running)

Particles carry their own wheel-speed scale and gyro bias, the speed noise grows
with wheel slip, and fresh particles are drawn around the estimate when the scan
fits poorly. Also a cheaper beam model, and closed loop with the update delay
modelled.

# Filter v2: predictions before building (2026-12-15)

## Checked and not used: calibrated slip

Wheel speed over-reads true speed when the tyres drive hard (correlation of slip
with wheel acceleration 0.40 to 0.82 across recordings). An acceleration-only
slip model fitted on the Bristol recording (5 m/s cap) cut the launch error at
the stock cap (Red Bull Ring first 4 s: 0.36 to 0.02 m) but did not transfer to
the 8 m/s cap: it over-corrects in braking (residual 0.08 to 0.13 m/s sd, and the
whole-run distance error flips from +6.5 to -1.1 m, or -5.7 m with more
smoothing). A model with a speed term was worse (-41 m). So the filter learns the
errors instead of assuming a calibration.

## v2, fixed now

- **Motion model:** each particle carries its own wheel-speed scale error and
  gyro bias. Scale: initial sd 0.03, random walk 0.001 per step. Bias: initial sd
  0.005 rad/s, random walk 2e-5 rad/s per step. Speed noise per step: 0.05 m/s +
  3% of speed + 0.05 s x |wheel acceleration| (slip grows with drive force).
  Other noise as v1. Rationale: the v1 cloud stayed centimetres wide while
  correlated errors moved the truth a metre away.
- **Beam model (for speed):** returning beams use a likelihood field: distance
  from the beam's end point to the nearest obstacle on the same map, Gaussian
  with sd 0.10 m. Beams with no return are checked for free space by 12 steps of
  sphere tracing on the same distance table; a hit inside the range scores as a
  mismatch. Same mixture weight (0.05) and temper (0.3) as v1. 500 particles, 90
  beams.
- **Closed loop:** the controller uses the estimate from the previous control
  period (one period of latency). That is only realistic if updates take under
  20 ms; the measured times are reported.
- Same recordings, noise, seeds and scoring as v1.

## Predictions

| # | Prediction | Refuted if |
|---|---|---|
| M1 | Red Bull Ring 8 m/s, default noise: lateral p99 under 0.30 m on each of seeds 0, 1, 2 (v1: 1.64 to 2.11). | 0.30 m or more on any seed |
| M2 | Spa lateral p99 under 0.15 m (v1 0.39); Bristol stays under 0.10 m. | either bound missed |
| M3 | Red Bull Ring 8 m/s with gyro bias 0.01 rad/s: position error after one lap under 0.5 m (v1 lost track, 24 m). | 0.5 m or more |
| M4 | Update time median under 10 ms and p99 under 20 ms on every recording. | either bound exceeded anywhere |
| M5 | Ablation: v2's beam model with v1's motion model still loses track on Red Bull Ring 8 m/s (lateral p99 above 1 m). This isolates the motion model as the fix. | 1 m or less |
| M6 | Closed loop, Red Bull Ring 8 m/s cap, 6.0 m/s^2: clean lap, within 1% of the true-pose 59.00 s, peak true line error under 0.30 m. | off track or collision, 1% or slower, or 0.30 m or more |
| M7 | On the grid 6.0, 7.0, 8.5 the highest clean limit on the estimate is 7.0 (true pose: at least 8.5). | any other limit |

## v2 outcome (2026-12-15)

Settings unchanged from the registered ones. Lateral p99 in metres, seed 0 unless
stated; v1 in brackets.

| Recording | v2 lateral p99 | after one lap |
|---|---|---|
| Red Bull Ring 8 m/s, seeds 0 / 1 / 2 | 0.295 / 0.193 / 0.455 (v1 2.11 / 1.68 / 1.64) | 0.42 / 0.35 / 0.38 |
| Red Bull Ring 5 m/s | 2.254 (v1 1.03) | 0.27 |
| Spa | 0.435 (v1 0.39) | 0.65 |
| Bristol, seeds 0 / 1 / 2 | 0.239 / 0.125 / 0.125 (v1 seed 0: 0.058) | 0.09 / 0.08 / 0.14 |
| Red Bull Ring 8 m/s, gyro bias 0.01 | 1.717 | 0.54 (v1 lost, 24 m) |
| Ablation: v2 beams, v1 motion, Red Bull Ring 8 m/s | 0.588 | 0.29 |

| # | Verdict |
|---|---|
| M1 | Refuted: seed 2 is 0.455. Seeds 0 and 1 pass. All three are 4 to 9 times better than v1. |
| M2 | Refuted: Spa 0.435, Bristol 0.125 to 0.239. v2 is no better than v1 on Spa and worse on Bristol. |
| M3 | Refuted by a small margin: 0.54 m. The filter no longer loses track (v1: 24 m). |
| M4 | Supported, after fixing the timing bug below. Re-timed v2 seed 0: Bristol 6.9 / 8.5 ms (median / p99), Red Bull Ring 8 m/s 5.9 / 8.5, Red Bull Ring 5 m/s 5.4 / 6.5, Spa 5.4 / 6.8; closed loop 5.4 to 6.4 / 6.5 to 10.6. Not re-timed: the seed 1-2, bias and ablation runs (same code, same maps). v1 re-timed: 2.7 to 3.7 / 6.7 to 10.8. |
| M5 | Refuted: the ablation stays on track (0.588 m, not above 1 m). Caveat found after scoring: the ablation switched off only the per-particle scale and bias states. It kept v2's wider, slip-aware speed noise and 500 particles, so it is not v1's motion model as registered. One seed, one recording. |
| M6 | Refuted: at 6.0 m/s^2 the car leaves the track at t = 28.5 s (sustained off-road). |
| M7 | Refuted: no limit on the grid gives a clean lap. 6.0 and 7.0 end in sustained off-road about 30 s in; 8.5 completes one lap (58.6 s) and ends in a collision 64 s in. One filter seed and one noise seed per limit. |

### Reading (post hoc)

- **Open circuits are tracked better offline, not solved.** One measure for
  both filters, share of time with lateral error above 1 m: Red Bull Ring 8 m/s
  v1 23%, v2 0% on all three seeds; with gyro bias 0.01, v1 90% (ends 66 m
  off), v2 9%; Red Bull Ring 5 m/s v1 1.3%, v2 6%. Every v2 excursion recovers
  (last 10 s under 0.7 m on every run), but at 5 m/s v2 is worse than v1, with
  two excursions (around 77 s and 170 s, peak 2.5 m).
- **Which change mattered is not settled.** The ablation (scale and bias states
  off, everything else v2) also tracks the 8 m/s recording, so the per-particle
  states are not needed for that run. It cannot separate the beam model from
  v2's wider slip-aware speed noise. The v1 diagnosis still stands: the cloud
  was centimetres wide while the truth was metres away, and the scan preferred
  the truth.
- **Precision got worse where v1 already worked.** Bristol 0.06 to 0.13-0.24,
  Red Bull Ring 5 m/s 1.03 to 2.25. The likelihood field scores the end point
  against the nearest obstacle on the map, which is coarser than the expected
  range along the beam (checked before the scoring runs: best-scoring shift has
  mean 0.07 to 0.11 m against 0.003 m for v1, with no bias). I did not tune it
  after seeing these numbers.
- **Closed loop fails in the same way at every limit.** The controller follows
  the estimate closely, so the true line error equals the estimate error (6.0
  run: line error -0.81 m when lateral estimate error is +0.80 m). The error
  grows from about 21 s, first along the track (-0.45 m at 24 s), then sideways
  at the next corner (+1.87 m at 30 s). The 8.5 run survives that stretch on
  lap 1 and fails the same way on lap 2. An along-track error on a stretch with
  few returns makes the car turn in at the wrong place. Offline errors on the
  recordings driven on true pose do not predict this: closed loop the car's own
  errors change the path and what the lidar sees.
- **Timing.** The first offline update times (v1 17 to 114 ms, v2 34 to 116 ms)
  were wrong: the scoring script re-read the whole scan array from the
  compressed recording on every step (45 ms per read), inside the timed region.
  Fixed; rows written before the fix keep the inflated times and are superseded
  by the re-timed rows. Accuracy columns are unchanged by the fix (the filter is seeded and got the
  same data).

### Next (to be registered before running)

Along-track error on low-return stretches is now the limiting error. Options: use
the lap's known geometry as a prior on along-track position (map matching on
curvature from the gyro), or slow the speed command when the cloud's along-track
spread is large. Not started.

# Filter v3: predictions before building (2026-12-15)

## Diagnosis (measured, data named so the rest stays held out)

Used: offline replays of `rbr_v8` (seed 0) and `rbr` (seed 0); closed loop at
6.0 and 8.5 m/s^2, seed 0, with the filter's own state logged
(`diagnose_along.py`, `drive_localised.py`).

1. **Wrong gyro bias, set at the standing start.** The closed-loop runs fail
   from a steadily growing heading error on stretches with no returns: +4 to
   +33 mrad in 4.5 s at 6.0, +4 to +35 in 5 s at 8.5. The filter's bias state is
   -4.6e-3 and -2.8e-3 rad/s; the true bias is +3.0e-3. The resulting yaw-rate
   error (7.6e-3 and 5.8e-3) matches the heading growth (6.5 and 6.2 mrad/s).
   The bias went wrong between 2 and 4 s, when wheelspin at the start had put
   the estimate about 1 m ahead with no walls in view; when walls came back the
   filter kept particles whose wrong bias had curved them back. Its random walk
   (2e-5 per step) cannot undo that in a race. The same thing explains the
   5 m/s regression: there the bias stuck at +0.3 to +1.4e-3, the heading drifted
   35 mrad and lateral error reached 2.4 m. On `rbr_v8` offline seed 0 it
   happened to come out right (+3.2e-3). Whether it does is luck at the start.
2. **Speed scale absorbs corner slip, then carries it onto blind straights.**
   Offline on `rbr_v8`, the wheels slip 3 to 7% in the slow corner before the
   zero-return stretch at s 146 to 178. The scale state rises to 0.032 there;
   the straight needs 0.013. (0.032 - 0.013) x 7.6 m/s = 0.144 m/s, against an
   observed drift of 0.144 m/s (lap 1, -0.30 to -0.66 m over 2.5 s); lap 2:
   0.099 predicted, 0.116 observed.
3. The cloud is over-confident: along-track error is a median 2.0 and a p95 7.8
   times its spread (`rbr_v8`).
4. The simulated car is still during a 1 s hold after reset (clean gyro mean
   -1.6e-6 rad/s, moved 0.3 mm), so the bias can be measured there.

## v3, fixed now

v2 plus two changes; everything else as v2.

- **Standstill gyro calibration.** The car holds zero speed for the first
  1.0 s (50 samples); the particles' bias is initialised at the mean gyro
  reading over the hold, sd 0.001 rad/s (v2: mean 0, sd 0.005). Expected
  calibration error: 0.005 / sqrt(50) = 0.0007 rad/s. Closed loop measures the
  real hold. Offline recordings have no hold, so the 50 samples are drawn from
  the same noise model (bias + 0.005 x N(0,1), own seed). Lap 1 is 1 s longer;
  the flying lap is unaffected.
- **Transient slip state.** Each particle carries a slip ratio that decays with
  time constant 0.5 s and is driven by noise of sd 0.002 + 0.0008 x |wheel
  acceleration| per step (stationary sd about 0.007 cruising, 0.03 at
  10 m/s^2). Speed used: wheel speed x (1 - scale - slip). So slip that lasts
  for a corner no longer has to be explained by the scale.
- **Ablations, exact config diffs:** `v3_nocal`: bias prior mean 0, sd 0.005
  (as v2), no hold used. `v3_noslip`: slip-state noise 0 (state stays at 0).

## Predictions

Held out: seeds 1 and 2 everywhere, Bristol, Spa, closed loop at 7.0, and all
v3 runs. "Lateral p99" as before.

| # | Prediction | Refuted if |
|---|---|---|
| N1 | Bias state (weighted mean) within 0.001 rad/s of the true +0.003 at t = 10 s and at the end, on every v3 run (offline and closed loop). | any run outside |
| N2 | `rbr_v8`, seeds 0 to 2: along-track error at the end of the zero-return stretch (s = 176) under 0.25 m in magnitude on both laps (v2 seed 0: 0.66, 0.53). | any of the six over |
| N3 | `rbr_v8`, seeds 0 to 2: lateral p99 under 0.25 m and along p99 under 0.50 m (v2: 0.19 to 0.46, 0.88 to 0.94). | any seed over either |
| N4 | `rbr` (5 m/s) lateral p99 under 1.0 m (v1 1.03, v2 2.25). Bristol seeds 0 to 2 and Spa: lateral p99 no more than 0.03 m above v2's (v2: 0.239, 0.125, 0.125; 0.435). | any over |
| N5 | Closed loop at 6.0 m/s^2, seeds 0 to 2: runs the full 140 s with no termination; flying lap within 1% of the true-pose 59.00 s; peak true line error on it under 0.30 m (true pose 0.123). | any seed fails any part |
| N6 | Closed loop on 6.0, 7.0, 8.5, seeds 0 to 2: highest limit clean on all three seeds is 7.0 (true pose: clean at 8.5). | any other |
| N7 | Ablations, closed loop at 6.0, seeds 0 to 2: `v3_nocal` fails N5 on at least one seed; `v3_noslip` passes N1 but fails N2 offline on at least one of the six laps. | either does not happen |
| N8 | Update median under 10 ms, p99 under 20 ms, offline and closed loop. | any over |

## v3 outcome (2026-12-15)

Settings as registered. Offline, lateral p99 / along p99 (m):

| Recording | v3 | v3_noslip | v2 |
|---|---|---|---|
| `rbr_v8` seeds 0 / 1 / 2 | 0.26 / 0.23 / **3.49**; along 0.90 / 0.89 / 3.81 | 0.22 / 0.33 / 0.27 | 0.30 / 0.19 / 0.46 |
| `rbr` (5 m/s) | 0.45 | | 2.25 |
| Bristol seeds 0 / 1 / 2 | 0.245 / 0.229 / 0.122 | | 0.239 / 0.125 / 0.125 |
| Spa | 0.51 | | 0.435 |

Closed loop, Red Bull Ring, 8 m/s cap (true pose, from PREDICTIONS.md: 6.0 gives
59.00 s / 0.123 m; 7.0 gives 58.44 s / 0.228 m):

| Limit | Seed 0 | Seed 1 | Seed 2 |
|---|---|---|---|
| 6.0 | clean, flying lap 58.94 s, peak line error 0.326 m | clean, 58.88, 0.215 | clean, 58.90, 0.222 |
| 7.0 | clean, 58.34, 0.578 | clean, 58.36, 0.314 | clean, 58.36, 0.445 |
| 8.5 | off track 41 s in | off track 105 s in (one lap 59.56) | no termination, 26 off-track frames |
| 6.0, `v3_nocal` | clean, 58.92, 0.433 | off track 33 s in | clean, 58.88, 0.723 |

"Clean": the full 140 s with no off-track frame. Laps include the 1 s hold only
on lap 1.

| # | Verdict |
|---|---|
| N1 | Refuted. The calibration lands at 0.0028 to 0.0040 (closed loop) and 0.0020 to 0.0040 (offline draws), as expected; but the filter then moves the bias state away: 0.0009 to 0.0054 at 10 s or at the end. |
| N2 | Refuted. Along-track error at s = 176: 0.54, 0.54 / 0.24, 0.73 / 0.56, 1.88 m, no better than v2. `v3_noslip`: 0.17, 0.42 / 0.43, 0.81 / 0.45, 0.39. The slip state did not change this. |
| N3 | Refuted. Seed 2 has a 3.8 m excursion on lap 2; its bias state had moved from the calibrated 0.0020 to 0.0009 by 10 s and the heading error reached 30 to 56 mrad. Seeds 0 and 1 are 0.26 and 0.23 lateral, along 0.9. |
| N4 | Refuted. Red Bull Ring 5 m/s improves from 2.25 to 0.45 (passes), but Bristol seed 1 (0.229 against 0.125) and Spa (0.51 against 0.435) are more than 0.03 m worse. |
| N5 | Refuted by one part. All three seeds run the full 140 s with no off-track frame, flying laps 58.88 to 58.94 s (true pose 59.00); peak line error on seed 0 is 0.326 m, over 0.30. |
| N6 | Supported. 7.0 is clean on all three seeds; 8.5 is not (two leave the track). |
| N7 | Refuted as worded. `v3_nocal` fails at 6.0 on seed 1 (the calibration part holds). `v3_noslip` fails N1 itself, so its condition is not met; its N2 numbers match v3's. |
| N8 | Supported. Offline median 5.2 to 5.8 ms, p99 at most 6.7; closed loop the same with three runs sharing the CPU. |

### Extra runs after scoring (post hoc, not predictions)

Run because the first reading below over-claimed (advisor review). Closed-loop
seeds change sensor noise and the filter's random numbers only; the simulator
key is fixed.

| Run | Result |
|---|---|
| Closed loop 6.0, three seeds: v2 / `v3_nocal` (slip state only) / `v3_noslip` (calibration only) / v3 | leaves the track on 2 / 1 / 0 / 0 seeds |
| `rbr` 5 m/s lateral p99: v2 / `v3_nocal` / `v3_noslip` / v3 | 2.25 / 0.24 / 0.37 / 0.45 |
| `rbr_v8` seeds 0 to 5 lateral p99, v3 | 0.26, 0.23, 3.49, 0.36, 0.25, 0.20 |
| same, `v3_noslip` | 0.22, 0.33, 0.27, 0.31, 0.25, 0.31 |
| Along error at s = 176, seeds 3 to 5, v3 / `v3_noslip` | 0.03, 0.06, 0.28, 0.54, 0.30, 0.55 / 0.62, 0.35, 0.42, 0.39, 0.17, 0.36 |

Replay of the failing run (`rbr_v8`, v3, seed 2; `diagnose_along.py filter=v3
seed=2`): at the start the estimate runs 1 m ahead in wheelspin with no returns
(the slip state stays at 0; nothing is observed). When walls appear at 3 s the
filter snaps back by keeping particles with a high scale (0.065) and a lower
bias (2.0 to 1.1e-3 by 4 s). The bias then drifts to about 0 by 55 s. At the
start of lap 2 (blind straight) the heading is 16 mrad off, and at 60 to 65 s
the filter settles on a position 2 to 3.9 m behind the truth with a spread of
only 0.02 to 0.13 m, the scale jumping to 0.06 to 0.075 to match. It does not
fully recover: after 85 s the error is still over 1 m on 39% of steps
(corrected; this first said it recovers at 80 s).

Late braking does not explain the faster laps on the estimate: the signed
along-track error while braking on the flying lap is +0.01 to +0.02 m on all six
clean runs.

### Reading (post hoc)

- **Driving on the estimate now works up to 7.0 m/s^2** on all three seeds; the
  first time any filter here completed a lap without leaving the track. One
  limit below the true pose (8.5). The 0.06 to 0.12 s faster laps are not
  explained.
- **Which change helped is not settled.** In closed loop at 6.0 the runs with
  the calibration never left the track (6 of 6) and those without did on 3 of 6,
  but that is three seeds per cell. Offline the picture differs: at 5 m/s the
  slip state alone did best, and the one offline failure (seed 2) was with
  both changes while the same seed without the slip state was fine.
- **A common pattern in every failure seen so far:** after a stretch with no
  returns, when walls come back the filter re-chooses position together with
  the slow states (scale, bias), and can lock confidently onto a wrong
  along-track position with a matching wrong scale. The cloud is over-confident
  (seed 2: error a median 4.6 times the spread).
- Peak line error on the estimate (0.22 to 0.58 m) is about twice the true
  pose's; the estimate's position error p99 is 0.6 to 1.0 m.

### Next (to be registered before running)

Not chosen yet. Candidates: stop reacquisition from rewriting the slow states
(e.g. resample position only, or inflate the cloud before walls return), or keep
the bias fixed at the calibrated value. Any of these needs more than three
seeds per cell to be judged.

# Filter v4: predictions before building (2026-12-15)

## Diagnosis (measured)

Data used: `rbr_v8` seeds 1, 2 and 10 to 33; `rbr` seed 0; closed loop v3 at
8.5, seeds 0 and 1. Everything named below as fresh is held out.

1. **The lock is deprivation, not ambiguity.** In the seed-2 lock (`diagnose_lock.py`)
   the scan scores the true pose higher than every particle from 61.5 s on, by
   up to 100 (tempered log-likelihood); no particle is near the truth.
2. **A detector after the fact comes too late.** The gap between a slow and a
   fast average of the scan agreement stays under 6 when tracking is healthy
   (`rbr_v8` seeds 1, 2, `rbr` seed 0) but first passes 6 to 10 at 64.7 s, when
   the error is already 2.1 m, and is above it on only 21 to 25% of the steps
   with error over 1 m. Augmented-MCL-style injection was therefore not used.
3. **Before the lock the bias had been dragged off its calibration** (0.0020 to
   about 0 by 55 s, heading 16 mrad off at the start of the blind straight).
   On 24 fresh seeds (10 to 33), failure (lateral error over 1 m after the first
   second, defined before the sweep): v3 2 of 24, `v3_noslip` 2 of 24, v3 with
   the bias held at the calibration 0 of 24 (worst 0.58 m). 0 of 24 against 2 of
   24 is not significant on its own (Fisher p about 0.5); it is the direction
   the mechanism predicts.
4. **The 8.5 closed-loop failures are a different mechanism.** In both v3
   failures the car slides sideways for about 0.5 s (lateral speed 0.9 to 2.0
   m/s, sideslip up to 290 mrad) and the heading error jumps from about -5 to
   -26 mrad right after. The motion model allows 0.05 m/s of sideways motion.
   At 6.0 and 7.0 lateral speed stays under 0.13 m/s (p99). v4 does not address
   this.

## v4, fixed now

v3 with the gyro bias held at the standstill calibration: `bias_init` 0 and
`bias_walk` 0 (named `v4` in `FILTERS`; the same config as `v3_pinbias` in the
sweep above). Limit stated now: the simulator's gyro bias is constant; a real
gyro drifts with temperature, which a fixed bias would not follow.

## Predictions

Fresh data: `rbr_v8` seeds 40 to 99; closed-loop seeds 3 to 8; Bristol seeds
0 to 2, Spa and `rbr` seed 0 for v4.

| # | Prediction | Refuted if |
|---|---|---|
| Q1 | `rbr_v8` seeds 40 to 99: v4 fails (lateral over 1 m after 1 s) on at most 1 of 60; v3 on the same seeds fails on at least 3. | v4 2 or more, or v3 2 or fewer |
| Q2 | Median lateral p99 over seeds 40 to 99: v4 no higher than v3. | higher |
| Q3 | Bristol seeds 0 to 2, Spa, `rbr` seed 0: v4 lateral p99 within 0.05 m of v3 or lower. | any more than 0.05 above |
| Q4 | Closed loop at 6.0 and 7.0, seeds 3 to 8: v4 clean (full 140 s, no off-track frame) on all 12. v3 on the same 12 is run and reported, no prediction. | any v4 run not clean |
| Q5 | Closed loop at 8.5, seeds 3 to 8: v4 leaves the track on at least 3 of 6 (sideslip not addressed). | 2 or fewer |
| Q6 | Update median under 10 ms. | over |

## v4 outcome (2026-12-15)

| # | Verdict |
|---|---|
| Q1 | Refuted on the v4 bound. On fresh seeds 40 to 99, v4 fails on 2 of 60 (seeds 52, 60; worst 2.0 m), v3 on 6 of 60 (worst 7.0 m). Both v4 failures are seeds where v3 also fails. v3 and v4 draw the same random numbers on each seed, so the test is paired: v3 fails alone on 4 seeds (55, 58, 66, 82), v4 never fails alone; exact p = 0.125. Not significant on its own. |
| Q2 | Supported. Median lateral p99: v4 0.246, v3 0.261. |
| Q3 | Refuted by Bristol seed 2: 0.244 against v3's 0.122. Bristol seeds 0, 1: 0.218, 0.183 (v3 0.245, 0.229); Spa 0.465 (0.51); Red Bull Ring 5 m/s 0.264 (0.448). |
| Q4 | Supported. v4 clean on all 12 runs at 6.0 and 7.0, seeds 3 to 8 (flying laps 58.90 to 58.94 and 58.32 to 58.36 s). v3 was also clean on all 12, so these seeds do not separate them. Peak line error: at 6.0 v4 is higher on all six seeds (0.31 to 0.55 m against 0.20 to 0.45; true pose 0.123); at 7.0 v4 is lower on all six (0.25 to 0.49 against 0.27 to 0.70; true pose 0.228). |
| Q5 | Supported. At 8.5 v4 leaves the track on 3 of 6 seeds and has 3 to 8 off-track frames on the other 3; no clean run. |
| Q6 | Supported. Median 5.3 to 7.0 ms (closed loop with six runs sharing the CPU). |

### Reading (post hoc)

- Holding the bias at the calibration cut the offline lock rate from 6 of 60 to
  2 of 60 and removed the worst cases (7.0 m to 2.0 m), but it did not remove
  the lock, and the difference is not yet significant.
- In closed loop at 6.0 and 7.0 both v3 and v4 are clean on all 18 seeds run so
  far each; the lock is rare enough that closed loop has not shown a difference.
- The clean limit on the estimate stays at 7.0 m/s^2 (true pose 8.5).
- **The 8.5 failures are consistent with unmodelled sideslip.** Checked after
  scoring on all three v4 failures: the estimate is within 0.1 m until the car
  slides at the corner at s = 221 (lateral speed 0.75 to 0.98 m/s); during the
  slide the estimate picks up 0.34 to 0.44 m of lateral error and the car leaves
  the track within about 1 s. On the true pose the car slides at the same
  corner (up to 1.13 m/s) and stays on. An earlier slide at about 21 s happens
  on every seed, clean ones included, without a heading jump, so not every
  slide breaks the estimate.
- **v4 is not clearly better than v3.** Fewer offline locks (not significant),
  the same closed-loop record, worse on Bristol seed 2 and on peak line error
  at 6.0, better at 7.0. v4 is kept as the default because it removes a state
  (fewer things to go wrong) and its locks were milder; that is a judgement,
  not a result.

### Next (to be registered before running)

Sideslip-aware motion noise (sideways noise growing with measured lateral
acceleration, speed x yaw rate) for the 8.5 failures; and a look at the two
remaining v4 lock seeds (52, 60).

## 8.5 m/s^2: diagnosis before registering a sideslip fix (2026-12-15, not registered)

The v4 write-up called the 8.5 failures consistent with unmodelled sideslip.
Before registering a fix, three checks, all on design seeds 3, 4, 7 (the v4
failures):

1. **Baseline matches.** `record.py` at 8.5 (cap 8, line `_v8`, the same MPC
   settings as `drive_localised.py`) runs 140 s with 0 off-track frames
   (`results/raw/rbr_a85.npz`).
2. **A sideslip state did not help.** v5 (v4 plus a per-particle sideways speed,
   AR(1) with tau 0.3 s, noise 0.06 m/s per m/s^2 of wheel speed x gyro above 6
   m/s^2, sized from the true-pose 8.5 trace) left the track on all three seeds
   (101, 197, 101 off-track frames; v4 120, 153, 177). On seed 7 its estimate
   stayed within 0.25 m through the slide and was 0.08 m off when the car left
   the track. Seeds 3 and 4 got past that corner and spun later (sideways speed
   3 to 6 m/s).
3. **The controller has no margin at 8.5.** No filter, the MPC gets the true pose
   plus white noise of N cm and N mrad (`drive_localised.py ... oracleN`), with
   the same noisy wheel speed:

   | Pose noise | Seed 3 | Seed 4 | Seed 7 |
   |---|---|---|---|
   | 0 | clean | clean | clean |
   | 1 cm, 10 mrad | 1 frame off | 66 frames off | collision |
   | 2 cm, 20 mrad | left track | left track | 3 frames off |
   | 5 cm, 50 mrad | left track | left track | left track |
   | 10 cm, 100 mrad | left track | left track | left track |

   Calibration at 7.0, same seeds: 1 cm and 2 cm are clean on all six runs.

4. **The filter's jitter is in that range.** From the v4 closed-loop traces
   (seeds 3 to 8, before the first slide), the estimate error changes by 13 to
   19 mm rms per step (p99 22 to 40 mm) and 0.7 to 1.0 mrad, the same at 7.0 and
   8.5. White noise of N cm per axis changes by about 2N cm per step, so the
   filter sits between the 1 cm and 2 cm rows.
5. **Causal test.** v4 drives, but the controller gets the true pose either only
   while the car slides (true sideways speed above 0.3 m/s) or everywhere except
   there (`RS_SLIDE_POSE`):

   | Controller gets the true pose | Seed 3 | Seed 4 | Seed 7 |
   |---|---|---|---|
   | only during slides | left track | left track | left track |
   | everywhere except slides | rollover (55 frames off) | clean | clean |

6. **Offline, on the 8.5 recording, v5 against v4 (seeds 0 to 3).** Lateral
   p99: v4 10.6 (seed 0 locks, 13 m), 0.68, 0.63, 0.63; v5 0.30, 0.32, 0.33,
   0.59. At the slide corner alone (s 215 to 232) v5 is not better: worst
   lateral 0.46 to 1.19 m against 0.41 to 0.87 m. There the scan does not prefer
   the truth over the estimate (`diagnose_lock`, seed 2), so that corner is
   weakly observable. One untuned setting, not a result.

**Correction (same day).** The `oracleN` runs applied N cm of position noise
and N/100 rad (10N mrad, not N mrad) of heading noise, so the table above mixes
in heading noise 10 times the filter's. The jitter reading drawn from it, and
the 13 to 19 mm comparison, are withdrawn. See the next section.

## 8.5 m/s^2: where it fails, and v6 registration (2026-12-15)

### Diagnosis (design seeds 3, 4, 7)

- **One corner.** Every v4 run at 8.5, including the three that finished with
  3 to 8 off-track frames, first leaves the track at s = 226 (seeds 3 to 8).
  The oracle runs mostly failed at s = 48, a different corner: they were
  probing something else.
- **Corner handover** (`RS_TRUTH_S`): with the estimate only at s 205 to 232
  and the true pose elsewhere, the car leaves the track at that corner on
  seeds 3 and 4 (seed 7 at s = 208). With the true pose only there, it gets
  through and then fails at s = 279 to 302 (12, 26 off-track frames on seeds 3
  and 4; seed 7 leaves the track at s = 279).
- **Noise kept separate** (`oracle pos= head=`): position-only white noise of
  0.5 cm is clean on all three; 1 cm leaves the track on one (s = 292) and is
  3 frames off on another. Heading-only noise of 1 mrad is clean, 10 mrad
  is 4 frames off on one.
- **The corner is sparse.** At s = 221 one to three of the filter's 90 beams
  return, and the v4 heading error is 15 to 21 mrad there.
- **Pose smoothing was tried and set aside.** A complementary smoother (odometry
  forward, pulled toward the estimate with tau 0.1 or 0.2 s) halved the step
  jitter (8 to 10 mm) and gave 1 clean, 1 marginal, 1 failed run at tau 0.1;
  tau 0.2 was worse. Seed 3 failed at s = 226 as before. `PoseSmoother` stays
  in `rstack/localise.py` with its test; it is not part of v6.
- **v6 design check.** v6 = v4 plus `min_returns=30`: when fewer than 30 of the
  90 beams return, add evenly spaced returning beams from the full 1080 scan up
  to 30 (hit terms only, same tempering). Seeds 3 and 7: clean (flying laps
  58.04, 58.22 s); seed 4: leaves the track at s = 226, with the heading error
  already 11 to 13 mrad at s = 218 to 221 while 23 beams return. v4 on the same
  seeds left the track on all three. A partial fix at best.

### Predictions (registered before any run on these seeds)

Clean = termination 0 and no off-track frame. Fresh seeds only.

| # | Prediction | Refuted if |
|---|---|---|
| R1 | Closed loop at 8.5, seeds 9 to 20: v6 clean on at least 6 of 12; v4 clean on at most 3 of 12. | either bound missed |
| R2 | Same runs: v6's total off-track frames at most half of v4's. | more than half |
| R3 | Closed loop at 6.0 and 7.0, seeds 9 to 14: v6 clean on all 12 (v4 run alongside, no prediction). | any v6 run not clean |
| R4 | Offline rbr_v8 seeds 40 to 99: v6 fails (lateral over 1 m after 1 s) on at most 2 of 60; median lateral p99 at most v4's 0.246 + 0.02. | either bound missed |
| R5 | Offline Bristol seeds 0 to 2 (median), Spa seed 0, Red Bull Ring 5 m/s seed 0: v6 lateral p99 within 0.05 m of v4's (0.218, 0.465, 0.264). | any off by more |
| R6 | Median update under 10 ms in every run above. | any at or over |
attacks the jitter directly, or give the controller margin at 8.5.

### v6 outcome (2026-12-15)

| # | Verdict |
|---|---|
| R1 | Refuted. At 8.5, seeds 9 to 20: v6 clean on 0 of 12, v4 on 3 of 12. |
| R2 | Refuted. Off-track frames: v6 1333, v4 1151. |
| R3 | Refuted. v6 not clean on 5 of 12 (7.0: 4 of 6 leave the track; 6.0: 1 of 6). v4 clean on all 12. |
| R4 | Refuted. Offline seeds 40 to 99: v6 fails on 4 of 60 (52, 57, 60, 81; v4 52, 60); median lateral p99 0.347 against v4's 0.246. |
| R5 | Refuted by Red Bull Ring 5 m/s: 0.354 against 0.264. Bristol median 0.249 (0.218), Spa 0.449 (0.465) within bounds. |
| R6 | Supported. Median update at most 6.6 ms. |

**Reading.** The trigger was broader than intended: fewer than 30 of the 90
beams return on 93% of steps (v4, 7.0, seed 9), so v6 added full-scan beams
almost all the time, not only at the sparse corner. What is refuted is "extra
beams whenever fewer than 30 return", and that made the filter worse
everywhere, including at speeds v4 handles cleanly (the v6 failures at 6.0 and
7.0 start at s = 187 to 225 with 0.5 to 2.1 m of estimate error). The
2-of-3 design result did not hold up on fresh seeds. A likely reason,
unchecked: the added beams are neighbours on the same few wall patches, so
their errors are correlated, and counting 30 of them as independent makes the
weights overconfident. v4 stays the default; v6 stays in `FILTERS` only
because its rows reference it. Extra beams only at s = 221 itself is untested.

On the fresh seeds 9 to 20, v4's 8.5 failures start at s = 225 to 227 on 7 of
9 and at s = 279 or 299 on 2. Over all 18 v4 seeds at 8.5: 3 clean, 5 with 1 to
8 off-track frames, 10 leave the track. The design-seed handover showed that
getting through s = 226 alone does not give a clean lap (all three then failed
at s = 279 to 302). 8.5 is unfixed.

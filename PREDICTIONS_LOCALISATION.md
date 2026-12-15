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

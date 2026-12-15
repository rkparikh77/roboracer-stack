# Lidar localisation: predictions before building

Written 2026-12-15, after the observability check (`observability.py`) and before
any filter code, recording or closed-loop run. Simulation only.

## Setup, fixed now

- **Sensors the estimator may read:** the simulator's 2-D lidar (1080 beams,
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

## Setup change made before any scoring

The first recordings integrated only the gyro axis normal to the car's floor. On
Bristol's banked turns that axis sees only part of the turn about the vertical,
so both dead reckoning and the filter lost track (errors of 8 to 16 m). The yaw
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
with no added noise (wheel slip and the gyro's one-step lag alone), 6.8 m at
the default bias, 28.5 m at 0.01 rad/s. Particle filter: 0.30 m at the default,
0.40 m at 3% scale error, 24.2 m at 0.01 rad/s bias (it loses track).

Closed loop, Red Bull Ring, 8 m/s cap: at 6.0, 7.0 and 8.5 the car hits a wall at
the first corner (s = 44 m, t = 6.4 s) with the estimate 1.5 m off. The error
comes from the launch down the blind start straight: wheel speed reads high while
the tyres slip.

| # | Verdict | Evidence |
|---|---|---|
| L1 | Supported | dead reckoning 6.82 m (8 m/s) and 13.9 m (5 m/s) from the truth after one lap |
| L2 | Refuted | Bristol 0.058 m, but Spa 0.39 m |
| L3 | Refuted | the maximum (1.10 and 2.15 m) is not inside a blind stretch: the error grows there (about 22 mm per 0.2 s) and decays about ten times more slowly after, so it peaks just after one |
| L4 | Refuted | Red Bull Ring lateral is larger (2.11 against 1.87 m at 8 m/s; 1.03 against 0.56 at 5 m/s) |
| L5 | Refuted | median 16.7 to 113.6 ms; the cost grows with open space near walls, where rays take many short steps |
| L6 | Refuted | collision at the first corner at every limit |
| L7 | Supported, trivially | no limit gives a clean lap |

## Reading (post hoc)

- The lidar is worth 10 to 100 times less error than odometry alone, but on
  these open circuits the filter as specified is not good enough to drive on.
- Two failure modes are visible in the traces. Wheel slip under hard
  acceleration and braking pushes the estimate along the track faster than
  the motion model's 3% speed noise allows. And once the particles have all
  drifted a metre off, none is near the truth, so returning scans correct the
  estimate slowly (particle deprivation).
- The pre-registered limits stay as written. Fixes are a new step with new
  predictions.

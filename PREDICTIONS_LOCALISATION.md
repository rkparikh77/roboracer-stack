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

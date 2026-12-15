# Predictions, written before the racing line and MPC exist

Written 2026-12-15, after the car identification and the Bristol grip sweep, and
before the Red Bull Ring sweep finished, before any racing line was computed and
before any MPC code was written. Simulation only (RoboRacer Sim `v0.1`, commit
`5f47d6c`, MuJoCo/MJX on CPU).

## What is already known

- Stock pure pursuit laps Bristol in 24.2 s (flying). With its speed caps lifted
  it laps in 18.1 s, and lateral acceleration never passes 2.8 m/s^2: Bristol is
  close to flat-out at the car's ~4.9 m/s top speed.
- Stock pure pursuit covers about 414 to 420 m in 120 s on all three circuits,
  so it is limited by its 3.75 m/s cap, not by corners.
- Open-loop circles reached 6 to 8 m/s^2 lateral acceleration, with up to
  1.8 m/s of side slip. Kinematic curvature holds to about 4% at 1 m/s.
- Acceleration from rest is about 7 m/s^2; 90% of top speed in 0.66 s.
- The simulator is deterministic apart from a ~5 cm spawn jitter, so repeated
  seeds are a repeatability check, not statistical evidence.

## Design

Two lines (track centre line, minimum-curvature line) times two controllers
(the simulator's pure pursuit, my MPC), all four using the same speed-profile
generator with the same acceleration limits. Stock pure pursuit is reported
separately as the "as shipped" reference. Metrics: flying lap time, peak
distance from the intended line, off-track frames, crashes.

## Predictions

| # | Prediction | Refuted if |
|---|---|---|
| P1 | On Bristol the four configurations finish within 3% of each other in flying lap time. | spread > 3% |
| P2 | On Red Bull Ring and Spa the minimum-curvature line is 3% to 10% faster than the centre line under the same controller and limits. | gain < 3% or > 10% on either circuit, for either controller |
| P3 | Lifting the stock speed caps (stock pure pursuit to pure pursuit with the shared profile, centre line) cuts lap time by more than 20% on every circuit, and is the largest of the three effects (profile, line, controller). | < 20% anywhere, or another effect is larger |
| P4 | On the same line and profile, MPC and pure pursuit lap within 2% of each other, but MPC's peak distance from the line is at least 30% lower on Red Bull Ring and Spa. | lap gap > 2%, or error reduction < 30% on either |
| P5 | The highest lateral-acceleration limit at which a lap is completed with no off-track frames is higher for MPC than for pure pursuit on Red Bull Ring, and MPC's best clean lap is 1% to 5% faster. | limits equal or reversed, or gain outside 1% to 5% |
| P6 | The MPC uses a kinematic bicycle model, so its peak line error at the highest clean limit is more than twice its error at half that limit. | ratio <= 2 |
| P7 | Median MPC solve time is under the 20 ms control period on this Mac's CPU; the 99th percentile is under 40 ms. | either bound exceeded |

## What would change the plan

- If P6 holds strongly (error grows fast with slip), the next step is a dynamic
  bicycle model identified from the logged circles, not more tuning.
- If MPC is no better than pure pursuit on tracking error anywhere, that is the
  result and it gets reported as such.

## Extension: raised speed cap (added 2026-12-15, before any run above 5 m/s)

Added after the offline line computation showed that at the stock 5 m/s cap the
profile-predicted gain from the better line is only about 1.5% (Red Bull Ring
90.0 s to 88.5 s at 6 m/s^2), because the car is limited by top speed, not grip.
P2 is therefore expected to be refuted at the stock cap; it stays as written.
At the time of writing, the Bristol four-way comparison had run and the Red Bull
Ring and Spa comparisons had not finished. Nothing had been run above 5 m/s.

The simulator's own teleop mode raises the cap to 10 m/s, so a higher cap is a
supported condition. The extension uses `maximum_target_speed = 8` on Red Bull
Ring, with acceleration limits re-measured at that cap first.

| # | Prediction | Refuted if |
|---|---|---|
| E1 | At the 8 m/s cap the minimum-curvature line is 3% to 10% faster than the centre line under the same controller and limits. | gain outside 3% to 10% for either controller |
| E2 | The highest lateral-acceleration limit with a clean lap (no off-track frames, no crash) is higher for MPC than for pure pursuit, and MPC's best clean lap is 1% to 5% faster. | limits equal or reversed, or gain outside 1% to 5% |
| E3 | The kinematic MPC's peak line error at its highest clean limit is more than twice its error at half that limit. | ratio <= 2 |

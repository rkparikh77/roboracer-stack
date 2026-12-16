# roboracer-stack

Racing line, speed profile and path-tracking model-predictive control for the
1/10-scale car in [RoboRacer Sim](https://github.com/f1tenth/roboracer_sim).
Simulation only: nothing here has run on a car.

- `rstack/raceline.py`: minimum-curvature line inside the corridor and a
  friction-ellipse speed profile (forward and backward passes).
- `rstack/mpc.py`: linear time-varying MPC on a kinematic bicycle in path
  coordinates; 1 s horizon, steering limits, solved as bounded least squares
  with SciPy. Median solve under 1 ms on a laptop CPU.
- `rstack/harness.py`: runs any controller, logs every step, and times laps from
  logged positions as a check on the simulator's lap counter.
- `rstack/localise.py`: particle filter on the simulator's 2-D lidar, gyro and
  wheel speed, with dead reckoning as the baseline.
- `PREDICTIONS.md`, `PREDICTIONS_LOCALISATION.md`: what was predicted before
  building, and how it turned out.

## Main results

Flying laps on Red Bull Ring (1:10), racing line, same speed profile and speed
rule for both controllers:

| Car speed cap | Shipped pure pursuit | Pure pursuit, best clean lap | MPC, best clean lap |
|---|---|---|---|
| 5 m/s (stock) | 124.40 s | 89.92 s | 90.00 s |
| 8 m/s | not run | 58.28 s (limit 7.0 m/s^2) | 58.14 s (limit 8.5 m/s^2, highest run) |

- At the stock cap almost all of the gain is the speed profile (26%); the car is
  limited by top speed, and the controller makes no difference to lap time.
- At 8 m/s the racing line is worth about 4%.
- Reading the target speed 2.6 m ahead made the car's stiff speed loop ask for
  full drive force mid-corner, and the tyres slid. Reading it one speed-loop time
  constant (0.089 s) ahead raised pure pursuit's clean limit from 5.0 to 7.0 m/s^2
  and the MPC's from 6.0 to at least 8.5.
- With that fix the two controllers lap within 0.3% of each other. The MPC tracks
  the line tighter and stays on track at higher limits; pure pursuit is slightly
  faster where both finish. Above about 7 m/s^2 the car is out of grip, so neither
  gains much more.

`PREDICTIONS.md` has every prediction made before the runs, including the ones
that were refuted (a hill-crest explanation among them), and the limits of these
results.

## Localisation (lidar particle filter, simulation only)

The car's lidar sees almost nothing on long stretches of Red Bull Ring (the
longest blind stretch is 30.5 m). Scored offline against the truth on recordings
driven on the true pose; sideways error, 99th percentile:

| Circuit | Dead reckoning, error after one lap | Filter v1 | Filter v2 |
|---|---|---|---|
| Bristol (walls all round), three seeds | 0.71 m | 0.05 to 0.08 m | 0.13 to 0.24 m |
| Red Bull Ring, 8 m/s, three seeds | 6.8 m | 1.6 to 2.1 m | 0.19 to 0.46 m |
| Red Bull Ring, 5 m/s | 13.9 m | 1.03 m | 2.25 m |
| Spa | 41 m | 0.39 m | 0.44 m |

Filter v3 (see the next paragraphs) on the same recordings: Bristol 0.12 to 0.25, Red Bull Ring
8 m/s 0.20 to 0.36 on five of six seeds, 3.49 on one, 5 m/s 0.45, Spa 0.51.

v1 lost the truth on Red Bull Ring at 8 m/s: the particle cloud stayed a few centimetres
wide while slip and gyro bias moved the car metres away. v2 (likelihood-field
beams, slip-aware speed noise, per-particle wheel-speed scale and gyro bias)
recovers from every excursion on every recording, including five times the gyro
bias, at about 6 ms per update. It is not better everywhere: it is less precise
where walls are close, and worse than v1 on Red Bull Ring at 5 m/s. Which of its
changes matters most is not settled.

**Driving on the estimate (filter v3).** The car stands still for 1 s to
measure the gyro bias first, and carries a short-lived wheel-slip term. Before
that, the filter could pick up a wrong bias during wheelspin at the start, and
the heading then drifted on blind straights. With it, the car laps Red
Bull Ring on the estimate with no off-track frame at 6.0 and 7.0 m/s^2 on all
three seeds (flying laps 58.34 to 58.94 s; true pose 59.00 and 58.44 s), but
not at 8.5, where it runs on the true pose. Peak line error is 1.1 to 4.5 times the
true pose's. Three seeds is too few to say which of the two changes did it, and
after a blind stretch the filter can lock onto a wrong position (v3: 6 of 60
fresh offline seeds go more than 1 m off). v4 holds the gyro bias at the
calibrated value: 2 of 60 (paired test p = 0.125, not significant). Both lap
cleanly at 6.0 and 7.0 on six more seeds; v4 tracks the line worse at 6.0 and
better at 7.0, so neither is clearly better. The bias in the simulator is
constant; a real gyro's drifts, which a fixed bias would not follow. At 8.5, over 18 seeds, v4 laps
clean on 3, has 1 to 8 off-track frames on 5 and leaves the track on 10. Most
failures start at one sparse corner (s = 226, 1 to 3 of the filter's 90 beams
return), the rest near s = 280 to 300; given the true pose at the first corner,
the car gets through it and then fails at the second. A sideslip state (v5)
and adding full-scan beams whenever few return (v6) both failed; v6 was
registered and made the filter worse at every speed. Predictions, verdicts and the
full tables are in [PREDICTIONS_LOCALISATION.md](PREDICTIONS_LOCALISATION.md).

## Run

Needs a RoboRacer Sim checkout (branch `v0.1`) installed with `uv sync`, next to
this folder or pointed to by `RR`.

```bash
source env.sh
$PY -m pytest -q tests
$PY make_lines.py
$PY compare.py red_bull_ring 200 6.0
```

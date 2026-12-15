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

## Localisation (first version, does not yet work on open circuits)

The car's lidar sees almost nothing on long stretches of Red Bull Ring (the
longest blind stretch is 30.5 m). Scored offline against the truth, sideways
error, 99th percentile over three seeds:

| Circuit | Dead reckoning, error after one lap | Particle filter, sideways p99 |
|---|---|---|
| Bristol (walls all round) | 0.71 m | 0.05 to 0.08 m |
| Red Bull Ring, 8 m/s | 6.8 m | 1.6 to 2.1 m |

Driving on the estimate, the car hits a wall at Red Bull Ring's first corner. The
cause, measured: wheel slip and gyro bias drift the estimate while the particle
cloud stays a few centimetres wide, so no particle is near the truth when the
walls come back into view. The scan itself picks the true pose correctly.

## Run

Needs a RoboRacer Sim checkout (branch `v0.1`) installed with `uv sync`, next to
this folder or pointed to by `RR`.

```bash
source env.sh
$PY -m pytest -q tests
$PY make_lines.py
$PY compare.py red_bull_ring 200 6.0
```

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
- `PREDICTIONS.md`: what was predicted before building, and how it turned out.

## Main results

Flying laps on Red Bull Ring (1:10), same speed profile for every controller:

| Car speed cap | Shipped pure pursuit | Pure pursuit, racing line | MPC, racing line |
|---|---|---|---|
| 5 m/s (stock) | 124.40 s | 90.04 s | 90.10 s |
| 8 m/s, best clean lap | not run | 60.76 s | 59.02 s |

At the stock cap almost all of the gain is the speed profile, the car is limited by
top speed, and the controller makes no difference to lap time. At 8 m/s the racing
line is worth about 4%, and the MPC stays on track at a cornering limit where pure
pursuit does not. Both are limited by one corner at a hill crest. See
`PREDICTIONS.md` for the refuted predictions and the limits of these runs.

## Run

Needs a RoboRacer Sim checkout (branch `v0.1`) installed with `uv sync`; edit the
path in `env.sh`.

```bash
source env.sh
$PY -m pytest -q tests
$PY make_lines.py
$PY compare.py red_bull_ring 200 6.0
```

"""How much lateral acceleration can a path follower use? Pure pursuit on the
centre line with the speed cap lifted and the lateral-acceleration limit swept.
Simulation only."""
import json, sys
import numpy as np
from roboracer_sim.tracks import load_track
from rstack.baseline import pure_pursuit
from rstack.harness import make_env, run

track, duration = sys.argv[1], float(sys.argv[2])
L = load_track(track).reference_line.total_length
env = make_env(track, duration)
rows = []
for label, kw in [("stock", {})] + [
    (f"ay{a}", dict(maximum_lateral_acceleration=a, authored_speed_scale=3.0, maximum_speed=5.0, steering_limit=0.4189))
    for a in map(float, sys.argv[3:])
]:
    policy, _ = pure_pursuit(env, **kw)
    r = run(env, policy)
    mine = r.lap_times(L)
    rows.append(dict(config=label, termination=r.termination, sim_laps=r.sim_lap_count,
        sim_lap_times=[round(x, 2) for x in r.sim_lap_times], my_lap_times=[round(x, 2) for x in mine],
        mean_speed=round(float(r.vx.mean()), 2), max_abs_lat_err=round(float(np.abs(r.lateral_error).max()), 3),
        offroad_frac=round(float(r.offroad.mean()), 4), max_abs_vy=round(float(np.abs(r.vy).max()), 2),
        max_ay=round(float(np.percentile(np.abs(r.vx * r.yaw_rate), 99.5)), 2), ms_per_step=round(float(np.median(r.solve_ms)), 3)))
    print(json.dumps(rows[-1]), flush=True)
json.dump(rows, open(f"results/grip_sweep_{track}.json", "w"), indent=1)

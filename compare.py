"""Lines x controllers on one circuit, same speed profile for all. Simulation only.

usage: compare.py TRACK DURATION AY [CONFIG ...]   CONFIG = pp|mpc : centre|mincurv
"""
import json, sys
import numpy as np
from roboracer_sim.tracks import load_track
from rstack.baseline import pure_pursuit
from rstack.harness import make_env, run
from rstack.mpc import Line, MPCPolicy

track, duration, ay = sys.argv[1], float(sys.argv[2]), sys.argv[3]
configs = sys.argv[4:] or ["pp:centre", "mpc:centre", "pp:mincurv", "mpc:mincurv"]
L = load_track(track).reference_line.total_length
env = make_env(track, duration)
for config in configs:
    controller, line_name = config.split(":")
    csv = f"results/lines/{track}_{line_name}_ay{ay}.csv"
    line = Line.from_csv(csv)
    if controller == "pp":
        # the shared profile governs: scale 1, no extra lateral cap, full steering
        policy, _ = pure_pursuit(env, path=csv, authored_speed_scale=1.0, maximum_speed=5.0,
                                 maximum_lateral_acceleration=50.0, steering_limit=0.4189, minimum_speed=0.5)
    else:
        policy = MPCPolicy(line)
    r = run(env, policy)
    # distance from the intended line, measured the same way for both controllers
    probe = Line.from_csv(csv)
    line_error = np.array([probe.project(p)[1] for p in r.xy])
    laps = r.lap_times(L)
    flying = r.progress > L  # after the standing lap
    row = dict(track=track, ay=float(ay), controller=controller, line=line_name, termination=r.termination,
        sim_lap_times=[round(x, 2) for x in r.sim_lap_times], my_lap_times=[round(x, 2) for x in laps],
        flying_lap=round(min(laps[1:]), 2) if len(laps) > 1 else None,
        peak_line_error=round(float(np.abs(line_error[flying]).max()), 3) if flying.any() else None,
        rms_line_error=round(float(np.sqrt(np.mean(line_error[flying] ** 2))), 3) if flying.any() else None,
        offroad_frames=int(r.offroad.sum()), max_ay=round(float(np.percentile(np.abs(r.vx * r.yaw_rate), 99.5)), 2),
        max_abs_vy=round(float(np.abs(r.vy).max()), 2), mean_speed=round(float(r.vx[flying].mean()), 2) if flying.any() else None,
        steer_rate_rms=round(float(np.sqrt(np.mean(np.diff(r.action[:, 0]) ** 2)) / 0.02), 2),
        solve_ms_median=round(float(np.median(r.solve_ms)), 2), solve_ms_p99=round(float(np.percentile(r.solve_ms, 99)), 2))
    print(json.dumps(row), flush=True)
    with open(f"results/compare_{track}.jsonl", "a") as f:
        f.write(json.dumps(row) + "\n")

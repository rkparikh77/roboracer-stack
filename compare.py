"""Lines x controllers on one circuit, same speed profile for all. Simulation only.

usage: compare.py TRACK DURATION AY [CONFIG ...]   CONFIG = pp|mpc : centre|mincurv
"""
import json, sys
import numpy as np
from roboracer_sim.tracks import load_track
from rstack.baseline import pure_pursuit
from rstack.harness import gate, lap_times_from_gate, last_lap, make_env, run
from rstack.harness import body_state
from rstack.mpc import SPEED_LOOP_TAU, Line, MPCConfig, MPCPolicy, speed_command

import os
TAG = os.environ.get("RS_TAG", "")
os.makedirs("results/traces", exist_ok=True)
track, duration, ay = sys.argv[1], float(sys.argv[2]), sys.argv[3]
configs = sys.argv[4:] or ["pp:centre", "mpc:centre", "pp:mincurv", "mpc:mincurv"]
L = load_track(track).reference_line.total_length
CAP = float(os.environ.get("RS_CAP", 5.0))  # car target-speed cap
LINE_TAG = os.environ.get("RS_LINE_TAG", "")
# Both controllers read the target speed at their look-ahead point, so they must
# share this cap or they run different speed plans. 1.25 m is the simulator's
# value, set for 5 m/s; at 7+ m/s pure pursuit weaves and spins with it.
LOOKAHEAD = float(os.environ.get("RS_LOOKAHEAD", 1.25))
# "lookahead": speed read at the steering look-ahead point (the simulator's rule);
# "lead": speed read v * tau ahead, tau the speed loop's time constant.
RULE = os.environ.get("RS_SPEED_RULE", "lookahead")
env = make_env(track, duration, max_speed=CAP)

def with_lead_speed(policy, own_line):
    """Keep pure pursuit's steering; replace its speed with the shared lead rule."""

    def wrapped(state):
        action = np.array(policy(state), dtype=np.float32)
        xy, _, vx, _, _ = body_state(state)
        action[1] = speed_command(own_line, own_line.project(xy)[0], vx)
        return action

    return wrapped


for config in configs:
    controller, line_name = config.split(":")
    csv = f"results/lines/{track}_{line_name}_ay{ay}{LINE_TAG}.csv"
    line = Line.from_csv(csv)
    if controller == "pp":
        # the shared profile governs: scale 1, no extra lateral cap, full steering
        policy, _ = pure_pursuit(env, path=csv, authored_speed_scale=1.0, maximum_speed=CAP,
                                 maximum_lateral_acceleration=50.0, steering_limit=0.4189, minimum_speed=0.5, maximum_lookahead=LOOKAHEAD)
        if RULE == "lead":
            policy = with_lead_speed(policy, Line.from_csv(csv))
    else:
        policy = MPCPolicy(line, MPCConfig(maximum_lookahead=LOOKAHEAD, speed_lead_s=SPEED_LOOP_TAU if RULE == "lead" else None))
    r = run(env, policy)
    # distance from the intended line, measured the same way for both controllers
    probe = Line.from_csv(csv)
    where = np.array([probe.project(p) for p in r.xy])
    line_error = where[:, 1]
    # how far each speed command runs ahead of the plan at the car's own position;
    # this is what the speed rule changes, so it is logged as a check on the rule
    command_lead = r.action[:, 0 + 1] - probe.at(where[:, 0])[1]
    laps = r.lap_times(L)
    gate_laps = lap_times_from_gate(r.t, r.xy, *gate(env))
    np.savez_compressed(f"results/traces/{track}_{controller}_{line_name}_ay{ay}{TAG}.npz", t=r.t, xy=r.xy, vx=r.vx, vy=r.vy, yaw_rate=r.yaw_rate, action=r.action, line_error=line_error, offroad=r.offroad)
    flying = last_lap(r.xy, *gate(env))
    row = dict(cap=CAP, lookahead=LOOKAHEAD, speed_rule=RULE, track=track, ay=float(ay), controller=controller, line=line_name, termination=r.termination,
        sim_lap_times=[round(x, 2) for x in r.sim_lap_times], my_lap_times=[round(x, 2) for x in laps], gate_lap_times=[round(x, 2) for x in gate_laps],
        flying_lap=round(r.sim_lap_times[-1], 2) if len(r.sim_lap_times) > 1 else None,
        peak_line_error=round(float(np.abs(line_error[flying]).max()), 3) if flying.any() else None,
        rms_line_error=round(float(np.sqrt(np.mean(line_error[flying] ** 2))), 3) if flying.any() else None,
        command_lead_p99=round(float(np.percentile(command_lead, 99)), 2),
        offroad_frames=int(r.offroad.sum()), max_ay=round(float(np.percentile(np.abs(r.vx * r.yaw_rate), 99.5)), 2),
        max_abs_vy=round(float(np.abs(r.vy).max()), 2), mean_speed=round(float(r.vx[flying].mean()), 2) if flying.any() else None,
        steer_rate_rms=round(float(np.sqrt(np.mean(np.diff(r.action[:, 0]) ** 2)) / 0.02), 2),
        solve_ms_median=round(float(np.median(r.solve_ms)), 2), solve_ms_p99=round(float(np.percentile(r.solve_ms, 99)), 2))
    print(json.dumps(row), flush=True)
    with open(f"results/compare_{track}{TAG}.jsonl", "a") as f:
        f.write(json.dumps(row) + "\n")

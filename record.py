"""Record a run for offline localisation: truth, scan, gyro, wheel speed.

The MPC drives on the true pose (lead speed rule). Simulation only.
usage: record.py TRACK CAP AY LINE_TAG DURATION OUT
"""
import sys
import jax
import numpy as np
from rstack.harness import DT, Sensors, body_state, make_env
from rstack.mpc import SPEED_LOOP_TAU, Line, MPCConfig, MPCPolicy

track, cap, ay, line_tag, duration, out = sys.argv[1], float(sys.argv[2]), sys.argv[3], sys.argv[4], float(sys.argv[5]), sys.argv[6]
env = make_env(track, duration, max_speed=cap, lidar=True)
sensors = Sensors(env)
csv = f"results/lines/{track}_mincurv_ay{ay}{line_tag}.csv"
policy = MPCPolicy(Line.from_csv(csv), MPCConfig(speed_lead_s=SPEED_LOOP_TAU))
reset, step = jax.jit(env.reset), jax.jit(env.step)
_, state = reset(jax.random.PRNGKey(0))
truth, scans, gyro, speed, offroad = [], [], [], [], []
x0 = body_state(state)
for i in range(int(env.config.max_steps)):
    action = np.asarray(policy(state), np.float32)
    _, state, _, done, info = step(jax.random.fold_in(jax.random.PRNGKey(0), i + 1), state, action)
    scan, g, v = sensors.read(state)
    xy, yaw, vx, _, _ = body_state(state)
    truth.append((xy[0], xy[1], yaw, vx)); scans.append(scan.astype(np.float32)); gyro.append(g); speed.append(v); offroad.append(bool(info.offroad))
    if bool(done):
        break
np.savez_compressed(out, start=np.array([x0[0][0], x0[0][1], x0[1]]), truth=np.array(truth), scans=np.array(scans),
                    gyro=np.array(gyro), speed=np.array(speed), offroad=np.array(offroad), line=csv, max_range=env.config.lidar.max_range)
print(out, "steps", len(truth), "offroad frames", int(np.sum(offroad)), flush=True)

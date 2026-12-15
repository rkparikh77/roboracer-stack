"""What limits grip at Red Bull Ring s = 141 m? Logs tyre load, surface and slip.
Simulation only. usage: diagnose_crest.py pp|mpc AY"""
import sys
import jax, mujoco
import numpy as np
from rstack.baseline import pure_pursuit
from rstack.harness import DT, body_state, make_env
from rstack.mpc import Line, MPCConfig, MPCPolicy

controller, ay = sys.argv[1], sys.argv[2]
csv = f"results/lines/red_bull_ring_mincurv_ay{ay}_v8.csv"
env = make_env("red_bull_ring", 60.0, max_speed=8.0)
line = Line.from_csv(csv)
if controller == "mpc":
    policy = MPCPolicy(line, MPCConfig(maximum_lookahead=2.6))
else:
    policy, _ = pure_pursuit(env, path=csv, authored_speed_scale=1.0, maximum_speed=8.0, maximum_lateral_acceleration=50.0,
                             steering_limit=0.4189, minimum_speed=0.5, maximum_lookahead=2.6)
model = env.model_mujoco
mass = float(model.body_subtreemass[1])
data = mujoco.MjData(model)
reset, step = jax.jit(env.reset), jax.jit(env.step)
_, state = reset(jax.random.PRNGKey(0))
probe = Line.from_csv(csv)
rows = []
for i in range(int(36 / DT)):
    _, state, _, done, info = step(jax.random.fold_in(jax.random.PRNGKey(0), i + 1), state, np.asarray(policy(state), np.float32))
    xy, yaw, vx, vy, r = body_state(state)
    s, e, _ = probe.project(xy)
    vz = float(np.asarray(state.data.qvel)[2])
    rows.append((i * DT, s, e, vx, vy, r, vz, float(np.asarray(state.data.qpos)[2]), *np.asarray(info.wheel_surface_ids).ravel()[:4], float(np.min(np.asarray(info.surface_traction)))))
    if bool(done):
        break
a = np.array(rows)
np.save(f"results/diagnose_{controller}_{ay}.npy", a)
az = np.gradient(np.convolve(a[:, 6], np.ones(3) / 3, "same"), DT)
print(f"{controller} ay {ay}: mass {mass:.2f} kg, surfaces {[m.name + ':' + str(m.traction_scale) for m in env.track_spec.surface_materials] if hasattr(env.track_spec, 'surface_materials') else '?'}")
for lo, hi in ((134, 146), (214, 224)):
    print(f"  s {lo}-{hi}:   s    err   vx    vy   ay   az(vertical)  load/g  traction  wheel surfaces")
    for s0 in np.arange(lo, hi, 1.0):
        j = np.flatnonzero((a[:, 1] >= s0) & (a[:, 1] < s0 + 1.0))
        if len(j):
            m = a[j].mean(0)
            print(f"           {s0:6.0f} {m[2]:+.2f} {m[3]:5.2f} {m[4]:+.2f} {abs(m[3]*m[5]):5.2f} {az[j].mean():+6.2f}       {1+az[j].mean()/9.81:.2f}   {a[j,12].min():.2f}    {sorted(set(a[j,8:12].astype(int).ravel().tolist()))}")

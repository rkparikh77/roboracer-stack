"""Identify the simulated car: acceleration, braking, grip limit, steering response.

Open-loop inputs on the flat debug track; simulation only.
"""
import json
import numpy as np
from roboracer_sim.tracks import load_track
from rstack.harness import DT, make_env, run

spec = load_track("flat_debug")
b = spec.bounds
print("flat_debug bounds", b.x_min, b.x_max, b.y_min, b.y_max, "lap", spec.reference_line.total_length)
env = make_env("flat_debug", duration=40.0, allow_offroad=True)
out = {}; TA = 2.0  # s of full acceleration before braking (the flat map is small)


def scripted(fn):
    k = [0]
    def policy(state):
        a = fn(k[0] * DT); k[0] += 1
        return np.array(a, dtype=np.float32)
    return policy

# A: speed step 0 -> 5 m/s for 4 s, then 0
r = run(env, scripted(lambda t: (0.0, 5.0 if t < TA else 0.0)), max_steps=int(6 / DT))
ax = np.gradient(r.vx, DT)
print("A", r.termination, len(r.t), r.xy[0], r.xy[-1], r.vx.max()); i4 = min(int(TA / DT), len(r.t) - 2)
out["A_termination"] = r.termination
out["top_speed"] = float(r.vx[:i4].max())
out["max_accel"] = float(np.percentile(ax[:i4], 99))
out["t_to_90pct"] = float(r.t[np.argmax(r.vx > 0.9 * r.vx[:i4].max())])
out["max_brake"] = float(-np.percentile(ax[i4:], 1))
out["t_brake_to_0.3"] = float(r.t[i4 + np.argmax(r.vx[i4:] < 0.3)] - TA) if (r.vx[i4:] < 0.3).any() else None
np.savez("results/sysid_A.npz", t=r.t, vx=r.vx, action=r.action)

# B: constant steering, slow speed ramp 0.5 -> 5 m/s over 25 s: find the grip limit
out["B"] = []
for delta in (0.10, 0.20, 0.30, 0.40):
    r = run(env, scripted(lambda t, d=delta: (d, min(0.5 + 0.18 * t, 5.0))), max_steps=int(27 / DT))
    ay = r.vx * r.yaw_rate
    kin = np.tan(delta) / 0.325  # kinematic curvature
    curv = r.yaw_rate / np.maximum(r.vx, 0.3)
    low = (r.vx > 0.8) & (r.vx < 1.2)
    out["B"].append({
        "delta": delta, "termination": r.termination, "steps": len(r.t),
        "ay_max": float(np.percentile(np.abs(ay), 99.5)),
        "vx_at_ay_max": float(r.vx[np.argmax(np.abs(ay))]),
        "curvature_ratio_at_1mps": float(np.median(curv[low]) / kin) if low.any() else None,
        "vx_max": float(r.vx.max()), "vy_abs_max": float(np.abs(r.vy).max()),
    })
    np.savez(f"results/sysid_B_{delta:.2f}.npz", t=r.t, vx=r.vx, vy=r.vy, r=r.yaw_rate, action=r.action)

# C: steering step 0 -> 0.15 rad at 2.5 m/s: yaw-rate lag
r = run(env, scripted(lambda t: (0.0 if t < 3.0 else 0.15, 2.5)), max_steps=int(6 / DT))
i3 = int(3.0 / DT)
final = float(np.median(r.yaw_rate[-50:]))
rise = r.yaw_rate[i3:]
out["C_termination"] = r.termination
out["C_yaw_rate_final"] = final
out["C_kinematic_yaw_rate"] = float(np.median(r.vx[-50:]) * np.tan(0.15) / 0.325)
out["C_t63"] = float(np.argmax(rise > 0.63 * final) * DT)
out["C_t90"] = float(np.argmax(rise > 0.90 * final) * DT)
np.savez("results/sysid_C.npz", t=r.t, vx=r.vx, r=r.yaw_rate)
json.dump(out, open("results/sysid.json", "w"), indent=1)
print(json.dumps(out, indent=1))

"""Identify the simulated car: acceleration, braking, steering response, grip.

Acceleration and braking run on Red Bull Ring's opening straight with the MPC
holding the line; steering steps on Bristol and constant-steering circles on the
flat debug oval are open loop. Simulation only.
Writes results/sysid.json.
"""
import json
import numpy as np
from rstack.harness import DT, make_env, run

out = {}


def scripted(fn):
    k = [0]

    def policy(state):
        a = fn(k[0] * DT)
        k[0] += 1
        return np.array(a, dtype=np.float32)

    return policy


def between(t, v, lo, hi, rising=True):
    """Mean acceleration magnitude between two speeds (m/s^2), or None."""
    if rising:
        if v.max() <= hi:
            return None
        a, b = np.argmax(v > lo), np.argmax(v > hi)
    else:
        a, b = np.argmax(v < hi), np.argmax(v < lo)
        if v.min() >= lo or b <= a:
            return None
    return round(float((hi - lo) / (t[b] - t[a])), 2)


def held_straight(cap, brake_at):
    """Full throttle then full brake with the MPC steering, on Red Bull Ring's
    40 m opening straight (open-loop runs drift off line and spin)."""
    from rstack.mpc import Line, MPCPolicy

    env = make_env("red_bull_ring", 30.0, max_speed=cap)
    steering = MPCPolicy(Line.from_csv("results/lines/red_bull_ring_centre_ay6.0.csv"))
    clock = scripted(lambda t: (0.0, cap if t < brake_at else 0.0))

    def policy(state):
        return np.array((steering(state)[0], clock(state)[1]), dtype=np.float32)

    return run(env, policy, max_steps=int((brake_at + 2.0) / DT))


for cap, brake_at, bands, top in (
    (5.0, 2.0, ((0.5, 4.0),), 4.0),
    (8.0, 3.0, ((0.5, 5.0), (5.0, 6.5), (6.5, 7.5)), 7.0),
):
    r = held_straight(cap, brake_at)
    i = int(brake_at / DT)
    out[f"cap_{cap:g}"] = {
        "offroad_frames": int(r.offroad.sum()),
        "max_side_slip_speed": round(float(np.abs(r.vy).max()), 2),
        "top_speed_reached": round(float(r.vx.max()), 2),
        "accel": {f"{lo}-{hi}": between(r.t[:i], r.vx[:i], lo, hi) for lo, hi in bands},
        "brake": {f"{hi}-{lo}": between(r.t[i:], r.vx[i:], lo, hi, rising=False) for lo, hi in ((1.0, top), (4.0, top)) if hi > lo},
    }

bristol = make_env("bristol_motor_speedway", 30.0, allow_offroad=True)
for speed, steer in ((2.5, 0.10), (4.5, 0.05)):
    r = run(bristol, scripted(lambda t: (steer if t >= 1.2 else 0.0, speed)), max_steps=int(2.0 / DT))
    i = int(1.2 / DT)
    yaw = r.yaw_rate[i:]
    final = float(np.median(yaw[-10:]))
    out[f"steer_step_{speed:g}mps_{steer:g}rad"] = {
        "yaw_rate": round(final, 3),
        "ratio_to_kinematic": round(final / float(np.median(r.vx[-10:]) * np.tan(steer) / 0.325), 3),
        "t63_s": round(float(np.argmax(yaw > 0.63 * final) * DT), 3),
    }

env = make_env("flat_debug", duration=40.0, allow_offroad=True)
out["circles"] = []
for steer in (0.20, 0.30, 0.40):
    r = run(env, scripted(lambda t: (steer, min(0.5 + 0.18 * t, 5.0))), max_steps=int(27 / DT))
    curvature = r.yaw_rate / np.maximum(r.vx, 0.3)
    slow = (r.vx > 0.8) & (r.vx < 1.2)
    out["circles"].append({
        "steer": steer, "termination": r.termination,
        "lateral_accel_p99.5": round(float(np.percentile(np.abs(r.vx * r.yaw_rate), 99.5)), 2),
        "curvature_ratio_at_1mps": round(float(np.median(curvature[slow]) / (np.tan(steer) / 0.325)), 3),
        "max_side_slip_speed": round(float(np.abs(r.vy).max()), 2),
    })
json.dump(out, open("results/sysid.json", "w"), indent=1)
print(json.dumps(out, indent=1))

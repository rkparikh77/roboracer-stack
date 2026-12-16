"""Drive the MPC on the particle filter's estimate instead of the true pose.

The controller gets the filter's (x, y, yaw) and the noisy wheel speed; the true
pose is used only to score. Simulation only.
usage: drive_localised.py TRACK CAP AY LINE_TAG DURATION [v1|v2|v3|v3_nocal|v3_noslip|v4|v5|oracleN] [seed=0] [smooth=TAU]
smooth=TAU: the controller gets the estimate through PoseSmoother(TAU) instead of raw.
RS_SLIDE_POSE (env, the causal test at the grip limit): "truth" hands the controller the true pose only while the true
sideways speed exceeds 0.3 m/s; "estimate" hands it the true pose everywhere except there.
oracleN: the controller gets the true pose plus white noise of N cm in x and y and N/100 rad (10N mrad) in yaw.
oracle with pos=CM head=MRAD: the same, with position and heading noise set separately.
RS_TRUTH_S=A:B (env): the controller gets the true pose while the car's track position s is in [A, B]; !A:B: outside it.
"""
import json
import os
import sys
import time

import jax
import numpy as np
from roboracer_sim.lidar import build_lidar_tables
from rstack.harness import DT, Sensors, body_state, gate, lap_times_from_gate, last_lap, make_env
from rstack.localise import FILTERS, HOLD_STEPS, OdometryNoise, ParticleFilter, ParticleFilterV2, PoseSmoother
from rstack.mpc import SPEED_LOOP_TAU, Line, MPCConfig, MPCPolicy

track, cap, ay, line_tag, duration = sys.argv[1], float(sys.argv[2]), sys.argv[3], sys.argv[4], float(sys.argv[5])
kind = sys.argv[6] if len(sys.argv) > 6 else "v1"
opts = dict(a.split("=") for a in sys.argv[7:])
seed, smooth = int(opts.get("seed", 0)), float(opts.get("smooth", 0))
oracle_pos, oracle_head = float(opts.get("pos", 0)) / 100.0, float(opts.get("head", 0)) / 1000.0
noise = OdometryNoise()
rng = np.random.default_rng(seed)
env = make_env(track, duration, max_speed=cap, lidar=True)
sensors = Sensors(env)
arrays = env.track_spec.to_numpy()
tables = build_lidar_tables(np.asarray(arrays.heightfield_m, np.float32), np.asarray(arrays.origin_xy), np.asarray(arrays.cell_size_xy), env.config.lidar)
config, calibrate = FILTERS.get(kind, (None, False))
slide_pose = os.environ.get("RS_SLIDE_POSE", "")
oracle = float(kind[6:]) / 100.0 if kind.startswith("oracle") and kind[6:] else None
truth_s = os.environ.get("RS_TRUTH_S", "")
pf = ParticleFilterV2(tables, env.config.lidar, config, seed=seed) if config else ParticleFilter(tables, env.config.lidar, seed=seed)
csv = f"results/lines/{track}_mincurv_ay{ay}{line_tag}.csv"
mpc = MPCPolicy(Line.from_csv(csv), MPCConfig(speed_lead_s=SPEED_LOOP_TAU))
probe = Line.from_csv(csv)
reset, step = jax.jit(env.reset), jax.jit(env.step)
_, state = reset(jax.random.PRNGKey(0))
bias, step_index = 0.0, 0
if calibrate:  # stand still and average the gyro (it reads bias plus noise)
    readings = []
    for step_index in range(1, HOLD_STEPS + 1):
        _, state, *_ = step(jax.random.fold_in(jax.random.PRNGKey(0), step_index), state, np.zeros(2, np.float32))
        readings.append(sensors.read(state)[1] + noise.gyro_bias + noise.gyro_sigma * rng.standard_normal())
    bias = float(np.mean(readings))
xy0, yaw0, *_ = body_state(state)
if config:
    pf.reset(xy0[0], xy0[1], yaw0, bias=bias)  # known start pose
else:
    pf.reset(xy0[0], xy0[1], yaw0)
estimate, speed = (xy0[0], xy0[1], yaw0), 0.0
smoother = PoseSmoother(smooth) if smooth > 0 else None
truth, est, lap_times, offroad, update_ms, states = [], [], [], [], [], []
for i in range(step_index, int(env.config.max_steps)):
    action = np.array(mpc.control(np.array(estimate[:2]), estimate[2], speed), np.float32)
    _, state, _, done, info = step(jax.random.fold_in(jax.random.PRNGKey(0), i + 1), state, action)
    scan, gyro, wheel = sensors.read(state)
    gyro += noise.gyro_bias + noise.gyro_sigma * rng.standard_normal()
    speed = wheel * (1 + noise.speed_scale) + noise.speed_sigma * rng.standard_normal()
    t0 = time.perf_counter()
    estimate = pf.step(scan, speed, gyro)
    if smoother is not None:
        estimate = smoother.step(estimate, speed, gyro - bias)
    if oracle is not None:
        txy, tyaw, *_ = body_state(state)
        estimate = (txy[0] + oracle * rng.standard_normal(), txy[1] + oracle * rng.standard_normal(), tyaw + oracle * rng.standard_normal())
    if kind == "oracle":
        txy, tyaw, *_ = body_state(state)
        estimate = (txy[0] + oracle_pos * rng.standard_normal(), txy[1] + oracle_pos * rng.standard_normal(), tyaw + oracle_head * rng.standard_normal())
    if truth_s:
        txy, tyaw, *_ = body_state(state)
        a, b = map(float, truth_s.lstrip("!").split(":"))
        if (a <= probe.project(txy)[0] <= b) != truth_s.startswith("!"):
            estimate = (txy[0], txy[1], tyaw)
    if slide_pose:
        txy, tyaw, _, tvy, _ = body_state(state)
        if (abs(tvy) > 0.3) == (slide_pose == "truth"):
            estimate = (txy[0], txy[1], tyaw)
    update_ms.append((time.perf_counter() - t0) * 1e3)
    xy, yaw, vx, *_ = body_state(state)
    truth.append((xy[0], xy[1], yaw)); est.append(estimate); offroad.append(bool(info.offroad))
    if config:  # filter's own state for diagnosis: mean scale, mean bias, position spread, returning beams it uses, true speed
        w = pf.weights
        states.append((w @ pf.particles[:, 3], w @ pf.particles[:, 4], float(np.sqrt(w @ np.sum((pf.particles[:, :2] - w @ pf.particles[:, :2]) ** 2, axis=1))),
                       int(np.sum(np.asarray(scan)[pf.beam_index] < env.config.lidar.max_range - 0.5)), float(vx), speed))
    if bool(info.lap_completed):
        lap_times.append(float(info.last_lap_time))
    if bool(done):
        break
truth, est = np.array(truth), np.array(est)
line_error = np.array([probe.project(p)[1] for p in truth[:, :2]])
flying = last_lap(truth[:, :2], *gate(env))
position_error = np.hypot(*(est[:, :2] - truth[:, :2]).T)
row = dict(track=track, cap=cap, ay=float(ay), seed=seed, calibrated_bias=round(bias, 5), controller="mpc", pose="oracle" if kind.startswith("oracle") else "particle_filter", oracle_pos_cm=opts.get("pos"), oracle_head_mrad=opts.get("head"), truth_s=truth_s or None, slide_pose=slide_pose or None, smooth=smooth or None, filter=kind, termination=str(info.termination_code),
           sim_lap_times=[round(x, 2) for x in lap_times], flying_lap=round(lap_times[-1], 2) if len(lap_times) > 1 else None,
           gate_lap_times=[round(x, 2) for x in lap_times_from_gate(np.arange(1, len(truth) + 1) * DT, truth[:, :2], *gate(env))],
           peak_line_error=round(float(np.abs(line_error[flying]).max()), 3) if flying.any() else None,
           offroad_frames=int(np.sum(offroad)), steps=len(truth),
           position_error_p99=round(float(np.percentile(position_error[50:], 99)), 3), position_error_max=round(float(position_error[50:].max()), 3),
           bias_state_10s=round(float(states[500 - step_index][1]), 5) if len(states) > 500 else None, bias_state_end=round(float(states[-1][1]), 5) if states else None,
           update_ms_median=round(float(np.median(update_ms[20:])), 1), update_ms_p99=round(float(np.percentile(update_ms[20:], 99)), 1))
print(json.dumps(row), flush=True)
with open("results/closed_loop_localised.jsonl", "a") as f:
    f.write(json.dumps(row) + "\n")
tag = (f"_sm{smooth}" if smooth else "") + (f"_slide{slide_pose}" if slide_pose else "") + (f"_truths{truth_s}" if truth_s else "")
if kind == "oracle":
    tag += f"_pos{opts.get('pos', 0)}head{opts.get('head', 0)}"
np.savez_compressed(f"results/traces/{track}_mpc_pf{kind}{tag}_ay{ay}{line_tag}_seed{seed}.npz", truth=truth, est=est, line_error=line_error, offroad=np.array(offroad), states=np.array(states))

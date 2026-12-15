"""Score dead reckoning and the particle filter on a recorded run. Simulation only.

usage: evaluate_localisation.py RECORDING TRACK [pf] [bias=0.003] [scale=0.01] [seed=0] [filter=v1|v2|v2_v1motion|v3|v3_nocal|v3_noslip]
Appends one JSON row per method to results/localisation.jsonl.
"""
import json
import sys
import time

import numpy as np
from roboracer_sim.config import LidarConfig
from roboracer_sim.lidar import build_lidar_tables
from roboracer_sim.tracks import load_track
from rstack.localise import FILTERS, HOLD_STEPS, OdometryNoise, ParticleFilter, ParticleFilterV2, dead_reckon, noisy_odometry
from rstack.mpc import Line

path, track = sys.argv[1], sys.argv[2]
options = dict(a.split("=") for a in sys.argv[3:] if "=" in a)
run_pf = "pf" in sys.argv[3:]
noise = OdometryNoise(gyro_bias=float(options.get("bias", 0.003)), speed_scale=float(options.get("scale", 0.01)))
seed = int(options.get("seed", 0))
kind = options.get("filter", "v1")
rec = np.load(path)
truth, start = rec["truth"], rec["start"]
gyro, speed = noisy_odometry(rec["gyro"], rec["speed"], noise, seed)
line = Line.from_csv(str(rec["line"]))

# which recorded positions the lidar is blind at (from observability.py)
obs = np.load(f"results/observability_{track}.npz")
obs_line = Line.from_csv(f"results/lines/{track}_mincurv_ay6.0{'_v8' if track == 'red_bull_ring' else ''}.csv")
blind_s = obs["s"][(obs["along"] == 0) | (obs["lateral"] == 0)]


def frame_errors(est):
    """Along-track, lateral and heading error of each estimate, in the line's frame at the truth."""
    rows = []
    line._hint = None
    for (tx, ty, tyaw, _), (ex, ey, eyaw) in zip(truth, est):
        _, _, heading = line.project(np.array([tx, ty]))
        d = np.array([ex - tx, ey - ty])
        rows.append((d @ [np.cos(heading), np.sin(heading)], d @ [-np.sin(heading), np.cos(heading)], (eyaw - tyaw + np.pi) % (2 * np.pi) - np.pi))
    return np.array(rows)


def blind_at(i):
    obs_line._hint = None
    s = obs_line.project(truth[i, :2])[0]
    return bool(np.any(np.abs(blind_s - s) <= 0.5))


def lap_index():
    """First step at which the car has driven one line length."""
    travelled = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(truth[:, :2], axis=0), axis=1))]
    hit = np.flatnonzero(travelled >= line.length)
    return int(hit[0]) if len(hit) else len(truth) - 1


def summary(method, est, extra):
    e = frame_errors(est)
    use = slice(50, None)  # from 1 s on
    lat, along = np.abs(e[use, 1]), np.abs(e[use, 0])
    worst = int(np.argmax(np.abs(e[:, 1]) * (np.arange(len(e)) >= 50)))
    k = lap_index()
    row = dict(track=track, recording=path, method=method, filter=kind if method != "dead_reckoning" else None, bias=noise.gyro_bias, scale=noise.speed_scale, seed=seed,
               steps=len(truth), lateral_p99=round(float(np.percentile(lat, 99)), 3), lateral_max=round(float(lat.max()), 3),
               along_p99=round(float(np.percentile(along, 99)), 3), along_max=round(float(along.max()), 3),
               heading_p99=round(float(np.percentile(np.abs(e[use, 2]), 99)), 4),
               position_error_after_one_lap=round(float(np.hypot(*e[k, :2])), 3),
               worst_lateral_time=round(worst * 0.02, 2), worst_lateral_in_blind_stretch=blind_at(worst), **extra)
    print(json.dumps(row), flush=True)
    with open("results/localisation.jsonl", "a") as f:
        f.write(json.dumps(row) + "\n")
    np.save(f"results/raw/{path.split('/')[-1][:-4]}_{method}{'_' + kind if method != 'dead_reckoning' else ''}_b{noise.gyro_bias}_s{noise.speed_scale}_seed{seed}.npy", e)


summary("dead_reckoning", dead_reckon(*start, gyro, speed), {})
if run_pf:
    spec = load_track(track); arrays = spec.to_numpy()
    lidar = LidarConfig(enabled=True)
    tables = build_lidar_tables(np.asarray(arrays.heightfield_m, np.float32), np.asarray(arrays.origin_xy), np.asarray(arrays.cell_size_xy), lidar)
    if kind == "v1":
        pf = ParticleFilter(tables, lidar, seed=seed); pf.reset(*start)
    else:
        config, calibrate = FILTERS[kind]
        pf = ParticleFilterV2(tables, lidar, config, seed=seed)
        # recordings have no standstill hold: draw its gyro samples from the same noise model
        still = noise.gyro_bias + noise.gyro_sigma * np.random.default_rng(seed + 1000).standard_normal(HOLD_STEPS)
        pf.reset(*start, bias=float(still.mean()) if calibrate else 0.0)
    est, times, bias_state = [], [], []
    scans = rec["scans"]  # NpzFile re-reads the whole array on every index; load once
    for i in range(len(truth)):
        t0 = time.perf_counter()
        est.append(pf.step(scans[i], speed[i], gyro[i]))
        times.append(time.perf_counter() - t0)
        if kind != "v1":
            bias_state.append(float(pf.weights @ pf.particles[:, 4]))
    times = np.array(times[20:]) * 1e3
    extra = dict(update_ms_median=round(float(np.median(times)), 1), update_ms_p99=round(float(np.percentile(times, 99)), 1))
    if bias_state:
        extra.update(bias_state_10s=round(bias_state[500], 5), bias_state_end=round(bias_state[-1], 5))
    if track == "red_bull_ring":  # along-track error where the zero-return stretch ends (s = 176), each lap
        line._hint = None
        s_truth = np.array([line.project(p)[0] for p in truth[:, :2]])
        crossing = np.flatnonzero((s_truth[:-1] < 176) & (s_truth[1:] >= 176)) + 1
        e_pf = frame_errors(np.array(est))
        extra.update(along_at_s176=[round(float(e_pf[i, 0]), 3) for i in crossing])
    summary("particle_filter", np.array(est), extra)

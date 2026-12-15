"""Failure rate of a filter over many noise/filter seeds on one recording. Simulation only.

usage: seed_sweep.py FILTER FIRST_SEED LAST_SEED [rec=rbr_v8]
Failure: lateral error above 1 m at any step after the first second (fixed before any sweep was run).
Appends one row per seed to results/seed_sweep.jsonl.
"""
import json
import sys

import numpy as np
from roboracer_sim.config import LidarConfig
from roboracer_sim.lidar import build_lidar_tables
from roboracer_sim.tracks import load_track
from rstack.localise import FILTERS, HOLD_STEPS, OdometryNoise, ParticleFilterV2, noisy_odometry
from rstack.mpc import Line

kind, first, last = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
name = dict(a.split("=") for a in sys.argv[4:]).get("rec", "rbr_v8")
rec = np.load(f"results/raw/{name}.npz"); truth, scans = rec["truth"], rec["scans"]
spec = load_track("red_bull_ring"); arrays = spec.to_numpy(); lidar = LidarConfig(enabled=True)
tables = build_lidar_tables(np.asarray(arrays.heightfield_m, np.float32), np.asarray(arrays.origin_xy), np.asarray(arrays.cell_size_xy), lidar)
line = Line.from_csv(str(rec["line"]))
frames = []  # line heading at each true position, once
for p in truth[:, :2]:
    frames.append(line.project(p)[2])
normal = np.c_[-np.sin(frames), np.cos(frames)]
noise = OdometryNoise()
config, calibrate = FILTERS[kind]
for seed in range(first, last + 1):
    gyro, speed = noisy_odometry(rec["gyro"], rec["speed"], noise, seed)
    still = noise.gyro_bias + noise.gyro_sigma * np.random.default_rng(seed + 1000).standard_normal(HOLD_STEPS)
    pf = ParticleFilterV2(tables, lidar, config, seed=seed)
    pf.reset(*rec["start"], bias=float(still.mean()) if calibrate else 0.0)
    est = np.array([pf.step(scans[i], speed[i], gyro[i]) for i in range(len(truth))])
    lateral = np.abs(np.sum((est[:, :2] - truth[:, :2]) * normal, axis=1))[50:]
    row = dict(recording=name, filter=kind, seed=seed, lateral_p99=round(float(np.percentile(lateral, 99)), 3),
               lateral_max=round(float(lateral.max()), 3), failed=bool(lateral.max() > 1.0))
    print(json.dumps(row), flush=True)
    with open("results/seed_sweep.jsonl", "a") as f:
        f.write(json.dumps(row) + "\n")

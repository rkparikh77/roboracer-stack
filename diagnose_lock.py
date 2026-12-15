"""Is a wrong-position lock a deprivation problem (the scan prefers the truth, no particle is there) or an
ambiguity problem (the scan prefers the wrong pose)? Offline replay. Simulation only.

usage: diagnose_lock.py [rec=rbr_v8] [seed=2] [filter=v3] [from=55] [to=82]
"""
import sys

import numpy as np
from roboracer_sim.config import LidarConfig
from roboracer_sim.lidar import build_lidar_tables
from roboracer_sim.tracks import load_track
from rstack.localise import FILTERS, HOLD_STEPS, OdometryNoise, ParticleFilterV2, noisy_odometry

opts = dict(a.split("=") for a in sys.argv[1:])
name, seed, kind = opts.get("rec", "rbr_v8"), int(opts.get("seed", 2)), opts.get("filter", "v3")
t_from, t_to = float(opts.get("from", 55)), float(opts.get("to", 82))
rec = np.load(f"results/raw/{name}.npz"); truth, scans = rec["truth"], rec["scans"]
spec = load_track("red_bull_ring"); arrays = spec.to_numpy(); lidar = LidarConfig(enabled=True)
tables = build_lidar_tables(np.asarray(arrays.heightfield_m, np.float32), np.asarray(arrays.origin_xy), np.asarray(arrays.cell_size_xy), lidar)
noise = OdometryNoise()
gyro, speed = noisy_odometry(rec["gyro"], rec["speed"], noise, seed)
config, calibrate = FILTERS[kind]
still = noise.gyro_bias + noise.gyro_sigma * np.random.default_rng(seed + 1000).standard_normal(HOLD_STEPS)
pf = ParticleFilterV2(tables, lidar, config, seed=seed); pf.reset(*rec["start"], bias=float(still.mean()) if calibrate else 0.0)

rows = []  # t, loglik(truth) - max loglik(particles), loglik(estimate) - loglik(truth), mean particle loglik, error
for i in range(int(t_to / 0.02)):
    est = pf.step(scans[i], speed[i], gyro[i])
    if i >= int(t_from / 0.02):
        ll = pf.log_likelihood(pf.particles, scans[i])
        ll_truth, ll_est = pf.log_likelihood(np.array([truth[i, :3], est]), scans[i])
        rows.append((i * 0.02, ll_truth - ll.max(), ll_est - ll_truth, float(pf.weights @ ll), float(np.hypot(*(np.array(est[:2]) - truth[i, :2])))))
r = np.array(rows)
np.save(f"results/raw/diagnose_lock_{name}_{kind}_seed{seed}.npy", r)
print("columns: t, truth minus best particle, estimate minus truth (log-likelihood, tempered), mean particle loglik, position error m")
for k in range(0, len(r), 25):
    print(f"t={r[k,0]:5.1f} truth-best={r[k,1]:+7.1f} est-truth={r[k,2]:+7.1f} mean_ll={r[k,3]:7.1f} err={r[k,4]:.2f}")

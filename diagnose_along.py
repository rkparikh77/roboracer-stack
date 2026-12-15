"""Where and why does filter v2's along-track error grow? Offline replay of the 8 m/s Red Bull Ring recording. Simulation only.

usage: diagnose_along.py [rec=rbr_v8] [track=red_bull_ring] [seed=0] [filter=v2]
"""
import sys

import numpy as np
from roboracer_sim.config import LidarConfig
from roboracer_sim.lidar import build_lidar_tables
from roboracer_sim.tracks import load_track
from rstack.localise import FILTERS, HOLD_STEPS, OdometryNoise, ParticleFilterV2, noisy_odometry
from rstack.mpc import Line

opts = dict(a.split("=") for a in sys.argv[1:]); seed, name, track = int(opts.get("seed", 0)), opts.get("rec", "rbr_v8"), opts.get("track", "red_bull_ring")
kind = opts.get("filter", "v2")
rec = np.load(f"results/raw/{name}.npz"); truth, scans = rec["truth"], rec["scans"]
spec = load_track(track); arrays = spec.to_numpy(); lidar = LidarConfig(enabled=True)
tables = build_lidar_tables(np.asarray(arrays.heightfield_m, np.float32), np.asarray(arrays.origin_xy), np.asarray(arrays.cell_size_xy), lidar)
gyro, speed = noisy_odometry(rec["gyro"], rec["speed"], OdometryNoise(), seed)
config, calibrate = FILTERS[kind]
still = OdometryNoise().gyro_bias + OdometryNoise().gyro_sigma * np.random.default_rng(seed + 1000).standard_normal(HOLD_STEPS)  # as evaluate_localisation.py
pf = ParticleFilterV2(tables, lidar, config, seed=seed); pf.reset(*rec["start"], bias=float(still.mean()) if calibrate else 0.0)
line = Line.from_csv(str(rec["line"]))

rows = []  # t, along error, along spread, returning beams, needed scale, mean scale, s, mean bias, heading error, lateral error, mean slip
for i in range(len(truth)):
    est = pf.step(scans[i], speed[i], gyro[i])
    s, _, heading = line.project(truth[i, :2])
    t = np.array([np.cos(heading), np.sin(heading)])
    w = pf.weights
    along = (pf.particles[:, :2] - truth[i, :2]) @ t
    returning = int(np.sum(scans[i] < lidar.max_range - 0.5))
    needed = 1.0 - truth[i, 3] / speed[i] if speed[i] > 0.5 else np.nan  # v_true = speed * (1 - k)
    rows.append((i * 0.02, (np.array(est[:2]) - truth[i, :2]) @ t, np.sqrt(w @ (along - w @ along) ** 2), returning, needed, w @ pf.particles[:, 3], s, w @ pf.particles[:, 4], (est[2] - truth[i, 2] + np.pi) % (2 * np.pi) - np.pi, (np.array(est[:2]) - truth[i, :2]) @ [-t[1], t[0]], w @ pf.particles[:, 5]))
r = np.array(rows)
np.save(f"results/raw/diagnose_along_{name}_{kind}_seed{seed}.npy", r)

err, spread, ret = r[:, 1], r[:, 2], r[:, 3]
print("along error p99 |e|", round(float(np.percentile(np.abs(err[50:]), 99)), 3), "mean", round(float(err[50:].mean()), 3))
print("error / cloud spread: median", round(float(np.median(np.abs(err[50:]) / spread[50:])), 1), "p95", round(float(np.percentile(np.abs(err[50:]) / spread[50:], 95)), 1))
few = ret < 60
print(f"steps with <60 of 1080 beams returning: {few.mean():.0%}")
d = np.diff(err)
print("along error growth per second: few returns", round(float(np.abs(d[few[1:]]).mean() * 50), 3), "many returns", round(float(np.abs(d[~few[1:]]).mean() * 50), 3))
ok = np.isfinite(r[:, 4])
print("needed scale (true slip+scale) mean", round(float(np.nanmean(r[ok, 4])), 4), "sd", round(float(np.nanstd(r[ok, 4])), 4),
      "| filter's mean scale", round(float(r[ok, 5].mean()), 4), "| corr(needed, filter)", round(float(np.corrcoef(r[ok, 4], r[ok, 5])[0, 1]), 2))
print("mean bias state e-3 at t = 1, 4, 10, 30 s:", [round(float(r[int(x / 0.02), 7]) * 1e3, 2) for x in (1, 4, 10, 30)], "(true +3.0)")
print("worst along errors (t, err, spread, returning, s):")
for k in np.argsort(-np.abs(err))[:400:50]:
    print(f"  t={r[k,0]:6.1f} err={err[k]:+.2f} spread={spread[k]:.2f} ret={int(ret[k])} s={r[k,6]:.0f}")

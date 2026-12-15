"""Why does the filter drift on Red Bull Ring? Offline, on the 8 m/s recording. Simulation only."""
import numpy as np
from roboracer_sim.config import LidarConfig
from roboracer_sim.lidar import build_lidar_tables
from roboracer_sim.tracks import load_track
from rstack.localise import OdometryNoise, ParticleFilter, noisy_odometry
from rstack.mpc import Line

rec = np.load("results/raw/rbr_v8.npz"); truth = rec["truth"]
# 1. launch slip: along-track distance wheel speed over-reads in the first 4 s
k = int(4.0 / 0.02)
print("launch, first 4 s: wheel-speed excess integrated", round(float(np.sum(rec["speed"][:k] - truth[:k, 3]) * 0.02), 3), "m (no added noise);",
      "with +1% scale", round(float(np.sum(rec["speed"][:k] * 1.01 - truth[:k, 3]) * 0.02), 3), "m; distance driven", round(float(np.sum(truth[:k, 3]) * 0.02), 1), "m")

spec = load_track("red_bull_ring"); arrays = spec.to_numpy(); lidar = LidarConfig(enabled=True)
tables = build_lidar_tables(np.asarray(arrays.heightfield_m, np.float32), np.asarray(arrays.origin_xy), np.asarray(arrays.cell_size_xy), lidar)
gyro, speed = noisy_odometry(rec["gyro"], rec["speed"], OdometryNoise(), 0)
pf = ParticleFilter(tables, lidar, seed=0); pf.reset(*rec["start"])
line = Line.from_csv(str(rec["line"]))
c = pf.config


def loglik(poses, scan):
    observed = np.minimum(np.asarray(scan)[pf.beam_index], lidar.max_range)
    expected = pf.expected_ranges(poses)
    g = np.exp(-0.5 * ((observed - expected) / c.sigma_hit) ** 2) / (c.sigma_hit * np.sqrt(2 * np.pi))
    return c.temper * np.log((1 - c.uniform_weight) * g + c.uniform_weight / lidar.max_range).sum(axis=1), expected, observed


rows = []
for i in range(int(40 / 0.02)):
    est = pf.step(rec["scans"][i], speed[i], gyro[i])
    if i % 25 == 0:
        _, _, heading = line.project(truth[i, :2])
        t, n = np.array([np.cos(heading), np.sin(heading)]), np.array([-np.sin(heading), np.cos(heading)])
        d = pf.particles[:, :2] - truth[i, :2]
        w = pf.weights
        spread_along = np.sqrt(w @ (d @ t - w @ (d @ t)) ** 2); spread_lat = np.sqrt(w @ (d @ n - w @ (d @ n)) ** 2)
        err = np.array(est[:2]) - truth[i, :2]
        ll, expected, observed = loglik(np.array([truth[i, :3], est]), rec["scans"][i])
        informative = int(np.sum(np.abs(expected[0] - expected[1]) > 0.03))
        rows.append((i * 0.02, err @ t, err @ n, spread_along, spread_lat, ll[0] - ll[1], informative, int(np.sum(observed < lidar.max_range - 0.5))))
a = np.array(rows)
print(" t     err along  lateral | cloud sd along  lateral | loglik(truth) - loglik(estimate) | beams differing | beams returning (of 90)")
for r in a[::4]:
    print(f"{r[0]:5.1f}  {r[1]:+6.2f}  {r[2]:+6.2f}   |  {r[3]:5.3f}  {r[4]:5.3f}        | {r[5]:+8.1f}                       | {int(r[6]):3d}             | {int(r[7]):3d}")
big = np.hypot(a[:, 1], a[:, 2]) > 0.5
print("where error > 0.5 m:", int(big.sum()), "samples; median |error| / cloud sd:", round(float(np.median(np.hypot(a[big,1],a[big,2]) / np.hypot(a[big,3],a[big,4]))), 1),
      "; truth scores higher than the estimate in", int((a[big, 5] > 0).sum()), "of them; median gap", round(float(np.median(a[big, 5])), 1))

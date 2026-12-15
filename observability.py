"""Where does the lidar constrain the pose? Simulation only.

Along each circuit's racing line (every 0.5 m), shift the car 0.10 m along the
track, 0.10 m sideways and 0.0175 rad (1 degree) in heading, and count the beams
whose noise-free range changes by more than 3 sigma (0.03 m). Zero beams means
the scan carries no information about that direction there.
"""
import json
import jax
import numpy as np
from roboracer_sim.config import LidarConfig
from roboracer_sim.lidar import build_lidar_tables, lidar_scan
from roboracer_sim.tracks import load_track
from rstack.mpc import Line

CFG = LidarConfig(enabled=True, std_dev=0.0)
THRESH = 0.03
out = {}
for track, tag in (("bristol_motor_speedway", ""), ("red_bull_ring", "_v8"), ("spa_francorchamps", "")):
    spec = load_track(track); arrays = spec.to_numpy()
    tables = build_lidar_tables(np.asarray(arrays.heightfield_m, np.float32), np.asarray(arrays.origin_xy), np.asarray(arrays.cell_size_xy), CFG)
    scan = jax.jit(jax.vmap(lambda x, y, h: lidar_scan(tables, CFG, x, y, h, None)))
    line = Line.from_csv(f"results/lines/{track}_mincurv_ay6.0{tag}.csv")
    s = np.arange(0.0, line.length, 0.5)
    xy = np.c_[np.interp(s, np.r_[line.s, line.length], np.r_[line.xy[:, 0], line.xy[0, 0]]),
               np.interp(s, np.r_[line.s, line.length], np.r_[line.xy[:, 1], line.xy[0, 1]])]
    i = np.searchsorted(line.s, s, side="right") - 1
    heading = line.heading[i]
    t = np.c_[np.cos(heading), np.sin(heading)]; n = np.c_[-t[:, 1], t[:, 0]]
    mount = xy + CFG.mount_x * t

    def ranges(p, h):
        return np.asarray(scan(p[:, 0].astype(np.float32), p[:, 1].astype(np.float32), h.astype(np.float32)))

    base = ranges(mount, heading)
    returning = (base < CFG.max_range - 0.5).mean(axis=1)
    counts = {}
    for name, (dp, dh) in {"along": (0.10 * t, 0.0), "lateral": (0.10 * n, 0.0), "heading": (0.0 * t, 0.0175)}.items():
        moved = ranges(mount + dp, heading + dh)
        counts[name] = (np.abs(moved - base) > THRESH).sum(axis=1)

    def longest_blind(c):
        blind = c == 0; best = run = 0
        for b in np.r_[blind, blind]:  # closed loop: wrap once
            run = run + 1 if b else 0; best = max(best, run)
        return min(best, len(c)) * 0.5

    out[track] = {
        "length_m": round(line.length, 1),
        "returning_beams_median_pct": round(float(np.median(returning) * 100), 1),
        **{f"{k}_blind_pct": round(float((v == 0).mean() * 100), 1) for k, v in counts.items()},
        **{f"{k}_longest_blind_m": longest_blind(v) for k, v in counts.items()},
        **{f"{k}_informative_beams_median": int(np.median(v)) for k, v in counts.items()},
    }
    np.savez_compressed(f"results/observability_{track}.npz", s=s, returning=returning, **counts)
    print(track, json.dumps(out[track]), flush=True)
json.dump(out, open("results/observability.json", "w"), indent=1)

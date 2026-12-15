"""Compute centre and minimum-curvature lines with speed profiles for each circuit.

Writes results/lines/<track>_<line>_ay<limit>.csv as x,y,z,speed (the simulator's
saved-path format) and results/lines/summary.json. Offline; simulation only.
"""
import json, os, time
from pathlib import Path
import numpy as np
from roboracer_sim.tracks import load_track
from rstack.raceline import geometry, lap_time, min_curvature_line, smooth_closed, speed_profile

# Car limits measured in sysid.py / the Bristol brake test, with headroom.
# stock 5 m/s cap: measured 4.9 m/s top, 6.5 m/s^2 acceleration, 7.5 m/s^2 braking.
# 8 m/s cap (RS_VMAX=7.7 RS_AX=4.5 RS_TAG=_v8): measured 7.85 m/s top, 4.5 m/s^2 near the top.
V_MAX, AX, BRAKE = float(os.environ.get("RS_VMAX", 4.85)), float(os.environ.get("RS_AX", 5.0)), 6.0
TAG = os.environ.get("RS_TAG", "")
TRACKS = os.environ.get("RS_TRACKS", "bristol_motor_speedway,red_bull_ring,spa_francorchamps").split(",")
MARGIN = 0.25                        # m kept from the corridor edge: half car width 0.113 + 0.14
STRIDE = 2                           # use every 2nd reference point (0.30 m spacing)
AY = tuple(float(a) for a in os.environ.get("RS_AY", "3.0,4.5,6.0,7.5").split(","))
out = Path("results/lines"); out.mkdir(parents=True, exist_ok=True)
summary = {}
for track in TRACKS:
    spec = load_track(track); ref = spec.reference_line
    centre = np.asarray(ref.points, dtype=np.float64)[::STRIDE, :2]
    left = np.asarray(ref.lateral_axes, dtype=np.float64)[::STRIDE, :2]
    left /= np.linalg.norm(left, axis=1, keepdims=True)
    widths = np.asarray(ref.widths, dtype=np.float64)[::STRIDE]   # columns: left, right
    start = time.perf_counter()
    alpha = min_curvature_line(centre, left, widths[:, 0] - MARGIN, widths[:, 1] - MARGIN)
    solve_s = time.perf_counter() - start
    lines = {"centre": centre, "mincurv": centre + alpha[:, None] * left}
    summary[track] = {"points": len(centre), "solve_s": round(solve_s, 1),
                      "alpha_min": round(float(alpha.min()), 3), "alpha_max": round(float(alpha.max()), 3),
                      "at_bound_frac": round(float(np.mean((alpha > widths[:, 0] - MARGIN - 1e-3) | (alpha < -(widths[:, 1] - MARGIN) + 1e-3))), 3)}
    for name, xy in lines.items():
        ds, kappa, _ = geometry(xy)
        kappa = smooth_closed(kappa, 5)   # the reference is piecewise linear; average out vertex noise
        z = spec.sample_height(xy)
        entry = {"length_m": round(float(ds.sum()), 2), "kappa_abs_max": round(float(np.abs(kappa).max()), 3),
                 "int_kappa2": round(float(np.sum(kappa**2 * ds)), 3), "predicted_lap_s": {}}
        for ay in AY:
            v = speed_profile(kappa, ds, V_MAX, ay, AX, BRAKE)
            entry["predicted_lap_s"][str(ay)] = round(lap_time(v, ds), 2)
            np.savetxt(out / f"{track}_{name}_ay{ay}{TAG}.csv", np.c_[xy, z, v], delimiter=",", fmt="%.4f",
                       header="x_m,y_m,z_m,speed_mps (closed loop)")
        summary[track][name] = entry
    print(track, json.dumps(summary[track]), flush=True)
json.dump(summary, open(out / f"summary{TAG}.json", "w"), indent=1)

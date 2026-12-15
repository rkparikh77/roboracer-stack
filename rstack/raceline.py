"""Minimum-curvature racing line and a grip-limited speed profile.

Pure NumPy/SciPy and offline: nothing here touches the simulator. The line is a
closed loop ``centre + alpha * left_normal`` with ``alpha`` bounded by the
corridor; the optimiser minimises the integral of curvature squared.
"""

from __future__ import annotations

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix


def geometry(xy: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Segment lengths, signed curvature at each point, heading of each segment.

    ``xy`` is a closed loop (last point joins the first, not repeated).
    Curvature at point i is the heading change between the segments either side
    of it, divided by the mean of their lengths.
    """
    seg = np.roll(xy, -1, axis=0) - xy
    ds = np.linalg.norm(seg, axis=1)
    heading = np.arctan2(seg[:, 1], seg[:, 0])
    turn = heading - np.roll(heading, 1)
    turn = (turn + np.pi) % (2.0 * np.pi) - np.pi
    kappa = turn / (0.5 * (ds + np.roll(ds, 1)))
    return ds, kappa, heading


def _residuals(alpha: np.ndarray, centre: np.ndarray, normal: np.ndarray) -> np.ndarray:
    ds, kappa, _ = geometry(centre + alpha[:, None] * normal)
    return kappa * np.sqrt(0.5 * (ds + np.roll(ds, 1)))  # sum of squares = integral kappa^2 ds


def min_curvature_line(
    centre: np.ndarray,
    left_normal: np.ndarray,
    left_room: np.ndarray,
    right_room: np.ndarray,
) -> np.ndarray:
    """Offsets ``alpha`` (m, + to the left) of the minimum-curvature loop.

    ``left_room``/``right_room`` are how far the car's centre may move each way
    (corridor half-widths already shrunk by the car and a safety margin).
    """
    if np.any(left_room <= 0) or np.any(right_room <= 0):
        raise ValueError("the corridor is narrower than the car plus its margin")
    n = len(centre)
    # each curvature depends on its own point and one neighbour each side
    sparsity = lil_matrix((n, n), dtype=int)
    for k in (-1, 0, 1):
        sparsity[np.arange(n), (np.arange(n) + k) % n] = 1
    result = least_squares(
        _residuals,
        np.zeros(n),
        bounds=(-right_room, left_room),
        jac_sparsity=sparsity,
        args=(centre, left_normal),
        method="trf",
        x_scale=0.1,
        max_nfev=200,
    )
    return result.x


def speed_profile(
    kappa: np.ndarray,
    ds: np.ndarray,
    v_max: float,
    ay_max: float,
    ax_max: float,
    brake_max: float,
) -> np.ndarray:
    """Fastest speed at each point of a closed loop under a friction ellipse.

    Corner speed is capped at ``sqrt(ay_max / |kappa|)``; a forward pass limits
    acceleration and a backward pass limits braking, each with what is left of
    the grip after cornering. Two trips round the loop settle the seam.
    """
    n = len(kappa)
    v = np.minimum(v_max, np.sqrt(ay_max / np.maximum(np.abs(kappa), 1e-9)))

    def longitudinal(speed: float, curvature: float, limit: float) -> float:
        used = min(1.0, (speed * speed * abs(curvature)) / ay_max)
        return limit * np.sqrt(max(0.0, 1.0 - used * used))

    for i in range(2 * n):  # forward: accelerate out of point a into point b
        a, b = i % n, (i + 1) % n
        reach = np.sqrt(v[a] ** 2 + 2.0 * longitudinal(v[a], kappa[a], ax_max) * ds[a])
        v[b] = min(v[b], reach)
    for i in range(2 * n, 0, -1):  # backward: brake from point a down to point b
        a, b = (i - 1) % n, i % n
        reach = np.sqrt(v[b] ** 2 + 2.0 * longitudinal(v[b], kappa[b], brake_max) * ds[a])
        v[a] = min(v[a], reach)
    return v


def lap_time(v: np.ndarray, ds: np.ndarray) -> float:
    """Time round the loop at profile ``v`` (trapezoid in speed per segment)."""
    return float(np.sum(ds / np.maximum(0.5 * (v + np.roll(v, -1)), 1e-6)))


def smooth_closed(values: np.ndarray, window: int) -> np.ndarray:
    """Circular moving average (odd ``window``)."""
    if window <= 1:
        return values
    kernel = np.ones(window) / window
    padded = np.r_[values[-window:], values, values[:window]]
    return np.convolve(padded, kernel, mode="same")[window:-window]

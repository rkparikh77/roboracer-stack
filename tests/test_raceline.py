import numpy as np
import pytest
from rstack.raceline import geometry, lap_time, min_curvature_line, speed_profile


def circle(radius, n=200):
    theta = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.c_[radius * np.cos(theta), radius * np.sin(theta)], np.c_[-np.cos(theta), -np.sin(theta)]


def stadium(straight=10.0, radius=3.0, step=0.25):
    """Counter-clockwise stadium; returns points and left (inward) normals."""
    pts, nrm = [], []
    for x in np.arange(-straight / 2, straight / 2, step):
        pts.append((x, -radius)); nrm.append((0.0, 1.0))
    for a in np.arange(-np.pi / 2, np.pi / 2, step / radius):
        pts.append((straight / 2 + radius * np.cos(a), radius * np.sin(a))); nrm.append((-np.cos(a), -np.sin(a)))
    for x in np.arange(straight / 2, -straight / 2, -step):
        pts.append((x, radius)); nrm.append((0.0, -1.0))
    for a in np.arange(np.pi / 2, 3 * np.pi / 2, step / radius):
        pts.append((-straight / 2 + radius * np.cos(a), radius * np.sin(a))); nrm.append((-np.cos(a), -np.sin(a)))
    return np.array(pts), np.array(nrm)


def test_curvature_of_circle_and_sign():
    xy, _ = circle(4.0)
    ds, kappa, _ = geometry(xy)
    np.testing.assert_allclose(kappa, 0.25, rtol=1e-3)  # counter-clockwise is positive
    np.testing.assert_allclose(geometry(xy[::-1])[1], -0.25, rtol=1e-3)
    assert abs(ds.sum() - 2 * np.pi * 4.0) < 0.01


def test_circle_line_goes_to_the_outside():
    # on a ring the lowest-curvature loop is the largest one: right of a CCW centre line
    xy, left = circle(4.0)
    room = np.full(len(xy), 0.5)
    alpha = min_curvature_line(xy, left, room, room)
    np.testing.assert_allclose(alpha, -0.5, atol=0.02)


def test_stadium_line_stays_inside_and_lowers_curvature():
    xy, left = stadium()
    lroom, rroom = np.full(len(xy), 0.8), np.full(len(xy), 0.6)  # unequal on purpose
    alpha = min_curvature_line(xy, left, lroom, rroom)
    assert np.all(alpha <= lroom + 1e-9) and np.all(alpha >= -rroom - 1e-9)
    assert alpha.max() > 0.05 and alpha.min() < -0.4  # outside on straights, inward at the apex

    def cost(a):  # integral of curvature squared
        ds, kappa, _ = geometry(xy + a[:, None] * left)
        return float(np.sum(kappa**2 * 0.5 * (ds + np.roll(ds, 1))))

    # The objective is total curvature, not peak curvature: on a 180-degree
    # constant-radius corner the optimum spreads the turn out and leaves the
    # peak where it was. Measured: 2.07 -> 1.59; a single wider arc scores 1.75.
    assert cost(alpha) < 0.8 * cost(np.zeros(len(xy)))
    assert cost(alpha) < 1.70
    # the seam (index 0) is like any other point: its step is no bigger than the rest
    assert abs(alpha[0] - alpha[-1]) <= np.abs(np.diff(alpha)).max() + 1e-9


def test_narrow_corridor_is_rejected():
    xy, left = circle(4.0)
    with pytest.raises(ValueError):
        min_curvature_line(xy, left, np.full(len(xy), 0.5), np.zeros(len(xy)))


def test_speed_profile_limits():
    xy, _ = stadium(straight=30.0, radius=2.0, step=0.2)
    ds, kappa, _ = geometry(xy)
    v = speed_profile(kappa, ds, v_max=5.0, ay_max=4.0, ax_max=3.0, brake_max=6.0)
    assert v.max() <= 5.0 + 1e-9
    corner = np.abs(kappa) > 0.4
    assert np.all(v[corner] <= np.sqrt(4.0 / np.abs(kappa[corner])) + 1e-6)
    accel = (np.roll(v, -1) ** 2 - v**2) / (2 * ds)
    assert accel.max() <= 3.0 + 1e-6 and accel.min() >= -6.0 - 1e-6
    assert v.max() > 4.9  # the straight is long enough to reach top speed
    # more grip can only be faster
    faster = speed_profile(kappa, ds, 5.0, 6.0, 3.0, 6.0)
    assert lap_time(faster, ds) < lap_time(v, ds)


def test_constant_speed_lap_time():
    xy, _ = circle(10.0, 400)
    ds, kappa, _ = geometry(xy)
    v = speed_profile(kappa, ds, 3.0, 50.0, 5.0, 5.0)
    assert abs(lap_time(v, ds) - 2 * np.pi * 10.0 / 3.0) < 0.02

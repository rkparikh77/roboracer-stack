import numpy as np
from rstack.harness import lap_times_from_gate, lap_times_from_progress, last_lap


def test_lap_times_constant_speed():
    t = np.arange(0, 100.0, 0.02)
    laps = lap_times_from_progress(t, 5.0 * t, 100.0)  # 5 m/s on a 100 m lap
    assert len(laps) == 4
    np.testing.assert_allclose(laps, 20.0, atol=1e-6)


def test_no_lap_when_short():
    t = np.arange(0, 10.0, 0.02)
    assert lap_times_from_progress(t, t, 100.0) == []


def test_standing_lap_is_slower():
    t = np.arange(0, 60.0, 0.02)
    v = np.minimum(t, 5.0)  # accelerate at 1 m/s^2 to 5 m/s
    progress = np.cumsum(v) * 0.02
    laps = lap_times_from_progress(t, progress, 100.0)
    assert laps[0] > laps[1] and abs(laps[1] - 20.0) < 0.05


def test_gate_lap_times_on_a_circle():
    t = np.arange(0, 70.0, 0.02)
    radius, speed = 10.0, 4.0
    angle = speed * t / radius - 0.3  # starts just before the gate at angle 0
    xy = radius * np.c_[np.cos(angle), np.sin(angle)]
    laps = lap_times_from_gate(t, xy, np.array([radius, 0.0]), np.array([0.0, 1.0]))
    assert len(laps) == 4
    np.testing.assert_allclose(laps, 2 * np.pi * radius / speed, atol=1e-3)
    # the far side of the circle crosses the same plane but is out of reach, and
    # driving the other way never counts
    assert lap_times_from_gate(t, xy[::-1], np.array([radius, 0.0]), np.array([0.0, 1.0])) == []


def test_last_lap_covers_one_full_lap_whichever_side_the_car_starts():
    t = np.arange(0, 40.0, 0.02)
    centre, normal = np.array([10.0, 0.0]), np.array([0.0, 1.0])
    for start in (-0.3, 0.3):  # just before and just after the gate
        angle = 0.4 * t + start
        xy = 10.0 * np.c_[np.cos(angle), np.sin(angle)]
        mask = last_lap(xy, centre, normal)
        assert abs(mask.sum() * 0.02 - 2 * np.pi / 0.4) < 0.03  # one whole lap
        assert mask[angle > 2 * np.pi * np.floor(angle[-1] / (2 * np.pi))].sum() <= 1  # ends at the last crossing
    assert not last_lap(xy[:200], centre, normal).any()

import numpy as np
from rstack.harness import lap_times_from_progress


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

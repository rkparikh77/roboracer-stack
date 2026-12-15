import jax
import numpy as np
from roboracer_sim.config import LidarConfig
from roboracer_sim.lidar import build_lidar_tables, lidar_scan
from rstack.localise import (
    FilterConfig,
    OdometryNoise,
    ParticleFilter,
    dead_reckon,
    noisy_odometry,
    subset_config,
)

LIDAR = LidarConfig(enabled=True)
CELL = 0.15


def corridor():
    """A 60 m corridor 3 m wide, walls at y = +-1.5, posts every 4 m on the left wall."""
    xs = np.arange(-5.0, 65.0, CELL)
    ys = np.arange(-4.0, 4.0, CELL)
    heights = np.zeros((len(ys), len(xs)), np.float32)
    heights[np.abs(ys) >= 1.5, :] = 1.0
    for x in np.arange(0.0, 60.0, 4.0):
        heights[(ys > 1.0) & (ys < 1.5), int((x + 5.0) / CELL)] = 1.0
    return build_lidar_tables(heights, np.array([xs[0], ys[0]]), np.array([CELL, CELL]), LIDAR)


def scan_from(tables, x, y, yaw, noisy=True, step=0):
    mx, my = x + LIDAR.mount_x * np.cos(yaw), y + LIDAR.mount_x * np.sin(yaw)
    key = jax.random.PRNGKey(step) if noisy else None
    return np.asarray(lidar_scan(tables, LIDAR, mx, my, yaw, key))


def test_subset_matches_the_full_scan():
    tables = corridor()
    full = scan_from(tables, 10.0, 0.3, 0.2, noisy=False)
    pf = ParticleFilter(tables, LIDAR)
    sub = pf.expected_ranges(np.array([[10.0, 0.3, 0.2]]))[0]
    np.testing.assert_allclose(sub, full[pf.beam_index], atol=1e-4)
    cfg, shift = subset_config(LIDAR, 12, 90)
    assert cfg.num_beams == 90 and shift < 0


def test_dead_reckoning_integrates_a_circle():
    n = 500
    pose = dead_reckon(0.0, 0.0, 0.0, np.full(n, 0.5), np.full(n, 2.0))  # radius 4 m, 10 s
    radius = 2.0 / 0.5
    angle = 0.5 * n * 0.02
    np.testing.assert_allclose(pose[-1, :2], [radius * np.sin(angle), radius * (1 - np.cos(angle))], atol=1e-3)


def test_filter_beats_dead_reckoning_in_a_corridor():
    tables = corridor()
    steps, speed = 600, 4.0  # 24 m along the corridor, weaving +-0.75 m about its centre
    t = np.arange(steps) * 0.02
    amplitude, omega = 0.15, 0.8  # yaw = 0.15 cos(0.8 t)
    yaw_rate = -amplitude * omega * np.sin(omega * t)
    true = dead_reckon(0.0, 0.0, amplitude, yaw_rate, np.full(steps, speed))
    assert np.abs(true[:, 1]).max() < 0.9  # stays clear of the walls at +-1.5 m
    gyro, wheel = noisy_odometry(yaw_rate, np.full(steps, speed), OdometryNoise(gyro_bias=0.01, speed_scale=0.03), seed=1)
    dr = dead_reckon(0.0, 0.0, amplitude, gyro, wheel)
    pf = ParticleFilter(tables, LIDAR, FilterConfig(particles=300), seed=2)
    pf.reset(0.0, 0.0, amplitude)
    est = np.array([pf.step(scan_from(tables, *true[i], step=i), wheel[i], gyro[i]) for i in range(steps)])
    lateral_dr = np.abs(dr[:, 1] - true[:, 1]).max()
    lateral = np.abs(est[:, 1] - true[:, 1])
    along = np.abs(est[:, 0] - true[:, 0])
    assert lateral_dr > 0.1  # a 0.01 rad/s gyro bias over 12 s
    assert lateral[100:].max() < 0.05
    assert along[100:].max() < 0.15  # the posts make along-track observable
    assert np.abs(dr[-1, 0] - true[-1, 0]) > 0.5  # 3% scale error over 24 m

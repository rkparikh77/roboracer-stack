import jax
import numpy as np
from roboracer_sim.config import LidarConfig
from roboracer_sim.lidar import build_lidar_tables, lidar_scan
from rstack.localise import (
    FILTERS,
    FilterConfig,
    FilterV2Config,
    ParticleFilterV2,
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


def open_ground():
    heights = np.zeros((200, 600), np.float32)
    return build_lidar_tables(heights, np.array([-10.0, -15.0]), np.array([CELL, CELL]), LIDAR)


def test_v2_cloud_spreads_along_track_where_the_lidar_is_blind():
    """30 m on open ground with wheel speed reading 3% high: the cloud must still contain the truth."""
    tables = open_ground()
    pf = ParticleFilterV2(tables, LIDAR, seed=3)
    pf.reset(0.0, 0.0, 0.0)
    for i in range(int(30.0 / 4.0 / 0.02)):
        pf.step(scan_from(tables, 4.0 * 0.02 * (i + 1), 0.0, 0.0, step=i), 4.0 * 1.03, 0.0)
    xs = pf.particles[:, 0]
    sd = np.sqrt(pf.weights @ (xs - pf.weights @ xs) ** 2)
    assert sd > 0.5  # the v1 cloud stayed a few centimetres wide here
    assert abs(pf.weights @ xs - 30.0 * 1.03) < 0.2  # the mean still follows the wheel
    assert abs(30.0 - pf.weights @ xs) < 2.0 * sd  # the truth is inside the cloud


def test_v2_free_space_check_penalises_a_pose_whose_beams_would_hit_a_wall():
    tables = corridor()
    pf = ParticleFilterV2(tables, LIDAR)
    scan = scan_from(tables, 20.0, 0.0, 0.0, noisy=False)
    right, wrong = pf.log_likelihood(np.array([[20.0, 0.0, 0.0, 0, 0], [20.0, 0.8, 0.0, 0, 0]]), scan)
    assert right > wrong + 10.0


def test_v2_tracks_the_corridor_and_learns_the_wheel_scale():
    tables = corridor()
    steps, speed, amplitude, omega = 600, 4.0, 0.15, 0.8
    t = np.arange(steps) * 0.02
    yaw_rate = -amplitude * omega * np.sin(omega * t)
    true = dead_reckon(0.0, 0.0, amplitude, yaw_rate, np.full(steps, speed))
    gyro, wheel = noisy_odometry(yaw_rate, np.full(steps, speed), OdometryNoise(gyro_bias=0.01, speed_scale=0.03), seed=1)
    pf = ParticleFilterV2(tables, LIDAR, FilterV2Config(particles=300), seed=2)
    pf.reset(0.0, 0.0, amplitude)
    est = np.array([pf.step(scan_from(tables, *true[i], step=i), wheel[i], gyro[i]) for i in range(steps)])
    assert np.abs(est[100:, 1] - true[100:, 1]).max() < 0.05
    assert np.abs(est[100:, 0] - true[100:, 0]).max() < 0.15
    learned_scale = pf.weights @ pf.particles[:, 3]
    assert abs(learned_scale - 0.03 / 1.03) < 0.015  # wheel reads 3% high


def test_v3_slip_state_slows_the_particles_and_decays():
    """Mechanics only. Whether it stops the scale absorbing corner slip is scored on the recordings (N2):
    a corridor toy with posts every 4 m did not reproduce that failure even for v2 (measured scale -0.002)."""
    pf = ParticleFilterV2(open_ground(), LIDAR, FILTERS["v3"][0], seed=6)
    pf.reset(0.0, 0.0, 0.0)
    pf.particles[:, 3] = 0.0
    pf.particles[:, 5] = 0.05
    pf.predict(4.0, 0.0)  # first call: no wheel acceleration yet
    assert abs(pf.particles[:, 0].mean() - 0.95 * 4.0 * 0.02) < 0.01  # speed used: wheel x (1 - scale - slip)
    for _ in range(24):  # 0.5 s more at constant wheel speed
        pf.predict(4.0, 0.0)
    assert abs(pf.particles[:, 5].mean() - 0.05 * np.exp(-25 * 0.02 / 0.5)) < 0.003  # decays with tau 0.5 s


def test_v3_bias_prior_sets_the_initial_bias():
    pf = ParticleFilterV2(corridor(), LIDAR, FILTERS["v3"][0], seed=5)
    pf.reset(0.0, 0.0, 0.0, bias=0.003)
    assert abs(pf.particles[:, 4].mean() - 0.003) < 2e-4 and pf.particles[:, 4].std() < 0.0015


def test_v4_holds_the_bias_at_the_calibration():
    tables = corridor()
    pf = ParticleFilterV2(tables, LIDAR, FILTERS["v4"][0], seed=7)
    pf.reset(0.0, 0.0, 0.0, bias=0.003)
    for i in range(100):
        pf.step(scan_from(tables, 4.0 * 0.02 * (i + 1), 0.0, 0.0, step=i), 4.0, 0.003)
    np.testing.assert_allclose(pf.particles[:, 4], 0.003)


def test_v5_sideslip_state_opens_only_in_hard_cornering_and_decays():
    tables = corridor()
    pf = ParticleFilterV2(tables, LIDAR, FILTERS["v5"][0], seed=7)
    pf.reset(0.0, 0.0, 0.0)
    pf.predict(5.0, 1.0)  # 5 m/s^2, below the 6 m/s^2 gate
    assert np.all(pf.particles[:, 6] == 0.0)
    for _ in range(10):
        pf.predict(5.0, 2.0)  # 10 m/s^2
    spread = pf.particles[:, 6].std()
    assert spread > 0.2  # m/s
    for _ in range(50):  # 1 s of straight driving, about 3 time constants
        pf.predict(5.0, 0.0)
    assert pf.particles[:, 6].std() < 0.1 * spread


def test_pose_smoother_removes_jitter_and_follows_a_turning_car():
    from rstack.localise import PoseSmoother

    rng = np.random.default_rng(0)
    smoother = PoseSmoother(tau=0.1)
    x = y = yaw = 0.0
    errors = []
    for i in range(500):  # 8 m/s, 1 rad/s turn, exact odometry, 2 cm / 2 mrad white jitter on the estimate
        heading = yaw + 0.5 * 1.0 * 0.02
        x, y, yaw = x + 8.0 * np.cos(heading) * 0.02, y + 8.0 * np.sin(heading) * 0.02, yaw + 1.0 * 0.02
        noisy = (x + 0.02 * rng.standard_normal(), y + 0.02 * rng.standard_normal(), yaw + 0.002 * rng.standard_normal())
        s = smoother.step(noisy, 8.0, 1.0)
        if i > 50:
            errors.append((s[0] - x, s[1] - y))
    errors = np.array(errors)
    assert np.abs(errors.mean(axis=0)).max() < 0.005  # no lag on a turning car
    assert errors.std(axis=0).max() < 0.008  # 2 cm jitter cut to well under 1 cm


def test_v6_adds_full_scan_beams_only_when_returns_are_sparse():
    tables = corridor()
    v4 = ParticleFilterV2(tables, LIDAR, FILTERS["v4"][0], seed=1)
    v6 = ParticleFilterV2(tables, LIDAR, FILTERS["v6"][0], seed=1)
    poses = np.array([[0.0, 0.0, 0.0], [0.0, 0.3, 0.0]])
    rich = scan_from(tables, 0.0, 0.0, 0.0, step=0)
    np.testing.assert_allclose(v6.log_likelihood(poses, rich), v4.log_likelihood(poses, rich))  # plenty of returns: identical
    sparse = np.full_like(np.asarray(rich), LIDAR.max_range)
    keep = np.setdiff1d(np.arange(len(sparse)), v4.beam_index)[::40]  # returns only between the filter's beams
    sparse[keep] = np.asarray(rich)[keep]
    assert np.ptp(v4.log_likelihood(poses, sparse)) < np.ptp(v6.log_likelihood(poses, sparse))  # v6 can tell the poses apart
    assert v6.log_likelihood(poses, sparse)[0] > v6.log_likelihood(poses, sparse)[1]  # and prefers the true one

"""Pose tracking from a 2-D lidar, a gyro and wheel speed: a particle filter.

The filter reads only the scan, the yaw rate about the vertical and the wheel
speed. That yaw rate is the 3-axis gyro projected using the true roll and pitch
(see harness.Sensors); the filter never sees the true position or heading.

Its expected scans come from the simulator's own ray caster on the simulator's
own obstacle map, so map and beam model are exact (an upper bound on what a real
map would give). Simulation only.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

import jax
import jax.numpy as jnp
import numpy as np
from roboracer_sim.config import LidarConfig
from roboracer_sim.lidar import LidarTables, lidar_scan

DT = 0.02


@dataclass(frozen=True)
class OdometryNoise:
    """Errors added to the simulator's noise-free gyro and wheel speed (assumed values)."""

    gyro_sigma: float = 0.005  # rad/s, white, per 20 ms sample
    gyro_bias: float = 0.003  # rad/s, constant
    speed_scale: float = 0.01  # fractional wheel-speed scale error
    speed_sigma: float = 0.02  # m/s, white


def noisy_odometry(gyro: np.ndarray, speed: np.ndarray, noise: OdometryNoise, seed: int = 0) -> tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    g = gyro + noise.gyro_bias + noise.gyro_sigma * rng.standard_normal(len(gyro))
    v = speed * (1.0 + noise.speed_scale) + noise.speed_sigma * rng.standard_normal(len(speed))
    return g, v


def dead_reckon(x0: float, y0: float, yaw0: float, gyro: np.ndarray, speed: np.ndarray) -> np.ndarray:
    """Integrate yaw rate and speed (no lidar): rows of (x, y, yaw) after each step."""
    yaw = yaw0 + np.cumsum(gyro) * DT
    heading = np.r_[yaw0, yaw[:-1]] + 0.5 * gyro * DT  # midpoint heading over the step
    x = x0 + np.cumsum(speed * np.cos(heading)) * DT
    y = y0 + np.cumsum(speed * np.sin(heading)) * DT
    return np.c_[x, y, yaw]


@dataclass(frozen=True)
class FilterConfig:
    particles: int = 500
    beams: int = 90  # every 12th of the 1080
    beam_stride: int = 12
    sigma_hit: float = 0.10  # m, range residual
    uniform_weight: float = 0.05  # mixture weight of a uniform range (clutter, model error)
    temper: float = 0.3  # beams are not independent: scale the summed log-likelihood
    speed_sigma: float = 0.05  # m/s, plus speed_sigma_rel * speed
    speed_sigma_rel: float = 0.03
    yaw_rate_sigma: float = 0.02  # rad/s
    slip_sigma: float = 0.05  # m/s sideways
    init_xy_sigma: float = 0.05
    init_yaw_sigma: float = 0.02


def subset_config(lidar: LidarConfig, stride: int, beams: int) -> tuple[LidarConfig, float]:
    """A lidar config whose beams are every ``stride``-th beam of ``lidar``, and the
    heading offset to pass with it (its field of view is narrower, so its first beam
    must be shifted back onto the full scan's first beam)."""
    fov = (beams - 1) * stride * lidar.angle_increment
    sub = replace(lidar, num_beams=beams, fov=fov, theta_dis=lidar.theta_dis)
    return sub, 0.5 * (fov - lidar.fov)


class ParticleFilter:
    def __init__(self, tables: LidarTables, lidar: LidarConfig, config: FilterConfig = FilterConfig(), seed: int = 0) -> None:
        self.config, self.lidar = config, lidar
        self.rng = np.random.default_rng(seed)
        sub, self.heading_shift = subset_config(lidar, config.beam_stride, config.beams)
        noiseless = replace(sub, std_dev=0.0)
        one = lambda x, y, h: lidar_scan(tables, noiseless, x, y, h, None)
        self._expected = jax.jit(jax.vmap(one))
        self.beam_index = np.arange(config.beams) * config.beam_stride
        self.particles = np.zeros((config.particles, 3))
        self.weights = np.full(config.particles, 1.0 / config.particles)

    def reset(self, x: float, y: float, yaw: float) -> None:
        c, n = self.config, self.config.particles
        self.particles = np.c_[
            x + c.init_xy_sigma * self.rng.standard_normal(n),
            y + c.init_xy_sigma * self.rng.standard_normal(n),
            yaw + c.init_yaw_sigma * self.rng.standard_normal(n),
        ]
        self.weights = np.full(n, 1.0 / n)

    def predict(self, speed: float, yaw_rate: float, dt: float = DT) -> None:
        c, n = self.config, self.config.particles
        v = speed + (c.speed_sigma + c.speed_sigma_rel * abs(speed)) * self.rng.standard_normal(n)
        side = c.slip_sigma * self.rng.standard_normal(n)
        w = yaw_rate + c.yaw_rate_sigma * self.rng.standard_normal(n)
        heading = self.particles[:, 2] + 0.5 * w * dt
        self.particles[:, 0] += (v * np.cos(heading) - side * np.sin(heading)) * dt
        self.particles[:, 1] += (v * np.sin(heading) + side * np.cos(heading)) * dt
        self.particles[:, 2] += w * dt

    def expected_ranges(self, poses: np.ndarray) -> np.ndarray:
        """Noise-free ranges of the filter's beams from chassis poses (x, y, yaw)."""
        mount = self.lidar.mount_x
        mx = poses[:, 0] + mount * np.cos(poses[:, 2])
        my = poses[:, 1] + mount * np.sin(poses[:, 2])
        return np.asarray(
            self._expected(
                jnp.asarray(mx, jnp.float32), jnp.asarray(my, jnp.float32), jnp.asarray(poses[:, 2] + self.heading_shift, jnp.float32)
            )
        )

    def update(self, scan: np.ndarray) -> None:
        c = self.config
        observed = np.minimum(np.asarray(scan)[self.beam_index], self.lidar.max_range)
        expected = self.expected_ranges(self.particles)
        gauss = np.exp(-0.5 * ((observed - expected) / c.sigma_hit) ** 2) / (c.sigma_hit * np.sqrt(2 * np.pi))
        likelihood = (1.0 - c.uniform_weight) * gauss + c.uniform_weight / self.lidar.max_range
        log_w = np.log(self.weights) + c.temper * np.log(likelihood).sum(axis=1)
        log_w -= log_w.max()
        w = np.exp(log_w)
        self.weights = w / w.sum()
        if 1.0 / np.sum(self.weights**2) < 0.5 * c.particles:
            self._resample()

    def _resample(self) -> None:
        n = self.config.particles
        positions = (self.rng.random() + np.arange(n)) / n
        index = np.minimum(np.searchsorted(np.cumsum(self.weights), positions), n - 1)
        self.particles = self.particles[index].copy()
        self.weights = np.full(n, 1.0 / n)

    def estimate(self) -> tuple[float, float, float]:
        w = self.weights
        x, y = w @ self.particles[:, 0], w @ self.particles[:, 1]
        yaw = np.arctan2(w @ np.sin(self.particles[:, 2]), w @ np.cos(self.particles[:, 2]))
        return float(x), float(y), float(yaw)

    def step(self, scan: np.ndarray, speed: float, yaw_rate: float) -> tuple[float, float, float]:
        self.predict(speed, yaw_rate)
        self.update(scan)
        return self.estimate()


@dataclass(frozen=True)
class FilterV2Config:
    particles: int = 500
    beams: int = 90
    beam_stride: int = 12
    sigma_hit: float = 0.10  # m, end point to nearest obstacle
    uniform_weight: float = 0.05
    temper: float = 0.3
    free_space_steps: int = 12  # sphere-tracing steps for beams with no return
    # motion model
    speed_sigma: float = 0.05
    speed_sigma_rel: float = 0.03
    speed_sigma_accel: float = 0.05  # s: extra m/s per m/s^2 of wheel acceleration (slip)
    yaw_rate_sigma: float = 0.02
    slip_sigma: float = 0.05
    scale_init: float = 0.03  # per-particle wheel-speed scale error
    scale_walk: float = 0.001
    bias_init: float = 0.005  # per-particle gyro bias, rad/s
    bias_walk: float = 2e-5
    correlated: bool = True  # False: no scale or bias states (the v2 ablation)
    # v3: a per-particle drive-slip ratio that decays with drive_slip_tau; noise 0 = off (v2)
    drive_slip_sigma: float = 0.0
    drive_slip_sigma_accel: float = 0.0  # extra per-step noise per m/s^2 of wheel acceleration
    drive_slip_tau: float = 0.5  # s
    # v5: a per-particle sideways speed (body sideslip) that decays with side_slip_tau; its noise
    # grows with lateral acceleration (wheel speed x gyro) above side_slip_gate; 0 = off (v4)
    side_slip_sigma_accel: float = 0.0  # per-step noise, m/s per m/s^2 above the gate
    side_slip_gate: float = 6.0  # m/s^2
    side_slip_tau: float = 0.3  # s
    # v6: when fewer of the filter's beams return than this, add evenly spaced returning beams
    # from the full scan up to this count (sparse corners); 0 = off (v4)
    min_returns: int = 0
    init_xy_sigma: float = 0.05
    init_yaw_sigma: float = 0.02


class ParticleFilterV2:
    """Particles carry (x, y, yaw, speed-scale error, gyro bias, drive slip); likelihood-field beams."""

    def __init__(self, tables: LidarTables, lidar: LidarConfig, config: FilterV2Config = FilterV2Config(), seed: int = 0) -> None:
        self.config, self.lidar = config, lidar
        self.rng = np.random.default_rng(seed)
        self.distance = np.asarray(tables.distance, dtype=np.float64)
        self.origin = np.asarray(tables.origin_xy, dtype=np.float64)
        self.cell = np.asarray(tables.cell_xy, dtype=np.float64)
        self.beam_index = np.arange(config.beams) * config.beam_stride
        full = -lidar.fov / 2.0 + np.arange(lidar.num_beams) * lidar.angle_increment
        self.angles = full[self.beam_index]
        self.full_angles = full
        self.particles = np.zeros((config.particles, 7))
        self.weights = np.full(config.particles, 1.0 / config.particles)
        self._last_speed, self._accel = None, 0.0

    def lookup(self, px: np.ndarray, py: np.ndarray) -> np.ndarray:
        """Distance (m) from points to the nearest obstacle cell; far away off the map."""
        rows, columns = self.distance.shape
        column = np.rint((px - self.origin[0]) / self.cell[0]).astype(np.int64)
        row = np.rint((py - self.origin[1]) / self.cell[1]).astype(np.int64)
        inside = (row >= 0) & (row < rows) & (column >= 0) & (column < columns)
        value = self.distance[np.clip(row, 0, rows - 1), np.clip(column, 0, columns - 1)]
        return np.where(inside, value, 2.0 * self.lidar.max_range)

    def reset(self, x: float, y: float, yaw: float, bias: float = 0.0) -> None:
        """bias: prior mean of the gyro bias, e.g. the mean gyro reading while standing still."""
        c, n = self.config, self.config.particles
        self.particles = np.c_[
            x + c.init_xy_sigma * self.rng.standard_normal(n),
            y + c.init_xy_sigma * self.rng.standard_normal(n),
            yaw + c.init_yaw_sigma * self.rng.standard_normal(n),
            (c.scale_init if c.correlated else 0.0) * self.rng.standard_normal(n),
            bias + (c.bias_init if c.correlated else 0.0) * self.rng.standard_normal(n),
            np.zeros(n),
            np.zeros(n),
        ]
        self.weights = np.full(n, 1.0 / n)
        self._last_speed, self._accel = None, 0.0

    def predict(self, speed: float, yaw_rate: float, dt: float = DT) -> None:
        c, n, p = self.config, self.config.particles, self.particles
        if self._last_speed is not None:
            self._accel = 0.8 * self._accel + 0.2 * (speed - self._last_speed) / dt
        self._last_speed = speed
        sigma_v = c.speed_sigma + c.speed_sigma_rel * abs(speed) + c.speed_sigma_accel * abs(self._accel)
        if c.correlated:
            p[:, 3] += c.scale_walk * self.rng.standard_normal(n)
            p[:, 4] += c.bias_walk * self.rng.standard_normal(n)
        if c.drive_slip_sigma > 0.0:
            sigma_slip = c.drive_slip_sigma + c.drive_slip_sigma_accel * abs(self._accel)
            p[:, 5] = np.exp(-dt / c.drive_slip_tau) * p[:, 5] + sigma_slip * self.rng.standard_normal(n)
        v = speed * (1.0 - p[:, 3] - p[:, 5]) + sigma_v * self.rng.standard_normal(n)
        w = yaw_rate - p[:, 4] + c.yaw_rate_sigma * self.rng.standard_normal(n)
        side = c.slip_sigma * self.rng.standard_normal(n)
        if c.side_slip_sigma_accel > 0.0:
            sigma_side = c.side_slip_sigma_accel * max(abs(speed * yaw_rate) - c.side_slip_gate, 0.0)
            p[:, 6] = np.exp(-dt / c.side_slip_tau) * p[:, 6] + sigma_side * self.rng.standard_normal(n)
            side = side + p[:, 6]
        heading = p[:, 2] + 0.5 * w * dt
        p[:, 0] += (v * np.cos(heading) - side * np.sin(heading)) * dt
        p[:, 1] += (v * np.sin(heading) + side * np.cos(heading)) * dt
        p[:, 2] += w * dt

    def log_likelihood(self, poses: np.ndarray, scan: np.ndarray) -> np.ndarray:
        c, lidar = self.config, self.lidar
        observed = np.minimum(np.asarray(scan, dtype=np.float64)[self.beam_index], lidar.max_range)
        returned = observed < lidar.max_range - 0.5
        ox = poses[:, 0:1] + lidar.mount_x * np.cos(poses[:, 2:3])
        oy = poses[:, 1:2] + lidar.mount_x * np.sin(poses[:, 2:3])
        angle = poses[:, 2:3] + self.angles[None, :]
        dx, dy = np.cos(angle), np.sin(angle)
        peak = (1.0 - c.uniform_weight) / (c.sigma_hit * np.sqrt(2.0 * np.pi))
        floor = c.uniform_weight / lidar.max_range
        # returning beams: distance from the end point to the nearest obstacle
        d = self.lookup(ox + observed * dx, oy + observed * dy)
        hit_term = np.log(peak * np.exp(-0.5 * (d / c.sigma_hit) ** 2) + floor)
        extra = 0.0
        if c.min_returns > int(returned.sum()):
            full = np.minimum(np.asarray(scan, dtype=np.float64), lidar.max_range)
            candidates = np.setdiff1d(np.flatnonzero(full < lidar.max_range - 0.5), self.beam_index)
            if len(candidates):
                k = min(c.min_returns - int(returned.sum()), len(candidates))
                pick = candidates[np.unique(np.linspace(0, len(candidates) - 1, k).round().astype(int))]
                a = poses[:, 2:3] + self.full_angles[pick][None, :]
                de = self.lookup(ox + full[pick] * np.cos(a), oy + full[pick] * np.sin(a))
                extra = np.log(peak * np.exp(-0.5 * (de / c.sigma_hit) ** 2) + floor).sum(axis=1)
        # beams with no return: is the path clear? (a few steps of sphere tracing)
        t = np.zeros_like(dx)
        blocked = np.zeros(dx.shape, dtype=bool)
        for _ in range(c.free_space_steps):
            step = self.lookup(ox + t * dx, oy + t * dy)
            blocked |= (step < 0.5 * self.cell.min()) & (t < lidar.max_range - 0.5)
            t = np.minimum(t + np.maximum(step, self.cell.min()), lidar.max_range)
        free_term = np.where(blocked, np.log(floor), np.log(peak + floor))
        return c.temper * (np.where(returned[None, :], hit_term, free_term).sum(axis=1) + extra)

    def update(self, scan: np.ndarray) -> None:
        log_w = np.log(self.weights) + self.log_likelihood(self.particles, scan)
        log_w -= log_w.max()
        w = np.exp(log_w)
        self.weights = w / w.sum()
        if 1.0 / np.sum(self.weights**2) < 0.5 * self.config.particles:
            n = self.config.particles
            positions = (self.rng.random() + np.arange(n)) / n
            index = np.minimum(np.searchsorted(np.cumsum(self.weights), positions), n - 1)
            self.particles = self.particles[index].copy()
            self.weights = np.full(n, 1.0 / n)

    def estimate(self) -> tuple[float, float, float]:
        w, p = self.weights, self.particles
        return float(w @ p[:, 0]), float(w @ p[:, 1]), float(np.arctan2(w @ np.sin(p[:, 2]), w @ np.cos(p[:, 2])))

    def step(self, scan: np.ndarray, speed: float, yaw_rate: float) -> tuple[float, float, float]:
        self.predict(speed, yaw_rate)
        self.update(scan)
        return self.estimate()


V3 = FilterV2Config(bias_init=0.001, drive_slip_sigma=0.002, drive_slip_sigma_accel=0.0008)
# name -> (config, use the standstill gyro calibration as the bias prior)
FILTERS = {
    "v2": (FilterV2Config(), False),
    "v2_v1motion": (FilterV2Config(correlated=False), False),
    "v3": (V3, True),
    "v3_nocal": (replace(V3, bias_init=0.005), False),
    "v3_noslip": (replace(V3, drive_slip_sigma=0.0, drive_slip_sigma_accel=0.0), True),
    "v4": (replace(V3, bias_init=0.0, bias_walk=0.0), True),  # v3 with the bias held at the standstill calibration
    "v6": (replace(V3, bias_init=0.0, bias_walk=0.0, min_returns=30), True),  # v4 plus extra beams on sparse corners
    "v5": (replace(V3, bias_init=0.0, bias_walk=0.0, side_slip_sigma_accel=0.06), True),  # v4 plus the sideslip state
}
HOLD_STEPS = 50  # v3: stand still for 1 s at the start to measure the gyro bias


class PoseSmoother:
    """Removes the estimate's step-to-step jitter before the controller sees it.

    Each step the smoothed pose is carried forward by odometry (wheel speed, bias-corrected
    gyro), then pulled a fraction dt/tau toward the filter's estimate. White jitter shrinks
    by about sqrt(alpha / (2 - alpha)); the cost is a lag of tau times any odometry error
    (wheel-speed scale, sideslip).
    """

    def __init__(self, tau: float, dt: float = DT) -> None:
        self.alpha, self.dt, self.pose = min(dt / tau, 1.0), dt, None

    def step(self, estimate: tuple[float, float, float], speed: float, yaw_rate: float) -> tuple[float, float, float]:
        if self.pose is None:
            self.pose = np.array(estimate, dtype=np.float64)
        else:
            x, y, yaw = self.pose
            heading = yaw + 0.5 * yaw_rate * self.dt
            predicted = np.array([x + speed * np.cos(heading) * self.dt, y + speed * np.sin(heading) * self.dt, yaw + yaw_rate * self.dt])
            d = np.array(estimate) - predicted
            d[2] = (d[2] + np.pi) % (2 * np.pi) - np.pi
            self.pose = predicted + self.alpha * d
        return float(self.pose[0]), float(self.pose[1]), float(self.pose[2])

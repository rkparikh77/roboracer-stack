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

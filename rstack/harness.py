"""Run a controller in RoboRacer Sim and log every control step.

Lap times are recomputed here from logged progress and time, independently of
the simulator's own lap counter, so the two can be checked against each other.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable

import jax
import numpy as np
from roboracer_sim import (
    ActionConfig,
    EnvConfig,
    EpisodeConfig,
    ObservationConfig,
    ResetConfig,
    RewardConfig,
    LidarConfig,
    TrackConfig,
    VehicleConfig,
    make,
)

DT = 0.02  # control period: 2 ms physics x decimation 10


def make_env(
    track: Any, duration: float, allow_offroad: bool = False, max_speed: float = 5.0, lidar: bool = False
) -> Any:
    """``max_speed`` is the car's target-speed cap (5 m/s is the simulator default)."""
    return make(
        EnvConfig(
            backend="mjx",
            vehicle=VehicleConfig(maximum_target_speed=max_speed),
            lidar=LidarConfig(enabled=lidar),
            track=TrackConfig(track=track),
            reset=ResetConfig(mode="authored", authored_spawn_index=0),
            observation=ObservationConfig(mode="state"),
            action=ActionConfig(mode="physical"),
            reward=RewardConfig.traversability_focused(),
            episode=EpisodeConfig(
                duration_seconds=duration,
                offroad_grace_seconds=(duration + 1.0) if allow_offroad else 2.0,
            ),
        )
    )


def body_state(state: Any) -> tuple[np.ndarray, float, float, float, float]:
    """World xy, yaw, body-frame forward speed, lateral speed and yaw rate."""
    qpos = np.asarray(state.data.qpos, dtype=np.float64)
    qvel = np.asarray(state.data.qvel, dtype=np.float64)
    w, x, y, z = qpos[3:7]
    yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    c, s = np.cos(yaw), np.sin(yaw)
    vx = c * qvel[0] + s * qvel[1]
    vy = -s * qvel[0] + c * qvel[1]
    # shortcut: free-joint angular velocity is body-frame; on these gentle grades
    # its z component is the yaw rate, revisit if the car is used on steep terrain.
    return qpos[:2].copy(), float(yaw), float(vx), float(vy), float(qvel[5])


@dataclass
class Run:
    t: np.ndarray
    xy: np.ndarray
    yaw: np.ndarray
    vx: np.ndarray
    vy: np.ndarray
    yaw_rate: np.ndarray
    action: np.ndarray
    progress: np.ndarray  # unwrapped distance along the track reference (m)
    lateral_error: np.ndarray
    offroad: np.ndarray
    sim_lap_count: int
    sim_lap_times: list[float]
    termination: str
    solve_ms: np.ndarray

    def lap_times(self, lap_length: float) -> list[float]:
        return lap_times_from_progress(self.t, self.progress, lap_length)


def lap_times_from_progress(t: np.ndarray, progress: np.ndarray, lap_length: float) -> list[float]:
    """Times between successive crossings of whole multiples of the lap length.

    The first entry is the standing lap from the spawn point.
    """
    n = int(np.floor(progress.max() / lap_length)) if len(progress) else 0
    if n < 1:
        return []
    # progress is monotone for a car driving forward; interp needs increasing x
    mono = np.maximum.accumulate(progress)
    crossings = np.interp(np.arange(0, n + 1) * lap_length, mono, t)
    return list(np.diff(crossings))


def gate_crossings(xy: np.ndarray, centre: np.ndarray, normal: np.ndarray, reach: float = 3.0) -> np.ndarray:
    """Indices of the last sample before each forward crossing of the start gate."""
    along = (xy - centre) @ normal
    near = np.linalg.norm(xy - centre, axis=1) < reach
    return np.flatnonzero((along[:-1] < 0) & (along[1:] >= 0) & near[1:])


def lap_times_from_gate(t: np.ndarray, xy: np.ndarray, centre: np.ndarray, normal: np.ndarray) -> list[float]:
    """Times between forward crossings of the start gate, from positions alone.

    Independent of the simulator's lap counter and of its progress measure
    (which does not advance by exactly one lap length on an offset line).
    """
    along = (xy - centre) @ normal
    hit = gate_crossings(xy, centre, normal)
    frac = -along[hit] / (along[hit + 1] - along[hit])
    return list(np.diff(t[hit] + frac * (t[hit + 1] - t[hit])))


def last_lap(xy: np.ndarray, centre: np.ndarray, normal: np.ndarray) -> np.ndarray:
    """Mask of the last complete gate-to-gate lap; all False if there is none.

    The car may spawn either side of the gate, so counting crossings from the
    start is not safe; the last two crossings always bound one full lap.
    """
    mask = np.zeros(len(xy), dtype=bool)
    hit = gate_crossings(xy, centre, normal)
    if len(hit) >= 2:
        mask[hit[-2] + 1 : hit[-1] + 1] = True
    return mask


def gate(env: Any) -> tuple[np.ndarray, np.ndarray]:
    g = env.track_spec.start_gate
    normal = np.asarray(g.normal[:2], dtype=np.float64)
    return np.asarray(g.center[:2], dtype=np.float64), normal / np.linalg.norm(normal)


def run(
    env: Any,
    policy: Callable[[Any], np.ndarray],
    seed: int = 0,
    max_steps: int | None = None,
) -> Run:
    """Drive ``policy(state) -> (steering rad, target speed m/s)`` until the episode ends."""
    import time

    reset, step = jax.jit(env.reset), jax.jit(env.step)
    _, state = reset(jax.random.PRNGKey(seed))
    limit = int(max_steps or env.config.max_steps)
    rows, actions, solve, laps = [], [], [], []
    info, done = None, False
    for index in range(limit):
        start = time.perf_counter()
        action = np.asarray(policy(state), dtype=np.float32)
        solve.append((time.perf_counter() - start) * 1e3)
        key = jax.random.fold_in(jax.random.PRNGKey(seed), index + 1)
        _, state, _, done_value, info = step(key, state, action)
        xy, yaw, vx, vy, r = body_state(state)
        rows.append(
            (
                (index + 1) * DT,
                xy[0],
                xy[1],
                yaw,
                vx,
                vy,
                r,
                float(state.unwrapped_progress),
                float(info.lateral_error),
                float(info.offroad),
            )
        )
        actions.append(action)
        if bool(info.lap_completed):
            laps.append(float(info.last_lap_time))
        done = bool(done_value)
        if done:
            break
    a = np.asarray(rows, dtype=np.float64).reshape(-1, 10)
    from roboracer_sim.training.common import _termination_reason

    return Run(
        t=a[:, 0],
        xy=a[:, 1:3],
        yaw=a[:, 3],
        vx=a[:, 4],
        vy=a[:, 5],
        yaw_rate=a[:, 6],
        action=np.asarray(actions),
        progress=a[:, 7],
        lateral_error=a[:, 8],
        offroad=a[:, 9],
        sim_lap_count=int(info.lap_count) if info is not None else 0,
        sim_lap_times=laps,
        termination=_termination_reason(info, done) if info is not None else "none",
        solve_ms=np.asarray(solve),
    )


class Sensors:
    """What a real car could read: lidar scan, gyro yaw rate, mean wheel speed."""

    def __init__(self, env: Any) -> None:
        import mujoco

        model = env.model_mujoco
        gyro = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "gyro")
        self.gyro = int(model.sensor_adr[gyro])  # 3-axis, body frame
        self.wheels = np.asarray(env._joint_addresses.wheel_qvel)
        self.radius = float(env.config.vehicle.wheel_radius)
        self._scan = jax.jit(env._lidar)

    def read(self, state: Any) -> tuple[np.ndarray, float, float]:
        data = state.data
        scan = np.asarray(self._scan(data, state.step))
        # Yaw rate about the world vertical: the body-frame gyro projected onto
        # "up" in the body frame. shortcut: roll and pitch come from the true
        # orientation (an IMU attitude filter estimates them well; yaw it cannot).
        w, x, y, z = np.asarray(data.qpos, dtype=np.float64)[3:7]
        up_in_body = np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])
        gyro = float(np.asarray(data.sensordata)[self.gyro : self.gyro + 3] @ up_in_body)
        speed = float(np.mean(np.asarray(data.qvel)[self.wheels])) * self.radius
        return scan, gyro, speed

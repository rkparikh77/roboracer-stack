"""Path-tracking model-predictive controller on a kinematic bicycle model.

States are the lateral and heading errors to a closed reference line; the input
is steering. The model is linearised about the line's own curvature at each
step of the horizon (linear time-varying), which makes the problem a
box-constrained least-squares problem solved with SciPy. Speed is not optimised
here: the target speed comes from the line's speed profile. Simulation only.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import lsq_linear

from rstack.raceline import geometry, smooth_closed


# Speed-loop time constant (s): car mass / (4 wheels x 10 N per m/s), from the
# simulator's vehicle.xml velocity actuators.
SPEED_LOOP_TAU = 3.55 / 40.0


def speed_command(line: "Line", s: float, vx: float, lead_s: float = SPEED_LOOP_TAU) -> float:
    """Planned speed ``lead_s`` seconds ahead of the car along the line.

    A first-order speed loop with time constant ``lead_s`` given this command
    follows a ramp in the plan with no steady lag, so the drive force matches the
    planned acceleration instead of saturating.
    """
    return float(line.at(np.array([s + max(vx, 0.0) * lead_s]))[1][0])


class Line:
    """A closed reference line with arc length, heading, curvature and speed."""

    def __init__(self, xy: np.ndarray, speed: np.ndarray) -> None:
        self.xy = np.asarray(xy, dtype=np.float64)
        self.speed = np.asarray(speed, dtype=np.float64)
        self.ds, kappa, self.heading = geometry(self.xy)
        self.kappa = smooth_closed(kappa, 5)
        self.s = np.r_[0.0, np.cumsum(self.ds)[:-1]]
        self.length = float(self.ds.sum())
        self._hint: int | None = None

    @classmethod
    def from_csv(cls, path: str) -> "Line":
        table = np.loadtxt(path, delimiter=",", comments="#", ndmin=2)
        return cls(table[:, :2], table[:, 3])

    def project(self, xy: np.ndarray, window: int = 40) -> tuple[float, float, float]:
        """Arc length, signed lateral offset (+ left) and line heading at ``xy``."""
        n = len(self.xy)
        if self._hint is None:
            candidates = np.arange(n)
        else:
            candidates = (self._hint + np.arange(-window, window + 1)) % n
        a = self.xy[candidates]
        d = np.roll(self.xy, -1, axis=0)[candidates] - a
        t = np.clip(np.einsum("ij,ij->i", xy - a, d) / np.maximum(self.ds[candidates] ** 2, 1e-12), 0.0, 1.0)
        gap = xy - (a + t[:, None] * d)
        best = int(np.argmin(np.einsum("ij,ij->i", gap, gap)))
        i = int(candidates[best])
        if self._hint is not None and np.hypot(*gap[best]) > 1.5:
            self._hint = None  # the car was moved: search the whole line
            return self.project(xy, window)
        self._hint = i
        heading = self.heading[i]
        offset = -np.sin(heading) * gap[best, 0] + np.cos(heading) * gap[best, 1]
        return float(self.s[i] + t[best] * self.ds[i]), float(offset), float(heading)

    def at(self, s: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Curvature and profile speed at arc lengths ``s`` (wrapped, interpolated)."""
        s = np.mod(s, self.length)
        knots = np.r_[self.s, self.length]
        return (
            np.interp(s, knots, np.r_[self.kappa, self.kappa[0]]),
            np.interp(s, knots, np.r_[self.speed, self.speed[0]]),
        )


@dataclass(frozen=True)
class MPCConfig:
    wheelbase: float = 0.325
    steering_limit: float = 0.4189
    horizon: int = 25
    dt: float = 0.04  # 1 s of preview
    q_lateral: float = 40.0
    q_heading: float = 4.0
    r_steer: float = 1.0  # steering away from the curvature feedforward
    r_rate: float = 20.0  # change in steering between steps
    # speed target is read this far ahead on the line, the same rule as the
    # simulator's pure pursuit, so the two controllers differ only in steering
    base_lookahead: float = 0.60
    speed_lookahead_gain: float = 0.25
    maximum_lookahead: float = 1.25
    # if set, ignore the three look-ahead fields above for speed and use
    # speed_command with this lead time instead
    speed_lead_s: float | None = None


def solve_steering(
    lateral: float,
    heading_error: float,
    speeds: np.ndarray,
    kappas: np.ndarray,
    previous_steer: float,
    config: MPCConfig,
) -> np.ndarray:
    """Steering sequence (rad) over the horizon.

    ``speeds`` and ``kappas`` are the predicted speed and line curvature at each
    step. Linearised error model, with ``u = steer - atan(L * kappa)``:
    ``e_y' = v * e_psi`` and ``e_psi' = v * (1 + (L kappa)^2) / L * u``.
    """
    n, dt, wheelbase = config.horizon, config.dt, config.wheelbase
    feedforward = np.arctan(wheelbase * kappas)
    gain = speeds * dt * (1.0 + (wheelbase * kappas) ** 2) / wheelbase
    # condensed prediction: error at step k+1 = free[k] + effect[k] @ u
    state = np.array([lateral, heading_error])
    effect = np.zeros((2, n))
    rows, targets = [], []
    for k in range(n):
        transition = np.array([[1.0, speeds[k] * dt], [0.0, 1.0]])
        state = transition @ state
        effect = transition @ effect
        effect[1, k] += gain[k]
        rows.append(np.sqrt(config.q_lateral) * effect[0])
        targets.append(-np.sqrt(config.q_lateral) * state[0])
        rows.append(np.sqrt(config.q_heading) * effect[1])
        targets.append(-np.sqrt(config.q_heading) * state[1])
    rows.extend(np.sqrt(config.r_steer) * np.eye(n))
    targets.extend(np.zeros(n))
    # steering change: (u_k + ff_k) - (u_{k-1} + ff_{k-1}), with the applied steer before step 0
    difference = np.eye(n) - np.eye(n, k=-1)
    before = np.r_[previous_steer, feedforward[:-1]]
    rows.extend(np.sqrt(config.r_rate) * difference)
    targets.extend(-np.sqrt(config.r_rate) * (feedforward - before))
    solution = lsq_linear(
        np.asarray(rows),
        np.asarray(targets),
        bounds=(-config.steering_limit - feedforward, config.steering_limit - feedforward),
        method="bvls",
    )
    return solution.x + feedforward


class MPCPolicy:
    """``policy(state) -> (steering rad, target speed m/s)`` for the harness."""

    def __init__(self, line: Line, config: MPCConfig = MPCConfig()) -> None:
        self.line, self.config = line, config
        self.previous_steer = 0.0

    def control(self, xy: np.ndarray, yaw: float, vx: float) -> tuple[float, float]:
        config = self.config
        s, lateral, line_heading = self.line.project(xy)
        heading_error = (yaw - line_heading + np.pi) % (2.0 * np.pi) - np.pi
        # predicted speeds: start from the measured speed, then follow the profile
        positions = np.empty(config.horizon)
        speeds = np.empty(config.horizon)
        position, speed = s, max(vx, 0.5)
        for k in range(config.horizon):
            positions[k], speeds[k] = position, speed
            position += speed * config.dt
            speed = max(float(self.line.at(np.array([position]))[1][0]), 0.5)
        kappas, _ = self.line.at(positions)
        steer = float(solve_steering(lateral, heading_error, speeds, kappas, self.previous_steer, config)[0])
        self.previous_steer = steer
        if config.speed_lead_s is not None:
            return steer, speed_command(self.line, s, vx, config.speed_lead_s)
        lookahead = np.clip(
            config.base_lookahead + config.speed_lookahead_gain * max(vx, 0.0),
            config.base_lookahead,
            config.maximum_lookahead,
        )
        target_speed = float(self.line.at(np.array([s + lookahead]))[1][0])
        return steer, target_speed

    def __call__(self, state) -> np.ndarray:
        from rstack.harness import body_state

        xy, yaw, vx, _, _ = body_state(state)
        return np.array(self.control(xy, yaw, vx), dtype=np.float32)

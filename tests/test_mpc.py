import numpy as np
from rstack.mpc import SPEED_LOOP_TAU, Line, MPCConfig, MPCPolicy, solve_steering, speed_command
from test_raceline import circle, stadium

CFG = MPCConfig()


def bicycle(policy, xy, yaw, speed, steps, dt=0.02, wheelbase=0.325):
    """Exact kinematic bicycle driven by the controller; returns lateral errors."""
    errors, steers = [], []
    for _ in range(steps):
        steer, _ = policy.control(xy, yaw, speed)
        steers.append(steer)
        xy = xy + speed * dt * np.array([np.cos(yaw), np.sin(yaw)])
        yaw += speed * dt * np.tan(steer) / wheelbase
        errors.append(policy.line.project(xy)[1])
    return np.array(errors), np.array(steers)


def test_projection_signs_and_seam():
    xy, _ = circle(5.0, 400)
    line = Line(xy, np.full(len(xy), 2.0))
    s, offset, heading = line.project(np.array([4.0, 0.0]))  # inside a CCW circle = left
    assert abs(offset - 1.0) < 1e-3 and abs(s) < 0.02 and abs(heading - np.pi / 2) < 0.02
    assert abs(line.project(np.array([6.0, 0.0]))[1] + 1.0) < 1e-3
    # just before the seam: arc length is near the full length, not near zero
    line._hint = None
    s, _, _ = line.project(np.array([5.0 * np.cos(-0.01), 5.0 * np.sin(-0.01)]))
    assert abs(s - (line.length - 0.05)) < 0.01


def test_on_a_straight_with_no_error_steering_is_zero():
    steer = solve_steering(0.0, 0.0, np.full(25, 3.0), np.zeros(25), 0.0, CFG)
    np.testing.assert_allclose(steer, 0.0, atol=1e-9)


def test_left_of_line_steers_right_and_respects_limit():
    steer = solve_steering(0.3, 0.0, np.full(25, 3.0), np.zeros(25), 0.0, CFG)
    assert steer[0] < 0
    huge = solve_steering(5.0, 1.0, np.full(25, 3.0), np.zeros(25), 0.0, CFG)
    assert np.all(np.abs(huge) <= CFG.steering_limit + 1e-9)
    assert abs(huge[0] + CFG.steering_limit) < 1e-6  # saturated, to the right


def test_on_a_circle_steering_is_the_feedforward():
    kappa = 0.25
    steer = solve_steering(0.0, 0.0, np.full(25, 3.0), np.full(25, kappa), np.arctan(0.325 * kappa), CFG)
    np.testing.assert_allclose(steer, np.arctan(0.325 * kappa), atol=1e-6)


def test_closed_loop_tracks_a_stadium_and_recovers_from_an_offset():
    xy, _ = stadium(straight=10.0, radius=3.0, step=0.15)
    line = Line(xy, np.full(len(xy), 3.0))
    policy = MPCPolicy(line)
    start = xy[0] + np.array([0.0, 0.4])  # 0.4 m to the left of the start
    errors, steers = bicycle(policy, start, 0.0, 3.0, steps=int(line.length / 3.0 / 0.02))
    assert abs(errors[0]) > 0.3
    assert np.abs(errors[100:]).max() < 0.05  # converged within 2 s and held round both corners
    assert np.abs(np.diff(steers)).max() < 0.2  # no chatter


def test_lead_speed_follows_a_ramp_where_lookahead_overshoots():
    """First-order speed loop on a straight whose planned speed rises 0.5 m/s per m."""
    x = np.arange(0.0, 200.0, 0.1)
    xy = np.c_[x, np.zeros_like(x)]
    xy = np.r_[xy, np.c_[x[::-1], np.full_like(x, -5.0)]]  # a closed loop; only the first leg is driven
    plan = np.r_[np.clip(2.0 + 0.5 * x, 0, 7.0), np.full_like(x, 7.0)]
    line = Line(xy, plan)
    tau = SPEED_LOOP_TAU

    def drive(command):
        line._hint = None
        pos, v, worst_gap, worst_force = 0.0, 2.0, 0.0, 0.0
        for _ in range(int(1.5 / 0.002)):
            planned = 2.0 + 0.5 * pos
            accel = (command(pos, v) - v) / tau
            worst_gap = max(worst_gap, v - planned)
            worst_force = max(worst_force, accel / (0.5 * v))  # actual / planned acceleration
            v += accel * 0.002
            pos += v * 0.002
        return worst_gap, worst_force

    gap, ratio = drive(lambda pos, v: speed_command(line, pos, v, tau))
    assert gap < 0.01 and ratio < 1.05  # never ahead of the plan, never pushes harder than it
    # the simulator's pure-pursuit rule: speed read at clip(0.6 + 0.25 v, 0.6, 1.25) m ahead
    gap, ratio = drive(lambda pos, v: float(line.at(np.array([pos + np.clip(0.6 + 0.25 * v, 0.6, 1.25)]))[1][0]))
    assert ratio > 2.0  # the look-ahead rule asks for more than twice the planned acceleration

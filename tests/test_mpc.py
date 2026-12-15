import numpy as np
from rstack.mpc import Line, MPCConfig, MPCPolicy, solve_steering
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

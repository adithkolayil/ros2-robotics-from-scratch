import math
import pytest
from my_robot_control.go_to_goal_math import wrap_angle, compute_errors, compute_command
from my_robot_control.pid import PID


@pytest.mark.parametrize('angle, expected', [
    (0.0, 0.0), (math.pi / 2, math.pi / 2), (3 * math.pi / 2, -math.pi / 2),
    (-3 * math.pi / 2, math.pi / 2), (4 * math.pi + 0.1, 0.1)])
def test_wrap_angle(angle, expected):
    assert wrap_angle(angle) == pytest.approx(expected)


def test_errors_goal_straight_ahead():
    d, e = compute_errors(0, 0, 0, 2, 0)
    assert d == pytest.approx(2.0) and e == pytest.approx(0.0)


def test_errors_goal_to_the_left():
    d, e = compute_errors(1, 1, 0, 1, 3)
    assert d == pytest.approx(2.0) and e == pytest.approx(math.pi / 2)


def test_errors_wraps_around():
    # robot faces +170 deg, goal is at -170 deg direction -> turn +20 deg, not -340
    th = math.radians(170)
    gx, gy = math.cos(math.radians(-170)), math.sin(math.radians(-170))
    _, e = compute_errors(0, 0, th, gx, gy)
    assert e == pytest.approx(math.radians(20))


def _pids():
    return PID(kp=0.5), PID(kp=2.0)


def test_command_at_goal_stops():
    lin, ang = _pids()
    assert compute_command(0.01, 1.0, lin, ang, 0.1) == (0.0, 0.0)


def test_command_turns_in_place_when_facing_away():
    lin, ang = _pids()
    v, w = compute_command(2.0, math.radians(90), lin, ang, 0.1)
    assert v == 0.0 and w == pytest.approx(2.0 * math.radians(90))


def test_command_drives_when_roughly_aligned():
    lin, ang = _pids()
    v, w = compute_command(2.0, math.radians(10), lin, ang, 0.1)
    assert v == pytest.approx(0.5 * 2.0 * math.cos(math.radians(10)))
    assert w == pytest.approx(2.0 * math.radians(10))

import pytest
from my_robot_control.pid import PID


def test_p_only():
    pid = PID(kp=2.0)
    assert pid.update(1.5, 0.1) == pytest.approx(3.0)
    assert pid.update(-1.0, 0.1) == pytest.approx(-2.0)


def test_invalid_dt():
    with pytest.raises(ValueError):
        PID(kp=1.0).update(1.0, 0.0)


def test_integral_accumulates():
    pid = PID(kp=0.0, ki=1.0)
    out = 0.0
    for _ in range(10):                 # error 2 for 10 * 0.1 s -> integral = 2
        out = pid.update(2.0, 0.1)
    assert out == pytest.approx(2.0)


def test_derivative_first_call_is_zero_then_slope():
    pid = PID(kp=0.0, kd=1.0)
    assert pid.update(5.0, 0.1) == pytest.approx(0.0)      # no previous error yet
    assert pid.update(4.0, 0.1) == pytest.approx(-10.0)    # (4-5)/0.1


def test_output_limits():
    pid = PID(kp=10.0, output_limits=(-1.0, 1.0))
    assert pid.update(5.0, 0.1) == pytest.approx(1.0)
    assert pid.update(-5.0, 0.1) == pytest.approx(-1.0)
    assert pid.update(0.05, 0.1) == pytest.approx(0.5)


def test_reset():
    pid = PID(kp=0.0, ki=1.0, kd=1.0)
    pid.update(1.0, 0.1)
    pid.update(2.0, 0.1)
    pid.reset()
    assert pid.update(1.0, 0.1) == pytest.approx(0.1)      # fresh integral, no D


def test_anti_windup():
    pid = PID(kp=0.0, ki=1.0, output_limits=(-1.0, 1.0))
    for _ in range(1000):               # long saturation: error 1 for 100 s
        pid.update(1.0, 0.1)
    # Without anti-windup the integral would be ~100 and the output would stay
    # stuck at +1 for a long time. With it, a negative error reacts quickly:
    out = 0.0
    for _ in range(25):
        out = pid.update(-1.0, 0.1)
    assert out < 0.0

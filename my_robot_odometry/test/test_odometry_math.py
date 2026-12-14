"""Unit tests for the odometry maths:  colcon test --packages-select my_robot_odometry"""
import math
import pytest
from my_robot_odometry.odometry_math import DiffDriveOdometry

R, L = 0.05, 0.30


def drive(odo, d_phi_left, d_phi_right, steps=100):
    phi_l = phi_r = 0.0
    odo.update(0.0, 0.0, 0.0)
    for _ in range(steps):
        phi_l += d_phi_left / steps
        phi_r += d_phi_right / steps
        odo.update(phi_l, phi_r, 0.01)


def test_straight_line():
    odo = DiffDriveOdometry(R, L)
    drive(odo, 20.0, 20.0)                       # 20 rad * 0.05 m = 1 m
    assert odo.x == pytest.approx(1.0)
    assert odo.y == pytest.approx(0.0, abs=1e-9)
    assert odo.theta == pytest.approx(0.0, abs=1e-9)


def test_spin_in_place_quarter_turn():
    odo = DiffDriveOdometry(R, L)
    # quarter turn: each wheel travels (pi/2 * L/2) metres in opposite directions
    d = (math.pi / 2) * (L / 2) / R
    drive(odo, -d, d)
    assert odo.theta == pytest.approx(math.pi / 2)
    assert math.hypot(odo.x, odo.y) == pytest.approx(0.0, abs=1e-9)


def test_quarter_circle_arc():
    odo = DiffDriveOdometry(R, L)
    radius = 1.0                                  # ICR 1 m to the left
    arc = math.pi / 2
    d_left = arc * (radius - L / 2) / R
    d_right = arc * (radius + L / 2) / R
    drive(odo, d_left, d_right, steps=1000)
    assert odo.x == pytest.approx(1.0, abs=1e-3)
    assert odo.y == pytest.approx(1.0, abs=1e-3)
    assert odo.theta == pytest.approx(math.pi / 2, abs=1e-6)

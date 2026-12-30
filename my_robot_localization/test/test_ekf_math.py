import math

import numpy as np
import pytest

from my_robot_localization.ekf_math import (
    motion_model, jacobian_F, predict, measurement_model, jacobian_H, update)

deg = math.radians


def numeric_jacobian(fun, x, eps=1e-6):
    """Finite differences: change one state variable a tiny bit, see how fun changes."""
    f0 = np.asarray(fun(x), dtype=float)
    J = np.zeros((f0.size, x.size))
    for i in range(x.size):
        dx = np.zeros_like(x)
        dx[i] = eps
        J[:, i] = (np.asarray(fun(x + dx)) - np.asarray(fun(x - dx))) / (2 * eps)
    return J


# ---------- motion model ----------
def test_motion_straight():
    assert motion_model(np.array([0.0, 0.0, 0.0]), (1.0, 0.0)) == pytest.approx([1, 0, 0])


def test_motion_facing_up():
    assert motion_model(np.array([1.0, 1.0, deg(90)]), (2.0, 0.0)) == pytest.approx([1, 3, deg(90)])


def test_motion_turn_in_place():
    assert motion_model(np.array([0.0, 0.0, 0.0]), (0.0, deg(90))) == pytest.approx([0, 0, deg(90)])


def test_motion_wraps_heading():
    out = motion_model(np.array([0.0, 0.0, deg(170)]), (0.0, deg(20)))
    assert out[2] == pytest.approx(deg(-170))


def test_motion_returns_numpy_array():
    assert isinstance(motion_model(np.zeros(3), (1.0, 0.1)), np.ndarray)


# ---------- jacobian F ----------
@pytest.mark.parametrize('x, u', [
    (np.array([0.0, 0.0, 0.0]), (1.0, 0.0)),
    (np.array([1.0, -2.0, deg(60)]), (0.5, deg(10))),
    (np.array([3.0, 1.0, deg(-120)]), (0.2, deg(-30)))])
def test_jacobian_F_matches_finite_differences(x, u):
    F = jacobian_F(x, u)
    assert F.shape == (3, 3)
    assert F == pytest.approx(numeric_jacobian(lambda s: motion_model(s, u), x), abs=1e-5)


# ---------- predict ----------
def test_predict_mean_is_motion_model():
    x = np.array([1.0, 2.0, deg(30)])
    x_new, _ = predict(x, np.eye(3) * 0.1, (0.5, deg(5)), np.eye(3) * 0.01)
    assert x_new == pytest.approx(motion_model(x, (0.5, deg(5))))


def test_predict_covariance_formula():
    x = np.array([0.0, 0.0, deg(45)])
    P = np.diag([0.1, 0.2, 0.05])
    Q = np.diag([0.01, 0.01, 0.001])
    u = (1.0, deg(10))
    F = jacobian_F(x, u)
    _, P_new = predict(x, P, u, Q)
    assert P_new == pytest.approx(F @ P @ F.T + Q)


def test_predict_heading_uncertainty_spreads_into_position():
    # only heading is uncertain; driving forward must make y uncertain too
    P = np.diag([0.0, 0.0, 0.1])
    _, P_new = predict(np.zeros(3), P, (2.0, 0.0), np.zeros((3, 3)))
    assert P_new[1, 1] > 0.3


# ---------- measurement model ----------
def test_measurement_basic():
    assert measurement_model(np.zeros(3), np.array([3.0, 4.0])) == pytest.approx(
        [5.0, math.atan2(4, 3)])


def test_measurement_bearing_is_relative_to_heading():
    assert measurement_model(np.array([0.0, 0.0, deg(90)]), np.array([0.0, 2.0])) == pytest.approx(
        [2.0, 0.0], abs=1e-9)


def test_measurement_bearing_wraps():
    x = np.array([0.0, 0.0, deg(170)])
    lm = np.array([math.cos(deg(-170)), math.sin(deg(-170))])
    assert measurement_model(x, lm)[1] == pytest.approx(deg(20))


# ---------- jacobian H ----------
@pytest.mark.parametrize('x, lm', [
    (np.array([0.0, 0.0, 0.0]), np.array([3.0, 4.0])),
    (np.array([1.0, 2.0, deg(70)]), np.array([-2.0, 5.0])),
    (np.array([-1.0, 0.5, deg(-100)]), np.array([2.0, -3.0]))])
def test_jacobian_H_matches_finite_differences(x, lm):
    H = jacobian_H(x, lm)
    assert H.shape == (2, 3)
    assert H == pytest.approx(numeric_jacobian(lambda s: measurement_model(s, lm), x), abs=1e-5)


# ---------- update ----------
R = np.diag([0.1 ** 2, deg(3) ** 2])
LM = np.array([4.0, 3.0])


def test_update_with_expected_measurement_keeps_mean_shrinks_cov():
    x = np.array([1.0, 1.0, deg(20)])
    P = np.diag([0.5, 0.5, 0.1])
    z = measurement_model(x, LM)
    x_new, P_new = update(x, P, z, LM, R)
    assert x_new == pytest.approx(x)
    assert np.trace(P_new) < np.trace(P)


def test_update_pulls_toward_truth():
    truth = np.array([1.0, 1.0, 0.0])
    guess = np.array([1.5, 0.6, 0.0])
    P = np.diag([1.0, 1.0, 0.01])
    z = measurement_model(truth, LM)
    x_new, _ = update(guess, P, z, LM, R)
    assert np.linalg.norm(x_new[:2] - truth[:2]) < np.linalg.norm(guess[:2] - truth[:2])


def test_update_wraps_bearing_innovation():
    # landmark almost straight behind: expected bearing ~ +179 deg, measured ~ -179 deg
    x = np.array([0.0, 0.0, 0.0])
    lm = np.array([-3.0, 0.05])
    z = measurement_model(x, lm)
    z[1] = -z[1]                       # tiny 2-degree difference across the +-180 line
    P = np.diag([0.1, 0.1, 0.1])
    x_new, _ = update(x, P, z, lm, R)
    assert abs(x_new[2]) < deg(5)      # without wrapping, theta would jump by ~ 360 deg * K


def test_update_keeps_covariance_symmetric():
    P = np.array([[0.4, 0.1, 0.02], [0.1, 0.3, 0.01], [0.02, 0.01, 0.05]])
    _, P_new = update(np.array([0.5, 0.5, 0.3]), P, np.array([3.6, 0.3]), LM, R)
    assert P_new == pytest.approx(P_new.T, abs=1e-9)

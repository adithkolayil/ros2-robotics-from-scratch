import math
import pytest
from my_robot_localization.gaussian_1d import gaussian_pdf, predict, update


# ---------- gaussian_pdf ----------
def test_pdf_peak_value():
    # at the mean, f = 1/sqrt(2*pi*var); for var=1 that's ~0.3989
    assert gaussian_pdf(0.0, 0.0, 1.0) == pytest.approx(0.398942, rel=1e-5)


def test_pdf_symmetric_and_smaller_away_from_mean():
    a = gaussian_pdf(3.0, 2.0, 0.5)
    b = gaussian_pdf(1.0, 2.0, 0.5)
    assert a == pytest.approx(b)
    assert a < gaussian_pdf(2.0, 2.0, 0.5)


def test_pdf_wider_is_flatter():
    assert gaussian_pdf(0.0, 0.0, 4.0) < gaussian_pdf(0.0, 0.0, 1.0)


def test_pdf_invalid_variance():
    with pytest.raises(ValueError):
        gaussian_pdf(0.0, 0.0, 0.0)


# ---------- predict ----------
def test_predict_adds_means_and_variances():
    assert predict(10.0, 4.0, 1.0, 2.0) == pytest.approx((11.0, 6.0))


def test_predict_uncertainty_only_grows():
    mu, var = 0.0, 1.0
    for _ in range(5):
        new_mu, new_var = predict(mu, var, 0.5, 0.1)
        assert new_var > var
        mu, var = new_mu, new_var


# ---------- update ----------
def test_update_equal_variances_gives_midpoint_and_half_variance():
    assert update(10.0, 4.0, 12.0, 4.0) == pytest.approx((11.0, 2.0))


def test_update_trusts_the_more_certain_source():
    mu, var = update(0.0, 100.0, 10.0, 1.0)     # very unsure belief, good sensor
    assert mu == pytest.approx(10.0 * 100 / 101)
    assert mu > 9.8
    mu, var = update(0.0, 1.0, 10.0, 100.0)     # good belief, bad sensor
    assert mu < 0.2


def test_update_never_increases_variance():
    for var, z_var in [(1, 1), (5, 0.1), (0.1, 5), (3, 3)]:
        _, new_var = update(0.0, var, 7.0, z_var)
        assert new_var < var and new_var < z_var


def test_update_variance_matches_parallel_formula():
    # 1/new_var = 1/var + 1/z_var
    _, new_var = update(3.0, 2.0, 5.0, 6.0)
    assert new_var == pytest.approx(1.0 / (1.0 / 2.0 + 1.0 / 6.0))


# ---------- a full filter cycle ----------
def test_predict_update_cycle():
    mu, var = 0.0, 1.0
    mu, var = predict(mu, var, 1.0, 0.5)        # -> N(1, 1.5)
    mu, var = update(mu, var, 1.4, 0.5)         # K = 0.75 -> N(1.3, 0.375)
    assert (mu, var) == pytest.approx((1.3, 0.375))

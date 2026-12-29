#!/usr/bin/env python3
"""
Session 5A - 2D EKF playground (uses YOUR ekf_math.py).

A differential-drive robot drives a loop among 6 known landmarks.
  - Odometry (wheel encoders) gives u = (ds, dtheta) every step, but the TRUE
    motion has slip noise the robot doesn't know about.
  - Every MEAS_EVERY steps a range-bearing sensor sees every landmark within
    MAX_RANGE, with noise.

Compare dead reckoning (predict only) with the EKF (predict + update).
Ellipses show the 95% position uncertainty (2 sigma).

Run (after your tests pass):   python3 python_basics/ekf_2d_playground.py
Try: MEAS_EVERY = 5 / 50,  MAX_RANGE = 2.0 / 10.0,  SLIP_STD = 0.02 / 0.15,
     LANDMARKS = only one of them,  R_SCALE = 0.1 (filter trusts sensor too much)
"""
import math
import os
import random
import sys

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Ellipse

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'my_robot_localization'))
from my_robot_localization.ekf_math import predict, update, measurement_model, wrap_angle  # noqa: E402

DT = 0.1
STEPS = 1400               # 140 s = about two laps
LANDMARKS = np.array([[4.5, -1.5], [10.5, 2.0], [10.5, 7.5], [4.0, 10.0], [-1.5, 6.0], [-1.0, 1.0]])

SLIP_STD = 0.08            # relative noise of the real motion (8%)
TURN_SLIP_STD = 0.08
MAX_RANGE = 3.5            # sensor range [m]
RANGE_STD = 0.10           # [m]
BEARING_STD = math.radians(3.0)
MEAS_EVERY = 10            # one sensor scan per second
R_SCALE = 0.1             # >1: filter distrusts the sensor, <1: trusts it too much
SEED = 1


def command(t):
    """A square loop: 16 s straight (8 m), then a 90-degree left turn in 2 s."""
    phase = t % 18.0
    if phase < 16.0:
        return 0.5, 0.0
    return 0.3, math.pi / 4.0


def motion_cov(u):
    """Given. Process noise Q grows with how far / how much the robot moved."""
    ds, dth = u
    return np.diag([(SLIP_STD * ds) ** 2 + 1e-6,
                    (SLIP_STD * ds) ** 2 + 1e-6,
                    (TURN_SLIP_STD * dth) ** 2 + (0.01 * ds) ** 2 + 1e-6])


def ellipse(ax, x, P, color, alpha=0.25):
    vals, vecs = np.linalg.eigh(P[:2, :2])
    vals = np.maximum(vals, 1e-12)
    angle = math.degrees(math.atan2(vecs[1, 1], vecs[0, 1]))
    w, h = 2 * 2 * math.sqrt(vals[1]), 2 * 2 * math.sqrt(vals[0])    # 2 sigma
    ax.add_patch(Ellipse((x[0], x[1]), w, h, angle=angle, fc=color, ec=color,
                         alpha=alpha, lw=1))


def main():
    random.seed(SEED)
    R = np.diag([RANGE_STD ** 2, BEARING_STD ** 2]) * R_SCALE
    start = np.array([0.5, 0.0, 0.0])
    x_true = start.copy()
    x_dr, P_dr = start.copy(), np.diag([0.01, 0.01, 0.001])
    x_ekf, P_ekf = start.copy(), P_dr.copy()

    hist = {k: [] for k in ('true', 'dr', 'ekf', 'err_dr', 'err_ekf', 'sig_ekf', 'sig_dr')}
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(14, 6), gridspec_kw={'width_ratios': [1.2, 1]})

    for k in range(STEPS):
        v, w = command(k * DT)
        u = (v * DT, w * DT)                                    # what odometry reports
        ds_true = u[0] * (1 + random.gauss(0, SLIP_STD))        # what really happened
        dth_true = u[1] * (1 + random.gauss(0, TURN_SLIP_STD)) + random.gauss(0, 0.01 * u[0])
        a = x_true[2] + dth_true / 2
        x_true = np.array([x_true[0] + ds_true * math.cos(a), x_true[1] + ds_true * math.sin(a),
                           wrap_angle(x_true[2] + dth_true)])

        Q = motion_cov(u)
        x_dr, P_dr = predict(x_dr, P_dr, u, Q)
        x_ekf, P_ekf = predict(x_ekf, P_ekf, u, Q)

        if k % MEAS_EVERY == 0:
            for lm in LANDMARKS:
                z_true = measurement_model(x_true, lm)
                if z_true[0] > MAX_RANGE:
                    continue
                z = z_true + np.array([random.gauss(0, RANGE_STD), random.gauss(0, BEARING_STD)])
                x_ekf, P_ekf = update(x_ekf, P_ekf, z, lm, R)
                ax.plot([x_true[0], lm[0]], [x_true[1], lm[1]], color='tab:red', lw=0.3, alpha=0.3)

        hist['true'].append(x_true[:2].copy())
        hist['dr'].append(x_dr[:2].copy())
        hist['ekf'].append(x_ekf[:2].copy())
        hist['err_dr'].append(np.linalg.norm(x_dr[:2] - x_true[:2]))
        hist['err_ekf'].append(np.linalg.norm(x_ekf[:2] - x_true[:2]))
        hist['sig_ekf'].append(math.sqrt(np.trace(P_ekf[:2, :2])))
        hist['sig_dr'].append(math.sqrt(np.trace(P_dr[:2, :2])))
        if k % 60 == 0 and k > 0:
            ellipse(ax, x_dr, P_dr, 'tab:orange', 0.12)
            ellipse(ax, x_ekf, P_ekf, 'tab:blue', 0.35)

    for key in ('true', 'dr', 'ekf'):
        hist[key] = np.array(hist[key])
    ax.plot(*hist['true'].T, 'k', lw=2, label='true path')
    ax.plot(*hist['dr'].T, color='tab:orange', lw=2, label='dead reckoning')
    ax.plot(*hist['ekf'].T, color='tab:blue', lw=2, label='EKF')
    ax.scatter(*LANDMARKS.T, marker='*', s=250, c='tab:red', zorder=5, label='landmarks')
    ax.set_aspect('equal'); ax.grid(True); ax.legend(loc='center', fontsize=8)
    ax.set_title('Paths and 95% uncertainty ellipses (red lines: landmark sightings)')

    t = np.arange(STEPS) * DT
    ax2.plot(t, hist['err_dr'], color='tab:orange', lw=2, label='dead reckoning error')
    ax2.plot(t, hist['err_ekf'], color='tab:blue', lw=2, label='EKF error')
    ax2.plot(t, 2 * np.array(hist['sig_ekf']), 'b--', lw=1, label='EKF 2σ (what it believes)')
    ax2.set_xlabel('time [s]'); ax2.set_ylabel('position error [m]')
    ax2.set_title('Error over time'); ax2.grid(True); ax2.legend(fontsize=8)

    print(f'final position error  dead reckoning: {hist["err_dr"][-1]:.2f} m '
          f'(σ={hist["sig_dr"][-1]:.2f}) | EKF: {hist["err_ekf"][-1]:.2f} m '
          f'(σ={hist["sig_ekf"][-1]:.2f})')
    print(f'mean position error   dead reckoning: {np.mean(hist["err_dr"]):.2f} m | '
          f'EKF: {np.mean(hist["err_ekf"]):.2f} m')
    out = os.path.join(os.path.dirname(__file__), 'ekf_2d.png')
    plt.tight_layout(); plt.savefig(out, dpi=100)
    print(f'saved {out}')
    plt.show()


if __name__ == '__main__':
    main()

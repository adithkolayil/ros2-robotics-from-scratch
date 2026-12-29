#!/usr/bin/env python3
"""
Session 4 - 1D Kalman filter playground (uses YOUR gaussian_1d.py).

A robot drives along a corridor. Each step it commands +1.0 m, but wheel slip
makes the real motion noisy. A sensor (e.g. a wall-distance sensor) gives a
noisy position measurement every MEAS_EVERY steps.

Compare:
  - dead reckoning : predict only           -> uncertainty grows forever
  - Kalman filter  : predict + update       -> uncertainty stays bounded

Run (after your tests pass):   python3 python_basics/kalman_1d_playground.py
Try: MEAS_EVERY = 1 / 5 / 20, MEAS_STD = 0.1 / 2.0, MOTION_STD = 0.05 / 0.5
"""
import math
import os
import random
import sys

import matplotlib.pyplot as plt

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'my_robot_localization'))
from my_robot_localization.gaussian_1d import predict, update  # noqa: E402

STEPS = 60
STEP = 1.0           # commanded motion per step [m]
MOTION_STD = 0.2     # real motion noise per step [m]
MEAS_STD = 0.8       # sensor noise [m]
MEAS_EVERY = 5       # a measurement every N steps
SEED = 42


def main():
    random.seed(SEED)
    x_true = 0.0
    dr_mu, dr_var = 0.0, 0.01          # dead reckoning
    kf_mu, kf_var = 0.0, 0.01          # Kalman filter
    log = {k: [] for k in ('t', 'true', 'dr_mu', 'dr_std', 'kf_mu', 'kf_std', 'zt', 'z')}

    for k in range(1, STEPS + 1):
        x_true += STEP + random.gauss(0.0, MOTION_STD)

        dr_mu, dr_var = predict(dr_mu, dr_var, STEP, MOTION_STD ** 2)
        kf_mu, kf_var = predict(kf_mu, kf_var, STEP, MOTION_STD ** 2)

        if k % MEAS_EVERY == 0:
            z = x_true + random.gauss(0.0, MEAS_STD)
            kf_mu, kf_var = update(kf_mu, kf_var, z, MEAS_STD ** 2)
            log['zt'].append(k)
            log['z'].append(z - k * STEP)

        log['t'].append(k)
        log['true'].append(x_true - k * STEP)          # plot DEVIATION from the plan
        log['dr_mu'].append(dr_mu - k * STEP)
        log['dr_std'].append(math.sqrt(dr_var))
        log['kf_mu'].append(kf_mu - k * STEP)
        log['kf_std'].append(math.sqrt(kf_var))

    t = log['t']
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8), sharex=True)
    ax1.plot(t, log['true'], 'k', lw=2, label='true position')
    ax1.scatter(log['zt'], log['z'], c='tab:red', s=25, zorder=3, label='measurements')
    for name, color, label in (('dr', 'tab:orange', 'dead reckoning'),
                               ('kf', 'tab:blue', 'Kalman filter')):
        mu = log[f'{name}_mu']
        sd = log[f'{name}_std']
        ax1.plot(t, mu, color=color, lw=2, label=f'{label} estimate')
        ax1.fill_between(t, [m - 2 * s for m, s in zip(mu, sd)],
                         [m + 2 * s for m, s in zip(mu, sd)], color=color, alpha=0.15,
                         label=f'{label} ±2σ')
    ax1.set_ylabel('deviation from plan [m]')
    ax1.set_title('1D localization: position minus commanded position')
    ax1.legend(fontsize=8, ncol=2)
    ax1.grid(True)

    ax2.plot(t, log['dr_std'], color='tab:orange', lw=2, label='dead reckoning σ')
    ax2.plot(t, log['kf_std'], color='tab:blue', lw=2, label='Kalman filter σ')
    ax2.set_xlabel('step'); ax2.set_ylabel('uncertainty σ [m]')
    ax2.set_title('Uncertainty: grows with motion, shrinks with each measurement')
    ax2.legend(); ax2.grid(True)

    out = os.path.join(os.path.dirname(__file__), 'kalman_1d.png')
    plt.tight_layout(); plt.savefig(out, dpi=110)
    print(f'final error  dead reckoning: {abs(log["dr_mu"][-1]-log["true"][-1]):.2f} m '
          f'(σ={log["dr_std"][-1]:.2f}) | Kalman: {abs(log["kf_mu"][-1]-log["true"][-1]):.2f} m '
          f'(σ={log["kf_std"][-1]:.2f})')
    print(f'saved {out}')
    plt.show()


if __name__ == '__main__':
    main()

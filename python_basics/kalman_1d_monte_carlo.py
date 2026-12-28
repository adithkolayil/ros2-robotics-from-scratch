#!/usr/bin/env python3
"""
Session 4 - Monte Carlo evaluation of the 1D Kalman filter (uses YOUR gaussian_1d.py).

Runs the same corridor simulation as kalman_1d_playground.py for many seeds
(= many "possible worlds" with different slip and sensor noise) and compares
the final error of dead reckoning and the Kalman filter on AVERAGE.

Run:   python3 python_basics/kalman_1d_monte_carlo.py
"""
import math
import os
import random
import sys

import matplotlib.pyplot as plt

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'my_robot_localization'))
from my_robot_localization.gaussian_1d import predict, update  # noqa: E402

# Same settings as the playground
STEPS = 60
STEP = 1.0
MOTION_STD = 0.2
MEAS_STD = 0.8
MEAS_EVERY = 5

N_SEEDS = 100   # how many possible worlds to try


def run_once(seed):
    """One simulation. Returns (dead reckoning error, Kalman error) at the end [m]."""
    random.seed(seed)
    x_true = 0.0
    dr_mu, dr_var = 0.0, 0.01
    kf_mu, kf_var = 0.0, 0.01

    for k in range(1, STEPS + 1):
        x_true += STEP + random.gauss(0.0, MOTION_STD)
        dr_mu, dr_var = predict(dr_mu, dr_var, STEP, MOTION_STD ** 2)
        kf_mu, kf_var = predict(kf_mu, kf_var, STEP, MOTION_STD ** 2)
        if k % MEAS_EVERY == 0:
            z = x_true + random.gauss(0.0, MEAS_STD)
            kf_mu, kf_var = update(kf_mu, kf_var, z, MEAS_STD ** 2)

    return abs(dr_mu - x_true), abs(kf_mu - x_true), math.sqrt(dr_var), math.sqrt(kf_var)


def main():
    dr_errors, kf_errors = [], []
    dr_wins = 0
    for seed in range(1, N_SEEDS + 1):
        dr_err, kf_err, dr_std, kf_std = run_once(seed)
        dr_errors.append(dr_err)
        kf_errors.append(kf_err)
        if dr_err < kf_err:
            dr_wins += 1

    def rms(values):
        return math.sqrt(sum(v * v for v in values) / len(values))

    print(f'{N_SEEDS} seeds (possible worlds)')
    print(f'                     mean error   RMS error   worst error   filter says σ')
    print(f'  dead reckoning     {sum(dr_errors)/N_SEEDS:8.2f} m  {rms(dr_errors):8.2f} m'
          f'   {max(dr_errors):8.2f} m     {dr_std:.2f} m')
    print(f'  Kalman filter      {sum(kf_errors)/N_SEEDS:8.2f} m  {rms(kf_errors):8.2f} m'
          f'   {max(kf_errors):8.2f} m     {kf_std:.2f} m')
    print(f'  dead reckoning got lucky (ended closer) in {dr_wins} of {N_SEEDS} worlds')

    plt.figure(figsize=(8, 5))
    bins = [i * 0.2 for i in range(0, 21)]
    plt.hist(dr_errors, bins=bins, alpha=0.6, color='tab:orange', label='dead reckoning')
    plt.hist(kf_errors, bins=bins, alpha=0.6, color='tab:blue', label='Kalman filter')
    plt.xlabel('final position error [m]')
    plt.ylabel(f'number of worlds (of {N_SEEDS})')
    plt.title('Final error over many seeds: who wins on average?')
    plt.legend()
    plt.grid(True)
    out = os.path.join(os.path.dirname(__file__), 'kalman_1d_monte_carlo.png')
    plt.savefig(out, dpi=110, bbox_inches='tight')
    print(f'saved {out}')
    plt.show()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""
Session 3 - PID tuning playground (pure Python, uses YOUR PID class).

Plant: the robot's HEADING. We command omega, but the motors can't change speed
instantly (first-order lag, time constant TAU) and are limited to MAX_OMEGA.
Goal: turn from 0 to 90 degrees. Compare gain sets and look at:
  rise time, overshoot, settling time, steady-state error.

Run (after your pid.py passes its tests):
    python3 python_basics/pid_playground.py
"""
import math
import os
import sys

import matplotlib.pyplot as plt

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'my_robot_control'))
from my_robot_control.pid import PID   # noqa: E402

DT = 0.01
TAU = 0.15          # motor time constant [s]
MAX_OMEGA = 2.0     # [rad/s]
DISTURBANCE = 0.3   # [rad/s] constant drift, e.g. one wheel has more friction
TARGET = math.radians(90)


def simulate(kp, ki, kd, t_end=6.0, disturbance=DISTURBANCE):
    pid = PID(kp, ki, kd, output_limits=(-MAX_OMEGA, MAX_OMEGA))
    theta, omega = 0.0, 0.0
    ts, thetas = [], []
    for k in range(int(t_end / DT)):
        u = pid.update(TARGET - theta, DT)
        omega += (u - omega) / TAU * DT          # motor lag
        theta += (omega - disturbance) * DT      # disturbance pulls heading back
        ts.append(k * DT)
        thetas.append(math.degrees(theta))
    return ts, thetas


if __name__ == '__main__':
    gain_sets = {
        'P only, kp=1 (slow, steady-state error)': (1.0, 0.0, 0.0),
        'P only, kp=8 (fast, overshoot)':          (8.0, 0.0, 0.0),
        'PI, kp=3 ki=2 (removes error)':           (3.0, 2.0, 0.0),
        'PID, kp=6 ki=2 kd=0.4 (tuned)':           (6.0, 2.0, 0.4),
    }
    plt.figure(figsize=(9, 5))
    for label, (kp, ki, kd) in gain_sets.items():
        t, th = simulate(kp, ki, kd)
        plt.plot(t, th, label=f'{label}  -> final {th[-1]:.1f} deg', lw=2)
    plt.axhline(90, color='k', ls='--', lw=1, label='target 90 deg')
    plt.xlabel('time [s]'); plt.ylabel('heading [deg]')
    plt.title('Heading control: effect of P, I and D (with motor lag + disturbance)')
    plt.grid(True); plt.legend(fontsize=8)
    out = os.path.join(os.path.dirname(__file__), 'pid_step_response.png')
    plt.savefig(out, dpi=120, bbox_inches='tight')
    print(f'saved {out}')
    plt.show()

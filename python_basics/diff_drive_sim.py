#!/usr/bin/env python3
"""
Session 2 - Differential-drive kinematics and odometry in pure Python.

Part 1: Forward kinematics  (wheel speeds  -> robot motion)
Part 2: Odometry            (encoder ticks -> estimated pose), with and
        without wheel slip, to show how errors pile up.

Run:  python3 diff_drive_sim.py
"""
import numpy as np
import matplotlib.pyplot as plt

# ---------------- Robot parameters ----------------
R = 0.05          # wheel radius [m]
L = 0.30          # wheel separation (track width) [m]
TICKS_PER_REV = 1024
DT = 0.02         # time step [s] (50 Hz)


def forward_kinematics(w_l, w_r):
    """Wheel angular speeds [rad/s] -> body velocities (v [m/s], omega [rad/s])."""
    v = R * (w_r + w_l) / 2.0
    omega = R * (w_r - w_l) / L
    return v, omega


def inverse_kinematics(v, omega):
    """Body velocities -> wheel angular speeds [rad/s]. This is what /cmd_vel does."""
    w_r = (v + omega * L / 2.0) / R
    w_l = (v - omega * L / 2.0) / R
    return w_l, w_r


def integrate_pose(pose, v, omega, dt):
    """Unicycle model, midpoint (2nd-order Runge-Kutta) integration."""
    x, y, th = pose
    th_mid = th + omega * dt / 2.0
    x += v * np.cos(th_mid) * dt
    y += v * np.sin(th_mid) * dt
    th = np.arctan2(np.sin(th + omega * dt), np.cos(th + omega * dt))  # wrap to [-pi, pi]
    return np.array([x, y, th])


def odometry_update(pose, d_ticks_l, d_ticks_r):
    """Encoder tick increments -> new pose estimate (what a real odom node does)."""
    d_l = 2 * np.pi * R * d_ticks_l / TICKS_PER_REV   # distance left wheel [m]
    d_r = 2 * np.pi * R * d_ticks_r / TICKS_PER_REV   # distance right wheel [m]
    d_s = (d_r + d_l) / 2.0                           # distance of robot centre
    d_th = (d_r - d_l) / L                            # change of heading
    x, y, th = pose
    x += d_s * np.cos(th + d_th / 2.0)
    y += d_s * np.sin(th + d_th / 2.0)
    th = np.arctan2(np.sin(th + d_th), np.cos(th + d_th))
    return np.array([x, y, th])


def command_profile(t):
    """A test drive: straight, left curve, straight, spin on the spot, straight."""
    if t < 3:   return 0.3, 0.0
    if t < 6:   return 0.3, 0.5
    if t < 9:   return 0.3, 0.0
    if t < 11:  return 0.0, -1.2
    return 0.3, 0.0


def main(slip_std=0.03, seed=0):
    rng = np.random.default_rng(seed)
    t_end = 15.0
    true_pose = np.zeros(3)
    odom_pose = np.zeros(3)
    ticks_l_prev = ticks_r_prev = 0.0
    wheel_angle_l = wheel_angle_r = 0.0
    true_path, odom_path = [true_pose.copy()], [odom_pose.copy()]

    for k in range(int(t_end / DT)):
        v_cmd, om_cmd = command_profile(k * DT)
        w_l, w_r = inverse_kinematics(v_cmd, om_cmd)

        # Encoders measure how far each wheel TURNED
        wheel_angle_l += w_l * DT
        wheel_angle_r += w_r * DT
        ticks_l = np.floor(wheel_angle_l / (2 * np.pi) * TICKS_PER_REV)
        ticks_r = np.floor(wheel_angle_r / (2 * np.pi) * TICKS_PER_REV)

        # ...but with slip, the ground only moves by a slightly different amount
        w_l_ground = w_l * (1 + rng.normal(0, slip_std))
        w_r_ground = w_r * (1 + rng.normal(0, slip_std))
        v, om = forward_kinematics(w_l_ground, w_r_ground)
        true_pose = integrate_pose(true_pose, v, om, DT)

        odom_pose = odometry_update(odom_pose, ticks_l - ticks_l_prev, ticks_r - ticks_r_prev)
        ticks_l_prev, ticks_r_prev = ticks_l, ticks_r

        true_path.append(true_pose.copy())
        odom_path.append(odom_pose.copy())

    true_path, odom_path = np.array(true_path), np.array(odom_path)
    err = np.linalg.norm(true_path[-1, :2] - odom_path[-1, :2])
    print(f"Final true pose : x={true_path[-1,0]:.3f}  y={true_path[-1,1]:.3f}  th={np.degrees(true_path[-1,2]):.1f} deg")
    print(f"Final odom pose : x={odom_path[-1,0]:.3f}  y={odom_path[-1,1]:.3f}  th={np.degrees(odom_path[-1,2]):.1f} deg")
    print(f"Position error after {t_end:.0f} s: {err*100:.1f} cm")

    plt.figure(figsize=(7, 6))
    plt.plot(true_path[:, 0], true_path[:, 1], label="true path (with slip)", lw=2)
    plt.plot(odom_path[:, 0], odom_path[:, 1], "--", label="odometry estimate", lw=2)
    plt.plot(0, 0, "ko", label="start")
    plt.axis("equal"); plt.grid(True); plt.legend()
    plt.xlabel("x [m]"); plt.ylabel("y [m]")
    plt.title(f"Differential-drive odometry drift (slip std = {slip_std*100:.0f}%)")
    plt.savefig("odometry_drift.png", dpi=120, bbox_inches="tight")
    plt.show()


if __name__ == "__main__":
    main()

"""Pure-Python differential-drive odometry (no ROS) - easy to unit-test.

Same equations as Session 2, section 5, but driven by wheel ANGLES [rad]
(what Gazebo's joint_states gives us) instead of encoder ticks.
"""
import math


class DiffDriveOdometry:
    def __init__(self, wheel_radius: float, wheel_separation: float):
        self.r = wheel_radius
        self.L = wheel_separation
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v = 0.0        # last linear velocity  [m/s]
        self.omega = 0.0    # last angular velocity [rad/s]
        self._prev = None   # previous (phi_left, phi_right)

    def update(self, phi_left: float, phi_right: float, dt: float):
        """phi_* = absolute wheel angles [rad], dt = time since last call [s]."""
        if self._prev is None:          # first message: just remember the angles
            self._prev = (phi_left, phi_right)
            return
        d_left = self.r * (phi_left - self._prev[0])     # arc length = r * d_phi
        d_right = self.r * (phi_right - self._prev[1])
        self._prev = (phi_left, phi_right)

        d_s = (d_right + d_left) / 2.0
        d_theta = (d_right - d_left) / self.L

        self.x += d_s * math.cos(self.theta + d_theta / 2.0)
        self.y += d_s * math.sin(self.theta + d_theta / 2.0)
        self.theta = math.atan2(math.sin(self.theta + d_theta),
                                math.cos(self.theta + d_theta))
        if dt > 0:
            self.v = d_s / dt
            self.omega = d_theta / dt

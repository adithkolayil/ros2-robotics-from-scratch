"""Session 3 - go-to-goal control law for a differential-drive robot.
                                                   >>> YOU WRITE THIS FILE <<<
Geometry (see lecture, section 6):
    distance      = sqrt(dx^2 + dy^2)
    heading_error = atan2(dy, dx) - theta        (wrapped to [-pi, pi])
    omega = PID_angular(heading_error)
    v     = PID_linear(distance) * cos(heading_error), but 0 while |heading_error|
            is large (turn on the spot first)

Run the tests:   python3 -m pytest test/test_go_to_goal_math.py -v
"""
import math

def wrap_angle(angle):
    """Return the same angle wrapped into [-pi, pi].
    Example: wrap_angle(3*pi/2) == -pi/2
    """
    # TODO (hint: one line with atan2, sin and cos)
    return math.atan2(math.sin(angle), math.cos(angle))


def compute_errors(x, y, theta, goal_x, goal_y):
    """Return (distance, heading_error) from the robot pose to the goal point.
    heading_error > 0 means the goal is to the robot's LEFT.
    """
    # TODO
    dx = goal_x - x
    dy = goal_y - y
    theta = wrap_angle(theta)
    distance = math.sqrt(dx**2+dy**2)
    heading_error = wrap_angle(math.atan2(dy, dx) - theta)
    return distance, heading_error


def compute_command(distance, heading_error, pid_linear, pid_angular, dt,
                    goal_tolerance=0.05, turn_in_place_angle=math.radians(30)):
    """Return (v, omega) for /cmd_vel.

    Rules (the tests check these):
      1. distance < goal_tolerance  -> reset both PIDs, return (0.0, 0.0)
      2. omega = pid_angular.update(heading_error, dt)
      3. |heading_error| > turn_in_place_angle -> v = 0.0 (only turn)
      4. otherwise v = pid_linear.update(distance, dt) * cos(heading_error)
    """
    # TODO
    if distance < goal_tolerance:
        pid_linear, pid_angular = 0, 0
        v = 0.0
        omega = 0.0
    else: 
        omega = pid_angular.update(heading_error, dt)
        if abs(heading_error) > turn_in_place_angle:
            v = 0.0
        else:
            v = pid_linear.update(distance, dt) * math.cos(heading_error)
    return v, omega

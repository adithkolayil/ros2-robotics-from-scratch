#!/usr/bin/env python3
"""Session 3 - go-to-goal node (ROS wrapper; the control law is in go_to_goal_math.py).

Subscribes : /my_odom     (your odometry from Session 2)
             /goal_pose   (click "2D Goal Pose" in RViz)
Publishes  : /cmd_vel
"""
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Twist

from my_robot_control.pid import PID
from my_robot_control.go_to_goal_math import compute_errors, compute_command


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GoToGoal(Node):
    def __init__(self):
        super().__init__('go_to_goal')
        p = self.declare_parameter
        p('kp_lin', 0.5); p('ki_lin', 0.0); p('kd_lin', 0.0); p('max_lin', 0.3)
        p('kp_ang', 2.0); p('ki_ang', 0.0); p('kd_ang', 0.1); p('max_ang', 1.5)
        p('goal_tolerance', 0.05); p('rate', 20.0)
        g = lambda n: self.get_parameter(n).value

        self.pid_lin = PID(g('kp_lin'), g('ki_lin'), g('kd_lin'), (-g('max_lin'), g('max_lin')))
        self.pid_ang = PID(g('kp_ang'), g('ki_ang'), g('kd_ang'), (-g('max_ang'), g('max_ang')))
        self.tol = g('goal_tolerance')
        self.dt = 1.0 / g('rate')

        self.pose = None
        self.goal = None
        self.create_subscription(Odometry, '/my_odom', self.on_odom, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # debug topic: plot the errors with rqt_plot /go_to_goal/errors/linear/x ...
        self.err_pub = self.create_publisher(Twist, '/go_to_goal/errors', 10)
        self.create_timer(self.dt, self.control_loop)
        self.get_logger().info('Waiting for a goal: use "2D Goal Pose" in RViz')

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

    def on_goal(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.pid_lin.reset()
        self.pid_ang.reset()
        self.get_logger().info(f'New goal: ({self.goal[0]:.2f}, {self.goal[1]:.2f})')

    def control_loop(self):
        if self.pose is None or self.goal is None:
            return
        distance, heading_error = compute_errors(*self.pose, *self.goal)
        v, omega = compute_command(distance, heading_error, self.pid_lin, self.pid_ang,
                                   self.dt, goal_tolerance=self.tol)
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = omega
        self.cmd_pub.publish(cmd)

        err = Twist()
        err.linear.x = distance
        err.angular.z = heading_error
        self.err_pub.publish(err)

        if distance < self.tol:
            self.get_logger().info(f'Goal reached (error {distance*100:.1f} cm)')
            self.goal = None


def main():
    rclpy.init()
    node = GoToGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())   # stop the robot
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

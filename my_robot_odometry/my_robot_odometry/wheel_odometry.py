#!/usr/bin/env python3
"""Session 2B - my own wheel-odometry node.

Subscribes : /joint_states   (wheel angles from Gazebo = our "encoders")
             /ground_truth   (true pose from Gazebo - only for grading!)
Publishes  : /my_odom        nav_msgs/Odometry
             TF odom -> base_footprint
             /path/odom, /path/ground_truth  (for RViz)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster

from my_robot_odometry.odometry_math import DiffDriveOdometry


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def quaternion_to_yaw(q: Quaternion) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WheelOdometryNode(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        # Parameters: the TRUE robot is r=0.05, L=0.30. Try wrong values on purpose!
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.30)
        self.declare_parameter('left_joint', 'left_wheel_joint')
        self.declare_parameter('right_joint', 'right_wheel_joint')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')

        r = self.get_parameter('wheel_radius').value
        L = self.get_parameter('wheel_separation').value
        self.left_joint = self.get_parameter('left_joint').value
        self.right_joint = self.get_parameter('right_joint').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.odom = DiffDriveOdometry(r, L)
        self.last_stamp = None
        self.truth = None  # latest ground-truth (x, y, yaw)

        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.create_subscription(Odometry, '/ground_truth', self.on_ground_truth, 10)
        self.odom_pub = self.create_publisher(Odometry, '/my_odom', 10)
        self.path_pub = self.create_publisher(Path, '/path/odom', 10)
        self.truth_path_pub = self.create_publisher(Path, '/path/ground_truth', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.path = Path()
        self.path.header.frame_id = self.odom_frame
        self.truth_path = Path()
        self.truth_path.header.frame_id = self.odom_frame

        self.create_timer(2.0, self.report_error)
        self.get_logger().info(f'Wheel odometry started (r={r} m, L={L} m)')

    # ---------- encoders -> pose ----------
    def on_joint_states(self, msg: JointState):
        try:
            i_l = msg.name.index(self.left_joint)
            i_r = msg.name.index(self.right_joint)
        except ValueError:
            return  # message without our wheels
        stamp = Time.from_msg(msg.header.stamp)
        dt = 0.0 if self.last_stamp is None else (stamp - self.last_stamp).nanoseconds * 1e-9
        self.last_stamp = stamp

        self.odom.update(msg.position[i_l], msg.position[i_r], dt)
        self.publish(msg.header.stamp)

    def publish(self, stamp):
        o = self.odom
        q = yaw_to_quaternion(o.theta)

        # 1) TF odom -> base_footprint  (this is what moves the robot in RViz)
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = o.x
        t.transform.translation.y = o.y
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

        # 2) nav_msgs/Odometry  (what Nav2 / EKF will consume later)
        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = self.odom_frame
        m.child_frame_id = self.base_frame
        m.pose.pose.position.x = o.x
        m.pose.pose.position.y = o.y
        m.pose.pose.orientation = q
        m.twist.twist.linear.x = o.v      # expressed in base frame
        m.twist.twist.angular.z = o.omega
        self.odom_pub.publish(m)

        # 3) Path for RViz (append only when moved > 1 cm, to keep it small)
        if not self.path.poses or math.hypot(
                o.x - self.path.poses[-1].pose.position.x,
                o.y - self.path.poses[-1].pose.position.y) > 0.01:
            p = PoseStamped()
            p.header = m.header
            p.pose = m.pose.pose
            self.path.poses.append(p)
            self.path.header.stamp = stamp
            self.path_pub.publish(self.path)

    # ---------- ground truth (grading only) ----------
    def on_ground_truth(self, msg: Odometry):
        pos = msg.pose.pose.position
        self.truth = (pos.x, pos.y, quaternion_to_yaw(msg.pose.pose.orientation))
        if not self.truth_path.poses or math.hypot(
                pos.x - self.truth_path.poses[-1].pose.position.x,
                pos.y - self.truth_path.poses[-1].pose.position.y) > 0.01:
            p = PoseStamped()
            p.header.stamp = msg.header.stamp
            p.header.frame_id = self.odom_frame
            p.pose = msg.pose.pose
            self.truth_path.poses.append(p)
            self.truth_path.header.stamp = msg.header.stamp
            self.truth_path_pub.publish(self.truth_path)

    def report_error(self):
        if self.truth is None:
            return
        o = self.odom
        e_pos = math.hypot(o.x - self.truth[0], o.y - self.truth[1])
        e_yaw = math.degrees(math.atan2(math.sin(o.theta - self.truth[2]),
                                        math.cos(o.theta - self.truth[2])))
        self.get_logger().info(
            f'odom=({o.x:+.2f}, {o.y:+.2f}, {math.degrees(o.theta):+6.1f} deg)  '
            f'error: position {e_pos*100:5.1f} cm, heading {e_yaw:+5.1f} deg')


def main():
    rclpy.init()
    node = WheelOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

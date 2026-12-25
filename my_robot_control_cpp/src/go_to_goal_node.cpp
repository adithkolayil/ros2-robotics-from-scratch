// Session 3b - go-to-goal node in C++ (rclcpp). Same behaviour as the Python node.
//   Subscribes: /my_odom, /goal_pose     Publishes: /cmd_vel
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

#include "my_robot_control_cpp/go_to_goal_math.hpp"
#include "my_robot_control_cpp/pid.hpp"

namespace mrc = my_robot_control_cpp;

struct Pose2D {double x, y, theta;};

class GoToGoalNode : public rclcpp::Node
{
public:
  GoToGoalNode()
  : Node("go_to_goal_cpp"),
    pid_lin_(make_pid("lin", 0.5, 0.0, 0.0, 0.3)),
    pid_ang_(make_pid("ang", 2.0, 0.0, 0.1, 1.5))
  {
    tol_ = declare_parameter("goal_tolerance", 0.05);
    dt_ = 1.0 / declare_parameter("rate", 20.0);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/my_odom", 10, [this](nav_msgs::msg::Odometry::SharedPtr msg) {
        const auto & q = msg->pose.pose.orientation;
        double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        pose_ = Pose2D{msg->pose.pose.position.x, msg->pose.pose.position.y, yaw};
      });

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 10, [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        goal_x_ = msg->pose.position.x;
        goal_y_ = msg->pose.position.y;
        has_goal_ = true;
        pid_lin_.reset();
        pid_ang_.reset();
        RCLCPP_INFO(get_logger(), "New goal: (%.2f, %.2f)", goal_x_, goal_y_);
      });

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(dt_ * 1000.0)),
      std::bind(&GoToGoalNode::control_loop, this));
    RCLCPP_INFO(get_logger(), "C++ go_to_goal ready: use \"2D Goal Pose\" in RViz");
  }

private:
  // Declares kp_<s>, ki_<s>, kd_<s>, max_<s> one after another (order matters:
  // a parameter must be declared before it is read) and builds the PID.
  mrc::PID make_pid(const std::string & s, double kp, double ki, double kd, double max)
  {
    double p = declare_parameter("kp_" + s, kp);
    double i = declare_parameter("ki_" + s, ki);
    double d = declare_parameter("kd_" + s, kd);
    double m = declare_parameter("max_" + s, max);
    return mrc::PID(p, i, d, -m, m);
  }

  void control_loop()
  {
    if (!pose_ || !has_goal_) {
      return;
    }
    mrc::Errors e = mrc::compute_errors(pose_->x, pose_->y, pose_->theta, goal_x_, goal_y_);
    mrc::Command c = mrc::compute_command(e.distance, e.heading_error, pid_lin_, pid_ang_, dt_, tol_);

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = c.v;
    cmd.angular.z = c.omega;
    cmd_pub_->publish(cmd);

    if (e.distance < tol_) {
      RCLCPP_INFO(get_logger(), "Goal reached (error %.1f cm)", e.distance * 100.0);
      has_goal_ = false;
    }
  }

  mrc::PID pid_lin_;
  mrc::PID pid_ang_;
  double tol_{0.05};
  double dt_{0.05};
  std::optional<Pose2D> pose_;
  double goal_x_{0.0};
  double goal_y_{0.0};
  bool has_goal_{false};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GoToGoalNode>());
  rclcpp::shutdown();
  return 0;
}

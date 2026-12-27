// Session 3b - go-to-goal math.     >>> YOU WRITE THE 3 FUNCTIONS <<<
// Same logic as your Python go_to_goal_math.py.
// Useful: std::atan2, std::sin, std::cos, std::hypot, std::abs  (all in <cmath>)
//
// Run tests:  ./build/my_robot_control_cpp/test_go_to_goal_math

#include "my_robot_control_cpp/go_to_goal_math.hpp"

#include <cmath>

namespace my_robot_control_cpp
{

double wrap_angle(double angle)
{
  // TODO (one line)
  return std::atan2( std::sin(angle),  std::cos(angle));
}

Errors compute_errors(double x, double y, double theta, double goal_x, double goal_y)
{
  // TODO: compute distance and heading_error, then
  //   return {distance, heading_error};      <- builds an Errors struct
  double dx = goal_x - x;
  double dy = goal_y - y;
  theta = wrap_angle(theta);
  double distance = std::sqrt(dx*dx + dy*dy);
  double heading_error = wrap_angle( std::atan2(dy,dx) - theta);
  return {distance,heading_error};
}

Command compute_command(
  double distance, double heading_error,
  PID & pid_linear, PID & pid_angular, double dt,
  double goal_tolerance, double turn_in_place_angle)
{
  // TODO: the same 4 rules as in Python.  Call methods with a dot:
  //   pid_angular.update(heading_error, dt);   pid_linear.reset();
  double v = 0.0;
  double omega = 0.0;
  if ( distance < goal_tolerance) {
    pid_linear.reset();
    pid_angular.reset();
    return {0, 0};
  } else {
    omega = pid_angular.update(heading_error ,dt);
    if ( std::abs(heading_error) > turn_in_place_angle) {
      v = 0.0;
    } else {
      v = pid_linear.update ( distance, dt) * std::cos( heading_error);
    }
    return {v, omega};
  }
  //return {v, omega};
}

}  // namespace my_robot_control_cpp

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
  return angle;
}

Errors compute_errors(double x, double y, double theta, double goal_x, double goal_y)
{
  // TODO: compute distance and heading_error, then
  //   return {distance, heading_error};      <- builds an Errors struct
  (void)x; (void)y; (void)theta; (void)goal_x; (void)goal_y;
  return {0.0, 0.0};
}

Command compute_command(
  double distance, double heading_error,
  PID & pid_linear, PID & pid_angular, double dt,
  double goal_tolerance, double turn_in_place_angle)
{
  // TODO: the same 4 rules as in Python.  Call methods with a dot:
  //   pid_angular.update(heading_error, dt);   pid_linear.reset();
  (void)distance; (void)heading_error; (void)pid_linear; (void)pid_angular;
  (void)dt; (void)goal_tolerance; (void)turn_in_place_angle;
  return {0.0, 0.0};
}

}  // namespace my_robot_control_cpp

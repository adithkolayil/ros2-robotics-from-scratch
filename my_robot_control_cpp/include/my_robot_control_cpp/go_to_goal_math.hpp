// Session 3b - go-to-goal control law in C++.  (header, given)
#pragma once

#include "my_robot_control_cpp/pid.hpp"

namespace my_robot_control_cpp
{

// Python returned tuples; in C++ a small struct is the clean way
struct Errors
{
  double distance;
  double heading_error;
};

struct Command
{
  double v;
  double omega;
};

double wrap_angle(double angle);

Errors compute_errors(double x, double y, double theta, double goal_x, double goal_y);

// PID& = "reference": the function works on the caller's PID objects, not copies,
// so their integral/prev_error state is updated (like passing objects in Python)
Command compute_command(
  double distance, double heading_error,
  PID & pid_linear, PID & pid_angular, double dt,
  double goal_tolerance = 0.05,
  double turn_in_place_angle = 0.5235987755982988);  // 30 degrees in radians

}  // namespace my_robot_control_cpp

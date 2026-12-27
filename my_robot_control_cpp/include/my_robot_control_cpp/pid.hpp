// Session 3b - PID controller in C++.  (header = the class "blueprint", given)
#pragma once

#include <limits>

namespace my_robot_control_cpp
{

class PID
{
public:
  // "no limit" is represented by +/- infinity (C++ has no None)
  explicit PID(
    double kp, double ki = 0.0, double kd = 0.0,
    double min_out = -std::numeric_limits<double>::infinity(),
    double max_out = std::numeric_limits<double>::infinity());

  void reset();
  double update(double error, double dt);

private:
  // member variables: the C++ version of Python's self.xxx
  // (trailing underscore = common naming convention for members)
  double kp_;
  double ki_;
  double kd_;
  double min_out_;
  double max_out_;
  double integral_;
  double prev_error_;
  bool has_prev_error_;   // replaces Python's "prev_error is None"
};

}  // namespace my_robot_control_cpp

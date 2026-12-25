// Session 3b - PID implementation.          >>> YOU WRITE reset() AND update() <<<
//
// Same requirements as your Python pid.py:
//   1. dt <= 0  -> throw std::invalid_argument("dt must be positive")
//   2. P = kp * error
//   3. I = ki * integral   (integral accumulates error * dt)
//   4. D = kd * (error - prev_error) / dt ; 0 on the first call (has_prev_error_ == false)
//   5. clamp output to [min_out_, max_out_]
//   6. anti-windup: only store the new integral if the output was NOT clamped
//
// Build + run tests:
//   cd ~/ros2_learn && colcon build --packages-select my_robot_control_cpp
//   ./build/my_robot_control_cpp/test_pid

#include "my_robot_control_cpp/pid.hpp"
#include<algorithm>
#include <stdexcept>

namespace my_robot_control_cpp
{

// Constructor (given): the ": kp_(kp), ..." part is a "member initializer list".
// It sets each member before the body runs - like the self.kp = kp lines in Python.
PID::PID(double kp, double ki, double kd, double min_out, double max_out)
: kp_(kp), ki_(ki), kd_(kd), min_out_(min_out), max_out_(max_out),
  integral_(0.0), prev_error_(0.0), has_prev_error_(false)
{
}

void PID::reset()
{
  // TODO: clear integral_ and forget the previous error (2 lines)
  integral_ = 0.0;
  has_prev_error_ = false;
}
double PID::update(double error, double dt)
{
  // TODO
  if ( dt <= 0) {
    throw std::invalid_argument("dt must be positive");
  } else {
    double p_term = kp_*error;
    double integral_ins = integral_+ (error*dt);
    double i_term = ki_*integral_ins;
    double derivative;
    if (!has_prev_error_) {
      derivative = 0;
    } else {
      derivative = ( error - prev_error_)/dt;
    }
    double d_term = kd_*derivative;
    prev_error_ = error;
    has_prev_error_ = true;
    double output_ = p_term+ i_term + d_term;
    double raw = output_;
    output_ = std::clamp(output_, min_out_, max_out_);
    if ( output_ == raw) {
      integral_ = integral_ins;
    }
    return output_;
  }
  
}

}  // namespace my_robot_control_cpp

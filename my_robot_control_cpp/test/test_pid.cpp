#include <gtest/gtest.h>

#include <stdexcept>

#include "my_robot_control_cpp/pid.hpp"

using my_robot_control_cpp::PID;

TEST(PID, POnly)
{
  PID pid(2.0);
  EXPECT_NEAR(pid.update(1.5, 0.1), 3.0, 1e-9);
  EXPECT_NEAR(pid.update(-1.0, 0.1), -2.0, 1e-9);
}

TEST(PID, InvalidDtThrows)
{
  PID pid(1.0);
  EXPECT_THROW(pid.update(1.0, 0.0), std::invalid_argument);
}

TEST(PID, IntegralAccumulates)
{
  PID pid(0.0, 1.0);
  double out = 0.0;
  for (int i = 0; i < 10; ++i) {
    out = pid.update(2.0, 0.1);
  }
  EXPECT_NEAR(out, 2.0, 1e-9);
}

TEST(PID, DerivativeFirstCallIsZeroThenSlope)
{
  PID pid(0.0, 0.0, 1.0);
  EXPECT_NEAR(pid.update(5.0, 0.1), 0.0, 1e-9);
  EXPECT_NEAR(pid.update(4.0, 0.1), -10.0, 1e-9);
}

TEST(PID, OutputLimits)
{
  PID pid(10.0, 0.0, 0.0, -1.0, 1.0);
  EXPECT_NEAR(pid.update(5.0, 0.1), 1.0, 1e-9);
  EXPECT_NEAR(pid.update(-5.0, 0.1), -1.0, 1e-9);
  EXPECT_NEAR(pid.update(0.05, 0.1), 0.5, 1e-9);
}

TEST(PID, Reset)
{
  PID pid(0.0, 1.0, 1.0);
  pid.update(1.0, 0.1);
  pid.update(2.0, 0.1);
  pid.reset();
  EXPECT_NEAR(pid.update(1.0, 0.1), 0.1, 1e-9);
}

TEST(PID, AntiWindup)
{
  PID pid(0.0, 1.0, 0.0, -1.0, 1.0);
  for (int i = 0; i < 1000; ++i) {
    pid.update(1.0, 0.1);
  }
  double out = 0.0;
  for (int i = 0; i < 25; ++i) {
    out = pid.update(-1.0, 0.1);
  }
  EXPECT_LT(out, 0.0);
}

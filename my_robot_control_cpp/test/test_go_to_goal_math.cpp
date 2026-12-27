#include <gtest/gtest.h>

#include <cmath>

#include "my_robot_control_cpp/go_to_goal_math.hpp"

using namespace my_robot_control_cpp;

static const double kPi = 3.14159265358979323846;
static double deg(double d) {return d * kPi / 180.0;}

TEST(WrapAngle, Cases)
{
  EXPECT_NEAR(wrap_angle(0.0), 0.0, 1e-9);
  EXPECT_NEAR(wrap_angle(kPi / 2), kPi / 2, 1e-9);
  EXPECT_NEAR(wrap_angle(3 * kPi / 2), -kPi / 2, 1e-9);
  EXPECT_NEAR(wrap_angle(-3 * kPi / 2), kPi / 2, 1e-9);
  EXPECT_NEAR(wrap_angle(4 * kPi + 0.1), 0.1, 1e-9);
}

TEST(ComputeErrors, GoalStraightAhead)
{
  Errors e = compute_errors(0, 0, 0, 2, 0);
  EXPECT_NEAR(e.distance, 2.0, 1e-9);
  EXPECT_NEAR(e.heading_error, 0.0, 1e-9);
}

TEST(ComputeErrors, GoalToTheLeft)
{
  Errors e = compute_errors(1, 1, 0, 1, 3);
  EXPECT_NEAR(e.distance, 2.0, 1e-9);
  EXPECT_NEAR(e.heading_error, kPi / 2, 1e-9);
}

TEST(ComputeErrors, WrapsAround)
{
  Errors e = compute_errors(0, 0, deg(170), std::cos(deg(-170)), std::sin(deg(-170)));
  EXPECT_NEAR(e.heading_error, deg(20), 1e-9);
}

TEST(ComputeCommand, AtGoalStops)
{
  PID lin(0.5), ang(2.0);
  Command c = compute_command(0.01, 1.0, lin, ang, 0.1);
  EXPECT_EQ(c.v, 0.0);
  EXPECT_EQ(c.omega, 0.0);
}

TEST(ComputeCommand, TurnsInPlaceWhenFacingAway)
{
  PID lin(0.5), ang(2.0);
  Command c = compute_command(2.0, deg(90), lin, ang, 0.1);
  EXPECT_EQ(c.v, 0.0);
  EXPECT_NEAR(c.omega, 2.0 * deg(90), 1e-9);
}

TEST(ComputeCommand, DrivesWhenRoughlyAligned)
{
  PID lin(0.5), ang(2.0);
  Command c = compute_command(2.0, deg(10), lin, ang, 0.1);
  EXPECT_NEAR(c.v, 0.5 * 2.0 * std::cos(deg(10)), 1e-9);
  EXPECT_NEAR(c.omega, 2.0 * deg(10), 1e-9);
}
TEST(ComputeCommand, StillDrivesAfterGoalReached)
{
  PID lin(0.5), ang(2.0);
  compute_command(0.01, 0.0, lin, ang, 0.1);             // goal reached -> reset
  Command c = compute_command(2.0, deg(10), lin, ang, 0.1);  // new goal
  EXPECT_GT(c.v, 0.0);
  EXPECT_GT(c.omega, 0.0);
}

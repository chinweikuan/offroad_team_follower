#include <gtest/gtest.h>

#include <cmath>

#include "offroad_description/swerve_kinematics.hpp"

using offroad_description::alignedSpeed;
using offroad_description::limitCommand;
using offroad_description::steerRate;
using offroad_description::wheelCommand;

constexpr double kCorner = 0.22;

TEST(WheelCommand, StraightAheadAndBack)
{
  const auto ahead = wheelCommand(0.5, 0.0, kCorner, kCorner, 0.3);
  EXPECT_DOUBLE_EQ(ahead.angle, 0.0);
  EXPECT_DOUBLE_EQ(ahead.speed, 0.5);
  const auto back = wheelCommand(-0.4, 0.0, kCorner, kCorner, 0.3);
  EXPECT_NEAR(back.angle, 0.0, 1e-12);  // rolls backward, not turned around
  EXPECT_DOUBLE_EQ(back.speed, -0.4);
}

TEST(WheelCommand, TurningInPlaceRollsAlongTheCircle)
{
  // Counterclockwise at 1 rad/s: the front left rim moves at (-0.22, 0.22), a quarter
  // turn and a half to the left; within +-pi/2 it points back-right and rolls backward.
  const auto front_left = wheelCommand(0.0, 1.0, kCorner, kCorner, 0.0);
  EXPECT_NEAR(front_left.angle, -M_PI / 4.0, 1e-12);
  EXPECT_NEAR(front_left.speed, -std::hypot(kCorner, kCorner), 1e-12);
  const auto front_right = wheelCommand(0.0, 1.0, kCorner, -kCorner, 0.0);
  EXPECT_NEAR(front_right.angle, M_PI / 4.0, 1e-12);
  EXPECT_NEAR(front_right.speed, std::hypot(kCorner, kCorner), 1e-12);
  // The four angles are tangent to the circle through the corners.
  for (double x : {kCorner, -kCorner}) {
    for (double y : {kCorner, -kCorner}) {
      const auto c = wheelCommand(0.0, 1.0, x, y, 0.0);
      const double vx = c.speed * std::cos(c.angle);
      const double vy = c.speed * std::sin(c.angle);
      EXPECT_NEAR(vx, -y, 1e-12);
      EXPECT_NEAR(vy, x, 1e-12);
    }
  }
}

TEST(WheelCommand, DrivingAndTurningGivesTheBodysMotionAtEachCorner)
{
  const double v = 0.6;
  const double w = -0.4;
  for (double x : {kCorner, -kCorner}) {
    for (double y : {kCorner, -kCorner}) {
      const auto c = wheelCommand(v, w, x, y, 0.0);
      EXPECT_LE(std::abs(c.angle), M_PI / 2.0);
      EXPECT_NEAR(c.speed * std::cos(c.angle), v - w * y, 1e-12);
      EXPECT_NEAR(c.speed * std::sin(c.angle), w * x, 1e-12);
    }
  }
}

TEST(WheelCommand, StandingStillKeepsTheAngle)
{
  const auto c = wheelCommand(0.0, 0.0, kCorner, kCorner, 0.7);
  EXPECT_DOUBLE_EQ(c.angle, 0.7);
  EXPECT_DOUBLE_EQ(c.speed, 0.0);
}

TEST(AlignedSpeed, ScaledByTheErrorAndZeroFromAQuarterTurn)
{
  EXPECT_DOUBLE_EQ(alignedSpeed(0.4, 0.0), 0.4);
  EXPECT_NEAR(alignedSpeed(0.4, M_PI / 3.0), 0.2, 1e-12);
  EXPECT_DOUBLE_EQ(alignedSpeed(0.4, M_PI / 2.0 + 0.1), 0.0);
  EXPECT_DOUBLE_EQ(alignedSpeed(-0.4, -M_PI), 0.0);
}

TEST(SteerRate, ProportionalWithinTheLimit)
{
  EXPECT_DOUBLE_EQ(steerRate(0.0, 0.1, 10.0, 6.0), 1.0);
  EXPECT_DOUBLE_EQ(steerRate(0.0, 1.0, 10.0, 6.0), 6.0);
  EXPECT_DOUBLE_EQ(steerRate(0.5, -1.0, 10.0, 6.0), -6.0);
}

TEST(LimitCommand, WithinTheRangeAndTheRates)
{
  // Up at 1 m/s per second: 0.01 m/s in a 10 ms step.
  EXPECT_DOUBLE_EQ(limitCommand(0.0, 0.6, -0.5, 1.0, 1.0, 1.0, 0.01), 0.01);
  EXPECT_DOUBLE_EQ(limitCommand(0.6, 0.0, -0.5, 1.0, 1.0, 1.0, 0.01), 0.59);
  // Clamped to the range first.
  EXPECT_DOUBLE_EQ(limitCommand(0.995, 2.0, -0.5, 1.0, 1.0, 1.0, 0.01), 1.0);
  EXPECT_DOUBLE_EQ(limitCommand(-0.5, -2.0, -0.5, 1.0, 1.0, 1.0, 0.01), -0.5);
  // No rate limit.
  EXPECT_DOUBLE_EQ(limitCommand(0.0, 0.8, -1.5, 1.5, 0.0, 0.0, 0.01), 0.8);
}

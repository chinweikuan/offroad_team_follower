#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "offroad_control/acceleration_limit.hpp"

using offroad_control::limitChange;

TEST(AccelerationLimit, SmallChangesPass)
{
  EXPECT_DOUBLE_EQ(limitChange(0.5, 0.52, 1.0, 0.05), 0.52);
  EXPECT_DOUBLE_EQ(limitChange(0.5, 0.48, 1.0, 0.05), 0.48);
}

TEST(AccelerationLimit, LargeChangesAreSpreadOverTicks)
{
  // A stop from 1 m/s at 1 m/s^2 and 20 Hz: 0.05 m/s less each tick, 20 ticks to zero.
  double v = 1.0;
  int ticks = 0;
  while (v > 0.0) {
    v = limitChange(v, 0.0, 1.0, 0.05);
    ++ticks;
  }
  EXPECT_EQ(ticks, 20);
  EXPECT_DOUBLE_EQ(limitChange(0.0, 1.0, 1.0, 0.05), 0.05);
}

TEST(AccelerationLimit, ALateTickAllowsMore)
{
  EXPECT_DOUBLE_EQ(limitChange(0.0, 1.0, 1.0, 0.1), 0.1);
}

TEST(AccelerationLimit, NoLimitAndNoTime)
{
  EXPECT_DOUBLE_EQ(limitChange(0.0, 1.0, 0.0, 0.05), 1.0);
  EXPECT_DOUBLE_EQ(limitChange(0.3, 1.0, 1.0, -1.0), 0.3);
}

using offroad_control::limitRamp;
using offroad_control::Ramp;

namespace
{
constexpr double kDt = 0.05;

// Ramps from `from` toward `to` at 1 m/s^2 and 2 m/s^3 until it stays there; checks the
// limits on every tick and returns the ticks it took.
int rampTicks(double from, double to)
{
  Ramp r{from, 0.0};
  int ticks = 0;
  for (; ticks < 1000; ++ticks) {
    const Ramp next = limitRamp(r, to, 1.0, 2.0, kDt);
    EXPECT_LE(std::abs(next.rate), 1.0 + 1e-9);
    if (next.value != to) {  // the last tick may stop at the target
      EXPECT_LE(std::abs(next.rate - r.rate), 2.0 * kDt + 1e-9);
    }
    EXPECT_LE(std::min(from, to) - 1e-9, next.value);  // never passes the target
    EXPECT_LE(next.value, std::max(from, to) + 1e-9);
    r = next;
    if (r.value == to && r.rate == 0.0) {
      break;
    }
  }
  return ticks;
}
}  // namespace

TEST(JerkLimit, AStartAndAStopAreSCurves)
{
  // 0 to 1 m/s: 0.5 s to reach 1 m/s^2, 0.5 s at it, 0.5 s back to zero: 1.5 s, a
  // little less in ticks, each of which applies its new acceleration for all of it.
  const int start = rampTicks(0.0, 1.0);
  EXPECT_GE(start, 25);
  EXPECT_LE(start, 36);
  EXPECT_EQ(rampTicks(1.0, 0.0), start);
}

TEST(JerkLimit, SmallStepsTakeNoLongerThanTheyMust)
{
  // 0.05 m/s: rate up and down, about 2 * sqrt(0.05 / 2) = 0.32 s.
  EXPECT_LE(rampTicks(0.5, 0.55), 9);
}

TEST(JerkLimit, ATargetThatTurnsBackSlowsFirst)
{
  Ramp r{0.0, 0.0};
  for (int k = 0; k < 15; ++k) {
    r = limitRamp(r, 1.0, 1.0, 2.0, kDt);
  }
  ASSERT_GT(r.rate, 0.5);
  const Ramp next = limitRamp(r, 0.0, 1.0, 2.0, kDt);
  EXPECT_NEAR(next.rate, r.rate - 2.0 * kDt, 1e-9);  // not straight to braking
}

TEST(JerkLimit, WithoutAJerkLimitItIsTheAccelerationLimit)
{
  const Ramp r = limitRamp({0.0, 0.0}, 1.0, 1.0, 0.0, kDt);
  EXPECT_DOUBLE_EQ(r.value, 0.05);
  EXPECT_DOUBLE_EQ(r.rate, 1.0);
}

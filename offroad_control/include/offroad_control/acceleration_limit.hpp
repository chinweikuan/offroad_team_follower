#ifndef OFFROAD_CONTROL__ACCELERATION_LIMIT_HPP_
#define OFFROAD_CONTROL__ACCELERATION_LIMIT_HPP_

#include <algorithm>
#include <cmath>

namespace offroad_control
{

// The value nearest `target` that is within max_rate * dt of `previous`: a command that
// changes by at most max_rate per second. A max_rate of zero or less means no limit.
inline double limitChange(double previous, double target, double max_rate, double dt)
{
  if (max_rate <= 0.0) {
    return target;
  }
  const double most = max_rate * std::max(dt, 0.0);
  return std::clamp(target, previous - most, previous + most);
}

// A command and how fast it was changing.
struct Ramp
{
  double value{0.0};
  double rate{0.0};  // per second
};

// The next command toward `target` after dt s, its rate of change within max_rate and the
// change of that rate within max_rate_change per second: for a speed, an acceleration
// within max_accel that itself changes by at most max_jerk per second. Without a jerk
// limit a speed limit that jumps is followed at full acceleration from one tick to the
// next, and the acceleration's own steps, at the start and at the end, are jerk (2.c).
//
// The rate is also kept low enough to come down to zero, at max_rate_change, by the time
// the value reaches the target: |rate| <= sqrt(2 * max_rate_change * |target - value|).
// The value never passes the target. max_rate_change of zero or less: limitChange alone.
inline Ramp limitRamp(
  const Ramp & previous, double target, double max_rate, double max_rate_change, double dt)
{
  dt = std::max(dt, 0.0);
  if (max_rate_change <= 0.0 || dt == 0.0) {
    const double value = limitChange(previous.value, target, max_rate, dt);
    return {value, dt > 0.0 ? (value - previous.value) / dt : 0.0};
  }
  const double error = target - previous.value;
  double rate = error / dt;  // what would reach the target in this tick
  if (max_rate > 0.0) {
    rate = std::clamp(rate, -max_rate, max_rate);
  }
  const double stoppable = std::sqrt(2.0 * max_rate_change * std::abs(error));
  rate = std::clamp(rate, -stoppable, stoppable);
  const double step = max_rate_change * dt;
  rate = std::clamp(rate, previous.rate - step, previous.rate + step);
  double value = previous.value + rate * dt;
  // Coming down at max_rate_change can still take a tick too many: stop at the target.
  if ((error >= 0.0 && value > target) || (error <= 0.0 && value < target)) {
    value = target;
    rate = error / dt;
  }
  return {value, rate};
}

}  // namespace offroad_control

#endif  // OFFROAD_CONTROL__ACCELERATION_LIMIT_HPP_

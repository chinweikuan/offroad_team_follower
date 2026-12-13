#ifndef OFFROAD_DESCRIPTION__SWERVE_KINEMATICS_HPP_
#define OFFROAD_DESCRIPTION__SWERVE_KINEMATICS_HPP_

// The stand-in's four-wheel steering (ADR 0020), without Gazebo: from the body's
// velocity to each wheel's steering angle and rolling speed, and the limits on the
// commands. The plugin (src/swerve_drive.cpp) applies them every simulation step.

#include <algorithm>
#include <cmath>

namespace offroad_description
{

// One wheel: its steering angle (rad, 0 along the body's x axis, counterclockwise
// positive) and the speed of its rim (m/s, positive rolling toward the angle).
struct WheelCommand
{
  double angle{0.0};
  double speed{0.0};
};

// Below this rim speed (m/s) a wheel keeps its last angle: the direction of a speed near
// zero is noise, and turning the wheel for it would scrub.
constexpr double kStillSpeed = 1e-3;

// The wheel at (x, y) in the body frame, for a body moving at v (m/s, along x) and
// turning at w (rad/s): its rim moves at (v - w y, w x). The angle is kept within
// +-pi/2, the wheel rolling backward for a direction behind it, so that it never turns
// more than a quarter turn. `previous` is the angle it has, kept when it stands still.
inline WheelCommand wheelCommand(double v, double w, double x, double y, double previous)
{
  const double ux = v - w * y;
  const double uy = w * x;
  const double speed = std::hypot(ux, uy);
  if (speed < kStillSpeed) {
    return {previous, 0.0};
  }
  double angle = std::atan2(uy, ux);
  double sign = 1.0;
  if (angle > M_PI / 2.0) {
    angle -= M_PI;
    sign = -1.0;
  } else if (angle < -M_PI / 2.0) {
    angle += M_PI;
    sign = -1.0;
  }
  return {angle, sign * speed};
}

// The rim speed while the wheel still turns toward its angle: scaled by the cosine of
// the error, so that a wheel pointing the wrong way does not drag the body sideways, and
// zero from a quarter turn off.
inline double alignedSpeed(double speed, double angle_error)
{
  return speed * std::max(std::cos(angle_error), 0.0);
}

// The steering joint's velocity toward `target`: proportional to the error with `gain`
// (1/s), within +-max_rate (rad/s).
inline double steerRate(double position, double target, double gain, double max_rate)
{
  return std::clamp(gain * (target - position), -max_rate, max_rate);
}

// `target` within [lowest, highest], reached from `previous` changing by at most
// max_rise per second upward and max_fall per second downward (both positive; zero or
// less: no limit), as DiffDrive limits its commands (ADR 0015).
inline double limitCommand(
  double previous, double target, double lowest, double highest, double max_rise,
  double max_fall, double dt)
{
  target = std::clamp(target, lowest, highest);
  dt = std::max(dt, 0.0);
  if (max_rise > 0.0) {
    target = std::min(target, previous + max_rise * dt);
  }
  if (max_fall > 0.0) {
    target = std::max(target, previous - max_fall * dt);
  }
  return target;
}

}  // namespace offroad_description

#endif  // OFFROAD_DESCRIPTION__SWERVE_KINEMATICS_HPP_

#pragma once
#include <algorithm>
#include <cmath>

namespace origincar_sim_bypass
{
inline bool preserveAlignment(bool aligned, double position_change, double heading_change)
{
  return aligned && position_change <= .06 &&
         std::abs(std::atan2(std::sin(heading_change), std::cos(heading_change))) <= .10;
}

inline bool pathRotationEnabled(bool requested, double distance, double tolerance)
{
  return requested && distance > 2.0 * tolerance;
}

inline bool goalAlignment(bool latched, bool enabled, double distance, double tolerance)
{
  return enabled && (latched || distance <= tolerance);
}

inline double headingRate(double error, double current, double dt,
  double gain = 3.0, double limit = 2.2, double acceleration = 6.0)
{
  error = std::atan2(std::sin(error), std::cos(error));
  const double target = std::clamp(gain * error, -limit, limit);
  const double step = acceleration * std::clamp(dt, .01, .10);
  return std::clamp(std::clamp(target, current - step, current + step), -limit, limit);
}
}

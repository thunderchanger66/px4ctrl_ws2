#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Core>

namespace controller
{
// Add damping normal to a sustained straight reference, without changing
// feedforward, along-track behavior, or the MRAC adaptation law.
inline Eigen::Vector2d crossTrackDamping(const Eigen::Vector2d & reference_velocity,
  const Eigen::Vector2d & reference_acceleration, const Eigen::Vector2d & position_error,
  const Eigen::Vector2d & velocity_error)
{
  const double speed = reference_velocity.norm();
  if (speed <= 0.15 || !std::isfinite(speed)) return Eigen::Vector2d::Zero();
  const Eigen::Vector2d normal{-reference_velocity.y() / speed, reference_velocity.x() / speed};
  const double bend = std::abs(normal.dot(reference_acceleration));
  const double straight_weight = std::clamp(1.0 - bend / 0.12, 0.0, 1.0);
  const double speed_weight = std::clamp((speed - 0.15) / 0.25, 0.0, 1.0);
  const double correction = std::clamp(0.40 * normal.dot(position_error) +
    0.55 * normal.dot(velocity_error), -0.25, 0.25);
  return straight_weight * speed_weight * correction * normal;
}
}  // namespace controller

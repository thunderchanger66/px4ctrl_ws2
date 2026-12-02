#pragma once

#include <cmath>
#include <Eigen/Core>

namespace controller
{
// First-order inverse of the measured horizontal acceleration response.
// The reference is unchanged; only the acceleration sent toward the actuator
// is corrected. Reject samples spanning a discontinuity, clamp the correction,
// and still apply the controller's normal jerk/thrust/tilt limits afterwards.
class HorizontalReferenceLead
{
public:
  using Vec = Eigen::Vector3d;

  void update(const Vec & dp, const Vec & dv, const Vec & mean_velocity,
    const Vec & mean_acceleration, const Vec & da, double dt, double jerk_limit = 4.0)
  {
    const double magnitude = da.norm();
    if (!(dt >= 0.002 && dt <= 0.05) || !std::isfinite(magnitude) || magnitude > (jerk_limit + 0.2) * dt ||
      (dp - mean_velocity * dt).norm() > 0.006 || (dv - mean_acceleration * dt).norm() > 0.008)
    {
      reset();
      return;
    }
    const Eigen::Vector2d jerk = da.head<2>() / dt;
    filtered_jerk_ += -std::expm1(-dt / 0.035) * (jerk - filtered_jerk_);
  }

  Eigen::Vector2d correction() const
  {
    Eigen::Vector2d result = 0.15 * filtered_jerk_;
    const double magnitude = result.norm();
    if (magnitude > 0.28) result *= 0.28 / magnitude;
    return result;
  }

  void reset() { filtered_jerk_.setZero(); }

private:
  Eigen::Vector2d filtered_jerk_{Eigen::Vector2d::Zero()};
};
}  // namespace controller

#pragma once

#include <Eigen/Core>
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <optional>

namespace ego_planner
{
struct KinematicState
{
    Eigen::Vector3d p{Eigen::Vector3d::Zero()};
    Eigen::Vector3d v{Eigen::Vector3d::Zero()};
    Eigen::Vector3d a{Eigen::Vector3d::Zero()};
};

// Subtract integer ROS timestamps before converting to seconds. No wall-clock
// measurements enter the prediction or deadline arithmetic.
inline std::optional<KinematicState> predictState(
    const KinematicState& measured, int64_t sample_ns, int64_t now_ns, int64_t switch_ns,
    double max_age, double max_horizon, bool use_acceleration)
{
    if (sample_ns <= 0 || now_ns <= 0 || switch_ns < now_ns || switch_ns < sample_ns ||
        !measured.p.allFinite() || !measured.v.allFinite() ||
        !std::isfinite(max_age) || !std::isfinite(max_horizon) || max_age <= 0 || max_horizon <= 0)
        return std::nullopt;
    const double age = (now_ns - sample_ns) * 1e-9;
    const double tau = (switch_ns - sample_ns) * 1e-9;
    // Small future scan stamps can occur in the supplied SITL pipeline. They
    // may be propagated to a later switch, but never backwards to 'now'.
    if (age > max_age || age < -max_age || tau > max_horizon)
        return std::nullopt;
    KinematicState result = measured;
    if (!use_acceleration || !result.a.allFinite()) result.a.setZero();
    result.p += tau * result.v + (0.5 * tau * tau) * result.a;
    result.v += tau * result.a;
    if (!result.p.allFinite() || !result.v.allFinite()) return std::nullopt;
    return result;
}

inline std::optional<Eigen::Vector3d> estimateAcceleration(
    const Eigen::Vector3d& current, const Eigen::Vector3d& previous,
    const Eigen::Vector3d& filtered, double dt, double limit)
{
    if (!current.allFinite() || !previous.allFinite() || !filtered.allFinite() ||
        !std::isfinite(dt) || dt < 0.004 || dt > 0.25 || !std::isfinite(limit) || limit <= 0.0)
        return std::nullopt;
    Eigen::Vector3d sample = (current - previous) / dt;
    const double magnitude = sample.norm();
    if (!std::isfinite(magnitude) || magnitude > 3 * limit) return std::nullopt;
    if (magnitude > limit) sample *= limit / magnitude;
    const double alpha = -std::expm1(-dt / 0.10);
    return Eigen::Vector3d(filtered + alpha * (sample - filtered));
}

inline bool canContinueActiveTrajectoryAfterSwitchFailure(
    double safe_remaining, double emergency_time, double retry_interval,
    bool activation_uncertain, bool state_fresh, bool map_fresh, bool vehicle_clear)
{
    if (activation_uncertain || !state_fresh || !map_fresh || !vehicle_clear ||
        !std::isfinite(safe_remaining) || !std::isfinite(emergency_time) ||
        !std::isfinite(retry_interval) || safe_remaining < 0.0 ||
        emergency_time < 0.0 || retry_interval < 0.0)
        return false;
    return safe_remaining > emergency_time + std::max(0.10, retry_interval);
}

inline bool canFinishActiveTrajectoryAfterSwitchFailure(
    double elapsed, double duration, double verified_until, const KinematicState& endpoint,
    bool activation_uncertain, bool state_fresh, bool map_fresh, bool tracking_clear)
{
    // An exhausted safe prefix is not a stopping trajectory. The exact end
    // must be certified, even if only a few milliseconds remain before it.
    return !activation_uncertain && state_fresh && map_fresh && tracking_clear &&
        std::isfinite(elapsed) && elapsed >= 0.0 && std::isfinite(duration) && duration > 0.0 &&
        std::isfinite(verified_until) && verified_until >= duration &&
        endpoint.p.allFinite() && endpoint.v.norm() <= 1e-6 && endpoint.a.norm() <= 1e-5;
}

}

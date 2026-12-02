#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace ego_planner
{
struct LocalTargetSample
{
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    double progress{0.0};
};

struct SelectedLocalTarget
{
    LocalTargetSample sample;
    bool stop_before_obstacle{false};
};

// Select the furthest collision-free point on the global reference that remains
// inside the local planning horizon. Occupied samples are skipped so the EGO
// optimizer can route to a later free endpoint; when that requires passing an
// occupied section, the endpoint is approached at zero speed.
template <typename IsOccupied>
std::optional<SelectedLocalTarget> selectSafeLocalTarget(
    const std::vector<LocalTargetSample>& samples,
    const Eigen::Vector3d& start,
    double horizon,
    double braking_distance,
    IsOccupied&& is_occupied)
{
    if (!start.allFinite() || !std::isfinite(horizon) || horizon <= 0.0 ||
        !std::isfinite(braking_distance) || braking_distance < 0.0)
        return std::nullopt;

    std::optional<SelectedLocalTarget> selected;
    bool occupied_ahead = false;
    for (const auto& candidate : samples)
    {
        if (!candidate.position.allFinite() || !candidate.velocity.allFinite() ||
            !std::isfinite(candidate.progress))
            return std::nullopt;
        if ((candidate.position - start).norm() > horizon) continue;
        if (is_occupied(candidate.position))
        {
            occupied_ahead = true;
            if (selected) selected->stop_before_obstacle = true;
            continue;
        }
        selected = SelectedLocalTarget{candidate, occupied_ahead};
    }

    if (!selected) return std::nullopt;
    if (selected->stop_before_obstacle ||
        (selected->sample.position - start).norm() <= braking_distance)
        selected->sample.velocity.setZero();
    return selected;
}
}  // namespace ego_planner

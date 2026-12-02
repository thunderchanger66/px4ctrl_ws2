#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include <ego_planner/trajectory_boundary.h>
#include <traj_utils/polynomial_traj.h>

namespace ego_planner
{
inline FeasibilityLimits terminalLimits(FeasibilityLimits limits)
{
    constexpr double max_speed = 0.20, max_acceleration = 0.25, max_jerk = 0.65;
    limits.enforce_total_speed = true;
    limits.legacy_velocity_max = std::min(limits.legacy_velocity_max, max_speed);
    limits.legacy_acceleration_max = std::min(limits.legacy_acceleration_max, max_acceleration);
    limits.legacy_jerk_max = std::min(limits.legacy_jerk_max, max_jerk);
    limits.v_total_max = std::min(limits.v_total_max, max_speed);
    limits.software_acceleration_max = std::min(limits.software_acceleration_max, max_acceleration);
    limits.jerk_max = std::min(limits.jerk_max, max_jerk);
    return limits;
}

// Lengthen only the tail's knot spans. The cubic remains C²; fully
// unchanged leading knots preserve the incoming handoff exactly. Nonuniform
// knots can change the geometry, so callers must recheck the entire spline.
inline std::optional<UniformBspline> softenTerminalApproach(UniformBspline& source, double stretch)
{
    constexpr double approach_distance = 1.20;
    constexpr int degree = 3;
    auto knots = source.getKnot();
    const Eigen::Index end = knots.size() - degree - 1;
    if (end < 8 || !(stretch > 1.0) || !std::isfinite(stretch)) return std::nullopt;
    const auto initial = splineBoundary(source, 0.0);
    const auto terminal = splineBoundary(source, source.getTimeSum());
    if (!matchesBoundary(terminal, {terminal.p, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}))
        return std::nullopt;

    auto retimed = knots;
    bool in_approach = true;
    Eigen::VectorXd scale = Eigen::VectorXd::Ones(knots.size());
    for (Eigen::Index i = end - 1; i >= 5 && in_approach; --i)
    {
        const auto p = source.evaluateDeBoorT(0.5 * (knots(i) + knots(i + 1)) - knots(degree));
        const double distance = (terminal.p - p).norm();
        in_approach = std::isfinite(distance) && distance < approach_distance;
        if (!in_approach) break;
        const double u = 1.0 - distance / approach_distance;
        scale(i) += (stretch - 1.0) * u * u * (3.0 - 2.0 * u);
    }
    for (Eigen::Index i = 5; i + 1 < knots.size(); ++i)
        retimed(i + 1) = retimed(i) + scale(std::min(i, end - 1)) * (knots(i + 1) - knots(i));
    if (retimed(end) <= knots(end) + 1e-6) return std::nullopt;
    auto candidate = source;
    candidate.setKnot(retimed);
    if (!matchesBoundary(splineBoundary(candidate, 0.0), initial) ||
        !matchesBoundary(splineBoundary(candidate, candidate.getTimeSum()), terminal))
        return std::nullopt;
    return candidate;
}

// Preserve the measured entry state; only the destination is at rest.
// Time growth relaxes the polynomial seed, not the validation limits.
template <typename CollisionFree>
std::optional<UniformBspline> fitTerminalCorrection(const KinematicState& start,
    const Eigen::Vector3d& goal, const FeasibilityLimits& limits, double budget,
    CollisionFree&& collision_free)
{
    const double distance = (goal - start.p).norm();
    if (!start.p.allFinite() || !goal.allFinite() || !start.v.allFinite() ||
        !start.a.allFinite() || !std::isfinite(distance) || !std::isfinite(budget) ||
        budget <= 0.0 || start.v.norm() > 0.5 * limits.v_total_max)
        return std::nullopt;
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    double duration = std::max({0.7, 1.875 * distance / limits.v_total_max,
        std::sqrt(5.774 * distance / limits.software_acceleration_max),
        std::cbrt(60.0 * distance / limits.jerk_max)});
    for (int attempt = 0; attempt < 8 && duration <= budget; ++attempt, duration *= 1.25)
    {
        const int count = std::clamp(static_cast<int>(std::ceil(duration / 0.1)), 12, 100);
        const double step = duration / count;
        auto polynomial = PolynomialTraj::one_segment_traj_gen(
            start.p, start.v, start.a, goal, zero, zero, duration);
        std::vector<Eigen::Vector3d> samples;
        samples.reserve(count + 1);
        for (int i = 0; i <= count; ++i) samples.push_back(polynomial.evaluate(i * step));
        const std::vector<Eigen::Vector3d> derivatives{start.v, zero, start.a, zero};
        Eigen::MatrixXd points;
        if (!UniformBspline::parameterizeToBspline(step, samples, derivatives, points)) continue;
        UniformBspline candidate(points, 3, step);
        candidate.setFeasibilityLimits(limits);
        double scale = 1.0;
        if (candidate.checkFeasibility(scale, false) &&
            matchesBoundary(splineBoundary(candidate, 0.0), start) &&
            matchesBoundary(splineBoundary(candidate, candidate.getTimeSum()), {goal, zero, zero}) &&
            collision_free(candidate)) return candidate;
    }
    return std::nullopt;
}
}  // namespace ego_planner

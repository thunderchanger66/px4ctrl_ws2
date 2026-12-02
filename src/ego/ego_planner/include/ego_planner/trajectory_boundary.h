#pragma once

#include <array>
#include <optional>

#include <Eigen/LU>

#include <bspline_opt/uniform_bspline.h>
#include <ego_planner/replan_prediction.h>

namespace ego_planner
{
inline KinematicState splineBoundary(UniformBspline& spline, double t)
{
    auto velocity = spline.getDerivative();
    auto acceleration = velocity.getDerivative();
    return {spline.evaluateDeBoorT(t), velocity.evaluateDeBoorT(t), acceleration.evaluateDeBoorT(t)};
}

inline bool matchesBoundary(const KinematicState& a, const KinematicState& b)
{
    return (a.p - b.p).norm() <= 1e-6 && (a.v - b.v).norm() <= 1e-6 && (a.a - b.a).norm() <= 1e-5;
}

// Exact cubic bridge: the first three control points are the only ones used
// by the left endpoint. Their basis and its derivatives are evaluated using
// the candidate's own knots, so the rest of the time axis is unchanged.
inline std::optional<UniformBspline> withContinuousStart(UniformBspline& candidate,
                                                        const KinematicState& start)
{
    auto controls = candidate.getControlPoint();
    const auto knots = candidate.getKnot();
    if (controls.cols() < 7 || !start.p.allFinite() || !start.v.allFinite() || !start.a.allFinite())
        return std::nullopt;
    Eigen::MatrixXd basis_controls = Eigen::MatrixXd::Zero(3, controls.cols());
    basis_controls.leftCols<3>().setIdentity();
    UniformBspline basis(basis_controls, 3, 1.0);
    basis.setKnot(knots);
    const auto response = splineBoundary(basis, 0.0);
    Eigen::Matrix3d matrix;
    matrix.row(0) = response.p.transpose();
    matrix.row(1) = response.v.transpose();
    matrix.row(2) = response.a.transpose();
    if (!matrix.allFinite()) return std::nullopt;
    Eigen::FullPivLU<Eigen::Matrix3d> solve(matrix);
    if (!solve.isInvertible() || solve.rcond() < 1e-10) return std::nullopt;
    const auto current = splineBoundary(candidate, 0.0);
    Eigen::Matrix3d difference;
    difference.row(0) = (start.p - current.p).transpose();
    difference.row(1) = (start.v - current.v).transpose();
    difference.row(2) = (start.a - current.a).transpose();
    controls.leftCols<3>() += solve.solve(difference).transpose();
    UniformBspline bridge(controls, 3, 1.0);
    bridge.setKnot(knots);
    if (!matchesBoundary(splineBoundary(bridge, 0.0), start)) return std::nullopt;
    return bridge;
}

// Keep the optimizer's interior polygon when changing the uniform knot span.
// At a cubic endpoint p=(q0+4q1+q2)/6, v=(q2-q0)/(2h),
// a=(q0-2q1+q2)/h². Re-lock both boundaries before dynamic and map checks.
inline UniformBspline retimeUniformCubic(const Eigen::MatrixXd& controls, double span,
                                       const KinematicState& start, const KinematicState& end)
{
    Eigen::MatrixXd retimed = controls;
    const auto lock = [&](Eigen::Index i, const KinematicState& state) {
        const Eigen::Vector3d offset = (span * span / 3.0) * state.a;
        retimed.col(i) = state.p + offset - span * state.v;
        retimed.col(i + 1) = state.p - 0.5 * offset;
        retimed.col(i + 2) = state.p + offset + span * state.v;
    };
    lock(0, start);
    lock(retimed.cols() - 3, end);
    return UniformBspline(retimed, 3, span);
}

// Additional tracking reserve for a brake, on top of map inflation.
inline const Eigen::Vector3d kBrakeTrackingReserve{0.32, 0.32, 0.12};
inline constexpr double kBrakeStopSpeed = 0.10;
inline constexpr double kBrakeStopError = 0.15;
inline constexpr double kBrakeDwell = 0.40;
inline constexpr double kBrakeRecoveryBudget = 4.0;

// Integral of a cubic velocity with v(0)=v, a(0)=a and v(T)=a(T)=0.
// Used to choose a terminal point for the existing bounded quintic fit.
inline Eigen::Vector3d brakingEndpoint(const KinematicState& state, double duration)
{
    return state.p + (0.5 * duration) * state.v + (duration * duration / 12.0) * state.a;
}
}  // namespace ego_planner

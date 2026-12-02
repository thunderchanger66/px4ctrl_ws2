#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Core>

namespace ego_planner
{
// If |dp_i/dt| <= bound_i, the whole interval is inside the midpoint box.
// Inputs refer to the currently inflated grid; a failed/budget-limited query
// is never claimed free. Return the first interval we could not certify.
template<class Sample, class BoxFree>
double certifiedPrefix(double begin, double end, const Eigen::Vector3d& bound,
                       Sample sample, BoxFree box_free, int& budget)
{
    if (!std::isfinite(begin) || !std::isfinite(end) || end < begin ||
        !bound.allFinite() || (bound.array() < 0).any()) return begin;
    auto verify = [&](auto&& recurse, double a, double b, int depth) -> double {
        if (budget-- <= 0) return a;
        const Eigen::Vector3d p = sample(a + (b - a) * 0.5);
        const Eigen::Vector3d radius = (bound * ((b - a) * 0.5)).array() + 1e-8;
        if (p.allFinite() && box_free(p - radius, p + radius)) return b;
        if (depth == 7 || b - a < 0.001 || budget <= 0) return a;
        const double mid = a + (b - a) * 0.5;
        const double left = recurse(recurse, a, mid, depth + 1);
        return left < mid ? left : recurse(recurse, mid, b, depth + 1);
    };
    for (double t = begin; t < end;)
    {
        const double next = std::min(t + 0.10, end);
        if (next <= t) return t;
        const auto checked = verify(verify, t, next, 0);
        if (checked < next) return checked;
        t = next;
    }
    return end;
}
}  // namespace ego_planner

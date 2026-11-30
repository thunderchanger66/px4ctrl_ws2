#ifndef BSPLINE_OPT_QUADROTOR_FEASIBILITY_H_
#define BSPLINE_OPT_QUADROTOR_FEASIBILITY_H_

#include <Eigen/Core>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace ego_planner
{
enum class FeasibilityMode { legacy_norm, quadrotor };

enum class ConstraintKind
{
    legacy_speed, legacy_acceleration, legacy_jerk,
    horizontal_speed, climb_speed, descent_speed, total_speed,
    thrust_upper, tilt, vertical_force_lower, software_acceleration, jerk
};

struct FeasibilityLimits
{
    FeasibilityMode mode{FeasibilityMode::legacy_norm};
    double v_xy_max{1.0};
    double v_up_max{1.0};
    double v_down_max{1.0};
    double v_total_max{1.0};
    bool enforce_total_speed{true};
    double legacy_velocity_max{1.0};
    double legacy_acceleration_max{1.0};
    double legacy_jerk_max{1.0};
    double feasibility_tolerance{0.0}; // legacy optimizer tolerance only
    double validation_tolerance{1e-5};
    double max_time_scale{4.0}; // bounded trajectory time-reallocation limit

    double gravity{9.81};
    double hover_thrust{0.864};
    double thrust_min{0.08};
    double thrust_max{0.95};
    double thrust_reserve{0.5};
    double tilt_plan_rad{0.4363323129985824}; // 25 deg
    double vertical_force_min{1.0};
    double software_acceleration_max{1.5};
    double jerk_max{4.0};

    double velocity_weight{1.0};
    double thrust_weight{1.0};
    double tilt_weight{1.0};
    double vertical_force_weight{1.0};
    double acceleration_weight{1.0};
    double jerk_weight{1.0};

    double velocity_scale{1.0};
    double force_scale{1.0};
    double tilt_scale{1.0};
    double vertical_force_scale{1.0};
    double acceleration_scale{1.0};
    double jerk_scale{1.0};

    double planned_force_max() const
    {
        return gravity * thrust_max / hover_thrust - thrust_reserve;
    }
    double modeled_force_min() const { return gravity * thrust_min / hover_thrust; }
    double tan_tilt() const { return std::tan(tilt_plan_rad); }
};

struct FeasibilityConfigValidation
{
    bool valid{false};
    std::string reason;
};

inline FeasibilityConfigValidation validateFeasibilityLimits(const FeasibilityLimits& p)
{
    const std::array<double, 23> positive{{
        p.v_xy_max,p.v_up_max,p.v_down_max,p.v_total_max,
        p.legacy_velocity_max,p.legacy_acceleration_max,p.legacy_jerk_max,
        p.gravity,p.hover_thrust,p.thrust_max,p.velocity_weight,p.thrust_weight,
        p.tilt_weight,p.vertical_force_weight,p.acceleration_weight,p.jerk_weight,
        p.velocity_scale,p.force_scale,p.tilt_scale,p.vertical_force_scale,
        p.jerk_scale,p.max_time_scale,p.jerk_max}};
    for (double x : positive)
        if (!std::isfinite(x) || x <= 0.0) return {false, "positive feasibility field is invalid"};
    if (!std::isfinite(p.thrust_min) || p.thrust_min <= 0.0)
        return {false, "minimum normalized thrust must be positive"};
    const std::array<double, 5> nonnegative{{p.thrust_reserve,
        p.feasibility_tolerance,p.validation_tolerance,p.software_acceleration_max,p.vertical_force_min}};
    for (double x : nonnegative)
        if (!std::isfinite(x) || x < 0.0) return {false, "nonnegative feasibility field is invalid"};
    if (p.thrust_min >= p.hover_thrust || p.hover_thrust >= p.thrust_max || p.thrust_max >= 1.0)
        return {false, "normalized thrust must satisfy min < hover < max < 1"};
    if (p.max_time_scale < 1.0)
        return {false, "maximum time scale must be at least one"};
    if (!std::isfinite(p.tilt_plan_rad) || p.tilt_plan_rad <= 0.0 || p.tilt_plan_rad >= 1.2)
        return {false, "planning tilt must be in (0, 1.2) radians"};
    if (!std::isfinite(p.acceleration_scale) || p.acceleration_scale <= 0.0)
        return {false, "acceleration scale must be positive"};
    if (!std::isfinite(p.vertical_force_min) || p.vertical_force_min < p.modeled_force_min())
        return {false, "vertical planning-force floor must be >= modeled PX4 minimum force"};
    if (!(p.planned_force_max() > p.gravity) ||
        !(p.gravity > p.vertical_force_min) || !(p.tan_tilt() > 0.0))
        return {false, "hover must lie strictly inside the configured thrust/tilt envelope"};
    return {true, "ok"};
}

struct ConstraintValue
{
    ConstraintKind kind;
    double violation{0.0}; // g(x) <= 0 is feasible
    double scale{1.0};
    double weight{1.0};
    Eigen::Vector3d gradient{Eigen::Vector3d::Zero()};
};

struct DerivativeConstraintValues
{
    std::vector<ConstraintValue> values;
    double speed{0.0};
    double horizontal_speed{0.0};
    double climb_speed{0.0};
    double descent_speed{0.0};
    double acceleration{0.0};
    double thrust_acceleration{0.0};
    double tilt_rad{0.0};
    double vertical_force{0.0};
    double jerk{0.0};
};

inline DerivativeConstraintValues evaluateDerivativeConstraints(
    const Eigen::Vector3d& velocity, const Eigen::Vector3d& acceleration,
    const Eigen::Vector3d& jerk, const FeasibilityLimits& p)
{
    DerivativeConstraintValues out;
    out.speed = velocity.norm();
    out.horizontal_speed = velocity.head<2>().norm();
    out.climb_speed = velocity.z();
    out.descent_speed = -velocity.z();
    out.acceleration = acceleration.norm();
    const Eigen::Vector3d force = acceleration + Eigen::Vector3d(0.0, 0.0, p.gravity);
    out.thrust_acceleration = force.norm();
    out.vertical_force = force.z();
    out.tilt_rad = std::atan2(acceleration.head<2>().norm(), force.z());
    out.jerk = jerk.norm();

    const auto add = [&](ConstraintKind kind, double g, double scale, double weight,
                         const Eigen::Vector3d& gradient) {
        out.values.push_back({kind, g, scale, weight, gradient});
    };
    const auto unit_or_zero = [](const Eigen::Vector3d& value, double norm) {
        Eigen::Vector3d unit=Eigen::Vector3d::Zero();
        if (norm>1e-12) unit=value/norm;
        return unit;
    };
    if (p.mode == FeasibilityMode::legacy_norm)
    {
        add(ConstraintKind::legacy_speed, out.speed-p.legacy_velocity_max,
            p.legacy_velocity_max, 1.0, unit_or_zero(velocity,out.speed));
        add(ConstraintKind::legacy_acceleration, out.acceleration-p.legacy_acceleration_max,
            p.legacy_acceleration_max, 1.0,
            unit_or_zero(acceleration,out.acceleration));
        add(ConstraintKind::legacy_jerk, out.jerk-p.legacy_jerk_max,
            p.legacy_jerk_max, 1.0, unit_or_zero(jerk,out.jerk));
        return out;
    }

    const double horizontal = std::max(out.horizontal_speed, 1e-12);
    add(ConstraintKind::horizontal_speed, out.horizontal_speed-p.v_xy_max, p.velocity_scale,
        p.velocity_weight, Eigen::Vector3d(velocity.x()/horizontal,velocity.y()/horizontal,0.0));
    add(ConstraintKind::climb_speed, velocity.z()-p.v_up_max, p.velocity_scale,
        p.velocity_weight, Eigen::Vector3d::UnitZ());
    add(ConstraintKind::descent_speed, -velocity.z()-p.v_down_max, p.velocity_scale,
        p.velocity_weight, -Eigen::Vector3d::UnitZ());
    if (p.enforce_total_speed)
        add(ConstraintKind::total_speed, out.speed-p.v_total_max, p.velocity_scale,
            p.velocity_weight, unit_or_zero(velocity,out.speed));

    const double force_norm = std::max(out.thrust_acceleration, 1e-12);
    add(ConstraintKind::thrust_upper, force_norm-p.planned_force_max(), p.force_scale,
        p.thrust_weight, force/force_norm);
    const double horizontal_acc = acceleration.head<2>().norm();
    const double tan_theta = p.tan_tilt();
    add(ConstraintKind::tilt, horizontal_acc-out.vertical_force*tan_theta, p.tilt_scale,
        p.tilt_weight, Eigen::Vector3d(horizontal_acc > 1e-12 ? acceleration.x()/horizontal_acc : 0.0,
            horizontal_acc > 1e-12 ? acceleration.y()/horizontal_acc : 0.0, -tan_theta));
    add(ConstraintKind::vertical_force_lower, p.vertical_force_min-out.vertical_force,
        p.vertical_force_scale,p.vertical_force_weight,-Eigen::Vector3d::UnitZ());
    if (p.software_acceleration_max > 0.0)
        add(ConstraintKind::software_acceleration,out.acceleration-p.software_acceleration_max,
            p.acceleration_scale,p.acceleration_weight,
            unit_or_zero(acceleration,out.acceleration));
    add(ConstraintKind::jerk,out.jerk-p.jerk_max,p.jerk_scale,p.jerk_weight,
        unit_or_zero(jerk,out.jerk));
    return out;
}

struct FeasibilityReport
{
    bool valid{false};
    bool feasible{false};
    double required_time_scale{std::numeric_limits<double>::infinity()};
    double max_normalized_violation{std::numeric_limits<double>::infinity()};
    double max_speed{0.0};
    double max_horizontal_speed{0.0};
    double max_climb_speed{0.0};
    double max_descent_speed{0.0};
    double max_acceleration{0.0};
    double max_thrust_acceleration{0.0};
    double max_tilt_rad{0.0};
    double min_vertical_force{std::numeric_limits<double>::infinity()};
    double max_jerk{0.0};
    std::string worst_constraint;
    Eigen::Index offending_control_point{-1};
};

inline FeasibilityReport validateDerivativeControlPoints(const Eigen::MatrixXd& velocity,
    const Eigen::MatrixXd& acceleration, const Eigen::MatrixXd& jerk,
    const FeasibilityLimits& p)
{
    FeasibilityReport report;
    const auto configuration = validateFeasibilityLimits(p);
    if (!configuration.valid || velocity.rows()!=3 || acceleration.rows()!=3 || jerk.rows()!=3 ||
        velocity.cols()==0 || acceleration.cols()==0 || jerk.cols()==0 ||
        !velocity.allFinite() || !acceleration.allFinite() || !jerk.allFinite())
        return report;
    report.valid = true;
    report.feasible = true;
    report.required_time_scale = 1.0;
    report.max_normalized_violation = 0.0;
    const double tol = p.mode == FeasibilityMode::legacy_norm ?
        p.feasibility_tolerance : p.validation_tolerance;
    for (Eigen::Index i=0; i<velocity.cols(); ++i)
    {
        const auto values=evaluateDerivativeConstraints(velocity.col(i),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),p);
        report.max_speed=std::max(report.max_speed,values.speed);
        report.max_horizontal_speed=std::max(report.max_horizontal_speed,values.horizontal_speed);
        report.max_climb_speed=std::max(report.max_climb_speed,values.climb_speed);
        report.max_descent_speed=std::max(report.max_descent_speed,values.descent_speed);
        for (const auto& c:values.values) if (c.kind==ConstraintKind::legacy_speed || c.kind==ConstraintKind::horizontal_speed || c.kind==ConstraintKind::climb_speed || c.kind==ConstraintKind::descent_speed || c.kind==ConstraintKind::total_speed)
        {
            const double v=std::max(0.0,c.violation)/(c.scale*(1.0+tol));
            if (v>report.max_normalized_violation){report.max_normalized_violation=v;report.worst_constraint=std::to_string(static_cast<int>(c.kind));report.offending_control_point=i;}
            const double numeric_tolerance = p.mode == FeasibilityMode::legacy_norm ?
                c.scale*tol+1e-4 : c.scale*tol+1e-8;
            report.feasible &= c.violation <= numeric_tolerance;
        }
    }
    for (Eigen::Index i=0; i<acceleration.cols(); ++i)
    {
        const auto values=evaluateDerivativeConstraints(Eigen::Vector3d::Zero(),acceleration.col(i),Eigen::Vector3d::Zero(),p);
        report.max_acceleration=std::max(report.max_acceleration,values.acceleration);
        report.max_thrust_acceleration=std::max(report.max_thrust_acceleration,values.thrust_acceleration);
        report.max_tilt_rad=std::max(report.max_tilt_rad,values.tilt_rad);
        report.min_vertical_force=std::min(report.min_vertical_force,values.vertical_force);
        for (const auto& c:values.values) if (c.kind!=ConstraintKind::legacy_speed && c.kind!=ConstraintKind::horizontal_speed && c.kind!=ConstraintKind::climb_speed && c.kind!=ConstraintKind::descent_speed && c.kind!=ConstraintKind::total_speed && c.kind!=ConstraintKind::legacy_jerk && c.kind!=ConstraintKind::jerk)
        {
            const double v=std::max(0.0,c.violation)/(c.scale*(1.0+tol));
            if (v>report.max_normalized_violation){report.max_normalized_violation=v;report.worst_constraint=std::to_string(static_cast<int>(c.kind));report.offending_control_point=i;}
            const double numeric_tolerance = p.mode == FeasibilityMode::legacy_norm ?
                c.scale*tol+1e-4 : c.scale*tol+1e-8;
            report.feasible &= c.violation <= numeric_tolerance;
        }
    }
    for (Eigen::Index i=0; i<jerk.cols(); ++i)
    {
        const auto values=evaluateDerivativeConstraints(Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),jerk.col(i),p);
        report.max_jerk=std::max(report.max_jerk,values.jerk);
        for (const auto& c:values.values) if (c.kind==ConstraintKind::legacy_jerk || c.kind==ConstraintKind::jerk)
        {
            const double v=std::max(0.0,c.violation)/(c.scale*(1.0+tol));
            if (v>report.max_normalized_violation){report.max_normalized_violation=v;report.worst_constraint=std::to_string(static_cast<int>(c.kind));report.offending_control_point=i;}
            const double numeric_tolerance = p.mode == FeasibilityMode::legacy_norm ?
                c.scale*tol+1e-4 : c.scale*tol+1e-8;
            report.feasible &= c.violation <= numeric_tolerance;
        }
    }
    if (p.mode == FeasibilityMode::legacy_norm)
    {
        report.required_time_scale = std::max({1.0,
            report.max_speed / p.legacy_velocity_max,
            std::sqrt(report.max_acceleration / p.legacy_acceleration_max),
            std::cbrt(report.max_jerk / p.legacy_jerk_max)});
    }
    else
    {
        report.required_time_scale = std::max({1.0,
            report.max_horizontal_speed / p.v_xy_max,
            std::max(0.0, report.max_climb_speed) / p.v_up_max,
            std::max(0.0, report.max_descent_speed) / p.v_down_max,
            p.enforce_total_speed ? report.max_speed / p.v_total_max : 1.0,
            std::cbrt(report.max_jerk / p.jerk_max),
            p.software_acceleration_max > 0.0 ?
                std::sqrt(report.max_acceleration / p.software_acceleration_max) : 1.0});
        const double vertical_margin=p.gravity-p.vertical_force_min;
        for (Eigen::Index i=0; i<acceleration.cols(); ++i)
        {
            const Eigen::Vector3d a=acceleration.col(i);
            const Eigen::Vector3d force=a+Eigen::Vector3d(0.0,0.0,p.gravity);
            double r=1.0;
            r=std::max(r,std::sqrt(a.norm()/std::max(p.planned_force_max()-p.gravity,1e-9)));
            const double tilt_coeff=a.head<2>().norm()-a.z()*p.tan_tilt();
            if (tilt_coeff>0.0) r=std::max(r,std::sqrt(tilt_coeff/std::max(p.gravity*p.tan_tilt(),1e-9)));
            if (a.z()<0.0) r=std::max(r,std::sqrt((-a.z())/std::max(vertical_margin,1e-9)));
            report.required_time_scale=std::max(report.required_time_scale,r);
            (void)force;
        }
    }
    if (!std::isfinite(report.required_time_scale)) report.required_time_scale=std::numeric_limits<double>::infinity();
    return report;
}

struct DerivativePenaltyResult
{
    bool valid{false};
    double cost{0.0};
    Eigen::MatrixXd gradient;
    FeasibilityReport report;
};

inline DerivativePenaltyResult evaluateDerivativePenalty(const Eigen::MatrixXd& q, double dt,
                                                         const FeasibilityLimits& p)
{
    DerivativePenaltyResult result;
    result.gradient=Eigen::MatrixXd::Zero(q.rows(),q.cols());
    if (!std::isfinite(dt)||dt<=0.0||q.rows()!=3||q.cols()<4||!q.allFinite()||
        !validateFeasibilityLimits(p).valid) return result;
    result.valid=true;
    struct Family{std::array<double,4> coeff; int order; double scale; ConstraintKind kind;};
    const std::array<Family,3> families{{
        {{{-1,1,0,0}},1,1.0,ConstraintKind::legacy_speed},
        {{{1,-2,1,0}},2,1.0,ConstraintKind::legacy_acceleration},
        {{{-1,3,-3,1}},3,1.0,ConstraintKind::legacy_jerk}}};
    for(const auto& family:families)
    {
        const int width=family.order+1;
        const double derivative_scale=std::pow(dt,-family.order);
        for(Eigen::Index i=0;i+width<=q.cols();++i)
        {
            Eigen::Vector4d coeff=Eigen::Vector4d::Zero();
            for(int j=0;j<width;++j) coeff(j)=family.coeff[j];
            const Eigen::Vector3d derivative=derivative_scale*q.middleCols(i,width)*coeff.head(width);
            DerivativeConstraintValues values;
            if(family.order==1) values=evaluateDerivativeConstraints(derivative,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),p);
            else if(family.order==2) values=evaluateDerivativeConstraints(Eigen::Vector3d::Zero(),derivative,Eigen::Vector3d::Zero(),p);
            else values=evaluateDerivativeConstraints(Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),derivative,p);
            for(const auto& c:values.values)
            {
                const bool selected = p.mode==FeasibilityMode::legacy_norm ?
                    ((family.order==1&&c.kind==ConstraintKind::legacy_speed)||(family.order==2&&c.kind==ConstraintKind::legacy_acceleration)||(family.order==3&&c.kind==ConstraintKind::legacy_jerk)) :
                    ((family.order==1&&(c.kind==ConstraintKind::horizontal_speed||c.kind==ConstraintKind::climb_speed||c.kind==ConstraintKind::descent_speed||c.kind==ConstraintKind::total_speed))||
                     (family.order==2&&(c.kind==ConstraintKind::thrust_upper||c.kind==ConstraintKind::tilt||c.kind==ConstraintKind::vertical_force_lower||c.kind==ConstraintKind::software_acceleration))||
                     (family.order==3&&c.kind==ConstraintKind::jerk));
                if(!selected) continue;
                const double excess=std::max(0.0,c.violation);
                if(excess<=0.0) continue;
                const double scale=p.mode==FeasibilityMode::legacy_norm?1.0:c.scale;
                const double weight=p.mode==FeasibilityMode::legacy_norm?
                    (family.order==3?dt*dt:1.0):c.weight;
                const double normalized=excess/scale;
                result.cost += weight*normalized*normalized;
                const Eigen::Vector3d grad_d=2.0*weight*excess/(scale*scale)*c.gradient;
                result.gradient.middleCols(i,width).noalias() +=
                    (derivative_scale*grad_d)*coeff.head(width).transpose();
            }
        }
    }
    return result;
}
} // namespace ego_planner

#endif

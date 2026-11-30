#include <gtest/gtest.h>

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <limits>

#include "bspline_opt/quadrotor_feasibility.h"
#include "bspline_opt/uniform_bspline.h"

namespace
{
ego_planner::FeasibilityLimits profile(ego_planner::FeasibilityMode mode)
{
    ego_planner::FeasibilityLimits p;
    p.mode = mode;
    p.v_xy_max = 2.0;
    p.v_up_max = 1.0;
    p.v_down_max = 1.2;
    p.v_total_max = 2.0;
    p.legacy_velocity_max = 2.0;
    p.legacy_acceleration_max = 1.5;
    p.legacy_jerk_max = 4.0;
    p.gravity = 9.81;
    p.hover_thrust = 0.864;
    p.thrust_min = 0.08;
    p.thrust_max = 0.95;
    p.thrust_reserve = 0.5;
    p.tilt_plan_rad = 25.0 * M_PI / 180.0;
    p.vertical_force_min = 1.0;
    p.software_acceleration_max = 1.5;
    p.jerk_max = 4.0;
    return p;
}

double legacyReference(const Eigen::MatrixXd& q, double dt, Eigen::MatrixXd* gradient)
{
    gradient->setZero(q.rows(), q.cols());
    double cost=0.0;
    const auto add=[&](int order, Eigen::Vector4d coeff, double max_norm, double weight) {
        const double scale=std::pow(dt,-order);
        const int width=order+1;
        for (Eigen::Index i=0;i+width<=q.cols();++i) {
            const Eigen::Vector3d d=scale*q.middleCols(i,width)*coeff.head(width);
            const double n=d.norm();
            if (n<=max_norm) continue;
            const double e=n-max_norm;
            cost += weight*e*e;
            gradient->middleCols(i,width).noalias() +=
                ((2.0*weight*e*scale/n)*d)*coeff.head(width).transpose();
        }
    };
    add(1,Eigen::Vector4d(-1,1,0,0),2.0,1.0);
    add(2,Eigen::Vector4d(1,-2,1,0),1.5,1.0);
    add(3,Eigen::Vector4d(-1,3,-3,1),4.0,dt*dt);
    return cost;
}

std::vector<double> violations(const ego_planner::DerivativeConstraintValues& x)
{
    std::vector<double> out;
    for (const auto& c:x.values) out.push_back(c.violation);
    return out;
}
}

TEST(QuadrotorFeasibility, HoverIsStrictlyFeasibleAndConfigurationIsValid)
{
    const auto p=profile(ego_planner::FeasibilityMode::quadrotor);
    EXPECT_TRUE(ego_planner::validateFeasibilityLimits(p).valid);
    Eigen::MatrixXd zero=Eigen::MatrixXd::Zero(3,8);
    const auto report=ego_planner::validateDerivativeControlPoints(zero,zero,zero,p);
    EXPECT_TRUE(report.valid);
    EXPECT_TRUE(report.feasible);
    EXPECT_NEAR(report.max_thrust_acceleration,9.81,1e-12);
    EXPECT_LT(report.max_tilt_rad,1e-12);
}

TEST(QuadrotorFeasibility, RejectsJointThrustTiltSpeedAndJerkViolations)
{
    const auto p=profile(ego_planner::FeasibilityMode::quadrotor);
    const auto state=ego_planner::evaluateDerivativeConstraints(
        Eigen::Vector3d(2.1,0.0,0.0),Eigen::Vector3d(5.0,0.0,0.0),
        Eigen::Vector3d(5.0,0.0,0.0),p);
    bool thrust=false,tilt=false,speed=false,jerk=false;
    for(const auto& c:state.values){
        thrust |= c.kind==ego_planner::ConstraintKind::thrust_upper && c.violation>0.0;
        tilt |= c.kind==ego_planner::ConstraintKind::tilt && c.violation>0.0;
        speed |= c.kind==ego_planner::ConstraintKind::horizontal_speed && c.violation>0.0;
        jerk |= c.kind==ego_planner::ConstraintKind::jerk && c.violation>0.0;
    }
    EXPECT_TRUE(thrust); EXPECT_TRUE(tilt); EXPECT_TRUE(speed); EXPECT_TRUE(jerk);
    auto state2=ego_planner::evaluateDerivativeConstraints(Eigen::Vector3d(0,0,1.1),
        Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),p);
    EXPECT_GT(state2.values[1].violation,0.0);
    state2=ego_planner::evaluateDerivativeConstraints(Eigen::Vector3d(0,0,-1.3),
        Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),p);
    EXPECT_GT(state2.values[2].violation,0.0);
    state2=ego_planner::evaluateDerivativeConstraints(Eigen::Vector3d::Zero(),
        Eigen::Vector3d(0,0,-9.0),Eigen::Vector3d::Zero(),p);
    auto vertical=std::find_if(state2.values.begin(),state2.values.end(),[](const auto& c){
        return c.kind==ego_planner::ConstraintKind::vertical_force_lower;});
    ASSERT_NE(vertical,state2.values.end()); EXPECT_GT(vertical->violation,0.0);
}

TEST(QuadrotorFeasibility, AnalyticPenaltyGradientMatchesCenteredFiniteDifference)
{
    const auto p=profile(ego_planner::FeasibilityMode::quadrotor);
    Eigen::MatrixXd q(3,9);
    for(Eigen::Index i=0;i<q.size();++i)
        q.data()[i]=0.19*std::sin(0.7*static_cast<double>(i)+0.3)+0.025*static_cast<double>(i);
    constexpr double dt=0.31,h=1e-6;
    const auto analytic=ego_planner::evaluateDerivativePenalty(q,dt,p);
    ASSERT_TRUE(analytic.valid);
    double max_relative=0.0;
    for(Eigen::Index i=0;i<q.size();++i){
        Eigen::MatrixXd plus=q,minus=q;
        plus.data()[i]+=h; minus.data()[i]-=h;
        const double numeric=(ego_planner::evaluateDerivativePenalty(plus,dt,p).cost-
                              ego_planner::evaluateDerivativePenalty(minus,dt,p).cost)/(2*h);
        const double actual=analytic.gradient.data()[i];
        max_relative=std::max(max_relative,std::abs(actual-numeric)/std::max({1e-5,std::abs(actual),std::abs(numeric)}));
    }
    EXPECT_LT(max_relative,1e-5);
}

TEST(QuadrotorFeasibility, LegacyModePreservesCostAndGradient)
{
    const auto p=profile(ego_planner::FeasibilityMode::legacy_norm);
    Eigen::MatrixXd q(3,8);
    for(Eigen::Index i=0;i<q.size();++i) q.data()[i]=0.4*std::cos(0.3*static_cast<double>(i));
    Eigen::MatrixXd reference(q.rows(),q.cols());
    const auto result=ego_planner::evaluateDerivativePenalty(q,0.27,p);
    ASSERT_TRUE(result.valid);
    EXPECT_NEAR(result.cost,legacyReference(q,0.27,&reference),1e-12);
    EXPECT_LT((result.gradient-reference).norm(),1e-12);
}

TEST(QuadrotorFeasibility, HorizontalYawRotationDoesNotChangeConstraints)
{
    const auto p=profile(ego_planner::FeasibilityMode::quadrotor);
    const Eigen::Vector3d v(2.2,-0.4,0.3),a(2.5,0.2,0.1),j(1.0,-0.7,0.4);
    const auto base=violations(ego_planner::evaluateDerivativeConstraints(v,a,j,p));
    constexpr double angle=0.79;
    Eigen::Matrix3d yaw;
    yaw<<std::cos(angle),-std::sin(angle),0,std::sin(angle),std::cos(angle),0,0,0,1;
    const auto rotated=violations(ego_planner::evaluateDerivativeConstraints(yaw*v,yaw*a,yaw*j,p));
    ASSERT_EQ(base.size(),rotated.size());
    for(size_t i=0;i<base.size();++i) EXPECT_NEAR(base[i],rotated[i],1e-12);
}

TEST(QuadrotorFeasibility, NEDStateConvertsOnceIntoGravityAlignedZUp)
{
    const auto limits=profile(ego_planner::FeasibilityMode::quadrotor);
    const Eigen::Matrix3d ned_to_zup=Eigen::Vector3d(1,1,-1).asDiagonal();
    // Same physical state represented in NED and after the single Z-up
    // conversion used by the production planner/bridge chain.
    const Eigen::Vector3d v_ned(0.4,-0.7,-1.35),a_ned(0.2,0.1,-0.2),j_ned(0.4,-0.2,0.7);
    const Eigen::Vector3d v_zup=ned_to_zup*v_ned;
    const Eigen::Vector3d a_zup=ned_to_zup*a_ned;
    const Eigen::Vector3d j_zup=ned_to_zup*j_ned;
    const auto out=ego_planner::evaluateDerivativeConstraints(v_zup,a_zup,j_zup,limits);
    EXPECT_NEAR(out.climb_speed,-v_ned.z(),1e-12);
    EXPECT_NEAR(out.descent_speed,v_ned.z(),1e-12);
    EXPECT_NEAR(out.thrust_acceleration,std::sqrt(a_ned.x()*a_ned.x()+a_ned.y()*a_ned.y()+
        (limits.gravity-a_ned.z())*(limits.gravity-a_ned.z())),1e-12);
    EXPECT_NEAR(out.jerk,j_ned.norm(),1e-12);
}

TEST(QuadrotorFeasibility, UniformCubicFitPreservesAllSixEndpointConditions)
{
    const Eigen::Vector3d p0(0.1,-0.2,0.5), p1(1.0,0.7,1.1);
    const Eigen::Vector3d v0(0.12,-0.05,0.03), v1(-0.08,0.04,0.0);
    const Eigen::Vector3d a0(0.02,0.01,-0.03), a1(0.0,-0.02,0.01);
    std::vector<Eigen::Vector3d> points;
    for(int i=0;i<=8;++i) {
        const double u=static_cast<double>(i)/8.0;
        points.push_back(p0+(p1-p0)*(u*u*u*(10.0+u*(-15.0+6.0*u))));
    }
    Eigen::MatrixXd controls;
    ASSERT_TRUE(ego_planner::UniformBspline::parameterizeToBspline(0.2,points,
        {v0,v1,a0,a1},controls));
    ego_planner::UniformBspline spline(controls,3,0.2);
    auto velocity=spline.getDerivative();
    auto acceleration=velocity.getDerivative();
    EXPECT_LT((spline.evaluateDeBoorT(0.0)-p0).norm(),1e-9);
    EXPECT_LT((spline.evaluateDeBoorT(spline.getTimeSum())-p1).norm(),1e-9);
    EXPECT_LT((velocity.evaluateDeBoorT(0.0)-v0).norm(),1e-8);
    EXPECT_LT((velocity.evaluateDeBoorT(spline.getTimeSum())-v1).norm(),1e-8);
    EXPECT_LT((acceleration.evaluateDeBoorT(0.0)-a0).norm(),1e-7);
    EXPECT_LT((acceleration.evaluateDeBoorT(spline.getTimeSum())-a1).norm(),1e-7);
}

TEST(QuadrotorFeasibility, PureTimeDilationPreservesGeometryAndScalesDerivatives)
{
    Eigen::MatrixXd controls(3,10);
    for(int i=0;i<10;++i)
        controls.col(i)=Eigen::Vector3d(0.1*i,0.02*i*i,0.005*i*i*i);
    ego_planner::UniformBspline original(controls,3,0.1);
    ego_planner::UniformBspline stretched=original;
    const double duration=original.getTimeSum();
    ASSERT_TRUE(stretched.scaleTimeUniform(2.0));
    EXPECT_NEAR(stretched.getTimeSum(),2.0*duration,1e-12);
    for(int i=0;i<=20;++i){
        const double t=duration*static_cast<double>(i)/20.0;
        EXPECT_LT((original.evaluateDeBoorT(t)-stretched.evaluateDeBoorT(2.0*t)).norm(),1e-10);
    }
    auto original_v=original.getDerivative();
    auto stretched_v=stretched.getDerivative();
    auto original_a=original_v.getDerivative();
    auto stretched_a=stretched_v.getDerivative();
    auto original_j=original_a.getDerivative();
    auto stretched_j=stretched_a.getDerivative();
    for(int i=0;i<=20;++i){
        const double t=duration*static_cast<double>(i)/20.0;
        EXPECT_LT((original_v.evaluateDeBoorT(t)-2.0*stretched_v.evaluateDeBoorT(2.0*t)).norm(),1e-9);
        EXPECT_LT((original_a.evaluateDeBoorT(t)-4.0*stretched_a.evaluateDeBoorT(2.0*t)).norm(),1e-8);
        EXPECT_LT((original_j.evaluateDeBoorT(t)-8.0*stretched_j.evaluateDeBoorT(2.0*t)).norm(),1e-7);
    }
}

TEST(QuadrotorFeasibility, LegacyAndQuadrotorValidatorsInspectNonuniformKnotDerivatives)
{
    Eigen::MatrixXd controls(3,8);
    controls << 0.0,0.03,0.14,0.35,0.64,0.88,0.97,1.0,
                0.0,0.02,0.08,0.18,0.31,0.42,0.48,0.5,
                0.5,0.5,0.53,0.59,0.68,0.76,0.8,0.8;
    ego_planner::UniformBspline spline(controls,3,0.1);
    auto knots=spline.getKnot();
    for(Eigen::Index i=4;i<knots.size()-4;++i) knots(i)+=0.015*static_cast<double>(i-3);
    spline.setKnot(knots);
    auto velocity=spline.getDerivative();
    auto acceleration=velocity.getDerivative();
    auto jerk=acceleration.getDerivative();
    const auto p=profile(ego_planner::FeasibilityMode::quadrotor);
    const auto report=ego_planner::validateDerivativeControlPoints(
        velocity.getControlPoint(),acceleration.getControlPoint(),jerk.getControlPoint(),p);
    EXPECT_TRUE(report.valid);
    EXPECT_TRUE(std::isfinite(report.required_time_scale));
    EXPECT_TRUE(std::isfinite(report.max_speed));
}

TEST(QuadrotorFeasibility, RejectsInvalidConfigurationsAndInputs)
{
    auto p=profile(ego_planner::FeasibilityMode::quadrotor);
    p.thrust_reserve=20.0;
    EXPECT_FALSE(ego_planner::validateFeasibilityLimits(p).valid);
    p=profile(ego_planner::FeasibilityMode::quadrotor);
    p.tilt_plan_rad=std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(ego_planner::validateFeasibilityLimits(p).valid);
    p=profile(ego_planner::FeasibilityMode::quadrotor);
    Eigen::MatrixXd zero=Eigen::MatrixXd::Zero(3,8);
    const auto invalid_dt=ego_planner::evaluateDerivativePenalty(zero,0.0,p);
    EXPECT_FALSE(invalid_dt.valid);
    zero(0,2)=std::numeric_limits<double>::quiet_NaN();
    const auto invalid_q=ego_planner::evaluateDerivativePenalty(zero,0.1,p);
    EXPECT_FALSE(invalid_q.valid);
    const auto finite=ego_planner::evaluateDerivativeConstraints(Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),p);
    for(const auto& c:finite.values) EXPECT_TRUE(c.gradient.allFinite());
}

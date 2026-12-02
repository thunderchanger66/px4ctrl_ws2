#include <ego_planner/terminal_motion.h>
#include <gtest/gtest.h>
#include <traj_utils/polynomial_traj.h>
#include <ego_planner/swept_volume.h>
#include <ego_planner/trajectory_boundary.h>

TEST(TrajectoryBoundary, NonuniformCubicBridgePreservesContinuation)
{
    Eigen::MatrixXd points = Eigen::MatrixXd::Random(3, 10);
    ego_planner::UniformBspline candidate(points, 3, 0.4);
    auto knots = candidate.getKnot();
    knots(6) += 0.05;
    candidate.setKnot(knots);
    const ego_planner::KinematicState start{{0.1, 0.2, 0.5}, {-0.1, 0.0, 0.1}, {0.0, 0.2, 0.1}};
    const double seam = knots(6) - knots(3);
    auto bridge = ego_planner::withContinuousStart(candidate, start);
    ASSERT_TRUE(bridge);
    EXPECT_TRUE(ego_planner::matchesBoundary(ego_planner::splineBoundary(*bridge, 0.0), start));
    for (double t : {seam, seam + 0.05, candidate.getTimeSum()})
        EXPECT_TRUE(ego_planner::matchesBoundary(ego_planner::splineBoundary(*bridge, t),
                                                ego_planner::splineBoundary(candidate, t)));
}

TEST(TrajectoryBoundary, BrakingFitDoesNotInventInitialVelocityOrStopInPlace)
{
    const ego_planner::KinematicState state{{2.0, 0.0, 1.0}, {-0.8, 0.2, 0.1}, {0.0, -0.1, 0.0}};
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    const double t = 1.6;
    const Eigen::Vector3d end = ego_planner::brakingEndpoint(state, t);
    EXPECT_LT(end.x(), state.p.x());
    auto polynomial = PolynomialTraj::one_segment_traj_gen(state.p, state.v, state.a, end, zero, zero, t);
    std::vector<Eigen::Vector3d> samples;
    for (int i = 0; i <= 16; ++i) samples.emplace_back(polynomial.evaluate(t * i / 16.0));
    Eigen::MatrixXd points;
    ASSERT_TRUE(ego_planner::UniformBspline::parameterizeToBspline(t / 16.0, samples,
                {state.v, zero, state.a, zero}, points));
    ego_planner::UniformBspline candidate(points, 3, t / 16.0);
    EXPECT_TRUE(ego_planner::matchesBoundary(ego_planner::splineBoundary(candidate, 0.0), state));
    EXPECT_TRUE(ego_planner::matchesBoundary(ego_planner::splineBoundary(candidate, t), {end, zero, zero}));
}

TEST(SweptVolume, ThinStripAndExhaustionCannotBeCalledFree)
{
    const auto line = [](double t) { return Eigen::Vector3d(t, 0.0, 0.5); };
    const auto no_strip = [](const auto& lo, const auto& hi) { return hi.x() < 0.053 || lo.x() > 0.054; };
    int budget = 100;
    const auto end = ego_planner::certifiedPrefix(0, 0.1, {1, 0, 0}, line, no_strip, budget);
    EXPECT_GE(end, 0.052);
    EXPECT_LT(end, 0.054);
    budget = 0;
    EXPECT_EQ(ego_planner::certifiedPrefix(0, 0.1, {1, 0, 0}, line, no_strip, budget), 0.0);
    budget = 100;
    EXPECT_EQ(ego_planner::certifiedPrefix(0, 0.05, {1, 0, 0}, line, no_strip, budget), 0.05);
}

TEST(TerminalMotion, SlowThreeDimensionalCorrectionAndExactBoundary)
{
    const auto limits = ego_planner::terminalLimits(ego_planner::FeasibilityLimits{});
    const ego_planner::KinematicState start{{4.0, -4.0, 0.50}, {0.037, -0.02, 0.01}, {0, 0, 0}};
    const Eigen::Vector3d goal{4.16, -3.93, 0.57};
    const auto free = [](auto&) { return true; };
    auto result = ego_planner::fitTerminalCorrection(start, goal, limits, 8.0, free);
    ASSERT_TRUE(result);
    auto v = result->getDerivative();
    auto a = v.getDerivative();
    EXPECT_LE(v.getControlPoint().colwise().norm().maxCoeff(), 0.20001);
    EXPECT_LE(a.getControlPoint().colwise().norm().maxCoeff(), 0.25001);
    EXPECT_LE(a.getDerivative().getControlPoint().colwise().norm().maxCoeff(), 0.65001);
    EXPECT_TRUE(ego_planner::matchesBoundary(ego_planner::splineBoundary(*result, 0.0), start));
    EXPECT_TRUE(ego_planner::matchesBoundary(ego_planner::splineBoundary(*result, result->getTimeSum()),
        {goal, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}));
    EXPECT_FALSE(ego_planner::fitTerminalCorrection(start, goal, limits, 8.0, [](auto&) { return false; }));
    EXPECT_FALSE(ego_planner::fitTerminalCorrection(start, goal, limits, 1.0, free));
}

TEST(TrajectoryBoundary, RetimeKeepsMovingBoundaryAndInteriorPolygon)
{
    using namespace ego_planner;
    const Eigen::MatrixXd controls = Eigen::MatrixXd::Random(3, 10);
    UniformBspline original(controls, 3, 0.4);
    const auto start = splineBoundary(original, 0.0);
    const auto end = splineBoundary(original, original.getTimeSum());
    auto candidate = retimeUniformCubic(controls, 0.58, start, end);
    ASSERT_NEAR(candidate.getTimeSum(), original.getTimeSum() * 1.45, 1e-12);
    EXPECT_TRUE(matchesBoundary(splineBoundary(candidate, 0.0), start));
    EXPECT_TRUE(matchesBoundary(splineBoundary(candidate, candidate.getTimeSum()), end));
    EXPECT_TRUE(candidate.getControlPoint().middleCols(3, 4).isApprox(controls.middleCols(3, 4), 1e-12));
}

TEST(TerminalMotion, SlowTailPreservesIncomingStateAndStationaryGoal)
{
    using namespace ego_planner;
    Eigen::MatrixXd points = Eigen::MatrixXd::Zero(3, 15);
    for (int i = 0; i <= 12; ++i) points(0, i) = 0.23 * i;
    points.row(0).tail<2>().setConstant(points(0, 12));
    UniformBspline original(points, 3, 0.40);
    auto slowed = softenTerminalApproach(original, 2.0);
    ASSERT_TRUE(slowed);
    EXPECT_GT(slowed->getTimeSum(), original.getTimeSum());
    EXPECT_TRUE(matchesBoundary(splineBoundary(*slowed, 0), splineBoundary(original, 0)));
    EXPECT_TRUE(matchesBoundary(splineBoundary(*slowed, slowed->getTimeSum()),
                                splineBoundary(original, original.getTimeSum())));
    EXPECT_TRUE(matchesBoundary(splineBoundary(*slowed, 0.4), splineBoundary(original, 0.4)));
    const auto before = splineBoundary(original, original.getTimeSum() - 0.20);
    const auto after = splineBoundary(*slowed, slowed->getTimeSum() - 0.20);
    EXPECT_LT(after.v.norm(), before.v.norm());
    points(0, 14) += 0.2;
    UniformBspline rolling(points, 3, 0.40);
    EXPECT_FALSE(softenTerminalApproach(rolling, 2.0));
}

#include <gtest/gtest.h>
#include "ego_planner/replan_prediction.h"
using ego_planner::KinematicState;
TEST(ReplanPrediction, ConstantVelocity) {
  auto p=ego_planner::predictState({{1,2,3},{2,-1,0.5},{0,0,0}},1000000000,1050000000,1200000000,0.2,0.5,false);
  ASSERT_TRUE(p); EXPECT_NEAR(p->p.x(),1.4,1e-12); EXPECT_NEAR(p->p.y(),1.8,1e-12); EXPECT_NEAR(p->p.z(),3.1,1e-12);
}
TEST(ReplanPrediction, ConstantAcceleration) {
  auto p=ego_planner::predictState({{0,0,0},{1,0,0},{2,0,0}},1000000000,1000000000,1200000000,0.2,0.5,true);
  ASSERT_TRUE(p); EXPECT_NEAR(p->p.x(),0.24,1e-12); EXPECT_NEAR(p->v.x(),1.4,1e-12); EXPECT_NEAR(p->a.x(),2,1e-12);
}
TEST(ReplanPrediction, RejectStaleFutureBadClockAndNonFinite) {
  EXPECT_FALSE(ego_planner::predictState({},1000000000,1400000000,1500000000,0.2,0.5,false));
  EXPECT_FALSE(ego_planner::predictState({},1000000000,1100000000,900000000,0.2,0.5,false));
  EXPECT_FALSE(ego_planner::predictState({},1000000000,1100000000,1800000000,0.2,0.5,false));
  KinematicState bad; bad.v.x()=NAN;
  EXPECT_FALSE(ego_planner::predictState(bad,1000000000,1100000000,1200000000,0.2,0.5,false));
}
TEST(ReplanPrediction, BoundedAccelerationEstimator) {
  auto a=ego_planner::estimateAcceleration({0.1,0,0},{0,0,0},{0,0,0},0.1,2);
  ASSERT_TRUE(a); EXPECT_GT(a->x(),0); EXPECT_LT(a->x(),1.0);
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  EXPECT_FALSE(ego_planner::estimateAcceleration(zero,zero,zero,0,2));
  EXPECT_FALSE(ego_planner::estimateAcceleration({100,0,0},zero,zero,0.1,2));
}

TEST(ReplanPrediction, ContinueCertifiedOldPathAfterRejectedCandidate)
{
  using ego_planner::canContinueActiveTrajectoryAfterSwitchFailure;
  EXPECT_TRUE(canContinueActiveTrajectoryAfterSwitchFailure(4.22, 1.0, 0.25, false, true, true, true));
  EXPECT_FALSE(canContinueActiveTrajectoryAfterSwitchFailure(1.24, 1.0, 0.25, false, true, true, true));
  EXPECT_FALSE(canContinueActiveTrajectoryAfterSwitchFailure(4.22, 1.0, 0.25, false, true, false, true));
  EXPECT_FALSE(canContinueActiveTrajectoryAfterSwitchFailure(4.22, 1.0, 0.25, false, true, true, false));
  EXPECT_FALSE(canContinueActiveTrajectoryAfterSwitchFailure(4.22, 1.0, 0.25, true, true, true, true));
}

TEST(ReplanPrediction, FinishCertifiedStopEvenWhenTooLateToRetryInFlight)
{
  using ego_planner::canFinishActiveTrajectoryAfterSwitchFailure;
  const KinematicState stop{{3.701, -1.303, 0.457}, {0, 0, 0}, {0, 0, 0}};
  EXPECT_TRUE(canFinishActiveTrajectoryAfterSwitchFailure(6.458, 7.450, 7.450, stop, false, true, true, true));
  EXPECT_TRUE(canFinishActiveTrajectoryAfterSwitchFailure(7.600, 7.450, 7.450, stop, false, true, true, true));
  EXPECT_FALSE(canFinishActiveTrajectoryAfterSwitchFailure(6.458, 7.450, 7.449, stop, false, true, true, true));
  EXPECT_FALSE(canFinishActiveTrajectoryAfterSwitchFailure(6.458, 7.450, 7.450, stop, true, true, true, true));
  EXPECT_FALSE(canFinishActiveTrajectoryAfterSwitchFailure(6.458, 7.450, 7.450, stop, false, false, true, true));
  EXPECT_FALSE(canFinishActiveTrajectoryAfterSwitchFailure(6.458, 7.450, 7.450, stop, false, true, false, true));
  EXPECT_FALSE(canFinishActiveTrajectoryAfterSwitchFailure(6.458, 7.450, 7.450, stop, false, true, true, false));
  auto moving = stop;
  moving.v.x() = 0.2;
  EXPECT_FALSE(canFinishActiveTrajectoryAfterSwitchFailure(6.458, 7.450, 7.450, moving, false, true, true, true));
  moving.v.setZero();
  moving.a.y() = 0.2;
  EXPECT_FALSE(canFinishActiveTrajectoryAfterSwitchFailure(6.458, 7.450, 7.450, moving, false, true, true, true));
}

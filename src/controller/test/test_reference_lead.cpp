#include "controller/cross_track_damping.hpp"
#include <gtest/gtest.h>
#include "controller/reference_lead.hpp"

TEST(HorizontalReferenceLead, CoherentSamplesAreBoundedAndGapClearsHistory)
{
  controller::HorizontalReferenceLead lead;
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  Eigen::Vector3d a = Eigen::Vector3d::Zero();
  constexpr double dt = 0.01;
  const Eigen::Vector3d j(3.0, -2.0, 0.4);
  for (int i = 0; i < 40; ++i) {
    const Eigen::Vector3d next_a = a + j * dt;
    const Eigen::Vector3d next_v = v + 0.5 * (a + next_a) * dt;
    const Eigen::Vector3d next_p = p + 0.5 * (v + next_v) * dt;
    lead.update(next_p - p, next_v - v, 0.5*(v + next_v), 0.5*(a + next_a), next_a - a, dt);
    p = next_p; v = next_v; a = next_a;
  }
  EXPECT_NEAR(lead.correction().norm(), 0.28, 1e-9);
  EXPECT_GT(lead.correction().dot(j.head<2>()), 0.0);
  lead.update(p, v, v, a, j * dt, 0.08);
  EXPECT_TRUE(lead.correction().isZero());
}

TEST(HorizontalReferenceLead, NoKickFromNewTrajectoryOrLimitStep)
{
  controller::HorizontalReferenceLead lead;
  const auto zero = Eigen::Vector3d::Zero();
  lead.update({0.30, 0, 0}, zero, zero, zero, {0.02, 0, 0}, 0.01);
  EXPECT_TRUE(lead.correction().isZero());
  lead.update(zero, zero, zero, zero, {0.08, 0, 0}, 0.01);
  lead.update(zero, zero, zero, zero, {0.03, 0, 0}, 0.01, 2.0);
  EXPECT_TRUE(lead.correction().isZero());
}

TEST(CrossTrackDamping, OnlyLateralAndFadesForTurnsAndHover)
{
  using controller::crossTrackDamping;
  const Eigen::Vector2d straight{1.0, 0.0}, zero{0.0, 0.0};
  const Eigen::Vector2d position_error{5.0, -0.1}, velocity_error{5.0, -0.2};
  const auto correction = crossTrackDamping(straight, {0.3, 0.0}, position_error, velocity_error);
  EXPECT_NEAR(correction.x(), 0.0, 1e-12);
  EXPECT_NEAR(correction.y(), -0.15, 1e-12);
  EXPECT_DOUBLE_EQ(crossTrackDamping(straight, {0.0, 0.2}, position_error, velocity_error).norm(), 0.0);
  EXPECT_DOUBLE_EQ(crossTrackDamping(zero, zero, position_error, velocity_error).norm(), 0.0);
  EXPECT_LE(crossTrackDamping(straight, zero, {0.0, 5.0}, velocity_error).norm(), 0.25);
}

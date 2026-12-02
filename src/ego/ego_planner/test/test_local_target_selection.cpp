#include <gtest/gtest.h>
#include <ego_planner/local_target_selection.h>

using ego_planner::LocalTargetSample;
using ego_planner::selectSafeLocalTarget;

TEST(LocalTargetSelection, SkipsOccupiedSamplesAndStopsBeforeObstacle)
{
    std::vector<LocalTargetSample> samples;
    for (int i = 0; i <= 100; ++i)
    {
        const double x = 10.0 - 0.1 * i;
        samples.push_back({{x, 0.0, 0.5}, {-1.0, 0.0, 0.0}, 0.1 * i});
    }
    const auto selected = selectSafeLocalTarget(samples, {10.0, 0.0, 0.5}, 7.5, 0.5,
        [](const Eigen::Vector3d& p) { return p.x() <= 2.8 && p.x() >= 1.5; });
    ASSERT_TRUE(selected);
    EXPECT_NEAR(selected->sample.position.x(), 2.9, 1e-9);
    EXPECT_TRUE(selected->stop_before_obstacle);
    EXPECT_DOUBLE_EQ(selected->sample.velocity.norm(), 0.0);
}

TEST(LocalTargetSelection, RoutesToFreeSampleBeyondOccupiedBandAtRest)
{
    std::vector<LocalTargetSample> samples{
        {{4.0, 0.0, 0.5}, {-1.0, 0.0, 0.0}, 0.0},
        {{3.0, 0.0, 0.5}, {-1.0, 0.0, 0.0}, 1.0},
        {{2.0, 0.0, 0.5}, {-1.0, 0.0, 0.0}, 2.0},
        {{1.0, 0.0, 0.5}, {-1.0, 0.0, 0.0}, 3.0},
        {{0.0, 0.0, 0.5}, {0.0, 0.0, 0.0}, 4.0},
    };
    const auto selected = selectSafeLocalTarget(samples, {4.0, 0.0, 0.5}, 4.5, 0.5,
        [](const Eigen::Vector3d& p) { return p.x() < 2.5 && p.x() > 0.5; });
    ASSERT_TRUE(selected);
    EXPECT_DOUBLE_EQ(selected->sample.position.x(), 0.0);
    EXPECT_TRUE(selected->stop_before_obstacle);
    EXPECT_DOUBLE_EQ(selected->sample.velocity.norm(), 0.0);
}

TEST(LocalTargetSelection, RejectsInvalidOrAllOccupiedSamples)
{
    const std::vector<LocalTargetSample> occupied{{{1.0, 0.0, 0.5}, Eigen::Vector3d::Zero(), 0.0}};
    EXPECT_FALSE(selectSafeLocalTarget(occupied, {0.0, 0.0, 0.5}, 2.0, 0.2,
        [](const Eigen::Vector3d&) { return true; }));
    EXPECT_FALSE(selectSafeLocalTarget(occupied, {NAN, 0.0, 0.5}, 2.0, 0.2,
        [](const Eigen::Vector3d&) { return false; }));
}

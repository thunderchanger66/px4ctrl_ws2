#include <chrono>
#include <thread>
#include <gtest/gtest.h>
#include <path_searching/dyn_a_star.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>

TEST(Phase2Map, SparseRetentionAndCoarseAStarEdge)
{
    rclcpp::Context::SharedPtr context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context).parameter_overrides({
        {"grid_map/frame_id", "test"},
        {"grid_map/resolution", 0.1}, {"grid_map/map_size_x", 6.0},
        {"grid_map/map_size_y", 6.0}, {"grid_map/map_size_z", 3.0},
        {"grid_map/ground_height", 0.0}, {"grid_map/local_update_range_x", 2.5},
        {"grid_map/local_update_range_y", 2.5}, {"grid_map/local_update_range_z", 1.5},
        {"grid_map/obstacles_inflation", 0.0}});
    const auto node = std::make_shared<rclcpp::Node>("phase2_map_test", options);
    auto map = std::make_shared<GridMap>();
    map->initMap(node);
    rclcpp::ExecutorOptions exec_options;
    exec_options.context = context;
    rclcpp::executors::SingleThreadedExecutor executor(exec_options);
    executor.add_node(node);
    auto odom = node->create_publisher<nav_msgs::msg::Odometry>("grid_map/odom", 10);
    auto cloud = node->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/cloud", 10);
    auto static_map = node->create_publisher<sensor_msgs::msg::PointCloud2>(
        "grid_map/static_cloud", rclcpp::QoS(1).transient_local());
    auto spin_until = [&](auto done) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!done() && std::chrono::steady_clock::now() < deadline) {
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return done();
    };
    ASSERT_TRUE(spin_until([&] { return odom->get_subscription_count() && cloud->get_subscription_count() && static_map->get_subscription_count(); }));
    nav_msgs::msg::Odometry state;
    state.header.frame_id = "test";
    state.header.stamp = node->now();
    state.pose.pose.position.z = 0.7;
    odom->publish(state);
    ASSERT_TRUE(spin_until([&] { return map->odomValid(); }));
    auto make_cloud = [&](float x, float y) {
        sensor_msgs::msg::PointCloud2 msg;
        msg.header.frame_id = "test";
        msg.header.stamp = node->now();
        sensor_msgs::PointCloud2Modifier modifier(msg);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(1);
        *sensor_msgs::PointCloud2Iterator<float>(msg, "x") = x;
        *sensor_msgs::PointCloud2Iterator<float>(msg, "y") = y;
        *sensor_msgs::PointCloud2Iterator<float>(msg, "z") = 0.75;
        return msg;
    };
    cloud->publish(make_cloud(0.15, 0.05));
    ASSERT_TRUE(spin_until([&] { return map->generation() == 1; }));
    auto sparse = make_cloud(1.0, 1.0);
    cloud->publish(sparse);
    ASSERT_TRUE(spin_until([&] { return map->generation() == 2; }));
    EXPECT_NE(map->getInflateOccupancy({0.15, 0.05, 0.75}), 0);
    EXPECT_FALSE(map->inflatedBoxFree({0.04, 0.05, 0.75}, {0.45, 0.05, 0.75}, true));
    AStar search;
    search.initGridMap(map, Eigen::Vector3i(17, 17, 9));
    ASSERT_TRUE(search.AstarSearch(0.5, {0.05, 0.05, 0.75}, {0.55, 0.05, 0.75}));
    EXPECT_GT(search.getPath().size(), 2u);

    // A new cloud alone cannot refresh the map against a stale window origin.
    std::this_thread::sleep_for(std::chrono::milliseconds(520));
    static_map->publish(make_cloud(-1.2, -1.2));
    cloud->publish(make_cloud(1.2, 1.2));
    EXPECT_FALSE(spin_until([&] { return map->generation() > 2; }));
    EXPECT_GT(map->cloudAgeSeconds(), 0.5);
    state.header.stamp = node->now();
    odom->publish(state);
    cloud->publish(make_cloud(1.3, 1.3));
    ASSERT_TRUE(spin_until([&] { return map->generation() == 3; }));
    EXPECT_NE(map->getInflateOccupancy({-1.2f, -1.2f, 0.75}), 0);
}


TEST(Phase2Map, InflationUsesConfiguredMetricRadius)
{
    rclcpp::Context::SharedPtr context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context).parameter_overrides({
        {"grid_map/frame_id", "test"}, {"grid_map/resolution", 0.1},
        {"grid_map/map_size_x", 6.0}, {"grid_map/map_size_y", 6.0},
        {"grid_map/map_size_z", 3.0}, {"grid_map/ground_height", 0.0},
        {"grid_map/local_update_range_x", 2.5}, {"grid_map/local_update_range_y", 2.5},
        {"grid_map/local_update_range_z", 1.5}, {"grid_map/obstacles_inflation", 0.45}});
    const auto node = std::make_shared<rclcpp::Node>("phase2_inflation_test", options);
    auto map = std::make_shared<GridMap>();
    map->initMap(node);
    rclcpp::ExecutorOptions exec_options;
    exec_options.context = context;
    rclcpp::executors::SingleThreadedExecutor executor(exec_options);
    executor.add_node(node);
    auto odom = node->create_publisher<nav_msgs::msg::Odometry>("grid_map/odom", 10);
    auto cloud = node->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/cloud", 10);
    ASSERT_TRUE([&] {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!odom->get_subscription_count() || !cloud->get_subscription_count()) {
            executor.spin_some();
            if (std::chrono::steady_clock::now() > deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return true;
    }());
    nav_msgs::msg::Odometry state;
    state.header.frame_id = "test";
    state.header.stamp = node->now();
    state.pose.pose.position.z = 0.75;
    odom->publish(state);
    const auto wait_for_odom = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!map->odomValid() && std::chrono::steady_clock::now() < wait_for_odom) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_TRUE(map->odomValid());
    sensor_msgs::msg::PointCloud2 obstacle;
    obstacle.header.frame_id = "test";
    obstacle.header.stamp = node->now();
    sensor_msgs::PointCloud2Modifier modifier(obstacle);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(1);
    *sensor_msgs::PointCloud2Iterator<float>(obstacle, "x") = 0.05f;
    *sensor_msgs::PointCloud2Iterator<float>(obstacle, "y") = 0.05f;
    *sensor_msgs::PointCloud2Iterator<float>(obstacle, "z") = 0.75f;
    cloud->publish(obstacle);
    const auto wait_for_map = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (map->generation() == 0 && std::chrono::steady_clock::now() < wait_for_map) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_EQ(map->generation(), 1u);
    EXPECT_NE(map->getInflateOccupancy({0.45, 0.05, 0.75}), 0);
    EXPECT_EQ(map->getInflateOccupancy({0.45, 0.45, 0.75}), 0);
}

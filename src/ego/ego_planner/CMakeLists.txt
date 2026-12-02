cmake_minimum_required(VERSION 3.8)
project(ego_planner)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake REQUIRED)
set(dependencies
        rclcpp
        geometry_msgs
        nav_msgs
        sensor_msgs
        std_msgs
        visualization_msgs
        quadrotor_msgs
        plan_env
        path_searching
        traj_utils
        bspline_opt
)
foreach (Dependency IN ITEMS ${dependencies})
    find_package(${Dependency} REQUIRED)
endforeach ()

include_directories(
        include
        SYSTEM
        ${EIGEN3_INCLUDE_DIR}
        ${PCL_INCLUDE_DIRS}
)

add_executable(ego_planner_node
        src/ego_planner_node.cpp
        src/ego_replan_fsm.cpp
        src/planner_manager.cpp
)
target_include_directories(ego_planner_node PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
ament_target_dependencies(
        ego_planner_node
        ${dependencies}
)

add_executable(traj_server src/traj_server.cpp)
target_include_directories(traj_server PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
ament_target_dependencies(traj_server
        ${dependencies})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_replan_prediction test/test_replan_prediction.cpp)
    target_include_directories(test_replan_prediction PRIVATE include ${EIGEN3_INCLUDE_DIR})
    ament_add_gtest(test_local_target_selection test/test_local_target_selection.cpp)
    target_include_directories(test_local_target_selection PRIVATE include ${EIGEN3_INCLUDE_DIR})
    ament_add_gtest(test_trajectory_boundary test/test_trajectory_boundary.cpp)
    ament_target_dependencies(test_trajectory_boundary bspline_opt traj_utils)
    ament_add_gtest(test_phase2_map test/test_phase2_map.cpp TIMEOUT 15)
    ament_target_dependencies(test_phase2_map path_searching plan_env sensor_msgs nav_msgs rclcpp)
endif()

install(
        TARGETS ego_planner_node traj_server
        DESTINATION lib/${PROJECT_NAME}
)

install(
        DIRECTORY launch
        DESTINATION share/${PROJECT_NAME}/
)

ament_package()

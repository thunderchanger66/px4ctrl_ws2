import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time", default="false")
    feasibility_profile = LaunchConfiguration("feasibility_profile")
    planning_frame = LaunchConfiguration("planning_frame", default="world")
    wait_for_stable_px4 = LaunchConfiguration('wait_for_stable_px4', default='false')
    # LaunchConfigurations
    map_size_x = LaunchConfiguration('map_size_x_', default=80.0)
    map_size_y = LaunchConfiguration('map_size_y_', default=80.0)
    map_size_z = LaunchConfiguration('map_size_z_', default=10.5)
    
    odometry_topic = LaunchConfiguration('odometry_topic', default='odom')
    cloud_topic = LaunchConfiguration('cloud_topic', default='cloud')
    max_vel = LaunchConfiguration('max_vel', default=2.0)
    max_acc = LaunchConfiguration('max_acc', default=3.0)
    max_jerk = LaunchConfiguration('max_jerk', default=4.0)
    lambda_smooth = LaunchConfiguration('lambda_smooth', default=2.0)
    planning_horizon = LaunchConfiguration('planning_horizon', default=7.5)
    obstacle_inflation = LaunchConfiguration('obstacle_inflation', default=0.45)
    collision_clearance = LaunchConfiguration('collision_clearance', default=0.65)
    min_flight_height = LaunchConfiguration('min_flight_height', default=0.25)
    goal_tolerance = LaunchConfiguration('goal_tolerance', default=0.20)
    goal_stability_enabled = LaunchConfiguration('goal_stability_enabled', default='false')
    goal_stable_duration_sec = LaunchConfiguration('goal_stable_duration_sec', default='0.40')
    p2 = {name: LaunchConfiguration(name) for name in (
        'replan/prediction_enabled', 'replan/prediction_model', 'replan/switch_lead_sec',
        'replan/max_switch_lateness_sec', 'replan/max_state_age_sec',
        'replan/max_prediction_sec', 'replan/max_map_age_sec',
        'replan/max_switch_position_error', 'replan/max_switch_velocity_error')}
    p2_defaults = {
        'replan/prediction_enabled': 'false', 'replan/prediction_model': 'cv',
        'replan/switch_lead_sec': '0.20', 'replan/max_switch_lateness_sec': '0.04',
        'replan/max_state_age_sec': '0.30', 'replan/max_prediction_sec': '0.45',
        'replan/max_map_age_sec': '0.50', 'replan/max_switch_position_error': '0.20',
        'replan/max_switch_velocity_error': '0.40'}
    
    point_num = LaunchConfiguration('point_num', default=1)
    point0_x = LaunchConfiguration('point0_x', default=0.0)
    point0_y = LaunchConfiguration('point0_y', default=0.0)
    point0_z = LaunchConfiguration('point0_z', default=0.0)
    point1_x = LaunchConfiguration('point1_x', default=10.0)
    point1_y = LaunchConfiguration('point1_y', default=10.0)
    point1_z = LaunchConfiguration('point1_z', default=0.0)
    point2_x = LaunchConfiguration('point2_x', default=20.0)
    point2_y = LaunchConfiguration('point2_y', default=20.0)
    point2_z = LaunchConfiguration('point2_z', default=1.0)
    point3_x = LaunchConfiguration('point3_x', default=-10.0)
    point3_y = LaunchConfiguration('point3_y', default=-10.0)
    point3_z = LaunchConfiguration('point3_z', default=1.0)
    point4_x = LaunchConfiguration('point4_x', default=30.0)
    point4_y = LaunchConfiguration('point4_y', default=30.0)
    point4_z = LaunchConfiguration('point4_z', default=1.0)

    flight_type = LaunchConfiguration('flight_type', default=2)
    use_distinctive_trajs = LaunchConfiguration('use_distinctive_trajs', default=True)
    
    drone_id = LaunchConfiguration('drone_id', default=0)

    # DeclareLaunchArguments
    map_size_x_arg = DeclareLaunchArgument('map_size_x_', default_value=map_size_x, description='Map size along X')
    map_size_y_arg = DeclareLaunchArgument('map_size_y_', default_value=map_size_y, description='Map size along Y')
    map_size_z_arg = DeclareLaunchArgument('map_size_z_', default_value=map_size_z, description='Map size along Z')
    odometry_topic_arg = DeclareLaunchArgument('odometry_topic', default_value=odometry_topic, description='Odometry topic')
    cloud_topic_arg = DeclareLaunchArgument('cloud_topic', default_value=cloud_topic, description='Point cloud topic')
    max_vel_arg = DeclareLaunchArgument('max_vel', default_value=max_vel, description='Maximum velocity')
    max_acc_arg = DeclareLaunchArgument('max_acc', default_value=max_acc, description='Maximum acceleration')
    max_jerk_arg = DeclareLaunchArgument('max_jerk', default_value=max_jerk, description='Maximum jerk')
    lambda_smooth_arg = DeclareLaunchArgument(
        'lambda_smooth', default_value=lambda_smooth, description='B-spline jerk smoothness weight')
    planning_horizon_arg = DeclareLaunchArgument('planning_horizon', default_value=planning_horizon, description='Planning horizon')
    obstacle_inflation_arg = DeclareLaunchArgument(
        'obstacle_inflation', default_value=obstacle_inflation,
        description='Inflated obstacle radius in metres')
    collision_clearance_arg = DeclareLaunchArgument(
        'collision_clearance', default_value=collision_clearance,
        description='Optimizer collision clearance in metres')
    min_flight_height_arg = DeclareLaunchArgument(
        'min_flight_height', default_value=min_flight_height,
        description='Minimum planning-frame flight height above FAST-LIO origin')
    goal_tolerance_arg = DeclareLaunchArgument(
        'goal_tolerance', default_value=goal_tolerance,
        description='Position tolerance for completing an EGO goal')
    
    point_num_arg = DeclareLaunchArgument('point_num', default_value=point_num, description='Number of waypoints')
    point0_x_arg = DeclareLaunchArgument('point0_x', default_value=point0_x, description='Waypoint 0 X coordinate')
    point0_y_arg = DeclareLaunchArgument('point0_y', default_value=point0_y, description='Waypoint 0 Y coordinate')
    point0_z_arg = DeclareLaunchArgument('point0_z', default_value=point0_z, description='Waypoint 0 Z coordinate')
    point1_x_arg = DeclareLaunchArgument('point1_x', default_value=point1_x, description='Waypoint 1 X coordinate')
    point1_y_arg = DeclareLaunchArgument('point1_y', default_value=point1_y, description='Waypoint 1 Y coordinate')
    point1_z_arg = DeclareLaunchArgument('point1_z', default_value=point1_z, description='Waypoint 1 Z coordinate')
    point2_x_arg = DeclareLaunchArgument('point2_x', default_value=point2_x, description='Waypoint 2 X coordinate')
    point2_y_arg = DeclareLaunchArgument('point2_y', default_value=point2_y, description='Waypoint 2 Y coordinate')
    point2_z_arg = DeclareLaunchArgument('point2_z', default_value=point2_z, description='Waypoint 2 Z coordinate')
    point3_x_arg = DeclareLaunchArgument('point3_x', default_value=point3_x, description='Waypoint 3 X coordinate')
    point3_y_arg = DeclareLaunchArgument('point3_y', default_value=point3_y, description='Waypoint 3 Y coordinate')
    point3_z_arg = DeclareLaunchArgument('point3_z', default_value=point3_z, description='Waypoint 3 Z coordinate')
    point4_x_arg = DeclareLaunchArgument('point4_x', default_value=point4_x, description='Waypoint 4 X coordinate')
    point4_y_arg = DeclareLaunchArgument('point4_y', default_value=point4_y, description='Waypoint 4 Y coordinate')
    point4_z_arg = DeclareLaunchArgument('point4_z', default_value=point4_z, description='Waypoint 4 Z coordinate')
    
    flight_type_arg = DeclareLaunchArgument('flight_type', default_value=flight_type, description='flight_type')
    use_distinctive_trajs_arg = DeclareLaunchArgument('use_distinctive_trajs', default_value=use_distinctive_trajs, description='Use distinctive trajectories')
    drone_id_arg = DeclareLaunchArgument('drone_id', default_value=drone_id, description='Drone ID')

    # Ego Planner Node
    ego_planner_node = Node(
        package='ego_planner',
        executable='ego_planner_node',
        name=['drone_', drone_id, '_ego_planner_node'],
        output='screen',
        remappings=[
            # ('odom_world', ['drone_', drone_id, '_', odometry_topic]),
            ('odom_world', [odometry_topic]),
            ('planning/bspline', ['drone_', drone_id, '_planning/bspline']),
            ('planning/switch', ['drone_', drone_id, '_planning/switch']),
            ('planning/switch_status', ['drone_', drone_id, '_planning/switch_status']),
            ('planning/data_display', ['drone_', drone_id, '_planning/data_display']),
            ('planning/broadcast_bspline_from_planner', '/broadcast_bspline'),
            ('planning/broadcast_bspline_to_planner', '/broadcast_bspline'),
            
            ('goal_point', ['drone_', drone_id, '_plan_vis/goal_point']),
            ('global_list', ['drone_', drone_id, '_plan_vis/global_list']),
            ('init_list', ['drone_', drone_id, '_plan_vis/init_list']),
            ('optimal_list', ['drone_', drone_id, '_plan_vis/optimal_list']),
            ('a_star_list', ['drone_', drone_id, '_plan_vis/a_star_list']),
            
            ('grid_map/odom', [odometry_topic]),
            ('grid_map/cloud', [cloud_topic]),
            ('grid_map/occupancy_inflate', ['drone_', drone_id, '_grid/grid_map/occupancy_inflate'])
        ],
        parameters=[
            {"use_sim_time": use_sim_time},
            {"planning_frame": planning_frame},
            feasibility_profile,
            {'fsm/wait_for_stable_px4': wait_for_stable_px4},
            {'fsm/flight_type': flight_type},
            *[{key: value} for key, value in p2.items()],
            {'fsm/thresh_replan_time': 1.0},
            {'fsm/thresh_no_replan_meter': 1.0},
            {'fsm/goal_tolerance_m': goal_tolerance},
            {'fsm/goal_speed_tolerance_mps': 0.20},
            {'fsm/goal_stability_enabled': goal_stability_enabled},
            {'fsm/goal_stable_duration_sec': goal_stable_duration_sec},
            {'fsm/replan_retry_interval': 0.25},
            {'fsm/planning_horizon': planning_horizon},
            {'fsm/planning_horizen_time': 3.0},
            {'fsm/emergency_time': 1.0},
            {'fsm/realworld_experiment': False},
            {'fsm/fail_safe': True},
            
            {'fsm/waypoint_num': point_num},
            {'fsm/waypoint0_x': point0_x},
            {'fsm/waypoint0_y': point0_y},
            {'fsm/waypoint0_z': point0_z},
            {'fsm/waypoint1_x': point1_x},
            {'fsm/waypoint1_y': point1_y},
            {'fsm/waypoint1_z': point1_z},
            {'fsm/waypoint2_x': point2_x},
            {'fsm/waypoint2_y': point2_y},
            {'fsm/waypoint2_z': point2_z},
            {'fsm/waypoint3_x': point3_x},
            {'fsm/waypoint3_y': point3_y},
            {'fsm/waypoint3_z': point3_z},
            {'fsm/waypoint4_x': point4_x},
            {'fsm/waypoint4_y': point4_y},
            {'fsm/waypoint4_z': point4_z},
            
            {'grid_map/resolution': 0.1},
            {'grid_map/map_size_x': map_size_x},
            {'grid_map/map_size_y': map_size_y},
            {'grid_map/map_size_z': map_size_z},
            {'grid_map/local_update_range_x': 10.0},
            {'grid_map/local_update_range_y': 10.0},
            {'grid_map/local_update_range_z': 3.0},
            # 0.45 m covers the X500 footprint, LiDAR/map quantization, and
            # residual PX4 tracking error at the reduced simulation speed.
            {'grid_map/obstacles_inflation': obstacle_inflation},
            # Keep the LiDAR hit map stable across sparse world-cloud scans.
            {'grid_map/cloud_voxel_retention_sec': 4.0},
            {'grid_map/local_map_margin': 10},
            # Leave enough vertical margin for FAST-LIO/PX4 ground and reset
            # offsets while the controller enforces the airborne flight floor.
            {'grid_map/ground_height': -0.15},
            {'grid_map/min_flight_height': min_flight_height},
            # local fusion
            {'grid_map/p_hit': 0.65},
            {'grid_map/p_miss': 0.35},
            {'grid_map/p_min': 0.12},
            {'grid_map/p_max': 0.90},
            {'grid_map/p_occ': 0.80},
            
            {'grid_map/virtual_ceil_height': 9.9},
            {'grid_map/visualization_truncate_height': 9.9},
            {'grid_map/show_occ_time': False},
            {'grid_map/frame_id': planning_frame},
            # planner manager
            {'manager/max_vel': max_vel},
            {'manager/max_acc': max_acc},
            {'manager/max_jerk': max_jerk},
            {'manager/control_points_distance': 0.4},
            {'manager/feasibility_tolerance': 0.05},
            {'manager/planning_horizon': planning_horizon},
            {'manager/use_distinctive_trajs': use_distinctive_trajs},
            {'manager/drone_id': drone_id},
            # Trajectory optimization parameters
            {'optimization/lambda_smooth': lambda_smooth},
            {'optimization/lambda_collision': 1.0},
            {'optimization/lambda_feasibility': 0.1},
            {'optimization/lambda_fitness': 1.0},
            {'optimization/dist0': collision_clearance},
            {'optimization/swarm_clearance': collision_clearance},

            # B-Spline parameters
            {'bspline/limit_vel': max_vel},
            {'bspline/limit_acc': max_acc},
            {'bspline/limit_ratio': 1.1},

        ]
    )

    # Create LaunchDescription
    ld = LaunchDescription()

    # Add LaunchArguments
    ld.add_action(map_size_x_arg)
    ld.add_action(map_size_y_arg)
    ld.add_action(map_size_z_arg)
    ld.add_action(odometry_topic_arg)
    ld.add_action(cloud_topic_arg)
    ld.add_action(max_vel_arg)
    ld.add_action(max_acc_arg)
    ld.add_action(max_jerk_arg)
    ld.add_action(lambda_smooth_arg)
    ld.add_action(planning_horizon_arg)
    ld.add_action(obstacle_inflation_arg)
    ld.add_action(collision_clearance_arg)
    ld.add_action(min_flight_height_arg)
    ld.add_action(goal_tolerance_arg)
    
    ld.add_action(point_num_arg)
    ld.add_action(point0_x_arg)
    ld.add_action(point0_y_arg)
    ld.add_action(point0_z_arg)
    ld.add_action(point1_x_arg)
    ld.add_action(point1_y_arg)
    ld.add_action(point1_z_arg)
    ld.add_action(point2_x_arg)
    ld.add_action(point2_y_arg)
    ld.add_action(point2_z_arg)
    ld.add_action(point3_x_arg)
    ld.add_action(point3_y_arg)
    ld.add_action(point3_z_arg)
    ld.add_action(point4_x_arg)
    ld.add_action(point4_y_arg)
    ld.add_action(point4_z_arg)
    
    ld.add_action(flight_type_arg)
    ld.add_action(use_distinctive_trajs_arg)
    ld.add_action(drone_id_arg)


    # Add Node
    ld.add_action(DeclareLaunchArgument("use_sim_time", default_value="false"))
    ld.add_action(DeclareLaunchArgument(
        "feasibility_profile",
        default_value=os.path.join(get_package_share_directory('ego_planner'), 'config', 'legacy_norm.yaml'),
        description="Feasibility profile YAML: legacy_norm or quadrotor_sitl"))
    ld.add_action(DeclareLaunchArgument("planning_frame", default_value="world"))
    ld.add_action(DeclareLaunchArgument(
        'wait_for_stable_px4', default_value=wait_for_stable_px4,
        description='Queue manual EGO goals until px4ctrl reports stable tracking'))
    for name, default in p2_defaults.items():
        ld.add_action(DeclareLaunchArgument(name, default_value=default))
    ld.add_action(DeclareLaunchArgument('goal_stability_enabled', default_value='false'))
    ld.add_action(DeclareLaunchArgument('goal_stable_duration_sec', default_value='0.40'))
    ld.add_action(ego_planner_node)

    return ld

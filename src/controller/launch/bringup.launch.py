"""Start the calibrated MID-360 X500 SITL navigation stack."""
from pathlib import Path
import math

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def read_params(file, name):
    with file.open(encoding='utf-8') as source:
        return yaml.safe_load(source)[name]['ros__parameters']


def checked_envelope(ctrl, ego, adapter):
    keys = ('gravity_mps2', 'hover_thrust', 'min_thrust', 'max_thrust')
    g, hover, minimum, maximum = (float(ctrl[k]) for k in keys)
    reserve, vertical, tilt = (float(ego[f'feasibility/{k}']) for k in
                               ('thrust_reserve_mps2', 'vertical_force_min_mps2', 'tilt_plan_deg'))
    control_tilt, speed_guard, accel_guard, jerk_guard = (float(ctrl[k]) for k in
        ('max_tilt_deg', 'max_tracking_speed_mps', 'max_acceleration_mps2', 'max_horizontal_jerk_mps3'))
    v, a, j = (float(ego[f'manager/max_{k}']) for k in ('vel', 'acc', 'jerk'))
    a_ref, j_ref = (adapter[f'max_reference_{k}'] for k in ('acceleration_mps2', 'jerk_mps3'))
    if not all(map(math.isfinite, (g, hover, minimum, maximum, reserve, vertical, tilt,
                                   control_tilt, speed_guard, accel_guard, jerk_guard, v, a, j, a_ref, j_ref))):
        raise ValueError('Non-finite X500 flight capability')
    if not (g > 0 and 0 < minimum < hover < maximum <= 1 and 0 < tilt <= control_tilt < 90 and
            reserve >= 0 and g * minimum / hover <= vertical < g < g * maximum / hover - reserve and
            0 < v < speed_guard and 0 < a <= min(a_ref, accel_guard) and 0 < j <= min(j_ref, jerk_guard)):
        raise ValueError('EGO limits conflict with PX4Ctrl, the adapter, or the hover envelope')
    return {f'feasibility/{k}': float(ctrl[k]) for k in keys}


def generate_launch_description():
    config = Path(get_package_share_directory('controller')) / 'config'
    ego_share = Path(get_package_share_directory('ego_planner'))
    bridge_config = Path(get_package_share_directory('fastlio2_px4_odom_bridge')) / 'config'
    controller_file = config / 'px4ctrl_gra_mid360.yaml'
    planner_file = config / 'ego_mid360.yaml'
    ctrl = read_params(controller_file, 'px4ctrl')
    ego = read_params(planner_file, 'drone_0_ego_planner_node')
    shared_time = {'use_sim_time': True}
    adapter = {**shared_time, 'max_reference_acceleration_mps2': 1.8, 'max_reference_jerk_mps3': 5.0}
    envelope = checked_envelope(ctrl, ego, adapter)
    start_agent = LaunchConfiguration('start_agent')
    start_takeoff = LaunchConfiguration('start_takeoff')
    goal_topic = LaunchConfiguration('goal_topic')
    agent_port = LaunchConfiguration('agent_port')
    trajectory_topics = [(f'planning/{topic}', f'/drone_0_planning/{topic}')
                         for topic in ('bspline', 'switch', 'switch_status')]
    lio = '/fastlio2/lio_odom'
    return LaunchDescription([
        DeclareLaunchArgument('agent_port', default_value='8888'),
        DeclareLaunchArgument('start_agent', default_value='true'),
        DeclareLaunchArgument('start_takeoff', default_value='true'),
        DeclareLaunchArgument('goal_topic', default_value='/goal_pose'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        LogInfo(msg=f"MID-360 X500 SITL: fixed CV/C², v/a/j={ego['manager/max_vel']}/"
                    f"{ego['manager/max_acc']}/{ego['manager/max_jerk']}, envelope={envelope}"),
        ExecuteProcess(cmd=['MicroXRCEAgent', 'udp4', '-p', agent_port], name='micro_xrce_agent', output='screen',
                       condition=IfCondition(start_agent)),
        Node(package='ego_planner', executable='ego_planner_node', name='drone_0_ego_planner_node', output='screen',
             parameters=[str(planner_file), envelope], remappings=[*trajectory_topics,
                 ('/goal_pose', goal_topic), ('odom_world', lio), ('grid_map/odom', lio),
                 ('grid_map/cloud', '/fastlio2/world_cloud'),
                 ('grid_map/static_cloud', '/inspection/ego_static_cloud'),
                 ('grid_map/occupancy_inflate', '/drone_0_grid/grid_map/occupancy_inflate'),
                 *[(name, f'/drone_0_plan_vis/{name}') for name in
                   ('goal_point', 'global_list', 'init_list', 'a_star_list')]]),
        Node(package='ego_planner', executable='traj_server', name='drone_0_traj_server', output='screen',
             remappings=[*trajectory_topics, ('/position_cmd', '/drone_0_planning/pos_cmd'),
                         ('planning/active_path', '/drone_0_planning/active_path'),
                         ('planning/active_marker', '/drone_0_plan_vis/optimal_list'), ('odom_world', lio)],
             parameters=[{**shared_time, 'planning_frame': ego['planning_frame'],
                 'traj_server/time_forward': 1.0, 'traj_server/initial_yaw': 0.0,
                 'replan/max_switch_lateness_sec': ego['replan/max_switch_lateness_sec']}]),
        # The SITL MID-360 plugin aligns sensor output axes with base_link.
        # Keep the physical offset from the sensor origin to the chassis.
        Node(package='tf2_ros', executable='static_transform_publisher', name='mid360_body_to_base_link',
             arguments=['--z', '-0.08', '--frame-id', 'body', '--child-frame-id', 'base_link'],
             parameters=[shared_time]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='mid360_body_to_livox_frame',
             arguments=['--frame-id', 'body', '--child-frame-id', 'livox_frame'], parameters=[shared_time]),
        Node(package='fastlio2_px4_odom_bridge', executable='fastlio2_px4_odom_bridge_node',
             name='fastlio2_px4_odom_bridge', output='screen', parameters=[
                 str(bridge_config / 'fastlio2_px4_odom_bridge.yaml'), shared_time]),
        Node(package='controller', executable='ego_position_command_adapter', output='screen', parameters=[adapter]),
        Node(package='controller', executable='px4ctrl_node', name='px4ctrl', output='screen',
             parameters=[str(controller_file), {**shared_time,
                 'planner_jerk_limit_mps3': float(ego['manager/max_jerk'])}]),
        ExecuteProcess(cmd=['ros2', 'run', 'controller', 'takeoff', '--altitude', str(ctrl['auto_takeoff_altitude_m']),
                            '--wait-timeout', '45', '--use-sim-time', 'true', '--require-ev-fusion', '--notify-planner'],
                       name='controller_takeoff', output='screen', condition=IfCondition(start_takeoff)),
        Node(package='rviz2', executable='rviz2', output='screen', parameters=[shared_time],
             arguments=['--display-config', str(ego_share / 'launch' / 'single_drone.rviz')],
             condition=IfCondition(LaunchConfiguration('start_rviz'))),
    ])

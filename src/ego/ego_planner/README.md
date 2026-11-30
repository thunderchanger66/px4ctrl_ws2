# EGO Planner

`ego_planner` consumes odometry and the local occupancy map, plans a collision-aware B-spline, and publishes `quadrotor_msgs/PositionCommand` through `traj_server`.

## Current PX4Ctrl SITL path

`px4ctrl/bringup.launch.py` includes `single_uav_gazebo.launch.py`, which starts `ego_planner_node`, `traj_server`, and the MID-360 frame transforms. PX4/Gazebo and FAST-LIO/PGO remain separate processes.

The active interfaces are:

- Odometry: `/fastlio2/lio_odom`, frame `lidar`
- Obstacle cloud: `/fastlio2/world_cloud`, frame `lidar`
- Goal: `/goal_pose`, frame `lidar`
- Trajectory: `/drone_0_planning/bspline`
- Position command: `/drone_0_planning/pos_cmd`
- Inflated local map: `/drone_0_grid/grid_map/occupancy_inflate`

The PX4Ctrl bringup adapts position commands from `lidar` into PX4 local NED. EGO itself remains in the FAST-LIO local frame.

## Launches and optional capabilities

`advanced_param.launch.py` starts the planner node and exposes the map, dynamic limits, collision clearance, and optimizer parameters. `single_uav_gazebo.launch.py` supplies the current single-vehicle SITL defaults. `rviz.launch.py` loads `single_drone.rviz`.

The EGO message types retain swarm-trajectory interfaces, but this workspace is configured for a single UAV. Dynamic obstacles are represented by the live LiDAR occupancy map; the unused dynamic-object prediction node and its optimizer hook were removed because the hook was never enabled in the active planner. This build does not predict moving-object trajectories.


## EGO feasibility profile

The default launch profile is `config/legacy_norm.yaml`, which retains the
current spherical derivative limits. For simulation-only quadrotor-envelope
experiments, launch with
`ego_feasibility_profile:=<ego_planner share>/config/quadrotor_sitl.yaml`.
The optional profile uses the configured normalized PX4 thrust approximation,
a conservative 25 degree planning tilt, and the same controller/manager speed,
acceleration, and jerk limits. It does not alter PX4Ctrl or claim hardware
calibration. The numerical validation tolerance is separate from optimizer
feasibility tolerance and safety reserves.

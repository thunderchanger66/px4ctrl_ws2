# EGO Planner

`ego_planner` consumes odometry and the local occupancy map, plans a collision-aware B-spline, and publishes `quadrotor_msgs/PositionCommand` through `traj_server`.

## Current PX4Ctrl SITL path

`controller bringup.launch.py` starts `ego_planner_node`, `traj_server`, and the MID-360 frame transforms. PX4/Gazebo and FAST-LIO2 remain separate processes. PGO is optional for visualization.

The active interfaces are:

- Odometry: `/fastlio2/lio_odom`, frame `lidar`
- Obstacle cloud: `/fastlio2/world_cloud`, frame `lidar`
- Goal: `/goal_pose`, frame `lidar`
- Trajectory: `/drone_0_planning/bspline`
- Position command: `/drone_0_planning/pos_cmd`
- Inflated local map: `/drone_0_grid/grid_map/occupancy_inflate`

The PX4Ctrl bringup adapts position commands from `lidar` into PX4 local NED. EGO itself remains in the FAST-LIO local frame.

## Planning and safety

`controller/config/ego_mid360.yaml` is the single planner configuration. The fixed-lead CV predictor schedules C² handovers with separate checks against measured motion. A bounded corridor check verifies the current inflated map again before activation and monitors the endpoint even after arrival. The map is a rolling LiDAR occupancy estimate, not proof of visibility or a moving-object predictor.

The brake branch accepts a finite stop only after verifying feasibility and an extra tracking corridor. It monitors that corridor and measured stopping; missing data, loss of clearance, or failure to stop escalates through the existing PX4Ctrl fault handling. Its bounds are calibrated for the current SITL setup.

Ordinary goals use EGO Rebound planning even in clear space. There is no direct
cruise bypass. The separate terminal correction runs only after sustained low
speed (or as the checked fallback for a short goal EGO cannot fit). It preserves
the measured entry position and velocity and ends at zero velocity and
acceleration. Its upper bounds are 0.20 m/s, 0.25 m/s² and 0.65 m/s³, further
limited by the regular profile. The planner validates the complete spline in
the current inflated map. Automatic heading holds for splines whose entire
horizontal control polygon stays within 0.30 m of its first point.

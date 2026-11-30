#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 || $# -gt 2 ]]; then
  echo "Usage: $0 OUTPUT_DIRECTORY [ROS_DOMAIN_ID]" >&2
  exit 2
fi
out=$1
if [[ -e "$out" ]]; then
  echo "Output path already exists: $out" >&2
  exit 2
fi
if [[ $# -eq 2 ]]; then export ROS_DOMAIN_ID=$2; fi
mkdir -p "$(dirname "$out")"
ros2 bag record -o "$out" \
  /clock /goal_pose /inspection/ego_goal /inspection/global_route_status \
  /inspection/world_to_lidar /fastlio2/lio_odom /fastlio2/world_cloud /inspection/ego_cloud \
  /drone_0_planning/bspline /drone_0_planning/pos_cmd \
  /controller/desired_state /controller/reference_adapter_status \
  /controller/pd_mrac_state /px4ctrl/status /px4ctrl/debug \
  /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v4 \
  /fmu/out/vehicle_land_detected /fmu/in/vehicle_attitude_setpoint_v1 \
  /drone_0_grid/grid_map/occupancy_inflate /planning/emergency_stop

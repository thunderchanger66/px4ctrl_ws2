#!/usr/bin/env bash
set -eo pipefail
ws=${INSPECTION_WS:-/home/thunder/inspection_ws}
nav=${EGO_NAVIGATION_WS:-/home/thunder/ego_planner_navigation}
out=${1:?output directory}
mkdir -p "$out"
source /opt/ros/jazzy/setup.bash
source "$nav/install/setup.bash"
export ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=inspection_certified_86 ROS_LOG_DIR="$out/roslogs"
export EGO_NAVIGATION_WS="$nav" INSPECTION_GAZEBO_GUI=false INSPECTION_RVIZ=false INSPECTION_AUTO_TAKEOFF=true
setsid "$ws/start_sim.sh" > "$out/start.log" 2>&1 & launcher=$!
bag_pid=
cleanup() {
  kill -TERM -- "-$launcher" 2>/dev/null || true
  if [[ -n "$bag_pid" ]]; then
    kill -TERM -- "-$bag_pid" 2>/dev/null || true
    wait "$bag_pid" 2>/dev/null || true
  fi
  wait "$launcher" 2>/dev/null || true
}
trap cleanup EXIT
for _ in {1..115}; do
  kill -0 "$launcher" || exit 1
  if rg -q 'PX4Ctrl takeoff complete:' "$out/start.log"; then break; fi
  sleep 1
done
rg -q 'PX4Ctrl takeoff complete:' "$out/start.log" || exit 1
run_dir=$(rg '^日志目录:' "$out/start.log" | tail -1 | cut -d' ' -f2-)
[[ -d "$run_dir" ]] || exit 1
printf '%s\n' "$run_dir" > "$out/run_path.txt"
setsid ros2 bag record --include-unpublished-topics \
 --qos-profile-overrides-path "$nav/scripts/ego_sitl_bag_qos.yaml" -o "$out/rosbag" \
 /clock /goal_pose /inspection/ego_goal /inspection/global_route_status /inspection/world_to_lidar \
 /fastlio2/lio_odom /drone_0_planning/pos_cmd /controller/desired_state /px4ctrl/debug \
 /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v4 > "$out/rosbag.log" 2>&1 & bag_pid=$!
for _ in {1..40}; do
  if rg -q "Subscribed to topic '/fmu/out/vehicle_local_position_v1'" "$out/rosbag.log" &&
     rg -q "Subscribed to topic '/inspection/ego_goal'" "$out/rosbag.log"; then break; fi
  sleep .2
done
rg -q "Subscribed to topic '/inspection/ego_goal'" "$out/rosbag.log" || exit 1
ros2 run controller manual_goal 3.0 0.0 0.65 --auto-yaw --wait-timeout 15 \
 --require-subscriber-node inspection_world_global_route > "$out/goal.log" 2>&1
for _ in {1..35}; do
  kill -0 "$launcher" || exit 1
  if rg -q 'result=settled' "$run_dir/ego_planner.log" && rg -q '已到达所选终点' "$run_dir/global_route.log"; then
    sleep 4
    [[ $(rg -c '已发送途经点' "$run_dir/global_route.log") == 1 ]]
    cp "$run_dir/ego_planner.log" "$out/bringup.log"
    cp "$run_dir/global_route.log" "$out/global_route.log"
    exit 0
  fi
  sleep 1
done
exit 1

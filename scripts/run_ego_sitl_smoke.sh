#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
gra=${GRA_WORKSPACE:-/home/thunder/GRA_1}
source /opt/ros/jazzy/setup.bash
source "$gra"/ws_livox/install/local_setup.bash
source "$gra"/mid360_ws/install/local_setup.bash
source "$gra"/fastlio2_pgo_ws/install/local_setup.bash
source "$root"/install/local_setup.bash
export ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=ego_p1_isolated PX4_UXRCE_DDS_PORT=18981
# All stock trials share the same domain, Gazebo partition and XRCE socket.
# Serialize them across shells; do not terminate someone else's simulation.
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/gra-ego-sitl-${UID}.lock"
flock -n 9 || { echo 'Another isolated EGO trial is still running' >&2; exit 2; }
out=${1:-$(mktemp -d /tmp/ego_sitl.XXXXXX)}
printf 'Logs: %s\n' "$out"
mkdir -p "$out"
if [[ -e "$out/rosbag" ]]; then
    echo "Trial already exists: $out/rosbag" >&2
    exit 2
fi
pids=()
stop() {
    if ((${#pids[@]} == 0)); then return; fi
    for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || :; done
    for _ in {1..8}; do
        alive=0
        for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1; done
        ((alive == 0)) && break
        sleep 1
    done
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || :; done
    for _ in {1..5}; do
        alive=0
        for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1; done
        ((alive == 0)) && break
        sleep 1
    done
    for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || :; wait "$pid" 2>/dev/null || :; done
}
trap stop EXIT
setsid ros2 launch "$gra"/mid360_ws/src/mid360_gazebo_harmonic/launch/mid360_posix_sitl.launch.py gui:=false use_nvidia_gpu:=false > "$out/sitl.log" 2>&1 & pids+=("$!")
setsid ros2 launch fastlio2 lio_launch.py rviz:=false > "$out/lio.log" 2>&1 & pids+=("$!")
setsid ros2 launch controller bringup.launch.py agent_port:=18981 > "$out/bringup.log" 2>&1 & pids+=("$!")
for i in {1..75}; do
    if rg -q 'EGO may now plan and execute' "$out/bringup.log"; then break; fi
    if rg -q 'process has died|FATAL|invalid EGO' "$out/bringup.log"; then break; fi
    sleep 1
done

if ! rg -q 'EGO may now plan and execute' "$out/bringup.log"; then
    echo "Failed to reach stable hover: $out/bringup.log" >&2
    exit 1
fi
if [[ "${EGO_DUMP_PARAMS:-false}" == true ]]; then
    dump_pids=()
    for node in drone_0_ego_planner_node drone_0_traj_server px4ctrl ego_position_command_adapter; do
        timeout 8 ros2 param dump --no-daemon --spin-time 1 --timeout 4 "/$node" \
            > "$out/$node.yaml" 2> "$out/$node.params.stderr" & dump_pids+=("$!")
    done
    for pid in "${dump_pids[@]}"; do wait "$pid" || true; done
fi
test_event=${EGO_TEST_EVENT:-none}
extra_topics=(/fmu/in/vehicle_visual_odometry)
if [[ "${EGO_RECORD_TRUTH:-false}" == true ]]; then
    setsid python3 "$root/scripts/record_gazebo_base_pose.py" > "$out/truth.log" 2>&1 & pids+=("$!")
    extra_topics+=(/diagnostics/gazebo_base_pose)
fi
if [[ "${EGO_RECORD_RVIZ:-false}" == true ]]; then
    extra_topics+=(/fastlio2/lio_path /drone_0_grid/grid_map/occupancy_inflate
                /drone_0_plan_vis/goal_point /drone_0_plan_vis/optimal_list /drone_0_planning/active_path)
fi
# Obstacle injection waits for both the planner and the bag recorder. Keep
# recording its input even when the optional RViz topics are disabled.
if [[ "$test_event" == obstacle || "$test_event" == brake_blocked || "$test_event" == switch_reject ]]; then
    extra_topics+=(/fastlio2/world_cloud)
fi
# Capture raw references, PX4 feedback and controller saturation for
# time-aligned post-run metrics. Bags are kept with the trial logs.
setsid ros2 bag record --include-unpublished-topics \
    --qos-profile-overrides-path "$root/scripts/ego_sitl_bag_qos.yaml" -o "$out/rosbag" --topics \
    /clock /goal_pose \
    /fastlio2/lio_odom \
    /drone_0_planning/bspline /drone_0_planning/pos_cmd \
    /drone_0_planning/switch /drone_0_planning/switch_status /planning/emergency_stop /planning/brake_failure \
    "${extra_topics[@]}" \
    /controller/desired_state /controller/reference_adapter_status \
    /controller/pd_mrac_state /px4ctrl/status /px4ctrl/debug \
    /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v4 \
    /fmu/out/vehicle_land_detected > "$out/rosbag.log" 2>&1 & pids+=("$!")
for _ in {1..40}; do
    kill -0 "${pids[-1]}" 2>/dev/null || { echo "Recorder failed: $out/rosbag.log" >&2; exit 1; }
    if rg -q "Subscribed to topic '/goal_pose'" "$out/rosbag.log" &&
       rg -q "Subscribed to topic '/fmu/out/vehicle_local_position_v1'" "$out/rosbag.log"; then
        break
    fi
    sleep 0.2
done
if ! rg -q "Subscribed to topic '/goal_pose'" "$out/rosbag.log" ||
   ! rg -q "Subscribed to topic '/fmu/out/vehicle_local_position_v1'" "$out/rosbag.log"; then
    echo "Required recording subscriptions weren't discovered: $out/rosbag.log" >&2
    exit 1
fi
if [[ "$test_event" == obstacle ]]; then
    EGO_TEST_CLOUD_TOPIC=/fastlio2/world_cloud \
        EGO_TEST_OBSTACLE_CENTER=${EGO_TEST_OBSTACLE_CENTER:-4.0,0.0,0.5} \
        setsid timeout 22 python3 "$root/scripts/inject_sitl_obstacle.py" --reference-delay-sec "${EGO_TEST_OBSTACLE_DELAY_SEC:-0.8}" \
        > "$out/obstacle.log" 2>&1 & obstacle_pid=$!
    pids+=("$obstacle_pid")
    for _ in {1..50}; do
        if rg -q 'Ready for first reference' "$out/obstacle.log"; then break; fi
        sleep 0.1
    done
    rg -q 'Ready for first reference' "$out/obstacle.log" || exit 1
fi
if [[ "$test_event" == switch_reject ]]; then
    setsid timeout 45 python3 "$root/scripts/inject_switch_candidate_obstacle.py" \
        > "$out/switch_obstacle.log" 2>&1 & switch_obstacle_pid=$!
    pids+=("$switch_obstacle_pid")
fi
sleep 1
goal_x=${EGO_TEST_GOAL_X:-4.0}
goal_y=${EGO_TEST_GOAL_Y:--4.0}
goal_z=${EGO_TEST_GOAL_Z:-0.5}
timeout 10 ros2 topic pub --once -w 2 /goal_pose geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: lidar}, pose: {position: {x: $goal_x, y: $goal_y, z: $goal_z}, orientation: {w: 1.0}}}" \
    > "$out/goal.log" 2>&1
if [[ "$test_event" == reject_goal ]]; then
    sleep "${EGO_TEST_OBSERVE_SEC:-4}"
    stop
    pids=()
    exit 0
fi
for _ in {1..80}; do
    if rg -q 'EGO_TRAJECTORY_ACCEPTED' "$out/bringup.log"; then break; fi
    sleep 0.25
done
if ! rg -q 'EGO_TRAJECTORY_ACCEPTED' "$out/bringup.log"; then
    echo "No executable trajectory: $out/bringup.log" >&2
    exit 1
fi
case "$test_event" in
    none) ;;
    obstacle) wait "$obstacle_pid" ;;
    switch_reject)
        next_x=${EGO_TEST_NEXT_GOAL_X:-10.0}
        next_y=${EGO_TEST_NEXT_GOAL_Y:-0.02}
        next_z=${EGO_TEST_NEXT_GOAL_Z:-0.5}
        timeout 10 ros2 topic pub --once -w 2 /goal_pose geometry_msgs/msg/PoseStamped \
            "{header: {frame_id: lidar}, pose: {position: {x: $next_x, y: $next_y, z: $next_z}, orientation: {w: 1.0}}}" \
            > "$out/goal_update.log" 2>&1
        wait "$switch_obstacle_pid" ;;
    lio_loss)
        sleep "${EGO_TEST_EMERGENCY_DELAY_SEC:-4}"
        kill -INT -- "-${pids[1]}" ;;
    brake|brake_blocked)
        sleep "${EGO_TEST_EMERGENCY_DELAY_SEC:-3}"
        timeout 8 ros2 topic pub --once -w 2 /planning/emergency_stop std_msgs/msg/Empty '{}' > "$out/emergency.log" 2>&1
        if [[ "$test_event" == brake_blocked ]]; then
            for _ in {1..15}; do
                if rg -q 'EGO_BRAKE id=' "$out/bringup.log"; then break; fi
                sleep 0.05
            done
            rg -q 'EGO_BRAKE id=' "$out/bringup.log"
            EGO_TEST_CLOUD_TOPIC=/fastlio2/world_cloud \
            EGO_TEST_OBSTACLE_CENTER=${EGO_TEST_OBSTACLE_CENTER:-2.5,0.0,0.5} \
            timeout 12 python3 "$root/scripts/inject_sitl_obstacle.py" > "$out/obstacle.log" 2>&1
        fi ;;
    *) echo 'Unknown test event' >&2; exit 2 ;;
esac
sleep "${EGO_TEST_OBSERVE_SEC:-22}"
stop
pids=()

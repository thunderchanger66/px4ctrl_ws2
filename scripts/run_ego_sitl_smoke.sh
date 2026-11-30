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
prediction=${EGO_PREDICTION_ENABLED:-false}
base=${1:-$(mktemp -d /tmp/ego_enhancement_sitl.XXXXXX)}
printf "Logs: %s\n" "$base"
mkdir -p "$base"
modes=(legacy_norm quadrotor_sitl)
if [[ -n "${EGO_TEST_PROFILE_MODE:-}" ]]; then
    case "$EGO_TEST_PROFILE_MODE" in
        legacy_norm|quadrotor_sitl) modes=("$EGO_TEST_PROFILE_MODE") ;;
        *) echo "Unknown EGO_TEST_PROFILE_MODE: $EGO_TEST_PROFILE_MODE" >&2; exit 2 ;;
    esac
elif [[ "$prediction" == "true" ]]; then
    modes=(quadrotor_sitl)
fi
for mode in "${modes[@]}"; do
    out="$base/$mode"; mkdir -p "$out"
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
    setsid ros2 launch controller bringup.launch.py start_rviz:=false agent_port:=18981 ego_feasibility_profile:="$root"/src/ego/ego_planner/config/"$mode".yaml replan_prediction_enabled:="$prediction" ego_goal_stability_enabled:="${EGO_GOAL_STABILITY_ENABLED:-false}" > "$out/bringup.log" 2>&1 & pids+=("$!")
    for i in {1..75}; do
        if rg -q 'EGO may now plan and execute' "$out/bringup.log"; then break; fi
        if rg -q 'process has died|FATAL|invalid EGO' "$out/bringup.log"; then break; fi
        sleep 1
    done

    if rg -q 'Find.*render|process has died|Traceback|Caught exception' "$out/sitl.log" && ! rg -q 'Running lockstep|simulation server' "$out/sitl.log"; then stop; pids=(); continue; fi
    if ! rg -q 'EGO may now plan and execute' "$out/bringup.log"; then stop; pids=(); continue; fi
    # Capture raw references, PX4 feedback and controller saturation for
    # time-aligned post-run metrics. Bags are kept with the trial logs.
    setsid ros2 bag record -o "$out/rosbag" \
        /clock /goal_pose /inspection/ego_goal /inspection/global_route_status \
        /fastlio2/lio_odom /fastlio2/world_cloud /inspection/ego_cloud \
        /drone_0_planning/bspline /drone_0_planning/pos_cmd \
        /controller/desired_state /controller/reference_adapter_status \
        /controller/pd_mrac_state /px4ctrl/status /px4ctrl/debug \
        /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v4 \
        /fmu/out/vehicle_land_detected > "$out/rosbag.log" 2>&1 & pids+=("$!")
    sleep 2
    goal_x=${EGO_TEST_GOAL_X:-4.0}
    goal_y=${EGO_TEST_GOAL_Y:--4.0}
    goal_z=${EGO_TEST_GOAL_Z:-0.5}
    timeout 10 ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
        "{header: {frame_id: lidar}, pose: {position: {x: $goal_x, y: $goal_y, z: $goal_z}, orientation: {w: 1.0}}}" \
        > "$out/goal.log" 2>&1 || :
    if [[ "$prediction" == "true" ]]; then
        for i in {1..60}; do
            if rg -q 'EGO_PLAN_EVENT .*result=accepted' "$out/bringup.log"; then break; fi
            sleep 1
        done
        if [[ "${EGO_P2_TRIGGER:-obstacle}" == "goal_update" ]]; then
            next_x=${EGO_TEST_NEXT_GOAL_X:-2.0}
            next_y=${EGO_TEST_NEXT_GOAL_Y:--0.5}
            next_z=${EGO_TEST_NEXT_GOAL_Z:-0.5}
            timeout 10 ros2 topic pub --once /inspection/ego_goal geometry_msgs/msg/PoseStamped \
                "{header: {frame_id: lidar}, pose: {position: {x: $next_x, y: $next_y, z: $next_z}, orientation: {w: 1.0}}}" \
                > "$out/goal_update.log" 2>&1 || :
        else
            # Add a temporary obstacle while the first spline is active. The
            # injector is separate so production callbacks never block.
            EGO_TEST_CLOUD_TOPIC=${EGO_TEST_CLOUD_TOPIC:-/inspection/ego_cloud} \
            EGO_TEST_OBSTACLE_CENTER=${EGO_TEST_OBSTACLE_CENTER:-2.0,-2.0,0.5} \
            timeout 8 python3 "$root/scripts/inject_sitl_obstacle.py" > "$out/obstacle.log" 2>&1 || :
        fi
        for i in {1..60}; do
            if rg -q 'P2_SWITCH_ACTIVE|P2_DEADLINE_MISS_KEEP_ACTIVE|P2_REJECTED_KEEP_ACTIVE|P2_DUE_VALIDATION_FAILED|P2_NO_CANDIDATE_KEEP_ACTIVE' "$out/bringup.log"; then break; fi
            sleep 1
        done
    else
        accepted=false
        for i in {1..60}; do
            if rg -q 'EGO_PLAN_EVENT .*result=accepted|EGO_TRAJECTORY_ACCEPTED' "$out/bringup.log"; then accepted=true; break; fi
            sleep 1
        done
        if [[ "$accepted" == "true" ]]; then sleep "${EGO_TEST_OBSERVE_SEC:-8}"; fi
    fi
    stop
    pids=()
done

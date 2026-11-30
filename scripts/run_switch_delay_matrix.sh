#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/jazzy/setup.bash
source "$root/install/local_setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-84} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
out=${1:-$root/test/experiments/2026-11-30_ego_codex/delay_matrix}
mkdir -p "$out"
for delay in 0 20 50 100 200; do
  log="$out/${delay}ms.log"
  setsid ros2 run ego_planner traj_server --ros-args -p replan/switch_protocol_enabled:=true -p planning_frame:=test > "$out/${delay}ms_server.log" 2>&1 & pid=$!
  sleep 1
  if python3 "$root/scripts/test_traj_switch_protocol.py" --delay-ms "$delay" > "$log" 2>&1; then
    echo "PASS delay_ms=$delay"
  else
    echo "FAIL delay_ms=$delay"
  fi
  kill -INT -- "-$pid" 2>/dev/null || true
  for _ in {1..5}; do
    kill -0 "$pid" 2>/dev/null || break
    sleep 1
  done
  kill -TERM -- "-$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
  sleep 1
done

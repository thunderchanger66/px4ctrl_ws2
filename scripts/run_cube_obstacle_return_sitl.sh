#!/usr/bin/env bash
set -eo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
GRA=${GRA_WORKSPACE:-/home/thunder/GRA_1}
OUT=${EGO_CUBE_TEST_OUT:-$(mktemp -d /tmp/ego_cube_obstacle_sitl.XXXXXX)}
mkdir -p "$OUT"
printf 'Results: %s\n' "$OUT"
source /opt/ros/jazzy/setup.bash
source "$GRA/ws_livox/install/local_setup.bash"
source "$GRA/mid360_ws/install/local_setup.bash"
source "$GRA/fastlio2_pgo_ws/install/local_setup.bash"
source "$ROOT/install/local_setup.bash"
export ROS_DOMAIN_ID=82 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=ego_cube_return_20261202 PX4_UXRCE_DDS_PORT=18983
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/gra-ego-sitl-${UID}.lock"
flock -n 9 || { echo 'Another isolated EGO test is running' >&2; exit 2; }
pids=()
stop() {
  for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  for _ in {1..10}; do
    alive=0
    for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1 || true; done
    ((alive == 0)) && break
    sleep 1
  done
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for _ in {1..5}; do
    alive=0
    for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1 || true; done
    ((alive == 0)) && break
    sleep 1
  done
  for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; done
}
trap stop EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
ready=false
for attempt in 1 2; do
  setsid ros2 launch "$GRA/mid360_ws/src/mid360_gazebo_harmonic/launch/mid360_posix_sitl.launch.py" gui:=false use_nvidia_gpu:=false >"$OUT/sitl.log" 2>&1 & pids+=("$!")
  setsid ros2 launch pgo pgo_launch.py rviz:=false >"$OUT/pgo_lio.log" 2>&1 & pids+=("$!")
  setsid ros2 launch controller bringup.launch.py start_rviz:=false agent_port:=18983 >"$OUT/bringup.log" 2>&1 & pids+=("$!")
  for _ in {1..75}; do
    if rg -q 'process has died|FATAL|invalid EGO' "$OUT"/{bringup,sitl,pgo_lio}.log; then break; fi
    if rg -q 'EGO may now plan and execute' "$OUT/bringup.log"; then ready=true; break; fi
    sleep 1
  done
  if [[ "$ready" == true ]]; then break; fi
  stop
  pids=()
  # Retry only a confirmed Gazebo startup crash, before any goal was sent.
  if [[ "$attempt" == 1 ]] && rg -q 'gz-.*process has died.*exit code -11' "$OUT/sitl.log"; then
    mkdir -p "$OUT/startup_attempt_1"
    mv "$OUT"/{bringup,sitl,pgo_lio}.log "$OUT/startup_attempt_1/"
    continue
  fi
  echo "BRINGUP_FAILED: $OUT" >&2
  exit 10
done
if [[ ${EGO_TERMINAL_TEST:-false} == true ]]; then
  python3 "$ROOT/scripts/measure_terminal_sitl.py" | tee "$OUT/terminal_metrics.jsonl"
  if rg -q 'EGO_GOAL_FAILED|BRAKE_FAILED|EGO_SAFE_HOLD' "$OUT/bringup.log"; then exit 12; fi
  exit 0
fi
: >"$OUT/use_sim_time.txt"
for node in /fastlio2/lio_node /pgo/pgo_node /fastlio2_px4_odom_bridge /drone_0_ego_planner_node /drone_0_traj_server /px4ctrl; do
  printf '%s ' "$node" >>"$OUT/use_sim_time.txt"
  timeout 8 ros2 param get --no-daemon --spin-time 1 --timeout 4 "$node" use_sim_time | tee -a "$OUT/use_sim_time.txt" | rg -q 'Boolean value is: True' || exit 11
done
publish_goal() {
  timeout 10 ros2 run controller manual_goal "$1" "$2" "$3" --auto-yaw --wait-timeout 30
}
wait_for_goal() {
  local x=$1 y=$2 z=$3 label=$4
  python3 - "$x" "$y" "$z" "$label" <<'PY'
import math,sys,time
import rclpy
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
x,y,z=map(float,sys.argv[1:4]); label=sys.argv[4]
rclpy.init(); n=rclpy.create_node('cube_test_wait_'+label,parameter_overrides=[Parameter('use_sim_time',value=True)])
last=[None]
def cb(m):
 p=m.pose.pose.position; v=m.twist.twist.linear
 last[0]=(p.x,p.y,p.z,math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z))
sub=n.create_subscription(Odometry,'/fastlio2/lio_odom',cb,10)
start=time.monotonic(); stable=None
while time.monotonic()-start<100:
 rclpy.spin_once(n,timeout_sec=.1)
 if last[0]:
  px,py,pz,speed=last[0]; error=math.dist((px,py,pz),(x,y,z))
  if error<0.25 and speed<0.18:
   stable=stable or time.monotonic()
   if time.monotonic()-stable>=1.5:
    print(f'{label}_REACHED p=({px:.3f},{py:.3f},{pz:.3f}) error_m={error:.3f} speed_mps={speed:.3f} elapsed_sec={time.monotonic()-start:.1f}'); break
  else: stable=None
else:
 print(f'{label}_TIMEOUT last={last[0]}'); n.destroy_node(); rclpy.shutdown(); sys.exit(2)
n.destroy_node(); rclpy.shutdown()
PY
}
sleep 2
publish_goal 10.0 0.0 0.5 >"$OUT/goal_outbound.log" 2>&1
wait_for_goal 10.0 0.0 0.5 outbound >"$OUT/outbound_result.txt" 2>&1
# Gazebo world ENU spawn for the aircraft is (0,7,0) in the factory scene.
# The cube's collision and visual geometry share the same world pose.
box="<sdf version='1.10'><model name='ego_return_test_cube'><static>true</static><pose>5 7 0.5 0 0 0</pose><link name='box'><collision name='collision'><geometry><box><size>1 1 1</size></box></geometry></collision><visual name='visual'><geometry><box><size>1 1 1</size></box></geometry></visual></link></model></sdf>"
python3 "$ROOT/scripts/verify_sitl_cube.py" --baseline >"$OUT/cube_baseline.txt" 2>&1
timeout 10 gz service -s /world/empty/create --reqtype gz.msgs.EntityFactory \
  --reptype gz.msgs.Boolean --timeout 5000 --req "sdf: \"$box\"" >"$OUT/gazebo_create.txt" 2>&1
rg -q 'data: true' "$OUT/gazebo_create.txt"
python3 "$ROOT/scripts/verify_sitl_cube.py" >"$OUT/cube_injection.txt" 2>&1
sleep 1
publish_goal 0.0 0.0 0.5 >"$OUT/goal_return.log" 2>&1
wait_for_goal 0.0 0.0 0.5 return >"$OUT/return_result.txt" 2>&1
python3 "$ROOT/scripts/audit_sim_clock.py" --duration 8 >"$OUT/clock_audit.json" 2>&1
rg -n 'Local target stops|EGO_PLAN_EVENT .*result=accepted|P2_SWITCH_ACTIVE|EGO_GOAL_FAILED|EGO_SAFE_HOLD|BRAKE_FAILED' "$OUT/bringup.log" >"$OUT/planning_result.txt" || true
if rg -q 'EGO_GOAL_FAILED|BRAKE_FAILED|EGO_SAFE_HOLD' "$OUT/bringup.log"; then echo PLANNER_FAILURE; exit 12; fi
cat "$OUT/outbound_result.txt" "$OUT/cube_baseline.txt" "$OUT/cube_injection.txt" "$OUT/return_result.txt" "$OUT/planning_result.txt"

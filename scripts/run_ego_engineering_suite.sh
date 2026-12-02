#!/usr/bin/env bash
# Acceptance scenarios use the same production configuration and isolated SITL domain.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
out=${1:?usage: run_ego_engineering_suite.sh directory [case ...]}
shift
if (( $# == 0 )); then set -- p03_1 p03_2 p03_3 straight obstacle brake lio_loss reject_goal; fi
mkdir -p "$out"
for name in "$@"; do
    event=none x=4 y=-4 z=0.5 observe=22 delay=0.8
    case "$name" in
        p03_[123]) ;;
        straight) x=10; y=0; observe=29 ;;
        obstacle) x=10; y=0; observe=30; event=obstacle; delay=1.8 ;;
        obstacle_entry) x=10; y=0; observe=30; event=obstacle ;;
        switch_reject) x=10; y=0; observe=30; event=switch_reject ;;
        brake) x=10; y=0; observe=10; event=brake ;;
        lio_loss) x=10; y=0; observe=5; event=lio_loss ;;
        reject_goal) x=4; y=-4; z=0.10; observe=4; event=reject_goal ;;
        *) printf 'Unknown case: %s\n' "$name" >&2; exit 2 ;;
    esac
    mkdir -p "$out/$name"
    status=0
    EGO_DUMP_PARAMS=true EGO_TEST_GOAL_X="$x" EGO_TEST_GOAL_Y="$y" EGO_TEST_GOAL_Z="$z" \
        EGO_TEST_OBSERVE_SEC="$observe" EGO_TEST_EVENT="$event" EGO_TEST_EMERGENCY_DELAY_SEC=5 \
        EGO_TEST_OBSTACLE_SEC=4 EGO_TEST_OBSTACLE_DELAY_SEC="$delay" bash "$root/scripts/run_ego_sitl_smoke.sh" "$out/$name" || status=$?
    printf '%s\n' "$status" > "$out/$name/runner_exit.txt"
done
set +u
source /opt/ros/jazzy/setup.bash
source "$root/install/local_setup.bash"
set -u
python3 "$root/scripts/check_ego_acceptance.py" "$out" "$@" | tee "$out/acceptance.json"

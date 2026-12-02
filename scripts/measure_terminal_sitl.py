#!/usr/bin/env python3
"""Send isolated SITL goals and report tracking and terminal motion without a bag."""
import argparse
import json
import math
import statistics
import subprocess
import time

import rclpy
from controller.msg import ControlDebug
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


def vector(v):
    return v.x, v.y, v.z


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goals', nargs='+', default=['4,-4,0.5', '4.18,-4,0.5'])
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('terminal_sitl_metrics', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    clock = node.get_clock()
    now = lambda: clock.now().nanoseconds / 1e9
    actual, reference, debug = [], [], []
    node.create_subscription(Odometry, '/fastlio2/lio_odom', lambda m: actual.append((
        m.header.stamp.sec + m.header.stamp.nanosec / 1e9, vector(m.pose.pose.position),
        math.hypot(*vector(m.twist.twist.linear)))), qos_profile_sensor_data)
    node.create_subscription(PositionCommand, '/drone_0_planning/pos_cmd', lambda m: reference.append((
        m.header.stamp.sec + m.header.stamp.nanosec / 1e9, vector(m.position),
        math.hypot(*vector(m.velocity)), math.hypot(*vector(m.acceleration)))), qos_profile_sensor_data)
    node.create_subscription(ControlDebug, '/px4ctrl/debug', lambda m: debug.append((
        now(), math.hypot(*vector(m.position_error)), m.failsafe)), qos_profile_sensor_data)
    try:
        for goal_text in args.goals:
            goal = tuple(map(float, goal_text.split(',')))
            ready = time.monotonic() + 8
            while (not now() or not actual) and time.monotonic() < ready:
                rclpy.spin_once(node, timeout_sec=0.1)
            if not now() or not actual:
                raise RuntimeError('simulation clock or odometry missing')
            start = now()
            actual.clear()
            reference.clear()
            debug.clear()
            command = subprocess.Popen(['ros2', 'run', 'controller', 'manual_goal',
                                        *map(str, goal), '--auto-yaw'], stdout=subprocess.DEVNULL)
            end_since = None
            try:
                deadline = time.monotonic() + 95
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if command.poll() not in (None, 0):
                        raise RuntimeError('manual_goal failed')
                    if not reference or not actual:
                        continue
                    stamp, p, v, a = reference[-1]
                    at_end = (math.dist(p, goal) < 0.02 and v < 0.015 and a < 0.035 and
                              0 <= now() - stamp <= 0.2)
                    end_since = (end_since if end_since is not None else stamp) if at_end else None
                    if end_since is not None and now() - end_since >= 9.0:
                        break
                else:
                    raise RuntimeError(f'endpoint reference did not hold: {goal}, actual={actual[-1:]}')
            finally:
                if command.poll() is None:
                    command.terminate()
                command.wait(timeout=5)
            hold = [(p, v) for t, p, v in actual if end_since + 3 <= t <= end_since + 9]
            motion = [e for t, e, _ in debug if start + 0.2 <= t < end_since]
            if len(hold) < 30 or not motion or any(fault for _, _, fault in debug):
                raise RuntimeError('missing samples or PX4 failsafe')
            p, v = hold[-1]
            print(json.dumps(dict(goal=goal, final_error_m=math.dist(p, goal), final_speed_mps=v,
                hold_position_p2p_m=[max(x[0][i] for x in hold) - min(x[0][i] for x in hold)
                                    for i in range(3)],
                hold_speed_rms_mps=math.sqrt(statistics.mean(s*s for _, s in hold)),
                tracking_ned_rmse_m=math.sqrt(statistics.mean(e*e for e in motion)),
                reference_end_sec=end_since-start, hold_samples=len(hold))), flush=True)
            if math.dist(p, goal) > 0.15:
                raise RuntimeError('terminal error exceeded 0.15 m test gate')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

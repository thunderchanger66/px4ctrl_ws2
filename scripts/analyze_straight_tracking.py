#!/usr/bin/env python3
"""Measure one goal from hover in a smoke-run MCAP, using PX4 local NED."""
import argparse
import json
import re
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def vector(msg):
    return msg.x, msg.y, msg.z


def held_since(mask, time, duration):
    """First sample of the final uninterrupted hold, or None."""
    failed = np.flatnonzero(~mask)
    index = failed[-1] + 1 if len(failed) else 0
    if index < len(time) and time[-1] - time[index] >= duration:
        return index
    return None


def analyze(trial):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(trial / 'rosbag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = {
        '/goal_pose': [], '/inspection/ego_goal': [], '/clock': [], '/controller/desired_state': [],
        '/fmu/out/vehicle_local_position_v1': [], '/px4ctrl/debug': [],
        '/px4ctrl/status': [], '/fmu/out/vehicle_status_v4': [],
    }
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in topics}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic in types:
            topics[topic].append((stamp, deserialize_message(data, types[topic])))

    text = (trial / 'bringup.log').read_text(errors='replace')
    goal_topic = '/goal_pose' if topics['/goal_pose'] else '/inspection/ego_goal'
    goals = topics[goal_topic]
    if goals:
        # Recovery regression may update a goal by a few centimetres during
        # flight; retain the original hover-to-goal measurement window.
        goal_rx, goal = goals[0]
        if goal.header.frame_id != 'lidar':
            raise ValueError('expected a goal in EGO lidar frame')
        goal_lidar = vector(goal.pose.position)
        start_source = f'{goal_topic} receive time'
    else:
        # Legacy smoke runs could publish before the recorder matched the goal
        # writer. Recover the exact goal and use the first planner event time.
        sent = re.search(r'position=geometry_msgs.msg.Point\(x=([^,]+), y=([^,]+), z=([^)]*)\)',
                         (trial / 'goal.log').read_text())
        planning = re.search(r'\[([0-9]+\.[0-9]+)\].*EGO_PLAN_EVENT .*event=start', text)
        if not sent or not planning:
            raise ValueError('goal is absent from the bag and the launch logs')
        goal_lidar = tuple(float(v) for v in sent.groups())
        sec, nano = planning[1].split('.')
        goal_rx = int(sec) * 10**9 + int(nano.ljust(9, '0'))
        start_source = 'first EGO plan log (recorder missed goal publication)'
    origin = re.search(r'lidar_to_ned_translation=\(([^)]*)\)', text)
    if not origin:
        raise ValueError('bringup log has no lidar-to-NED alignment')
    translation = np.array([float(value) for value in origin[1].split(',')])
    x, y, z = goal_lidar
    target = np.array([y, x, -z]) + translation
    clock = topics['/clock']
    if len(clock) < 2:
        raise ValueError('bag lacks /clock')
    clock_rx = [rx - goal_rx for rx, _ in clock]
    clock_sim = [seconds(msg.clock) for _, msg in clock]
    goal_sim = np.interp(0, clock_rx, clock_sim)

    # Receive time is common to both topics. Use /clock for elapsed time;
    # the PX4 message timestamp belongs to another clock domain.
    ref = topics['/controller/desired_state']
    ref_t = np.array([rx - goal_rx for rx, _ in ref])
    ref_p = np.array([vector(msg.position) for _, msg in ref])
    ref_v = np.array([vector(msg.velocity) for _, msg in ref])
    ref_a = np.array([vector(msg.acceleration) for _, msg in ref])
    actual = [(rx - goal_rx, msg) for rx, msg in topics['/fmu/out/vehicle_local_position_v1']
              if msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid and
              not msg.dead_reckoning]
    start = next((m for rx, m in reversed(actual) if rx <= 0), None)
    if start is None and actual and 0 <= actual[0][0] <= 500_000_000:
        # Inspection launch may start its recorder immediately before its
        # route node publishes the goal. Use the first healthy PX4 sample if
        # no pre-goal frame was captured; report this narrower baseline.
        start = actual[0][1]
        start_source += ' (first healthy PX4 sample after goal; recorder missed pre-goal frame)'
    if start is None or not len(ref_t):
        raise ValueError('bag lacks stable-hover position or reference')
    actual = [(rx, m) for rx, m in actual if max(0, ref_t[0]) <= rx <= ref_t[-1]]
    # Stop scoring flight at the last healthy Offboard sample. A later EKF
    # reset or PX4 landing cannot count as reaching the planned goal.
    failed = [(rx - goal_rx) for rx, m in topics['/px4ctrl/debug']
              if rx >= goal_rx and (m.failsafe or not m.offboard or not m.local_valid)]
    failed += [rx - goal_rx for rx, m in topics['/px4ctrl/status'] if rx >= goal_rx and
               m.data.startswith(('safety_', 'control_suspended_', 'waiting_for_fresh_px4_local_position',
                                  'waiting_for_healthy_px4_local_position'))]
    failed += [rx - goal_rx for rx, m in topics['/fmu/out/vehicle_status_v4'] if rx >= goal_rx and
               (m.failsafe or m.nav_state != m.NAVIGATION_STATE_OFFBOARD)]
    if failed:
        actual = [(rx, m) for rx, m in actual if rx < min(failed)]
    if len(actual) < 2:
        raise ValueError('insufficient overlapping reference and PX4 local position samples')
    ta = np.array([rx for rx, _ in actual])
    pa = np.array([(m.x, m.y, m.z) for _, m in actual])
    va = np.array([(m.vx, m.vy, m.vz) for _, m in actual])
    aa = np.array([(m.ax, m.ay, m.az) for _, m in actual])
    t = np.interp(ta, clock_rx, clock_sim) - goal_sim
    interpolate = lambda v: np.column_stack([np.interp(ta, ref_t, v[:, i]) for i in range(3)])
    pr, vr, ar = map(interpolate, (ref_p, ref_v, ref_a))
    norm = lambda a: np.linalg.norm(a, axis=1)
    err = norm(pa - pr)
    goal_err = norm(pa - target)
    speed = norm(va)
    direction = target[:2] - (start.x, start.y)
    length = np.linalg.norm(direction)
    if length <= 1e-3:
        raise ValueError("along-track overshoot requires a horizontal displacement")
    direction /= length
    settled = held_since((goal_err <= 0.10) & (speed <= 0.15), t, 1.0)
    stopped = held_since((norm(vr) <= 0.03) & (norm(ar) <= 0.08) &
                         (norm(pr - pr[-1]) <= 0.01), t, 1.0)
    if stopped is None:
        stop_reason = 'no stationary reference at end of healthy segment'
    elif np.linalg.norm(pr[-1] - target) > 0.05:
        stop_reason = 'held away from the requested goal'
    else:
        stop_reason = 'held requested goal'
    motion_end = settled if settled is not None else stopped
    window = slice(None if motion_end is None else motion_end + 1)
    tail = t >= t[-1] - 3.0
    resets = sum(1 for (_, a), (_, b) in zip(actual, actual[1:])
                 if (a.xy_reset_counter, a.z_reset_counter) != (b.xy_reset_counter, b.z_reset_counter))
    return {
        'goal_lidar_m': list(goal_lidar), 'goal_ned_m': target.tolist(),
        'start_source': start_source,
        'hover_ned_m': [start.x, start.y, start.z],
        'result': 'settled' if settled is not None and not failed and not resets and
                  stop_reason == 'held requested goal' else 'failed',
        'reference_outcome': stop_reason,
        'flight_window_end_s': float(t[window][-1]),
        'observed_healthy_s': float(t[-1]), 'position_resets_inside_window': resets,
        'reference_stop_s': None if stopped is None else float(t[stopped]),
        'stable_arrival_s': None if settled is None else float(t[settled]),
        'tracking_rmse_m': float(np.sqrt(np.mean(err[window]**2))),
        'tracking_p95_m': float(np.percentile(err[window], 95)),
        'tracking_max_m': float(np.max(err[window])),
        'last_healthy_goal_error_m': float(goal_err[-1]),
        'final_3s_p95_goal_error_m': float(np.percentile(goal_err[tail], 95)),
        'goal_along_track_overshoot_m': float(max(0.0, np.max((pa[:, :2] - target[:2]) @ direction))),
        'hold_max_deviation_m': None if stopped is None else float(np.max(norm(pa[stopped:] - pr[-1]))),
        'actual_speed_peak_mps': float(np.max(speed)),
        'px4_acceleration_peak_mps2': float(np.max(norm(aa))),
        'offboard_or_local_validity_lost': bool(failed),
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path, help='folder containing rosbag/ and bringup.log')
    parser.add_argument('--require-settled', action='store_true',
                        help='exit with status 1 if the goal did not settle')
    args = parser.parse_args()
    result = analyze(args.trial)
    print(json.dumps(result, indent=2, allow_nan=False))
    if args.require_settled and result['result'] != 'settled':
        raise SystemExit(1)

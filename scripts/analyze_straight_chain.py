#!/usr/bin/env python3
"""Separate line geometry, adapter fidelity and PX4 tracking in straight-leg bags."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import re

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from analyze_straight_tracking import analyze, seconds, vector

CLOCK = '/clock'
GOAL = '/goal_pose'
ROUTE_GOAL = '/inspection/ego_goal'
PLAN = '/drone_0_planning/pos_cmd'
ADAPTER = '/controller/desired_state'
PX4 = '/fmu/out/vehicle_local_position_v1'
LIO = '/fastlio2/lio_odom'
CTRL = '/px4ctrl/debug'
EV = '/fmu/in/vehicle_visual_odometry'
TRUTH = '/diagnostics/gazebo_base_pose'


def stats(x):
    x = np.abs(x)
    return {'rms': float(np.sqrt(np.mean(x ** 2))), 'p95': float(np.percentile(x, 95)),
            'max': float(np.max(x))}


def rotate(array):
    return array[..., [1, 0, 2]] * [1, 1, -1]


def audit(path):
    overall = analyze(path)
    data = defaultdict(list)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path / 'rosbag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    names = {CLOCK, GOAL, ROUTE_GOAL, PLAN, ADAPTER, PX4, LIO, CTRL, EV, TRUTH}
    classes = {x.name: get_message(x.type) for x in reader.get_all_topics_and_types() if x.name in names}
    while reader.has_next():
        topic, raw, rx = reader.read_next()
        if topic in classes:
            data[topic].append((rx, deserialize_message(raw, classes[topic])))
    clock_t, clocks = zip(*data[CLOCK])
    origin_ns = clock_t[0]
    clock_t = np.asarray(clock_t, dtype=np.int64) - origin_ns
    clock_sim = [seconds(c.clock) for c in clocks]

    def sim_time(rx):
        return np.interp(np.asarray(rx, dtype=np.int64) - origin_ns, clock_t, clock_sim)

    log = (path / 'bringup.log').read_text(errors='replace')
    offset_match = re.search(r'lidar_to_ned_translation=\(([^)]*)\)', log)
    offset = np.array([float(x) for x in offset_match[1].split(',')])
    first_rx, first_cmd = data[PLAN][0]
    goal_rx, goal = (data[GOAL] or data[ROUTE_GOAL])[0]
    end = sim_time(goal_rx) + overall['flight_window_end_s']
    start = np.array(vector(first_cmd.position))
    displacement = np.array(vector(goal.pose.position)) - start
    along = displacement[:2] / np.linalg.norm(displacement[:2])
    normal = np.array([-along[1], along[0]])
    lateral = lambda lidar: (lidar[..., :2] - start[:2]) @ normal
    time, streams = {}, {}
    for topic in (PLAN, ADAPTER, PX4, LIO, CTRL, EV, TRUTH):
        stream = [(rx, msg) for rx, msg in data[topic] if rx >= first_rx and sim_time(rx) <= end]
        if len(stream) < 2:
            continue
        rx, msgs = zip(*stream)
        time[topic] = sim_time(rx)
        streams[topic] = msgs
    timing = {}
    for topic, t in time.items():
        dt = np.diff(t)
        timing[topic] = {'samples': len(t), 'observed_hz': float((len(t) - 1) / (t[-1] - t[0])),
                         'period_p95_ms': float(1e3 * np.percentile(dt, 95))}
        if topic in (PLAN, ADAPTER, LIO, CTRL):
            age = t - np.array([seconds(m.header.stamp) for m in streams[topic]])
            timing[topic]['receive_age_median_ms'] = float(1e3 * np.median(age))
            timing[topic]['receive_age_p95_ms'] = float(1e3 * np.percentile(age, 95))
        if topic == EV:
            age = [(int(m.timestamp) - int(m.timestamp_sample)) * 1e-3 for m in streams[topic]]
            timing[topic]['px4_sample_age_median_ms'] = float(np.median(age))
            timing[topic]['px4_sample_age_p95_ms'] = float(np.percentile(age, 95))
    raw = np.array([vector(m.position) for m in streams[PLAN]])
    actual = rotate(np.array([(m.x, m.y, m.z) for m in streams[PX4]]) - offset)
    lio = np.array([vector(m.pose.pose.position) for m in streams[LIO]])
    raw_by_stamp = {seconds(m.header.stamp): np.array(vector(m.position)) for m in streams[PLAN]}
    pairs = [(raw_by_stamp[s], np.array(vector(m.position))) for m in streams[ADAPTER]
             if (s := seconds(m.header.stamp)) in raw_by_stamp]
    adapter_diff = [np.linalg.norm(actual_ref - rotate(expected) - offset) for expected, actual_ref in pairs]
    ctrl = np.array([vector(m.position_error) for m in streams[CTRL]])
    outcome = {'tracking': overall, 'timing': timing, 'trajectory_ids': sorted({m.trajectory_id for m in streams[PLAN]}),
               'reference_lateral_m': stats(lateral(raw)), 'px4_lateral_m': stats(lateral(actual)),
               'fastlio_lateral_m': stats(lateral(lio)), 'controller_lateral_error_m': stats(rotate(ctrl)[:, :2] @ normal),
               'adapter_same_stamp_translation_error_m': stats(np.asarray(adapter_diff))}
    if TRUTH in streams:
        points = np.array([vector(m.pose.position) for m in streams[TRUTH]])
        delta_xy = points[-1, :2] - points[0, :2]
        normal_xy = np.array([-delta_xy[1], delta_xy[0]]) / np.linalg.norm(delta_xy)
        outcome['gazebo_base_vs_own_endpoint_chord_m'] = stats((points[:, :2] - points[0, :2]) @ normal_xy)
    return outcome


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path)
    parser.add_argument('--require-straight-quality', action='store_true',
                        help='apply the 10 m clear-corridor quality gates including Gazebo truth')
    args = parser.parse_args()
    result = audit(args.trial)
    if args.require_straight_quality:
        truth = result.get('gazebo_base_vs_own_endpoint_chord_m')
        result['straight_quality'] = {
            'reference_collinear': result['reference_lateral_m']['max'] <= 1e-5,
            'px4_lateral_rms': result['px4_lateral_m']['rms'] <= 0.035,
            'px4_lateral_peak': result['px4_lateral_m']['max'] <= 0.080,
            'truth_lateral_peak': bool(truth and truth['max'] <= 0.12),
            'healthy_and_settled': result['tracking']['result'] == 'settled',
        }
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if all(result.get('straight_quality', {}).values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())

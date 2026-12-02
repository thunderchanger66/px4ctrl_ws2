#!/usr/bin/env python3
"""Measure ROS simulation-time freshness and PX4 sample age while SITL is running."""
import argparse
import json
import time

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from px4_msgs.msg import VehicleLocalPosition, VehicleOdometry


def summary(samples, stamp_index, units_per_ms=1_000_000.0):
    if not samples:
        return None
    wall = np.asarray([s[0] for s in samples], dtype=float)
    stamps = np.asarray([s[stamp_index] for s in samples], dtype=np.int64)
    d = np.diff(stamps)
    return {
        'count': int(len(samples)),
        'rate_hz': float((len(samples) - 1) / (wall[-1] - wall[0])) if len(samples) > 1 else 0.0,
        'nonmonotonic': int(np.count_nonzero(d <= 0)),
        'duplicate_stamps': int(np.count_nonzero(d == 0)),
        'backward_stamps': int(np.count_nonzero(d < 0)),
        'step_ms_p50_p95': (np.percentile(d, [50, 95]) / units_per_ms).tolist() if len(d) else [],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, default=8.0)
    parser.add_argument('--max-map-age-p95-ms', type=float, default=500.0)
    parser.add_argument('--max-px4-sample-age-p95-ms', type=float, default=500.0)
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node('sitl_clock_audit', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    data = {name: [] for name in ('clock', 'lio', 'cloud', 'map', 'px4_local', 'px4_visual')}
    current_ros_ns = [0]
    current_px4_us = [0]

    def clock_cb(msg):
        stamp = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        current_ros_ns[0] = stamp
        data['clock'].append((time.monotonic(), stamp))

    def odom_cb(msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if current_ros_ns[0] > 0:
            data['lio'].append((time.monotonic(), stamp, current_ros_ns[0] - stamp))

    def cloud_cb(msg, name):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if current_ros_ns[0] > 0:
            data[name].append((time.monotonic(), stamp, current_ros_ns[0] - stamp))

    def px4_cb(msg):
        current_px4_us[0] = msg.timestamp
        data['px4_local'].append((time.monotonic(), msg.timestamp))

    def visual_cb(msg):
        if current_px4_us[0] == 0:
            return
        sample_age = current_px4_us[0] - msg.timestamp_sample
        data['px4_visual'].append((time.monotonic(), msg.timestamp,
                                   msg.timestamp_sample, sample_age))

    subscriptions = [
        node.create_subscription(Clock, '/clock', clock_cb, 10),
        node.create_subscription(Odometry, '/fastlio2/lio_odom', odom_cb, qos_profile_sensor_data),
        node.create_subscription(PointCloud2, '/fastlio2/world_cloud',
                                 lambda m: cloud_cb(m, 'cloud'), qos_profile_sensor_data),
        node.create_subscription(PointCloud2, '/drone_0_grid/grid_map/occupancy_inflate',
                                 lambda m: cloud_cb(m, 'map'), qos_profile_sensor_data),
        node.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 px4_cb, qos_profile_sensor_data),
        node.create_subscription(VehicleOdometry, '/fmu/in/vehicle_visual_odometry',
                                 visual_cb, qos_profile_sensor_data),
    ]
    deadline = time.monotonic() + args.duration
    while time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)

    output = {
        'ros_sim_time_sec': current_ros_ns[0] / 1e9,
        'ros_clock': summary(data['clock'], 1),
        'fastlio_odom': summary(data['lio'], 1),
        'fastlio_odom_age_ms_p50_p95_max': np.percentile(
            [s[2] / 1e6 for s in data['lio']], [50, 95, 100]).tolist() if data['lio'] else None,
        'fastlio_cloud': summary(data['cloud'], 1),
        'fastlio_cloud_age_ms_p50_p95_max': np.percentile(
            [s[2] / 1e6 for s in data['cloud']], [50, 95, 100]).tolist() if data['cloud'] else None,
        'inflated_map': summary(data['map'], 1),
        'inflated_map_age_ms_p50_p95_max': np.percentile(
            [s[2] / 1e6 for s in data['map']], [50, 95, 100]).tolist() if data['map'] else None,
        'px4_local_clock': summary(data['px4_local'], 1, units_per_ms=1000.0),
        'px4_visual_sample_age_ms_p50_p95_max': np.percentile(
            [s[3] / 1000.0 for s in data['px4_visual']], [50, 95, 100]).tolist()
            if data['px4_visual'] else None,
        'px4_visual_published_sample_nonmonotonic': int(sum(
            data['px4_visual'][i][2] <= data['px4_visual'][i - 1][2]
            for i in range(1, len(data['px4_visual'])))),
    }
    print(json.dumps(output, indent=2))

    failures = []
    for name in ('ros_clock', 'fastlio_odom', 'fastlio_cloud', 'inflated_map', 'px4_local_clock'):
        if output[name] is None:
            failures.append(f'{name}: no samples')
        # The RViz map timer can publish the same input snapshot twice; only
        # a backward source stamp is a timing fault on that topic.
        elif output[name]['backward_stamps' if name == 'inflated_map' else 'nonmonotonic']:
            failures.append(f'{name}: non-monotonic source stamps')
    if output['px4_visual_published_sample_nonmonotonic']:
        failures.append('px4_visual: non-monotonic published sample stamps')
    for key, limit in (('inflated_map_age_ms_p50_p95_max', args.max_map_age_p95_ms),
                       ('px4_visual_sample_age_ms_p50_p95_max', args.max_px4_sample_age_p95_ms)):
        if output[key] is None or output[key][1] > limit:
            failures.append(f'{key}: P95 exceeds {limit:g} ms')
    node.destroy_node()
    rclpy.shutdown()
    if failures:
        raise SystemExit('; '.join(failures))


if __name__ == '__main__':
    main()

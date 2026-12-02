#!/usr/bin/env python3
"""Check the simulated cube returns before allowing the return goal."""
import argparse
import time

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('sitl_cube_perception_check', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    latest = {}

    def observe(message, name):
        stamp = message.header.stamp
        age = node.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)
        if message.header.frame_id != 'lidar' or not -50_000_000 <= age <= 500_000_000:
            return
        points = read_points(message, field_names=('x', 'y', 'z'), skip_nans=True)
        # The LiDAR faces the cube from x ~= 10 m. Check its near face,
        # away from the floor and the sides of the test box.
        hits = int(np.count_nonzero((abs(points['x'] - 5.5) < 0.20) &
                                    (abs(points['y']) < 0.38) &
                                    (points['z'] > 0.25) & (points['z'] < 0.8)))
        latest[name] = (hits, age / 1e6)

    node.create_subscription(PointCloud2, '/fastlio2/world_cloud',
                             lambda msg: observe(msg, 'world_cloud'), qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/drone_0_grid/grid_map/occupancy_inflate',
                             lambda msg: observe(msg, 'inflated_map'), qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(latest) != 2:
                continue
            hits = [value[0] for value in latest.values()]
            if (args.baseline and max(hits) == 0) or (not args.baseline and min(hits) >= 3):
                print(f'{"before spawn" if args.baseline else "after spawn"}: {latest}')
                return
        raise SystemExit(f'cube perception check failed: {latest}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

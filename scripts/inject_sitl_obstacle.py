#!/usr/bin/env python3
"""Inject a temporary lidar-frame voxel cluster for isolated SITL replanning tests."""
import argparse
import os
import time

import rclpy
from quadrotor_msgs.msg import PositionCommand
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2


class Injector(Node):
    def __init__(self, reference_delay_sec):
        super().__init__('ego_sitl_obstacle_injector', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.first_reference_ns = None
        self.reference_delay_ns = int(reference_delay_sec * 1e9) if reference_delay_sec is not None else None
        self.reference_sub = None
        if self.reference_delay_ns is not None:
            self.reference_sub = self.create_subscription(PositionCommand, '/drone_0_planning/pos_cmd', self.on_reference, 10)
        self.pub = self.create_publisher(PointCloud2, os.environ.get('EGO_TEST_CLOUD_TOPIC', '/inspection/ego_cloud'), 10)
        center = tuple(float(v) for v in os.environ.get(
            'EGO_TEST_OBSTACLE_CENTER', '2.0,-2.0,0.5').split(','))
        if len(center) != 3:
            raise ValueError('EGO_TEST_OBSTACLE_CENTER must contain x,y,z')
        self.points = []
        for ix in range(-5, 6):
            for iy in range(-5, 6):
                for iz in range(-3, 4):
                    self.points.append((center[0] + ix * 0.1, center[1] + iy * 0.1,
                                        center[2] + iz * 0.1))

    def on_reference(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.first_reference_ns is None and msg.trajectory_id > 0 and stamp > 0:
            self.first_reference_ns = stamp

    def ready(self):
        now = self.get_clock().now().nanoseconds
        return (self.pub.get_subscription_count() >= 2 and now > 0 and
                (self.reference_delay_ns is None or
                 (self.first_reference_ns is not None and now - self.first_reference_ns >= self.reference_delay_ns)))

    def publish_for(self, duration=2.5):
        end = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < end:
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = 'lidar'
            self.pub.publish(point_cloud2.create_cloud_xyz32(header, self.points))
            rclpy.spin_once(self, timeout_sec=0.005)
            time.sleep(0.05)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference-delay-sec', type=float)
    args = parser.parse_args()
    if args.reference_delay_sec is not None and not 0 <= args.reference_delay_sec <= 5.0:
        parser.error('--reference-delay-sec must be between 0 and 5 simulation seconds')
    rclpy.init()
    node = Injector(args.reference_delay_sec)
    try:
        end = time.monotonic() + (15.0 if args.reference_delay_sec is not None else 5.0)
        if node.reference_sub is not None:
            while rclpy.ok() and time.monotonic() < end and not (
                    node.reference_sub.get_publisher_count() > 0 and node.pub.get_subscription_count() >= 2):
                rclpy.spin_once(node, timeout_sec=0.05)
            if node.reference_sub.get_publisher_count() > 0 and node.pub.get_subscription_count() >= 2:
                print('Ready for first reference', flush=True)
        while rclpy.ok() and time.monotonic() < end and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.ready():
            raise RuntimeError('Missing planner/recorder subscriptions, simulation clock, or first reference')
        if node.first_reference_ns is not None:
            delay = (node.get_clock().now().nanoseconds - node.first_reference_ns) * 1e-9
            print(f'Injecting {delay:.3f} simulation seconds after the first active reference', flush=True)
        node.publish_for(float(os.environ.get('EGO_TEST_OBSTACLE_SEC', '2.5')))
        print(f'Injected {len(node.points)} lidar-frame obstacle points to {node.pub.get_subscription_count()} readers')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

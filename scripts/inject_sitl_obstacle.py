#!/usr/bin/env python3
"""Inject a temporary lidar-frame voxel cluster for isolated SITL replanning tests."""
import time
import os

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2


class Injector(Node):
    def __init__(self):
        super().__init__('ego_sitl_obstacle_injector')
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
    rclpy.init()
    node = Injector()
    try:
        end = time.monotonic() + 5.0
        while rclpy.ok() and node.pub.get_subscription_count() == 0 and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        if node.pub.get_subscription_count() == 0:
            raise RuntimeError('EGO cloud subscriber was not discovered')
        node.publish_for()
        print(f'Injected {len(node.points)} lidar-frame obstacle points')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

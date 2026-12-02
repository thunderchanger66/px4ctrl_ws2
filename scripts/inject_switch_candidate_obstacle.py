#!/usr/bin/env python3
"""Trigger a collision replan, then invalidate its candidate while old-path prefix remains safe."""
import time
import numpy as np
import rclpy
from quadrotor_msgs.msg import PositionCommand
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from traj_utils.msg import TrajectorySwitch


def evaluate(message, tau):
    points = np.array([[p.x, p.y, p.z] for p in message.pos_pts], dtype=float)
    knots = np.asarray(message.knots, dtype=float)
    degree = int(message.order)
    if degree != 3 or len(points) < 4 or len(knots) != len(points) + degree + 1:
        raise ValueError('invalid offered B-spline')
    end = knots[len(points)]
    u = min(max(knots[degree] + tau, knots[degree]), np.nextafter(end, -np.inf))
    span = next((i for i in range(degree, len(points)) if knots[i] <= u < knots[i + 1]), None)
    if span is None:
        raise ValueError('offered switch time outside candidate domain')
    work = [points[span - degree + j].copy() for j in range(degree + 1)]
    for order in range(1, degree + 1):
        for j in range(degree, order - 1, -1):
            lo, hi = span - degree + j, span + 1 + j - order
            alpha = (u - knots[lo]) / (knots[hi] - knots[lo])
            work[j] = (1.0 - alpha) * work[j - 1] + alpha * work[j]
    return work[degree]


def cluster(center):
    return [(center[0] + x * .1, center[1] + y * .1, center[2] + z * .1)
            for x in range(-5, 6) for y in range(-5, 6) for z in range(-4, 5)]


class Injector(Node):
    def __init__(self):
        super().__init__('ego_switch_candidate_obstacle_injector',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.reference = False
        self.candidate_center = None
        self.first_sub = self.create_subscription(PositionCommand, '/drone_0_planning/pos_cmd',
                                                  self.on_reference, 10)
        self.switch_sub = self.create_subscription(TrajectorySwitch, '/drone_0_planning/switch',
                                                   self.on_switch, qos)
        self.cloud_pub = self.create_publisher(PointCloud2, '/fastlio2/world_cloud',
            QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_reference(self, msg):
        if msg.trajectory_id > 0:
            self.reference = True

    def on_switch(self, msg):
        if msg.action == TrajectorySwitch.OFFER and self.candidate_center is None:
            self.candidate_center = evaluate(msg.trajectory, 5.5)
            self.get_logger().warning(
                f'Candidate-time obstacle id={msg.trajectory.traj_id} center={self.candidate_center.tolist()} after=5.5s')

    def publish_cluster(self, center, duration):
        points = cluster(center)
        until = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < until:
            header = Header(frame_id='lidar', stamp=self.get_clock().now().to_msg())
            self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))
            rclpy.spin_once(self, timeout_sec=.005)
            time.sleep(.05)


def main():
    rclpy.init()
    node = Injector()
    deadline = time.monotonic() + 45.0
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if node.first_sub.get_publisher_count() > 0 and node.cloud_pub.get_subscription_count() >= 2:
                break
        if node.first_sub.get_publisher_count() == 0 or node.cloud_pub.get_subscription_count() < 2:
            raise RuntimeError('planner and recorder subscriptions were not discovered')
        while rclpy.ok() and time.monotonic() < deadline and not node.reference:
            rclpy.spin_once(node, timeout_sec=.05)
        if not node.reference:
            raise RuntimeError('no active trajectory output was observed')
        print('Triggering the first collision on the active straight line', flush=True)
        node.publish_cluster((4.0, 0.0, 0.5), .65)
        while rclpy.ok() and time.monotonic() < deadline and node.candidate_center is None:
            rclpy.spin_once(node, timeout_sec=.05)
        if node.candidate_center is None:
            raise RuntimeError('no collision-triggered P2 OFFER was observed')
        print('Invalidating the offered candidate while the old path still has a safe prefix', flush=True)
        node.publish_cluster(node.candidate_center, .65)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

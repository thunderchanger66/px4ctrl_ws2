#!/usr/bin/env python3
"""SITL-free end-to-end active/pending protocol check for traj_server."""
import time
import argparse

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from traj_utils.msg import Bspline, TrajectorySwitch, TrajectorySwitchStatus


def stamp(sec_float):
    sec = int(sec_float)
    return Time(sec=sec, nanosec=int((sec_float-sec)*1e9))


class ProtocolCheck(Node):
    def __init__(self):
        super().__init__('traj_switch_protocol_check')
        self.qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.bspline_pub = self.create_publisher(Bspline, 'planning/bspline', self.qos)
        self.switch_pub = self.create_publisher(TrajectorySwitch, 'planning/switch', self.qos)
        self.status_sub = self.create_subscription(
            TrajectorySwitchStatus, 'planning/switch_status', self.on_status, self.qos)
        self.statuses = []

    def on_status(self, msg):
        self.statuses.append(msg)
        self.get_logger().info(
            f'SWITCH_STATUS state={msg.state} id={msg.trajectory_id} reason={msg.reason}')

    def pump_until(self, predicate, timeout=4.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return True
        return False

    def status(self, state):
        return next((m for m in reversed(self.statuses) if m.state == state), None)


def spline(identifier, start_stamp):
    msg = Bspline()
    msg.order = 3
    msg.traj_id = identifier
    msg.start_time = start_stamp
    msg.knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]
    msg.pos_pts = [Point(x=float(x), y=0.0, z=0.5) for x in (0, 0.3, 0.7, 1)]
    return msg


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--delay-ms',type=float,default=0.0)
    args=parser.parse_args()
    if not 0.0 <= args.delay_ms <= 200.0:
        parser.error('--delay-ms must be between 0 and 200')
    rclpy.init()
    node = ProtocolCheck()
    try:
        if not node.pump_until(lambda: node.bspline_pub.get_subscription_count() > 0 and
                               node.switch_pub.get_subscription_count() > 0):
            raise RuntimeError('traj_server subscriptions not discovered')
        now = node.get_clock().now().nanoseconds * 1e-9
        node.bspline_pub.publish(spline(1, stamp(now)))
        time.sleep(0.1)
        rclpy.spin_once(node, timeout_sec=0.1)
        candidate_start = node.get_clock().now().nanoseconds * 1e-9 + 1.0 + args.delay_ms*1e-3
        offer = TrajectorySwitch()
        offer.action = TrajectorySwitch.OFFER
        offer.previous_id = 1
        offer.trajectory = spline(2, stamp(candidate_start))
        node.switch_pub.publish(offer)
        if not node.pump_until(lambda: node.status(TrajectorySwitchStatus.READY)):
            raise RuntimeError('server did not READY the offered candidate')
        if args.delay_ms:
            time.sleep(args.delay_ms*1e-3)  # test harness only; never sleeps in planner/server executor
        commit = TrajectorySwitch()
        commit.action = TrajectorySwitch.COMMIT
        commit.previous_id = 1
        commit.trajectory.traj_id = 2
        node.switch_pub.publish(commit)
        if not node.pump_until(lambda: node.status(TrajectorySwitchStatus.COMMITTED)):
            raise RuntimeError('server did not COMMIT candidate while preserving active trajectory')
        if not node.pump_until(lambda: node.status(TrajectorySwitchStatus.DUE), timeout=2.0):
            raise RuntimeError('server did not request activation at scheduled ROS time')
        activate = TrajectorySwitch()
        activate.action = TrajectorySwitch.ACTIVATE
        activate.previous_id = 1
        activate.trajectory.traj_id = 2
        node.switch_pub.publish(activate)
        if not node.pump_until(lambda: node.status(TrajectorySwitchStatus.ACTIVE)):
            raise RuntimeError('server did not activate candidate after planner authorization')
        print(f'PASS: OFFER -> READY -> COMMIT -> DUE -> ACTIVATE -> ACTIVE (injected handshake delay {args.delay_ms:g} ms)')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

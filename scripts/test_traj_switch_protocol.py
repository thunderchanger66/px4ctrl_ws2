#!/usr/bin/env python3
"""SITL-free end-to-end active/pending protocol check for traj_server."""
import time
import argparse

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry, Path
from quadrotor_msgs.msg import PositionCommand
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, HistoryPolicy
from traj_utils.msg import Bspline, TrajectorySwitch, TrajectorySwitchStatus
from visualization_msgs.msg import Marker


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
        self.command_id = None
        self.command = None
        self.path = None
        self.marker = None
        self.command_sub = self.create_subscription(
            PositionCommand, '/position_cmd', self.on_command, self.qos)

    def on_command(self, msg):
        self.command_id = msg.trajectory_id
        self.command = msg

    def on_path(self, msg):
        self.path = msg

    def on_marker(self, msg):
        self.marker = msg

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


def check_rewind(node):
    clock = node.create_publisher(Clock, '/clock', 10)
    assert node.pump_until(lambda: clock.get_subscription_count() > 0)
    clock.publish(Clock(clock=stamp(100.0)))
    node.bspline_pub.publish(spline(1, stamp(100.0)))
    for value in (100.02, 100.04, 100.06):
        clock.publish(Clock(clock=stamp(value)))
        time.sleep(0.04)
    assert node.pump_until(lambda: node.command_id == 1)
    node.create_subscription(Marker, 'planning/active_marker', node.on_marker,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    assert node.pump_until(lambda: node.marker is not None and node.marker.action == Marker.ADD)
    candidate = spline(2, stamp(100.5))
    intent = TrajectorySwitch(action=TrajectorySwitch.OFFER, previous_id=1, trajectory=candidate)
    node.switch_pub.publish(intent)
    assert node.pump_until(lambda: node.status(TrajectorySwitchStatus.READY))
    intent.action = TrajectorySwitch.COMMIT
    node.switch_pub.publish(intent)
    assert node.pump_until(lambda: node.status(TrajectorySwitchStatus.COMMITTED))
    clock.publish(Clock(clock=stamp(90.0)))
    time.sleep(0.04)
    clock.publish(Clock(clock=stamp(90.02)))
    assert node.pump_until(lambda: any(m.state == m.REJECTED and 'backwards' in m.reason
                                      for m in node.statuses)), 'time rewind did not invalidate committed offer'
    assert node.pump_until(lambda: node.marker.action == Marker.DELETE), 'time rewind did not clear the old red curve'
    intent.action = TrajectorySwitch.ACTIVATE
    node.switch_pub.publish(intent)
    assert not node.pump_until(lambda: node.command_id == 2, timeout=0.1)
    node.bspline_pub.publish(spline(3, stamp(90.02)))
    for value in (90.04, 90.06, 90.08):
        clock.publish(Clock(clock=stamp(value)))
        time.sleep(0.04)
    assert node.pump_until(lambda: node.command_id == 3)
    print('PASS: ROS-clock rollback invalidated a committed candidate; fresh immediate trajectory executed')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--clock-rewind', action='store_true')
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
        if args.clock_rewind:
            check_rewind(node)
            return
        odom_pub = node.create_publisher(Odometry, 'odom_world', 10)
        assert node.pump_until(lambda: odom_pub.get_subscription_count() > 0)
        odom = Odometry()
        odom.header.frame_id = 'test'
        odom.header.stamp = node.get_clock().now().to_msg()
        odom.pose.pose.orientation.z = -0.7071067811865476
        odom.pose.pose.orientation.w = 0.7071067811865476
        odom_pub.publish(odom)
        assert odom_pub.wait_for_all_acked()
        time.sleep(0.03)
        now = node.get_clock().now().nanoseconds * 1e-9
        initial = spline(1, stamp(now))
        initial.pos_pts[1].y = initial.pos_pts[2].y = 0.4
        node.bspline_pub.publish(initial)
        assert node.pump_until(lambda: node.command_id == 1)
        assert node.command.yaw < -1.0, 'first heading must be seeded from fresh FAST-LIO when available'
        # Connect after publication; RViz must still get the current curve.
        path_sub = node.create_subscription(Path, 'planning/active_path', node.on_path,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(Marker, 'planning/active_marker', node.on_marker,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        assert node.pump_until(lambda: node.path is not None and node.marker is not None)
        assert node.marker.action == Marker.ADD and node.marker.type == Marker.LINE_STRIP
        assert (node.marker.color.r, node.marker.color.g, node.marker.color.b, node.marker.color.a) == (1., 0., 0., 1.)
        assert node.marker.header == node.path.header
        assert node.marker.points == [p.pose.position for p in node.path.poses]
        assert node.path.header.frame_id == 'test' and len(node.path.poses) > 4
        assert 0.25 < max(p.pose.position.y for p in node.path.poses) < 0.35, 'display must sample the spline'
        initial_path_stamp = node.path.header.stamp
        time.sleep(0.1)
        rclpy.spin_once(node, timeout_sec=0.1)
        candidate_start = node.get_clock().now().nanoseconds * 1e-9 + 1.0 + args.delay_ms*1e-3
        offer = TrajectorySwitch()
        offer.action = TrajectorySwitch.OFFER
        offer.previous_id = 1
        # Two consecutive degenerate interior spans make the derivative
        # undefined. This must be rejected before it can be committed.
        offer.trajectory = spline(2, stamp(candidate_start))
        offer.trajectory.knots = [-1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0]
        node.switch_pub.publish(offer)
        if not node.pump_until(lambda: node.status(TrajectorySwitchStatus.REJECTED)):
            raise RuntimeError('degenerate derivative knots were accepted')
        offer.trajectory = spline(2, stamp(candidate_start))
        node.switch_pub.publish(offer)
        if not node.pump_until(lambda: node.status(TrajectorySwitchStatus.READY)):
            raise RuntimeError('server did not READY the offered candidate')
        # Competing OFFERs and a cross-transaction CANCEL must not replace
        # the READY candidate or allow their trajectory to become active.
        competing = TrajectorySwitch(action=TrajectorySwitch.OFFER, previous_id=1,
                                     trajectory=spline(20, stamp(candidate_start)))
        node.switch_pub.publish(competing)
        assert node.pump_until(lambda: any(m.state == m.REJECTED and m.trajectory_id == 20
                                          for m in node.statuses))
        competing.action = TrajectorySwitch.CANCEL
        node.switch_pub.publish(competing)
        assert node.path.header.stamp == node.marker.header.stamp == initial_path_stamp, \
            'a pending offer replaced the displayed active curve'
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
        assert node.pump_until(lambda: node.command_id == 2), 'output did not switch'
        assert node.pump_until(lambda: node.path.header.stamp != initial_path_stamp and
                               node.marker.header == node.path.header)
        assert all(abs(p.pose.position.y) < 1e-10 for p in node.path.poses)
        active = node.status(TrajectorySwitchStatus.ACTIVE)
        assert (active.stamp.sec, active.stamp.nanosec) > (offer.trajectory.start_time.sec,
                                                          offer.trajectory.start_time.nanosec), \
            'ACTIVE must report actual activation, not its scheduled start'
        # A new immediate hold may arrive on a different topic while a timed
        # activation is in flight. The obsolete candidate must not replace it.
        offer.previous_id = 2
        offer.trajectory = spline(3, stamp(node.get_clock().now().nanoseconds * 1e-9 + 0.5))
        node.switch_pub.publish(offer)
        if not node.pump_until(lambda: any(m.state == m.READY and m.trajectory_id == 3
                                          for m in node.statuses)):
            raise RuntimeError('second candidate was not offered')
        commit.previous_id = 2
        commit.trajectory.traj_id = 3
        node.switch_pub.publish(commit)
        if not node.pump_until(lambda: any(m.state == m.DUE and m.trajectory_id == 3
                                          for m in node.statuses)):
            raise RuntimeError('second candidate did not become due')
        node.bspline_pub.publish(spline(4, stamp(node.get_clock().now().nanoseconds * 1e-9)))
        if not node.pump_until(lambda: node.command_id == 4, timeout=0.1):
            raise RuntimeError('immediate trajectory did not replace the active trajectory')
        activate.previous_id = 2
        activate.trajectory.traj_id = 3
        node.switch_pub.publish(activate)
        if not node.pump_until(lambda: any(m.state == m.REJECTED and m.trajectory_id == 3 and
                                          "id or timing mismatch" in m.reason for m in node.statuses)):
            raise RuntimeError('obsolete activation was not rejected after immediate trajectory')
        # Drop COMMIT deliberately. Even after its start and a late ACTIVATE
        # the uncommitted candidate cannot replace the last immediate spline.
        offer.previous_id = 4
        offer.trajectory = spline(5, stamp(node.get_clock().now().nanoseconds * 1e-9 + 0.25))
        node.switch_pub.publish(offer)
        assert node.pump_until(lambda: any(m.state == m.READY and m.trajectory_id == 5
                                          for m in node.statuses))
        assert node.pump_until(lambda: any(m.state == m.REJECTED and m.trajectory_id == 5
                                          for m in node.statuses))
        activate.previous_id = 4
        activate.trajectory.traj_id = 5
        node.switch_pub.publish(activate)
        assert not node.pump_until(lambda: node.command_id == 5, timeout=0.1)
        assert node.command_id == 4
        print(f'PASS: OFFER -> READY -> COMMIT -> DUE -> ACTIVATE -> ACTIVE (injected handshake delay {args.delay_ms:g} ms)')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

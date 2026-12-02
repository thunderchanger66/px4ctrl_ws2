#!/usr/bin/env python3
"""Bridge Gazebo model truth to a diagnostic ROS topic; no flight commands."""
import argparse
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/world/empty/dynamic_pose/info')
    args = parser.parse_args()
    rclpy.init()
    node = Node('gazebo_base_pose_diagnostics')
    pub = node.create_publisher(PoseStamped, '/diagnostics/gazebo_base_pose', qos_profile_sensor_data)
    gz = GazeboNode()
    snapshots = deque(maxlen=1)

    def on_pose(snapshot):
        models = [p for p in snapshot.pose if p.name.startswith('x500_gimbal_mid360')]
        bases = [p for p in snapshot.pose if p.name == 'base_link']
        if len(models) == 1 and len(bases) == 1:
            snapshots.append((snapshot.header.stamp, models[0], bases[0]))

    def xyz(p):
        return np.array([p.x, p.y, p.z])

    def qmul(left, right):
        aa, bb = left[1:], right[1:]
        return np.r_[left[0] * right[0] - aa @ bb,
                     left[0] * bb + right[0] * aa + np.cross(aa, bb)]

    def publish():
        try:
            stamp, model, base = snapshots.popleft()
        except IndexError:
            return
        if stamp.sec == 0 and stamp.nsec == 0:
            return
        q_model = np.r_[model.orientation.w, xyz(model.orientation)]
        q_base = np.r_[base.orientation.w, xyz(base.orientation)]
        v = qmul(qmul(q_model, np.r_[0.0, xyz(base.position)]), q_model * [1, -1, -1, -1])[1:]
        msg = PoseStamped()
        msg.header.frame_id = 'world'
        msg.header.stamp.sec = stamp.sec
        msg.header.stamp.nanosec = stamp.nsec
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, xyz(model.position) + v)
        q = qmul(q_model, q_base)
        msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = map(float, q)
        pub.publish(msg)

    if not gz.subscribe(Pose_V, args.topic, on_pose):
        raise RuntimeError(f'Unable to subscribe to {args.topic}')
    node.create_timer(0.02, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

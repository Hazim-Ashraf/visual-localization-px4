#!/usr/bin/env python3
"""Align ORB-SLAM3 poses with Gazebo truth and report localization error."""

import csv
from math import degrees, sqrt
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from .pose_math import angular_error_rad, compose, inverse, position_error


def transform_from_pose(message):
    p = message.pose.position
    q = message.pose.orientation
    return ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


class PoseEvaluator(Node):
    def __init__(self):
        super().__init__('pose_evaluator')
        self.declare_parameter('orb_pose_topic', '/orb_slam3/pose')
        self.declare_parameter('ground_truth_topic', '/model/x500_stereo/pose')
        self.declare_parameter('errors_topic', '/visual_localization/errors')
        self.declare_parameter('max_pair_age_sec', 0.05)
        self.declare_parameter('csv_path', '')
        self.declare_parameter('align_on_first_match', True)

        self.max_pair_age_ns = int(self.get_parameter('max_pair_age_sec').value * 1e9)
        self.align_on_first_match = self.get_parameter('align_on_first_match').value
        self.latest_truth = None
        self.world_from_orb = None
        self.count = 0
        self.sum_squared_position = 0.0
        self.sum_squared_angle = 0.0
        self.error_publisher = self.create_publisher(
            Float64MultiArray, self.get_parameter('errors_topic').value, 10)
        self.create_subscription(PoseStamped, self.get_parameter('ground_truth_topic').value,
                                 self.truth_callback, 30)
        self.create_subscription(PoseStamped, self.get_parameter('orb_pose_topic').value,
                                 self.orb_callback, 30)
        self.csv_file = None
        self.csv_writer = None
        csv_path = self.get_parameter('csv_path').value
        if csv_path:
            path = Path(csv_path).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            self.csv_file = path.open('w', newline='', encoding='utf-8')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(['stamp_sec', 'position_error_m', 'attitude_error_deg',
                                      'position_rmse_m', 'attitude_rmse_deg'])
        self.get_logger().info('Waiting for ground truth on %s and ORB pose on %s' % (
            self.get_parameter('ground_truth_topic').value,
            self.get_parameter('orb_pose_topic').value))

    def truth_callback(self, message):
        self.latest_truth = message

    def orb_callback(self, orb_message):
        if self.latest_truth is None:
            return
        orb_stamp = orb_message.header.stamp.sec * 1_000_000_000 + orb_message.header.stamp.nanosec
        truth_stamp = self.latest_truth.header.stamp.sec * 1_000_000_000 + self.latest_truth.header.stamp.nanosec
        if orb_stamp and truth_stamp and abs(orb_stamp - truth_stamp) > self.max_pair_age_ns:
            self.get_logger().debug('Ignoring unsynchronized pose pair')
            return

        orb = transform_from_pose(orb_message)
        truth = transform_from_pose(self.latest_truth)
        if self.world_from_orb is None:
            self.world_from_orb = compose(truth, inverse(orb)) if self.align_on_first_match else ((0., 0., 0.), (0., 0., 0., 1.))
            self.get_logger().info('ORB frame alignment initialized from first synchronized pose pair')
        estimated = compose(self.world_from_orb, orb)
        position = position_error(estimated[0], truth[0])
        angle = degrees(angular_error_rad(estimated[1], truth[1]))
        self.count += 1
        self.sum_squared_position += position ** 2
        self.sum_squared_angle += angle ** 2
        position_rmse = sqrt(self.sum_squared_position / self.count)
        angle_rmse = sqrt(self.sum_squared_angle / self.count)
        self.error_publisher.publish(Float64MultiArray(data=[position, angle, position_rmse, angle_rmse]))
        if self.csv_writer:
            stamp = orb_stamp / 1e9 if orb_stamp else self.get_clock().now().nanoseconds / 1e9
            self.csv_writer.writerow([stamp, position, angle, position_rmse, angle_rmse])
            self.csv_file.flush()

    def destroy_node(self):
        if self.csv_file:
            self.csv_file.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PoseEvaluator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        # rclpy's own signal handling raises ExternalShutdownException (not
        # KeyboardInterrupt) on SIGINT/SIGTERM, having already torn down the
        # context itself -- catching only KeyboardInterrupt let that exception
        # fall through to the unconditional rclpy.shutdown() below, which then
        # crashed with "rcl_shutdown already called" on every Ctrl-C.
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

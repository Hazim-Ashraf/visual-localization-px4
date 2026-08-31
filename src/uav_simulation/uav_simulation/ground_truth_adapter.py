"""Unwrap Gazebo's bridged model odometry into a plain PoseStamped."""
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


class GroundTruthAdapter(Node):
    def __init__(self):
        super().__init__('ground_truth_adapter')
        self.declare_parameter('odometry_topic', '/model/x500_stereo/odometry_with_covariance')
        self.declare_parameter('output_topic', '/model/x500_stereo/pose')
        self.publisher = self.create_publisher(PoseStamped, self.get_parameter('output_topic').value, 10)
        self.create_subscription(Odometry, self.get_parameter('odometry_topic').value, self.callback, 20)

    def callback(self, message):
        pose = PoseStamped()
        pose.header = message.header
        pose.pose = message.pose.pose
        self.publisher.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

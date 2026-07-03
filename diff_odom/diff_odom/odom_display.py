import math

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker

import tf_transformations


class OdomDisplay(Node):

    def __init__(self):
        super().__init__('odom_display')

        self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self.odom_cb,
            10
        )

        self.marker_pub = self.create_publisher(
            Marker,
            '/odom_text',
            10
        )

    def odom_cb(self, msg):

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        _, _, yaw = tf_transformations.euler_from_quaternion(
            [q.x, q.y, q.z, q.w]
        )

        yaw_deg = math.degrees(yaw)

        distance = math.sqrt(x*x + y*y)

        marker = Marker()
        marker.header = msg.header
        marker.ns = "odom_info"
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = 1.0

        marker.scale.z = 0.3

        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0

        marker.text = (
            f"X: {x:.3f} m\n"
            f"Y: {y:.3f} m\n"
            f"Dist: {distance:.3f} m\n"
            f"Yaw: {yaw_deg:.1f} deg"
        )

        self.marker_pub.publish(marker)


def main():
    rclpy.init()
    node = OdomDisplay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

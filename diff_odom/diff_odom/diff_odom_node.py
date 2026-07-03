import rclpy
from rclpy.node import Node

from vesc_msgs.msg import VescStateStamped
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion

import tf_transformations
import math


def quat_from_yaw(yaw):
    q = tf_transformations.quaternion_from_euler(0, 0, yaw)
    return Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])


class DiffOdom(Node):

    def __init__(self):
        super().__init__('diff_odom')

        # ---------------- PARAMETERS ----------------
        self.declare_parameter('wheel_base', 0.39)   # ✅ FIXED (30 cm)
        self.declare_parameter('erpm_per_mps_left', 8000.0)
        self.declare_parameter('erpm_per_mps_right', 8000.0)
        self.declare_parameter('max_speed_mps', 3.0)
        self.wheel_base = self.get_parameter('wheel_base').value
        self.k_l = self.get_parameter('erpm_per_mps_left').value
        self.k_r = self.get_parameter('erpm_per_mps_right').value
        self.max_speed = self.get_parameter('max_speed_mps').value

        # ---------------- STATE ----------------
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.v_left = 0.0
        self.v_right = 0.0

        self.last_time = self.get_clock().now()
        self.initialized = False

        # ---------------- SUBSCRIBERS ----------------
        self.create_subscription(
            VescStateStamped,
            '/sensors/core_left_front',
            self.left_cb,
            10)

        self.create_subscription(
            VescStateStamped,
            '/sensors/core_right_front',
            self.right_cb,
            10)

        # ---------------- PUBLISHERS ----------------
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        # NOTE: TF (odom -> base_link) is published by EKF (publish_tf: true).
        # Do NOT add a TransformBroadcaster here — it would conflict with EKF.

        self.create_timer(0.02, self.update)  # 50 Hz

    # ---------------- CONVERSION ----------------
    def erpm_to_mps(self, erpm, k):
        return erpm / k

    def clamp(self, v):
        return max(min(v, self.max_speed), -self.max_speed)

    # ---------------- CALLBACKS ----------------
    def left_cb(self, msg):
        v = self.erpm_to_mps(msg.state.speed, self.k_l)
        self.v_left = self.clamp(v)

    def right_cb(self, msg):
        # Negate: right motor is mirror-mounted, VESC reports negative ERPM for forward motion.
        # (cmdv_mapper publishes -right duty cycle to this motor)
        v = self.erpm_to_mps(-msg.state.speed, self.k_r)
        self.v_right = self.clamp(v)

    # ---------------- MAIN LOOP ----------------
    def update(self):
        now = self.get_clock().now()

        if not self.initialized:
            self.last_time = now
            self.initialized = True
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt <= 0.001:
            return

        self.last_time = now

        # ---------------- DEBUG----------------
        # self.get_logger().info(
        #     f"L:{self.v_left:.3f}  R:{self.v_right:.3f}"
        # )

        # ---------------- DIFF DRIVE MODEL ----------------
        v = (self.v_left + self.v_right) / 2.0
        w = (self.v_right - self.v_left) / self.wheel_base

        # integrate
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw += w * dt

        # normalize yaw
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))

        # ---------------- ODOM ----------------
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = quat_from_yaw(self.yaw)

        # Pose covariance (row-major 6x6: x, y, z, roll, pitch, yaw)
        # Higher values = less trust in this sensor's pose estimate
        odom.pose.covariance[0]  = 0.05   # x
        odom.pose.covariance[7]  = 0.05   # y
        odom.pose.covariance[35] = 0.05   # yaw

        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w

        # Twist covariance (row-major 6x6: vx, vy, vz, vroll, vpitch, vyaw)
        # High vx covariance = EKF trusts IMU ax more than wheel speed during slip
        odom.twist.covariance[0]  = 0.5    # vx  (high uncertainty due to possible wheel slip)

        self.odom_pub.publish(odom)


def main():
    rclpy.init()
    node = DiffOdom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

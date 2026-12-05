#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


def euler_from_quaternion(x, y, z, w):
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll_x = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else (-1.0 if t2 < -1.0 else t2)
    pitch_y = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw_z = math.atan2(t3, t4)
    return roll_x, pitch_y, yaw_z


class SafetySupervisorNode(Node):
    """Monitors body tilt from IMU and disables motors if the ballbot falls."""

    def __init__(self):
        super().__init__('safety_supervisor')
        self.fall_threshold_rad = math.radians(40.0)
        self.recover_threshold_rad = math.radians(10.0)
        self.motor_enabled = True

        self.sub_imu = self.create_subscription(
            Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data
        )
        self.pub_en = self.create_publisher(Bool, '/motor_enable', 10)
        self.timer = self.create_timer(0.02, self.publish_status)  # 50 Hz
        self.get_logger().info("Safety Supervisor Started (fall limit = 40 deg).")

    def imu_cb(self, msg: Imu):
        q = msg.orientation
        roll, pitch, _ = euler_from_quaternion(q.x, q.y, q.z, q.w)
        max_tilt = max(abs(roll), abs(pitch))

        if self.motor_enabled and max_tilt > self.fall_threshold_rad:
            self.motor_enabled = False
            self.get_logger().warn(
                f"Fall detected (tilt={math.degrees(max_tilt):.1f} deg). Motors DISABLED."
            )
            self.publish_status()
        elif not self.motor_enabled and max_tilt < self.recover_threshold_rad:
            self.motor_enabled = True
            self.get_logger().info(
                f"Robot upright again (tilt={math.degrees(max_tilt):.1f} deg). Motors RE-ENABLED."
            )
            self.publish_status()

    def publish_status(self):
        msg = Bool()
        msg.data = self.motor_enabled
        self.pub_en.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SafetySupervisorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

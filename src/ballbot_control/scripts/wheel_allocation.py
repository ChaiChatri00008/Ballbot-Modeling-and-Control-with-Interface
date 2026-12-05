#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class WheelAllocationNode(Node):
    def __init__(self):
        super().__init__('wheel_allocation')
        self.alpha = np.radians(45.08)
        self.max_effort = 2.5  # Matches wheel_max_effort in ballbot_params.yaml [Nm]

        # Maps virtual torques [Tx (Pitch/+Y), Ty (Roll/+X), Tz (Yaw/+Z)] -> [tau_1, tau_2, tau_3]
        # Satisfies: tau_ball = (r_K / r_W) * [Ty, Tx, Tz]^T in base_link frame
        self.allocation_matrix = np.array([
            [ 0.0,                                    2.0 / (3.0 * np.cos(self.alpha)), -1.0 / (3.0 * np.sin(self.alpha))],
            [ np.sqrt(3) / (3.0 * np.cos(self.alpha)), -1.0 / (3.0 * np.cos(self.alpha)), -1.0 / (3.0 * np.sin(self.alpha))],
            [-np.sqrt(3) / (3.0 * np.cos(self.alpha)), -1.0 / (3.0 * np.cos(self.alpha)), -1.0 / (3.0 * np.sin(self.alpha))]
        ])

        self.sub_virt = self.create_subscription(Twist, '/virtual_accel_cmd', self.virt_cb, 10)
        self.pub_wheel_cmd = self.create_publisher(Float64MultiArray, '/wheel_cmd', 10)
        self.pub_gz_wheel = self.create_publisher(Float64MultiArray, '/wheel_effort_controller/commands', 10)

    def virt_cb(self, msg: Twist):
        u_virtual = np.array([msg.linear.x, msg.linear.y, msg.angular.z])
        u_motors = self.allocation_matrix @ u_virtual
        u_motors = np.clip(u_motors, -self.max_effort, self.max_effort)

        wheel_msg = Float64MultiArray()
        wheel_msg.data = [float(u_motors[0]), float(u_motors[1]), float(u_motors[2])]
        self.pub_wheel_cmd.publish(wheel_msg)
        self.pub_gz_wheel.publish(wheel_msg)


def main(args=None):
    rclpy.init(args=args)
    node = WheelAllocationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

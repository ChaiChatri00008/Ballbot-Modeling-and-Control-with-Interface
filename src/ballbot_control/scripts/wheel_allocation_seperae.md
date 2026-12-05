#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray

class WheelAllocationNode(Node):
    def __init__(self):
        super().__init__('wheel_allocation')
        alpha = np.radians(45.08)
        self.max_effort = 2.0  # Nm, ค่าที่เหมาะสมสำหรับการทดสอบใน Gazebo
        
        self.allocation_matrix = np.array([
            [ 0.0,                           2.0 / (3.0 * np.cos(alpha)), -1.0 / (3.0 * np.sin(alpha))],
            [ np.sqrt(3) / (3.0 * np.cos(alpha)), -1.0 / (3.0 * np.cos(alpha)), -1.0 / (3.0 * np.sin(alpha))],
            [-np.sqrt(3) / (3.0 * np.cos(alpha)), -1.0 / (3.0 * np.cos(alpha)), -1.0 / (3.0 * np.sin(alpha))]
        ])
        #self.ratio = 0.0899759 / 0.035

        self.sub_virt = self.create_subscription(Twist, '/virtual_accel_cmd', self.virt_cb, 10)
        self.pub_wheel_cmd = self.create_publisher(Float64MultiArray, '/wheel_cmd', 10)
        self.pub_gz_wheel = self.create_publisher(Float64MultiArray, '/wheel_effort_controller/commands', 10)

    def virt_cb(self, msg: Twist):
        Tx, Ty, Tz = msg.linear.x, msg.linear.y, msg.angular.z
        u_virtual = np.array([Tx, Ty, Tz])
        u_motors = (self.allocation_matrix @ u_virtual)

        # จำกัดแรงบิดไม่ให้เกินลิมิตของมอเตอร์ใน URDF
        u_motors = np.clip(u_motors, -self.max_effort, self.max_effort)

        wheel_msg = Float64MultiArray()
        wheel_msg.data = [float(u_motors[0]), float(u_motors[1]), float(u_motors[2])]

        # ส่งคำสั่งแรงบิดจริงออกทั้ง /wheel_cmd และเข้าล้อทั้ง 3 ใน Gazebo โดยตรง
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
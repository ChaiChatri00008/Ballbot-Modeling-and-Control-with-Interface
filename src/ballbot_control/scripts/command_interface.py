#!/usr/bin/env python3
# ไฟล์: scripts/command_interface.py
import sys, select, termios, tty
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

MSG = """
=========================================
   Ballbot WASD Control (FRA502)
-----------------------------------------
   W / S : เดินหน้า / ถอยหลัง (Pitch)
   A / D : สไลด์ซ้าย / สไลด์ขวา (Roll)
   Q / E : หมุนซ้าย / หมุนขวา (Yaw)
   Space : หยุดนิ่ง (ทรงตัวอยู่กับที่)
   Ctrl+C: ออกจากโปรแกรม
=========================================
"""

class CommandInterfaceNode(Node):
    def __init__(self):
        super().__init__('command_interface')
        self.pub = self.create_publisher(Twist, '/cmd_vel_gui', 10)

def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    key = sys.stdin.read(1) if rlist else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main(args=None):
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init(args=args)
    node = CommandInterfaceNode()
    print(MSG)
    vx, vy, wz = 0.0, 0.0, 0.0
    try:
        while rclpy.ok():
            key = get_key(settings).lower()
            if key == 'w': vx, vy, wz = 2.5, 0.0, 0.0
            elif key == 's': vx, vy, wz = -2.5, 0.0, 0.0
            elif key == 'a': vx, vy, wz = 0.0, -2.5, 0.0   # สไลด์ซ้าย
            elif key == 'd': vx, vy, wz = 0.0, 2.5, 0.0    # สไลด์ขวา
            elif key == 'q': vx, vy, wz = 0.0, 0.0, 0.8
            elif key == 'e': vx, vy, wz = 0.0, 0.0, -0.8
            elif key == ' ': vx, vy, wz = 0.0, 0.0, 0.0
            elif key == '\x03': break

            msg = Twist()
            msg.linear.x = vx
            msg.linear.y = vy
            msg.angular.z = wz
            node.pub.publish(msg)
    finally:
        node.pub.publish(Twist())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
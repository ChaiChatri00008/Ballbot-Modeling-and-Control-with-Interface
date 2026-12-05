#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class CmdVelMuxNode(Node):
    def __init__(self):
        super().__init__('cmd_vel_mux')
        self.sub_gui = self.create_subscription(Twist, '/cmd_vel_gui', self.gui_cb, 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)

    def gui_cb(self, msg: Twist):
        self.pub_cmd.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMuxNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
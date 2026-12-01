#!/usr/bin/env python3
# This node simply prints to terminal like a talker

import rclpy
from rclpy.node import Node

num = 0

class MyNode(Node):
    def __init__(self, num):
        super().__init__("first_node")
        self.get_logger().info("Hellow from my first Node")
        self.num = 0
        self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):
        self.get_logger().info("Beacon "+ str(self.num))
        self.num += 1

def main(args=None):
    rclpy.init(args=args)
    node = MyNode(num)
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
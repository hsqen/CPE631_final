#!/usr/bin/env python3
"""
Twist -> TwistStamped bridge for Nav2 (Jazzy) + ros_gz_bridge mismatch.

Problem:
  - Nav2 publishes Twist on /cmd_vel (docking_server, collision_monitor, etc.)
  - ros_gz_bridge subscribes /cmd_vel as TwistStamped (Jazzy default)
  - Type mismatch -> robot never receives velocity commands.

Solution:
  This node subscribes /cmd_vel as Twist, wraps it in a TwistStamped header,
  and republishes back on /cmd_vel. The Gazebo bridge then picks it up and
  the robot starts moving.

Run:
  python3 twist_bridge.py
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped


class TwistToTwistStamped(Node):
    def __init__(self):
        super().__init__('twist_to_twist_stamped_bridge')

        # Subscribe to /cmd_vel as Twist (Nav2 publishes here)
        self.sub = self.create_subscription(
            Twist, '/cmd_vel', self.cb, 10)

        # Publish to /cmd_vel as TwistStamped (Gazebo bridge expects this)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        self.get_logger().info('Twist -> TwistStamped bridge running')
        self.get_logger().info('Sub:  /cmd_vel (Twist)')
        self.get_logger().info('Pub:  /cmd_vel (TwistStamped)')

    def cb(self, msg: Twist):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.twist = msg
        self.pub.publish(out)


def main():
    rclpy.init()
    node = TwistToTwistStamped()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()

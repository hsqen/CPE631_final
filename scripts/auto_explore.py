#!/usr/bin/env python3
"""
Simple Frontier-based Auto Exploration for Nav2
Author: for EE631 final project
Usage:
    1. Launch your gazebo + turtlebot
    2. Launch slam_toolbox (online_async)
    3. Launch nav2_bringup navigation_launch.py
    4. Run this script: python3 auto_explore.py
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
import numpy as np
from scipy import ndimage
import math
import random


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')

        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10)

        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        self.current_map = None
        self.is_navigating = False
        self.failed_goals = []  # blacklist for unreachable goals

        self.timer = self.create_timer(5.0, self.explore_step)
        self.get_logger().info('Frontier Explorer started! Waiting for map...')

    def map_callback(self, msg):
        self.current_map = msg

    def find_frontiers(self):
        """Find frontier cells: free cells (0) adjacent to unknown cells (-1)."""
        if self.current_map is None:
            return []

        w = self.current_map.info.width
        h = self.current_map.info.height
        data = np.array(self.current_map.data).reshape((h, w))

        free = (data == 0)
        unknown = (data == -1)

        # Dilate unknown to find free cells next to unknown
        unknown_dilated = ndimage.binary_dilation(unknown)
        frontier = free & unknown_dilated

        # Cluster frontier cells
        labeled, num = ndimage.label(frontier)
        if num == 0:
            return []

        # Get centroid of each cluster (only clusters with >5 cells)
        frontiers = []
        for i in range(1, num + 1):
            cluster = np.argwhere(labeled == i)
            if len(cluster) < 5:
                continue
            cy, cx = cluster.mean(axis=0)
            wx = self.current_map.info.origin.position.x + cx * self.current_map.info.resolution
            wy = self.current_map.info.origin.position.y + cy * self.current_map.info.resolution
            frontiers.append((wx, wy, len(cluster)))

        # Sort by cluster size (biggest = most info gain)
        frontiers.sort(key=lambda f: -f[2])
        return frontiers

    def explore_step(self):
        if self.is_navigating or self.current_map is None:
            return

        frontiers = self.find_frontiers()
        if not frontiers:
            self.get_logger().info('No more frontiers found! Mapping likely complete.')
            return

        # Pick a frontier not in blacklist
        for fx, fy, size in frontiers:
            if any(math.hypot(fx - bx, fy - by) < 0.5 for bx, by in self.failed_goals):
                continue
            self.send_goal(fx, fy)
            return

        self.get_logger().info('All remaining frontiers blacklisted, clearing list.')
        self.failed_goals.clear()

    def send_goal(self, x, y):
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('Nav2 server not available')
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        # random orientation
        yaw = random.uniform(-math.pi, math.pi)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        self.get_logger().info(f'Going to frontier ({x:.2f}, {y:.2f})')
        self.is_navigating = True
        self.current_goal = (x, y)

        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        handle = future.result()
        if not handle.accepted:
            self.is_navigating = False
            return
        result_future = handle.get_result_async()
        result_future.add_done_callback(self.result_cb)

    def result_cb(self, future):
        result = future.result()
        if result.status != 4:  # 4 = SUCCEEDED
            self.failed_goals.append(self.current_goal)
            self.get_logger().warn(f'Goal failed (status={result.status}), blacklisting.')
        self.is_navigating = False


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()

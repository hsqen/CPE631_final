#!/usr/bin/env python3
"""
Social-Aware Potential Field Navigator (EE631 Final Project)

Standalone navigation - does NOT use Nav2.
Implements the Khatib (1986) potential field method extended with
social-aware human repulsion (inspired by Social Force Model).

Inputs:
  /scan  (sensor_msgs/LaserScan)   - LIDAR
  /odom  (nav_msgs/Odometry)       - robot pose
  /goal_pose (geometry_msgs/PoseStamped) - set via RViz "2D Goal Pose"

Output:
  /cmd_vel (geometry_msgs/TwistStamped) - directly drives the robot

Run modes:
  python3 social_navigator.py            # social mode (people repulsion ON)
  python3 social_navigator.py --no-social # baseline mode for comparison

Press Ctrl+C to stop and print metric summary.
"""

import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, TwistStamped
from visualization_msgs.msg import Marker, MarkerArray


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class SocialNavigator(Node):
    def __init__(self, social_mode: bool = True):
        super().__init__('social_navigator')
        self.social_mode = social_mode

        # ----- Tunable parameters -----
        # Goal attraction
        self.K_GOAL = 1.0
        self.GOAL_TOLERANCE = 0.30          # m
        # Obstacle repulsion (walls/static)
        self.K_OBS = 0.8
        self.OBS_INFLUENCE = 1.5            # m, beyond this no force
        # People repulsion (social)
        self.K_PERSON = 2.5                 # stronger than obstacles
        self.PERSON_INFLUENCE = 2.5         # m, larger reach
        # Person detection
        self.PERSON_RADIUS_MIN = 0.10
        self.PERSON_RADIUS_MAX = 0.55
        self.PERSON_GAP = 0.30
        # Velocity limits
        self.MAX_LIN = 0.22
        self.MAX_ANG = 1.0
        # Person encounter threshold
        self.ENCOUNTER_THRESHOLD = 1.5
        self.ENCOUNTER_COOLDOWN = 3.0

        # ----- State -----
        self.goal = None                    # (x, y) in map frame -- here we use odom directly
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.last_pos = None
        self.path_length = 0.0
        self.start_time = None
        self.encounter_count = 0
        self.last_encounter_time = 0.0
        self.min_distances = []
        self.obstacles_local = []           # list of (x, y) in robot frame
        self.people_local = []              # list of (x, y, dist)

        # ----- ROS interfaces -----
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/social_nav/markers', 10)
        self.path_pub = self.create_publisher(Path, '/social_nav/path', 10)
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'

        # Control loop @ 10 Hz
        self.create_timer(0.1, self.control_loop)
        # Metrics print @ 0.2 Hz
        self.create_timer(5.0, self.print_metrics)

        self.get_logger().info(
            f'Social Navigator ready. Mode = {"SOCIAL" if social_mode else "BASELINE"}'
        )
        self.get_logger().info('Send a goal: RViz -> "2D Goal Pose" -> click on map')

    # ---------- Callbacks ----------
    def odom_cb(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        self.robot_yaw = yaw_from_quat(msg.pose.pose.orientation)

        if self.last_pos is not None:
            self.path_length += math.hypot(
                self.robot_x - self.last_pos[0], self.robot_y - self.last_pos[1])
        self.last_pos = (self.robot_x, self.robot_y)

        # Append to path for visualization (every ~10cm to avoid bloat)
        if (not self.path_msg.poses
                or math.hypot(
                    self.robot_x - self.path_msg.poses[-1].pose.position.x,
                    self.robot_y - self.path_msg.poses[-1].pose.position.y) > 0.1):
            ps = PoseStamped()
            ps.header.frame_id = 'odom'
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose = msg.pose.pose
            self.path_msg.poses.append(ps)
            # Limit length to last 500 poses (~50m)
            if len(self.path_msg.poses) > 500:
                self.path_msg.poses.pop(0)
            self.path_msg.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(self.path_msg)

    def goal_cb(self, msg: PoseStamped):
        # NB: we treat goal_pose's x/y as if in odom frame for simplicity
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.start_time = time.time()
        self.path_length = 0.0
        self.encounter_count = 0
        self.min_distances = []
        self.last_pos = None
        # Reset path for new run
        self.path_msg.poses = []
        self.get_logger().info(f'New goal: ({self.goal[0]:.2f}, {self.goal[1]:.2f})')

    def scan_cb(self, msg: LaserScan):
        # Convert scans to local (robot frame) points
        pts = []
        for i, r in enumerate(msg.ranges):
            if math.isinf(r) or math.isnan(r) or r > 5.0 or r < msg.range_min:
                continue
            a = msg.angle_min + i * msg.angle_increment
            pts.append((r * math.cos(a), r * math.sin(a), r))

        if not pts:
            self.obstacles_local = []
            self.people_local = []
            return

        # Cluster by gap
        clusters = [[pts[0]]]
        for p in pts[1:]:
            prev = clusters[-1][-1]
            if math.hypot(p[0] - prev[0], p[1] - prev[1]) < self.PERSON_GAP:
                clusters[-1].append(p)
            else:
                clusters.append([p])

        people = []
        obstacles = []
        for c in clusters:
            xs = [p[0] for p in c]
            ys = [p[1] for p in c]
            width = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
            cx = sum(xs) / len(xs)
            cy = sum(ys) / len(ys)
            d = math.hypot(cx, cy)
            if (3 <= len(c) <= 60
                    and self.PERSON_RADIUS_MIN < width < self.PERSON_RADIUS_MAX):
                people.append((cx, cy, d))
            else:
                # Sample obstacle points (every Nth point to avoid overload)
                obstacles.extend([(p[0], p[1]) for p in c[::3]])

        self.people_local = people
        self.obstacles_local = obstacles

        # Encounter tracking
        if people:
            min_d = min(p[2] for p in people)
            self.min_distances.append(min_d)
            now = time.time()
            if (min_d < self.ENCOUNTER_THRESHOLD
                    and now - self.last_encounter_time > self.ENCOUNTER_COOLDOWN):
                self.encounter_count += 1
                self.last_encounter_time = now
                self.get_logger().info(
                    f'Encounter #{self.encounter_count}, dist={min_d:.2f} m')

        self.publish_markers()

    # ---------- Control law (Potential Field) ----------
    def control_loop(self):
        if self.goal is None:
            self.publish_zero()
            return

        gx_world = self.goal[0]
        gy_world = self.goal[1]
        dx_world = gx_world - self.robot_x
        dy_world = gy_world - self.robot_y
        dist_to_goal = math.hypot(dx_world, dy_world)

        if dist_to_goal < self.GOAL_TOLERANCE:
            self.get_logger().info(f'Goal reached! Path = {self.path_length:.2f} m')
            self.publish_zero()
            self.goal = None
            return

        # Transform goal direction to robot frame
        cos_y = math.cos(-self.robot_yaw)
        sin_y = math.sin(-self.robot_yaw)
        gx_local = cos_y * dx_world - sin_y * dy_world
        gy_local = sin_y * dx_world + cos_y * dy_world

        # ----- Force accumulation -----
        # Attractive (goal)
        fx = self.K_GOAL * gx_local / max(dist_to_goal, 0.1)
        fy = self.K_GOAL * gy_local / max(dist_to_goal, 0.1)

        # Repulsive (static obstacles)
        for ox, oy in self.obstacles_local:
            d = math.hypot(ox, oy)
            if d < self.OBS_INFLUENCE and d > 0.05:
                strength = self.K_OBS * (1.0 / d - 1.0 / self.OBS_INFLUENCE) / (d * d)
                fx -= strength * ox / d
                fy -= strength * oy / d

        # Repulsive (people) - only in social mode
        if self.social_mode:
            for px, py, d in self.people_local:
                if d < self.PERSON_INFLUENCE and d > 0.05:
                    strength = self.K_PERSON * (1.0 / d - 1.0 / self.PERSON_INFLUENCE) / (d * d)
                    fx -= strength * px / d
                    fy -= strength * py / d

        # ----- Convert force vector to twist -----
        # Heading error wrt force direction
        force_angle = math.atan2(fy, fx)

        # Angular velocity proportional to heading error
        ang = max(-self.MAX_ANG, min(self.MAX_ANG, 1.5 * force_angle))

        # Linear velocity: scale by alignment (only go forward when roughly facing target)
        forward_align = max(0.0, math.cos(force_angle))
        lin = self.MAX_LIN * forward_align

        # Slow down near goal
        if dist_to_goal < 1.0:
            lin *= dist_to_goal

        # Slow down if person very close (extra safety even with potential field)
        if self.social_mode and self.people_local:
            min_pd = min(p[2] for p in self.people_local if p[0] > -0.3) \
                if any(p[0] > -0.3 for p in self.people_local) else 999
            if min_pd < 0.8:
                lin = 0.0  # full stop
            elif min_pd < 1.5:
                lin *= 0.5

        self.publish_cmd(lin, ang)

    # ---------- Publishing ----------
    def publish_cmd(self, lin: float, ang: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(lin)
        msg.twist.angular.z = float(ang)
        self.cmd_pub.publish(msg)

    def publish_zero(self):
        self.publish_cmd(0.0, 0.0)

    def publish_markers(self):
        ma = MarkerArray()
        clear = Marker()
        clear.header.frame_id = 'base_link'
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)

        # People markers (red cylinders)
        for i, (x, y, _) in enumerate(self.people_local):
            m = Marker()
            m.header.frame_id = 'base_link'
            m.header.stamp = self.get_clock().now().to_msg()
            m.id = i + 1
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(x)
            m.pose.position.y = float(y)
            m.pose.position.z = 0.5
            m.pose.orientation.w = 1.0
            m.scale.x = 0.5
            m.scale.y = 0.5
            m.scale.z = 1.0
            m.color.a = 0.6
            m.color.r = 1.0
            m.lifetime.sec = 1
            ma.markers.append(m)

        # Goal marker (green sphere)
        if self.goal is not None:
            g = Marker()
            g.header.frame_id = 'odom'
            g.header.stamp = self.get_clock().now().to_msg()
            g.id = 999
            g.type = Marker.SPHERE
            g.action = Marker.ADD
            g.pose.position.x = float(self.goal[0])
            g.pose.position.y = float(self.goal[1])
            g.pose.position.z = 0.2
            g.pose.orientation.w = 1.0
            g.scale.x = g.scale.y = g.scale.z = 0.4
            g.color.a = 0.8
            g.color.g = 1.0
            ma.markers.append(g)

        self.marker_pub.publish(ma)

    # ---------- Metrics ----------
    def print_metrics(self):
        if self.start_time is None:
            return
        elapsed = time.time() - self.start_time
        avg_min = (sum(self.min_distances) / len(self.min_distances)
                   if self.min_distances else float('nan'))
        self.get_logger().info(
            f'[METRICS] t={elapsed:.1f}s  path={self.path_length:.2f}m  '
            f'encounters={self.encounter_count}  avg_min_dist_to_human={avg_min:.2f}m'
        )

    def print_summary(self):
        if self.start_time is None:
            print('\nNo goal was sent during this run.')
            return
        elapsed = time.time() - self.start_time
        avg_min = (sum(self.min_distances) / len(self.min_distances)
                   if self.min_distances else float('nan'))
        print('\n' + '=' * 60)
        print(f'EXPERIMENT SUMMARY  (mode = {"SOCIAL" if self.social_mode else "BASELINE"})')
        print('=' * 60)
        print(f'  Total time:                {elapsed:.2f} s')
        print(f'  Total path length:         {self.path_length:.2f} m')
        print(f'  People encounters (<1.5m): {self.encounter_count}')
        print(f'  Avg min distance to human: {avg_min:.2f} m')
        print(f'  Average speed:             {self.path_length / max(elapsed, 0.001):.2f} m/s')
        print('=' * 60)


def main():
    social_mode = '--no-social' not in sys.argv
    rclpy.init()
    node = SocialNavigator(social_mode=social_mode)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.print_summary()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

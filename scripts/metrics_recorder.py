#!/usr/bin/env python3
"""
Performance Metrics Recorder for EE631 Final Project.

Records during a navigation run:
  - Path length (from /odom)
  - Elapsed time
  - Number of human encounters (from /scan clustering)
  - Minimum & average distance to humans

Usage:
  python3 metrics_recorder.py --run-id nav2_dwb_dynamic_1
  
  (then send goal in another terminal)
  
  Press Ctrl+C to save and exit.
"""

import argparse
import csv
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class MetricsRecorder(Node):
    def __init__(self, run_id: str, output_dir: str):
        super().__init__('metrics_recorder')
        self.run_id = run_id
        self.output_dir = Path(output_dir).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.csv_path = self.output_dir / 'metrics.csv'

        self.start_time = time.time()
        self.last_pos = None
        self.path_length = 0.0
        self.encounters = 0
        self.last_encounter_time = 0.0
        self.min_distances = []
        self.min_dist_overall = float('inf')

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_timer(5.0, self.print_metrics)

        self.get_logger().info(f'Recording: "{run_id}" -> {self.csv_path}')

    def odom_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self.last_pos is not None:
            self.path_length += math.hypot(x - self.last_pos[0], y - self.last_pos[1])
        self.last_pos = (x, y)

    def scan_cb(self, msg: LaserScan):
        pts = []
        for i, r in enumerate(msg.ranges):
            if math.isinf(r) or math.isnan(r) or r > 5.0 or r < msg.range_min:
                continue
            a = msg.angle_min + i * msg.angle_increment
            pts.append((r * math.cos(a), r * math.sin(a), r))
        if not pts:
            return
        clusters = [[pts[0]]]
        for p in pts[1:]:
            prev = clusters[-1][-1]
            if math.hypot(p[0] - prev[0], p[1] - prev[1]) < 0.3:
                clusters[-1].append(p)
            else:
                clusters.append([p])
        people = []
        for c in clusters:
            if not (3 <= len(c) <= 60):
                continue
            xs = [p[0] for p in c]
            ys = [p[1] for p in c]
            width = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
            if 0.10 < width < 0.55:
                cx = sum(xs) / len(xs)
                cy = sum(ys) / len(ys)
                people.append(math.hypot(cx, cy))
        if people:
            min_d = min(people)
            self.min_distances.append(min_d)
            self.min_dist_overall = min(self.min_dist_overall, min_d)
            now = time.time()
            if min_d < 1.5 and now - self.last_encounter_time > 3.0:
                self.encounters += 1
                self.last_encounter_time = now
                self.get_logger().info(f'Encounter #{self.encounters} (dist={min_d:.2f}m)')

    def print_metrics(self):
        elapsed = time.time() - self.start_time
        avg = sum(self.min_distances) / len(self.min_distances) if self.min_distances else float('nan')
        self.get_logger().info(
            f'[t={elapsed:.1f}s] path={self.path_length:.2f}m  enc={self.encounters}  '
            f'avg_min={avg:.2f}m  closest={self.min_dist_overall:.2f}m')

    def save_csv(self):
        elapsed = time.time() - self.start_time
        avg = sum(self.min_distances) / len(self.min_distances) if self.min_distances else float('nan')
        closest = self.min_dist_overall if self.min_dist_overall != float('inf') else float('nan')
        avg_speed = self.path_length / max(elapsed, 0.001)
        header = ['run_id', 'duration_s', 'path_length_m', 'avg_speed_mps',
                  'encounters', 'avg_min_dist_human_m', 'closest_dist_human_m']
        row = [self.run_id, f'{elapsed:.2f}', f'{self.path_length:.2f}',
               f'{avg_speed:.3f}', self.encounters, f'{avg:.2f}', f'{closest:.2f}']
        write_header = not self.csv_path.exists()
        with open(self.csv_path, 'a', newline='') as f:
            w = csv.writer(f)
            if write_header:
                w.writerow(header)
            w.writerow(row)
        print('\n' + '=' * 60)
        print(f'RUN COMPLETE: {self.run_id}')
        print('=' * 60)
        for k, v in zip(header, row):
            print(f'  {k:25s}: {v}')
        print('=' * 60)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--output', default='~/ee631_final/results')
    args = parser.parse_args()

    rclpy.init()
    node = MetricsRecorder(args.run_id, args.output)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_csv()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""
F1TENTH Disparity Extender controller for SaoPaulo map.
ROS 2 Humble: /scan, /ego_racecar/odom -> /drive, /lap_info.
Maximum target speed: 15.56 m/s (56 km/h), safety limits may reduce it.
"""

import math
import time
import json

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import String


class ReactiveDisparity(Node):
    def __init__(self):
        super().__init__('follow_gap_controller')

        # Speed and vehicle limits
        self.max_speed = 15.56
        self.min_speed = 1.5
        self.max_steering = 0.4189
        # Opponent tracking for overtaking
        self.ego_x = None
        self.ego_y = None
        self.ego_yaw = None
        self.opponent_poses = {}

        self.overtake_range = 12.0
        self.overtake_corridor = 1.5
        # Disparity Extender / safety geometry
        self.car_width = 0.30
        self.safety_margin = 0.20
        self.disparity_threshold = 0.50
        self.max_lidar_range = 30.0
        self.fov_deg = 90.0
        self.gap_tolerance = 0.25
        self.stop_dist = 0.50
        self.emergency_distance = 0.30

        # Steering
        self.steer_gain = 0.90
        self.steer_alpha = 0.70
        self.last_steering = 0.0

        # Speed planning: values are simulation assumptions, not guarantees
        self.lat_accel = 4.0
        self.decel = 4.0
        self.front_decel = 4.0
        self.front_half_angle_deg = 6.0
        self.curv_alpha = 0.50
        self.kappa_filtered = 0.0

        # Lap counting (10 laps)
        self.target_laps = 10
        self.arm_distance = 5.0
        self.gate_lateral_tolerance = 2.0
        self.gate_heading_tolerance = 0.50
        self.min_lap_distance = 50.0
        self.start_x = None
        self.start_y = None
        self.start_yaw = None
        self.prev_x = None
        self.prev_y = None
        self.total_distance = 0.0
        self.last_lap_distance = 0.0
        self.gate_armed = False
        self.lap_count = 0
        self.lap_times = []
        self.start_time = None
        self.last_lap_time = None
        self.odom_received = False
        self.finished = False

        self.last_scan_time = None
        self.scan_timeout = 0.5

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, '/drive', 10)
        self.lap_info_pub = self.create_publisher(
            String, '/lap_info', 10)
        self.create_subscription(LaserScan, '/scan', self.lidar_callback, 10)
        self.create_subscription(
            Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        for opponent_name, topic in [
            ('OPP', '/opp_racecar/odom'),
            ('OPP2', '/opp2_racecar/odom'),
            ('OPP3', '/opp3_racecar/odom'),
        ]:
            self.create_subscription(
                Odometry,
                topic,
                lambda msg, name=opponent_name:
                    self.opponent_odom_callback(msg, name),
                10
            )
        self.create_timer(0.05, self.watchdog)

        self.get_logger().info(
            'Disparity Extender controller ready | target max speed 15.56 m/s')

    def publish_drive(self, speed, steering):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)
        self.drive_pub.publish(msg)

    def watchdog(self):
        if (self.last_scan_time is None or
                time.monotonic() - self.last_scan_time > self.scan_timeout):
            self.publish_drive(0.0, 0.0)

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x, y = float(p.x), float(p.y)

        self.ego_x = x
        self.ego_y = y
        self.ego_yaw = yaw

        if self.finished:
            return

        if self.start_x is None:
            self.start_x, self.start_y, self.start_yaw = x, y, yaw
            now = time.monotonic()
            self.start_time = now
            self.last_lap_time = now
            self.prev_x, self.prev_y = x, y
            self.odom_received = True
            self.get_logger().info(
                f'Virtual start gate set at ({x:.2f}, {y:.2f}), yaw={yaw:.2f}')
            return

        dist_step = math.hypot(x - self.prev_x, y - self.prev_y)
        self.total_distance += dist_step
        dx, dy = x - self.start_x, y - self.start_y
        dist_start = math.hypot(dx, dy)
        yaw_diff = math.atan2(
            math.sin(yaw - self.start_yaw),
            math.cos(yaw - self.start_yaw))

        if dist_start > self.arm_distance:
            self.gate_armed = True

        crossed = (
            self.gate_armed
            and dist_start <= self.gate_lateral_tolerance
            and abs(yaw_diff) <= self.gate_heading_tolerance
            and self.total_distance - self.last_lap_distance >= self.min_lap_distance
        )

        if crossed:
            self.gate_armed = False
            self.lap_count += 1
            self.last_lap_distance = self.total_distance
            now = time.monotonic()
            lap_elapsed = now - self.last_lap_time
            total_elapsed = now - self.start_time
            self.last_lap_time = now
            self.lap_times.append(lap_elapsed)

            out = String()
            out.data = json.dumps({
                'lap': self.lap_count,
                'target_laps': self.target_laps,
                'lap_time': lap_elapsed,
                'total_time': total_elapsed,
                'lap_times': self.lap_times,
                'finished': self.lap_count >= self.target_laps
            })
            self.lap_info_pub.publish(out)
            self.get_logger().info(
                f'Lap {self.lap_count}/{self.target_laps} | '
                f'Lap time: {lap_elapsed:.2f} s | Total: {total_elapsed:.2f} s')

            if self.lap_count >= self.target_laps:
                self.finished = True
                self.publish_drive(0.0, 0.0)
                self.get_logger().info(
                    f'10 LAPS COMPLETED! CAR STOPPED! Total: {total_elapsed:.2f} s')

        self.prev_x, self.prev_y = x, y
        self.odom_received = True
    def opponent_odom_callback(self, msg, name):
        p = msg.pose.pose.position
        self.opponent_poses[name] = (float(p.x), float(p.y))

    def get_overtake_side(self):
        if self.ego_x is None or self.ego_yaw is None:
            return 0

        nearest = None

        for name, (ox, oy) in self.opponent_poses.items():
            dx = ox - self.ego_x
            dy = oy - self.ego_y

            longitudinal = (
                math.cos(self.ego_yaw) * dx
                + math.sin(self.ego_yaw) * dy
            )

            lateral = (
                -math.sin(self.ego_yaw) * dx
                + math.cos(self.ego_yaw) * dy
            )

            if 0.8 < longitudinal < self.overtake_range:
                if abs(lateral) < self.overtake_corridor:
                    if nearest is None or longitudinal < nearest[0]:
                        nearest = (longitudinal, lateral)

        if nearest is None:
            return 0

        lateral = nearest[1]

        if lateral > 0.25:
            return -1  # Vượt bên phải

        if lateral < -0.25:
            return 1   # Vượt bên trái

        return 0       # Ở giữa: để LiDAR tự chọn

    def lidar_callback(self, scan):
        self.last_scan_time = time.monotonic()
        if self.finished or not self.odom_received:
            self.publish_drive(0.0, 0.0)
            return

        ranges = np.asarray(scan.ranges, dtype=np.float32)
        if ranges.size < 10 or scan.angle_increment == 0.0:
            self.publish_drive(0.0, 0.0)
            return

        ranges[~np.isfinite(ranges)] = scan.range_max
        ranges[ranges <= 0.0] = scan.range_max
        ranges = np.clip(ranges, scan.range_min, min(scan.range_max, self.max_lidar_range))

        angles = scan.angle_min + np.arange(ranges.size) * scan.angle_increment
        fov = math.radians(self.fov_deg)
        roi = np.where(np.abs(angles) <= fov)[0]
        if roi.size < 5:
            self.publish_drive(0.0, 0.0)
            return

        i0, i1 = int(roi[0]), int(roi[-1])
        r_roi = ranges[i0:i1 + 1].copy()
        a_roi = angles[i0:i1 + 1]

        # Emergency response to a very close return in the forward sector.
        forward = np.where(np.abs(a_roi) <= math.radians(10.0))[0]
        if forward.size and float(np.min(r_roi[forward])) < self.emergency_distance:
            self.publish_drive(0.0, 0.0)
            self.get_logger().warn('Emergency stop: close obstacle')
            return

        # Disparity extender: extend nearer side of each range discontinuity.
        proc = r_roi.copy()
        half_width = self.car_width / 2.0 + self.safety_margin
        inc = abs(float(scan.angle_increment))
        if inc <= 1e-6:
            self.publish_drive(0.0, 0.0)
            return

        diffs = np.abs(np.diff(r_roi))
        for k in np.where(diffs > self.disparity_threshold)[0]:
            left, right = float(r_roi[k]), float(r_roi[k + 1])
            if left < right:
                near, start = left, k + 1
                count = int(math.ceil(math.atan2(half_width, max(near, 0.05)) / inc))
                stop = min(proc.size, start + count)
                proc[start:stop] = np.minimum(proc[start:stop], near)
            else:
                near, stop = right, k
                count = int(math.ceil(math.atan2(half_width, max(near, 0.05)) / inc))
                start = max(0, stop - count + 1)
                proc[start:stop + 1] = np.minimum(proc[start:stop + 1], near)

        # Smooth the processed scan modestly; keep edges bounded.
        seg = np.convolve(proc, np.ones(5, dtype=np.float32) / 5.0, mode='same')

        # Select a near-maximum contiguous opening, then bias its centre toward
        # the straight-ahead direction and the previous steering command.
        max_val = float(np.max(seg))
        good = seg >= max_val - self.gap_tolerance
        center = seg.size // 2
        candidates = []
        padded = np.concatenate(([False], good, [False]))
        transitions = np.diff(padded.astype(np.int8))
        starts = np.where(transitions == 1)[0]
        ends = np.where(transitions == -1)[0] - 1
        for s, e in zip(starts, ends):
            target_idx = (int(s) + int(e)) // 2
            theta = float(a_roi[target_idx])
            # Score near-maximum regions: length, forward direction,
            # and continuity with the preceding steering command.
            length = int(e - s + 1)
            score = (
                0.45 * (length / max(seg.size, 1))
                + 0.35 * (1.0 - min(abs(theta) / fov, 1.0))
                + 0.20 * (1.0 - min(abs(theta - self.last_steering) /
                                     self.max_steering, 1.0))
            )
            candidates.append((score, target_idx))
        if not candidates:
            self.publish_drive(0.0, 0.0)
            return

        overtake_side = self.get_overtake_side()

        if overtake_side != 0:
            preferred = [
                item for item in candidates
                if (a_roi[item[1]] * overtake_side) > 0.05
            ]

            if preferred:
                candidates = preferred

        target_idx = max(candidates, key=lambda item: item[0])[1]
        target_angle = float(a_roi[target_idx])
        target_angle = float(np.clip(
            target_angle, -self.max_steering, self.max_steering))

        raw_steering = float(np.clip(
            self.steer_gain * target_angle,
            -self.max_steering, self.max_steering))
        steering = (
            self.steer_alpha * raw_steering
            + (1.0 - self.steer_alpha) * self.last_steering
        )
        steering = float(np.clip(
            steering, -self.max_steering, self.max_steering))
        self.last_steering = steering

        # Approximate target-point curvature and speed constraints.
        free_dist = max(float(seg[target_idx]), 0.5)
        curvature = 2.0 * abs(math.sin(target_angle)) / free_dist
        self.kappa_filtered = (
            self.curv_alpha * curvature
            + (1.0 - self.curv_alpha) * self.kappa_filtered
        )
        v_corner = math.sqrt(self.lat_accel / max(self.kappa_filtered, 1e-3))
        v_path = math.sqrt(max(
            0.0, 2.0 * self.decel * (free_dist - self.stop_dist)))

        front_half = math.radians(self.front_half_angle_deg)
        front_idx = np.where(np.abs(angles) <= front_half)[0]

        front_dist = (
            float(np.min(ranges[front_idx]))
            if front_idx.size else free_dist
        )

        front_dist = max(front_dist, 0.0)

        v_front = math.sqrt(max(
            0.0,
            2.0 * self.front_decel * (front_dist - self.stop_dist)
        ))

        speed = min(self.max_speed, v_corner, v_path, v_front)

        if speed > 0.0:
            speed = max(0.0, speed)
        self.publish_drive(speed, steering)
        self.get_logger().info(
            f'Lap {self.lap_count}/{self.target_laps} | '
            f'Speed: {speed:.2f} m/s | Steering: {steering:.3f} rad | '
            f'Corner: {v_corner:.2f} | PathLimit: {v_path:.2f} | '
            f'FrontLimit: {v_front:.2f} | '
            f'Path: {free_dist:.2f} m | Front: {front_dist:.2f} m',
            throttle_duration_sec=0.5)


def main(args=None):
    rclpy.init(args=args)
    node = ReactiveDisparity()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_drive(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

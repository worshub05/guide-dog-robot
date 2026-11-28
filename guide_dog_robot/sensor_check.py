#!/usr/bin/env python3
"""
Day 1 sensor check: are all sensors alive, at the right rate, and do they see what they should?

Subscribes /scan (LiDAR), /odom (wheel odometry) and /depth_camera/depth_image (depth camera)
and every 2 s prints one line per sensor:
  rate            messages per second (LiDAR should be ~10 Hz, odometry ~50 Hz, depth camera ~15 Hz)
  LiDAR           closest obstacle in front (+-15 degrees) and its direction
  odometry        position, heading and speed
  depth camera    closest point straight ahead on the image's middle column, and whether the floor
                  just in front is where it should be (a drop or a step would change it)

  ros2 run guide_dog_robot sensor_check.py
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, LaserScan


class SensorCheck(Node):
    def __init__(self):
        super().__init__('sensor_check')
        self.count = {'scan': 0, 'odom': 0, 'depth': 0}
        self.scan, self.odom, self.depth = None, None, None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Image, '/depth_camera/depth_image', self.on_depth, qos_profile_sensor_data)
        self.period = 2.0
        self.create_timer(self.period, self.report)
        self.get_logger().info('sensor check running: drive the robot around and watch the numbers')

    def on_scan(self, msg):
        self.count['scan'] += 1
        self.scan = msg

    def on_odom(self, msg):
        self.count['odom'] += 1
        self.odom = msg

    def on_depth(self, msg):
        self.count['depth'] += 1
        self.depth = msg

    def lidar_front(self):
        """(distance, angle in degrees) of the closest return within +-15 degrees of straight ahead."""
        s = self.scan
        r = np.asarray(s.ranges, dtype=float)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > s.range_min) & (r < s.range_max) & (np.abs(ang) < math.radians(15))
        if not ok.any():
            return math.inf, 0.0
        i = np.argmin(np.where(ok, r, np.inf))
        return float(r[i]), math.degrees(float(ang[i]))

    def depth_centre(self):
        """Closest depth on the middle column of the image, and the depth at the bottom (floor) row."""
        m = self.depth
        if m.encoding != '32FC1':
            return None, None
        img = np.frombuffer(bytes(m.data), dtype=np.float32).reshape(m.height, m.width)
        col = img[:, m.width // 2]
        col = col[np.isfinite(col)]
        bottom = img[m.height - 5, m.width // 2]
        return (float(col.min()) if col.size else math.inf), float(bottom)

    def report(self):
        rates = {k: v / self.period for k, v in self.count.items()}
        self.count = {k: 0 for k in self.count}
        lines = [f'rates: LiDAR {rates["scan"]:.0f} Hz, odometry {rates["odom"]:.0f} Hz, '
                 f'depth camera {rates["depth"]:.0f} Hz']
        if self.scan is not None:
            d, a = self.lidar_front()
            lines.append(f'LiDAR: closest ahead {d:.2f} m at {a:+.0f} deg')
        else:
            lines.append('LiDAR: ❌ no /scan')
        if self.odom is not None:
            p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            lines.append(f'odometry: x {p.x:.2f} m, y {p.y:.2f} m, heading {math.degrees(yaw):+.0f} deg, '
                         f'speed {self.odom.twist.twist.linear.x:.2f} m/s')
        else:
            lines.append('odometry: ❌ no /odom')
        if self.depth is not None:
            near, floor = self.depth_centre()
            if near is None:
                lines.append(f'depth camera: unexpected encoding {self.depth.encoding}')
            else:
                lines.append(f'depth camera: closest on the centre line {near:.2f} m, floor just ahead {floor:.2f} m '
                             f'(about 0.14 m on a flat floor)')
        else:
            lines.append('depth camera: ❌ no /depth_camera/depth_image')
        self.get_logger().info('\n  ' + '\n  '.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = SensorCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()
    def depth_ahead(self):
        """
        Turn the middle fifth of the depth image into 3D points in the robot's frame and classify them.
        Returns dict(obstacle=(distance from the front, height) or None, drop=distance or None,
        floor=share of pixels that are floor, too_close=share closer than the camera's 0.1 m minimum).
        """
        m = self.depth
        if m.encoding != '32FC1':
            return None
        img = np.frombuffer(bytes(m.data), dtype=np.float32).reshape(m.height, m.width)
        H, W = img.shape
        if self.K is not None:
            fx, fy, cx, cy = self.K
        else:                               # from the URDF: 424 x 240 pixels, 1.5 rad horizontal view
            fx = fy = (W / 2) / math.tan(1.5 / 2)
            cx, cy = W / 2, H / 2
        u = np.arange(int(W * 0.4), int(W * 0.6))[None, :]
        v = np.arange(H)[:, None]
        d = img[:, u[0]].astype(float)
        too_close = float(np.mean(np.isneginf(d)))
        ok = np.isfinite(d) & (d > 0)
        d = np.where(ok, d, np.nan)
        # optical frame (x right, y down, z forward) -> camera body (x forward, y left, z up)
        xc, yc, zc = d, -(u - cx) / fx * d, -(v - cy) / fy * d
        # camera body -> robot: tilted down by CAM_PITCH, then the mounting offset
        c, s_ = math.cos(CAM_PITCH), math.sin(CAM_PITCH)
        x = c * xc + s_ * zc + CAM_X
        h = -s_ * xc + c * zc + CAM_Z + BASE_Z          # height above the floor
        near = ok & (np.abs(yc) < HALF_WIDTH)
        obst, drop = near & (h > STEP), near & (h < -STEP)
        res = dict(obstacle=None, drop=None, too_close=too_close,
                   floor=float(np.mean(near & ~obst & ~drop)) if near.any() else 0.0)
        if obst.any():
            x_near = float(np.nanmin(np.where(obst, x, np.nan)))
            close = obst & (x < x_near + 0.10)                  # the obstacle's front, any height
            res['obstacle'] = (x_near - FRONT, float(np.nanmax(np.where(close, h, np.nan))))
        if drop.any():
            # the lower floor behind an edge is hidden by the edge itself, so the step is where the
            # floor in front of it ends, not where the first lower point is seen
            x_low = float(np.nanmin(np.where(drop, x, np.nan)))
            floor_before = near & ~obst & ~drop & (x < x_low)
            edge = float(np.nanmax(np.where(floor_before, x, np.nan))) if floor_before.any() else x_low
            res['drop'] = edge - FRONT
        return res

    def report(self):
        rates = {k: v / self.period for k, v in self.count.items()}
        self.count = {k: 0 for k in self.count}
        lines = [f'rates: LiDAR {rates["scan"]:.0f} Hz, odometry {rates["odom"]:.0f} Hz, '
                 f'depth camera {rates["depth"]:.0f} Hz']
        if self.scan is not None:
            d, a = self.lidar_front()
            lines.append(f'LiDAR: closest ahead {d:.2f} m at {a:+.0f} deg')
        else:
            lines.append('LiDAR: ❌ no /scan')
        if self.odom is not None:
            p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            lines.append(f'odometry: x {p.x:.2f} m, y {p.y:.2f} m, heading {math.degrees(yaw):+.0f} deg, '
                         f'speed {self.odom.twist.twist.linear.x:.2f} m/s')
        else:
            lines.append('odometry: ❌ no /odom')
        if self.depth is not None:
            r = self.depth_ahead()
            if r is None:
                lines.append(f'depth camera: unexpected encoding {self.depth.encoding}')
            else:
                ob = 'none' if r['obstacle'] is None else f'{r["obstacle"][0]:.2f} m ahead ({100 * r["obstacle"][1]:.0f} cm high)'
                dr = 'none' if r['drop'] is None else f'{r["drop"]:.2f} m ahead'
                lines.append(f'depth camera: obstacle {ob}, drop {dr}, floor {100 * r["floor"]:.0f}% of the view'
                             + (f', {100 * r["too_close"]:.0f}% closer than 0.1 m' if r['too_close'] > 0.05 else ''))
        else:
            lines.append('depth camera: ❌ no /depth_camera/depth_image')
        self.get_logger().info('\n  ' + '\n  '.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = SensorCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()

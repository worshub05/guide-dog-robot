#!/usr/bin/env python3
"""Check that the sensors see what the Day 14 geometry says they should.

    python3 scripts/check_sensors.py       (with the workspace sourced)

Publishing is not seeing. This samples one depth image and one laser scan while the dog stands on an
empty floor, and compares them against robo_dog/sensing.py:

  depth: Gazebo's depth image reports Z-DEPTH, the distance along the camera's optical axis, not the
         Euclidean range to the point. For a ray `a` below horizontal with the optical axis `t` below
         horizontal, a floor hit therefore reads height * cos(a - t) / sin(a). Getting this wrong is
         obvious at the bottom of the frame, where a Euclidean range could never be less than the
         camera's own height but a Z-depth can. Above the horizon there is nothing, which arrives as
         infinity or not-a-number.

         The camera height is taken from /odom, which measures the body height from the stance feet.
         A CROUCHED dog sits 0.10 m lower than a standing one, which is enough to make every reading
         look wrong, so run `stand` or `walk` first and this script will use the real height.

  scan:  an empty floor should return nothing at all. Any CLOSE return is the dog seeing itself. The
         LiDAR plane sits at 0.38 m and the dog's own head occupies 0.38 to 0.48 m, so a return
         straight ahead at about 0.3 m would be the head, which would blind the mapper forwards.
"""
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, LaserScan

from robo_dog.sensing import (CAMERA_MOUNT_Z, CAMERA_TILT, CAMERA_VFOV, LIDAR_MOUNT_Z, floor_view)

TRUNK_FALLBACK = 0.28      # m, a standing dog, if /odom is not running


def expected_z_depth(angle_below_horizon, height, tilt=CAMERA_TILT):
    """What a floor hit reads in a Gazebo depth image: Z along the optical axis, not a range."""
    if angle_below_horizon <= 1e-6:
        return float('inf')
    return height * math.cos(angle_below_horizon - tilt) / math.sin(angle_below_horizon)


class Check(Node):
    def __init__(self):
        super().__init__('check_sensors', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        qos = QoSProfile(depth=5)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.depth = None
        self.scan = None
        self.trunk_z = None
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_timer(1.0, self.report)
        self.waited = 0
        self.get_logger().info('waiting for one depth image and one scan...')

    def on_depth(self, msg):
        if self.depth is None:
            self.depth = msg

    def on_scan(self, msg):
        if self.scan is None:
            self.scan = msg

    def on_odom(self, msg):
        self.trunk_z = msg.pose.pose.position.z

    def report(self):
        self.waited += 1
        if (self.depth is None or self.scan is None) and self.waited < 15:
            return
        print()
        if self.depth is None:
            print('NO DEPTH IMAGE on /camera/depth_image')
        else:
            self.report_depth(self.depth)
        print()
        if self.scan is None:
            print('NO SCAN on /scan')
        else:
            self.report_scan(self.scan)
        rclpy.shutdown()

    def report_depth(self, msg):
        import struct
        print(f'DEPTH  {msg.width}x{msg.height}  encoding {msg.encoding}  frame {msg.header.frame_id}')
        if msg.encoding != '32FC1':
            print(f'  expected 32FC1; cannot decode {msg.encoding} here')
            return
        if self.trunk_z is None:
            trunk = TRUNK_FALLBACK
            source = 'assumed standing; /odom was not running'
        else:
            trunk = self.trunk_z
            source = 'from /odom'
        h = trunk + CAMERA_MOUNT_Z
        print(f'  trunk {trunk:.3f} m up ({source}) -> camera {h:.3f} m up, '
              f'tilted {math.degrees(CAMERA_TILT):.0f} deg down, '
              f'{math.degrees(CAMERA_VFOV):.0f} deg vertical view')
        if trunk < 0.24:
            print('  NOTE: the dog is crouched. Run `stand` or `walk` for the standing geometry.')
        self._ratios = []
        print(f'  {"row":>9} {"angle below horiz":>18} {"measured":>10} {"predicted":>10}')
        for frac, label in ((0.5, 'centre'), (0.75, '3/4 down'), (0.98, 'bottom'), (0.02, 'top')):
            row = min(msg.height - 1, max(0, int(frac * msg.height)))
            col = msg.width // 2
            offset = row * msg.step + col * 4
            value, = struct.unpack_from('<f', msg.data, offset)
            # A camera projects onto a FLAT plane, so rows map to angles by atan, not linearly.
            # The linear version is good near the optical centre and 4% out by three-quarters down.
            focal_px = (msg.height / 2) / math.tan(CAMERA_VFOV / 2)
            ang = CAMERA_TILT + math.atan((row - (msg.height - 1) / 2) / focal_px)
            pred = expected_z_depth(ang, h)
            got = 'inf/nan' if (math.isinf(value) or math.isnan(value)) else f'{value:.3f} m'
            exp = 'nothing' if math.isinf(pred) or pred < 0 else f'{pred:.3f} m'
            print(f'  {label:>9} {math.degrees(ang):17.1f}  {got:>10} {exp:>10}')
            if (not math.isinf(pred) and pred > 0 and not math.isinf(value)
                    and not math.isnan(value) and value > 0):
                self._ratios.append(value / pred)
        if self.trunk_z is None and len(self._ratios) >= 2:
            lo, hi = min(self._ratios), max(self._ratios)
            if hi < 0.9 and (hi - lo) < 0.12:
                guess = trunk * sum(self._ratios) / len(self._ratios)
                print(f'  >>> every row reads about {100 * hi:.0f}% of predicted, by a consistent')
                print(f'      factor. That is not a geometry error: the body is near {guess:.2f} m,')
                print('      not 0.28 m, so the dog is crouched. Run `odom` and `stand` and retry.')
        near = h / math.tan(CAMERA_TILT + CAMERA_VFOV / 2)
        print(f'  the floor is invisible nearer than {near:.2f} m ahead '
              f'({floor_view()[0]:.2f} m when standing)')

    def report_scan(self, msg):
        n = len(msg.ranges)
        finite = [(r, msg.angle_min + i * msg.angle_increment)
                  for i, r in enumerate(msg.ranges)
                  if not math.isinf(r) and not math.isnan(r) and r < msg.range_max * 0.99]
        print(f'SCAN   {n} rays, {math.degrees(msg.angle_min):.0f} to '
              f'{math.degrees(msg.angle_max):.0f} deg, range {msg.range_min}-{msg.range_max} m, '
              f'frame {msg.header.frame_id}')
        lz = (self.trunk_z if self.trunk_z is not None else TRUNK_FALLBACK) + LIDAR_MOUNT_Z
        print(f'  LiDAR sits {lz:.2f} m up')
        if not finite:
            print('  nothing in range: correct for an empty floor, and no self-occlusion')
            return
        finite.sort()
        print(f'  {len(finite)} of {n} rays returned something. Closest:')
        for r, a in finite[:5]:
            print(f'    {r:6.3f} m at {math.degrees(a):+7.1f} deg')
        if finite[0][0] < 0.35:
            print('  >>> SELF-OCCLUSION: nothing in the world can be this close to the LiDAR, so')
            print('      this is the dog seeing its own body. The bearing says which part: 0 deg is')
            print('      the neck or head, about +/-9 deg the ears. A gpu_lidar renders against the')
            print('      VISUAL scene, so geometry with no collision still blocks rays.')
        else:
            print('  nothing implausibly close: no self-occlusion. (In the house, 0.54 m at +/-90 deg')
            print('   is the corridor walls, whose inner faces are exactly 0.54 m from the centre.)')


def main():
    rclpy.init()
    node = Check()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

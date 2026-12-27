#!/usr/bin/env python3
"""Compare the LIVE transform tree against what robo_dog/frames.py says it should be.

    python3 scripts/check_frames.py

Day 14 found three self-occlusions by comparing sensor readings against predicted geometry. This does the
same for frames. A wrong transform does not produce an error anywhere: the point cloud still looks like a
point cloud, SLAM still builds a map, and the map is simply wrong. It is worth an explicit check before
Day 17 builds anything on top of it.

It checks three things:
  1. every frame in frames.TREE exists in tf2 and sits where the module says it does
  2. odom -> base_link exists, because SLAM and Nav2 both require it
  3. each sensor message is stamped with the frame the tree expects
"""
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu, LaserScan
from tf2_ros import Buffer, TransformListener

from robo_dog.frames import BASE_FRAME, ODOM_FRAME, SENSOR_FRAMES, children, position_of


class CheckFrames(Node):
    def __init__(self):
        super().__init__('check_frames', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.stamps = {}
        qos = QoSProfile(depth=5)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.create_subscription(Imu, '/imu', lambda m: self.note('imu', m), qos)
        self.create_subscription(LaserScan, '/scan', lambda m: self.note('scan', m), qos)
        self.create_subscription(Image, '/camera/depth_image', lambda m: self.note('camera', m), qos)
        self.waited = 0
        self.create_timer(1.0, self.report)
        self.get_logger().info('listening to tf and the sensor topics...')

    def note(self, key, msg):
        self.stamps.setdefault(key, msg.header.frame_id)

    def report(self):
        self.waited += 1
        if self.waited < 5:
            return
        ok = True

        print('\n--- frames, measured against robo_dog/frames.py ---')
        print(f'  {"frame":<24}{"expected (base_link)":>26}{"actual":>26}{"err":>9}')
        for frame in sorted(children()):
            want = position_of(frame)
            try:
                tr = self.buffer.lookup_transform(BASE_FRAME, frame, rclpy.time.Time())
            except Exception as e:
                print(f'  {frame:<24}{self.fmt(want):>26}{"MISSING":>26}      {type(e).__name__}')
                ok = False
                continue
            t = tr.transform.translation
            got = (t.x, t.y, t.z)
            err = math.sqrt(sum((a - b) ** 2 for a, b in zip(want, got)))
            flag = '' if err < 0.002 else '   <-- MISMATCH'
            if err >= 0.002:
                ok = False
            print(f'  {frame:<24}{self.fmt(want):>26}{self.fmt(got):>26}{err * 1000:7.1f}mm{flag}')
        print('  (the neck is at its zero pose for these; a turned head moves the camera legitimately)')

        print('\n--- the transform SLAM and Nav2 require ---')
        try:
            tr = self.buffer.lookup_transform(ODOM_FRAME, BASE_FRAME, rclpy.time.Time())
            t = tr.transform.translation
            print(f'  {ODOM_FRAME} -> {BASE_FRAME}: present, at {self.fmt((t.x, t.y, t.z))}')
        except Exception as e:
            print(f'  {ODOM_FRAME} -> {BASE_FRAME}: MISSING ({type(e).__name__}) '
                  '- is the odom node running?')
            ok = False

        print('\n--- sensor message frames ---')
        for key, expected in sorted(SENSOR_FRAMES.items()):
            actual = self.stamps.get(key)
            if actual is None:
                print(f'  {key:<10} no message received')
                ok = False
            elif actual != expected:
                print(f'  {key:<10} stamps "{actual}", the tree expects "{expected}"   <-- MISMATCH')
                ok = False
            else:
                print(f'  {key:<10} stamps "{actual}"  ok')

        print('\n' + ('ALL FRAMES AGREE' if ok else 'SOMETHING DISAGREES - see the marks above'))
        rclpy.shutdown()
        sys.exit(0 if ok else 1)

    @staticmethod
    def fmt(p):
        return '(%+.3f, %+.3f, %+.3f)' % p


def main():
    rclpy.init()
    node = CheckFrames()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

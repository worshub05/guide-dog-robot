"""metrics: measure one walk and print a summary, so gains can be compared instead of guessed.

    ros2 run robo_dog metrics
    ros2 run robo_dog metrics --ros-args -p label:=kp0.8_kd0.08 -p duration:=30.0 -p csv:=/tmp/tune.csv

It waits until the dog is actually moving, records for `duration` seconds of SIMULATION time, prints the
summary and exits. With `csv` set it also appends a row, so a sweep builds a table.

Everything comes from topics the dog already publishes: /imu for tilt and rocking, /odom for the path.
Nothing here touches the gait, so a run is measured exactly the same way whatever gains are in use.
"""
import math
import os

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from robo_dog.metrics import (Running, csv_header, csv_row, format_summary, is_complete,
                              should_start, summarise)
from robo_dog.odometry import quaternion_to_rpy


def ros_now(node):
    return node.get_clock().now().nanoseconds * 1e-9


class Metrics(Node):
    def __init__(self):
        super().__init__('metrics', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('duration', 30.0)        # s of sim time to record
        self.declare_parameter('start_speed', 0.01)     # m/s, recording starts above this
        self.declare_parameter('label', 'run')
        self.declare_parameter('csv', '')
        self.declare_parameter('target_turn', 0.0)      # rad the dog was asked to turn during the run

        g = self.get_parameter
        self.duration = g('duration').value
        self.start_speed = g('start_speed').value
        self.label = g('label').value
        self.csv = g('csv').value
        self.target_turn = g('target_turn').value

        self.roll = Running()
        self.pitch = Running()
        self.gyro = Running()
        self.points = []
        self.t_start = None
        self.start_yaw = 0.0
        self.last_yaw = 0.0
        self.done = False
        self.have_imu = False
        self.last_note = 0.0

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.create_subscription(Imu, '/imu', self.on_imu, qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.get_logger().info(
            f'Metrics "{self.label}": waiting for the dog to start moving, then recording '
            f'{self.duration:.0f} s of simulation time.')

    def on_imu(self, msg):
        if self.t_start is None or self.done:
            return
        q = msg.orientation
        r, p, _ = quaternion_to_rpy(q.x, q.y, q.z, q.w)
        self.roll.push(r)
        self.pitch.push(p)
        w = msg.angular_velocity
        self.gyro.push(math.sqrt(w.x ** 2 + w.y ** 2 + w.z ** 2))
        self.have_imu = True

    def on_odom(self, msg):
        if self.done:
            return
        v = msg.twist.twist.linear
        speed = math.hypot(v.x, v.y)
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        _, _, self.last_yaw = quaternion_to_rpy(q.x, q.y, q.z, q.w)

        if self.t_start is None:
            if should_start(speed, ros_now(self), self.start_speed):
                self.t_start = ros_now(self)
                self.start_yaw = self.last_yaw     # measure this run against where it STARTED pointing
                self.get_logger().info(
                    f'Moving: recording started, reference heading '
                    f'{math.degrees(self.start_yaw):+.1f} deg.')
            return

        self.points.append((pos.x, pos.y))
        elapsed = ros_now(self) - self.t_start
        if elapsed - self.last_note > 10.0:
            self.last_note = elapsed
            self.get_logger().info(f'  {elapsed:.0f}/{self.duration:.0f} s of simulation time')
        try:
            done = is_complete(elapsed, self.duration)
        except ValueError as e:
            self.get_logger().error(f'{e} - discarding this run')
            self.done = True
            rclpy.shutdown()
            return
        if done:
            self.finish(elapsed)

    def finish(self, elapsed):
        self.done = True
        if not self.have_imu or len(self.points) < 2:
            self.get_logger().error('Not enough data: is /imu bridged and /odom running?')
            rclpy.shutdown()
            return
        s = summarise(self.roll, self.pitch, self.gyro, self.points, self.last_yaw,
                      self.start_yaw + self.target_turn, elapsed, heading=self.start_yaw)
        self.get_logger().info(f'\n=== {self.label} ===\n{format_summary(s)}')
        if self.csv:
            new = not os.path.exists(self.csv)
            with open(self.csv, 'a') as f:
                if new:
                    f.write(csv_header() + '\n')
                f.write(csv_row(self.label, s) + '\n')
            self.get_logger().info(f'appended to {self.csv}')
        rclpy.shutdown()


def main():
    rclpy.init()
    node = Metrics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

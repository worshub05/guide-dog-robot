"""walk: drive the dog with /cmd_vel, using the trot, with IMU balance and heading feedback.

    ros2 run robo_dog walk
    ros2 run robo_dog walk --ros-args -p balance:=false        # Day 8 behaviour, for comparison
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.08}}"
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.4}}"

linear.x forward (m/s), linear.y sideways (m/s), angular.z turn rate (rad/s, positive = left).
Commands are clamped, then smoothed by an acceleration limit. With no command for `cmd_timeout`
seconds the dog stops by itself.

Two feedback loops close over the IMU (see balance.py):
  * attitude: measured roll and pitch become a commanded counter-tilt, keeping the trunk level
  * heading : the yaw error against the integrated COMMANDED heading becomes a turn-rate correction,
              so a straight command walks straight instead of veering
Both need /imu. Without it the node still runs, open loop, and says so.

Do not run it together with stand, body_demo, crawl or trot (they publish the same joint commands).
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray

from robo_dog.balance import attitude_correction, heading_correction, rate_limit, wrap_angle
from robo_dog.body import body_pose_joints
from robo_dog.kinematics import JOINT_ORDER
from robo_dog.odometry import quaternion_to_rpy
from robo_dog.walk import foot_steps, limit_command, walk_joints


def ros_now(node):
    """Seconds from the node's clock. With use_sim_time this is Gazebo's clock, which starts at 0."""
    return node.get_clock().now().nanoseconds * 1e-9


def smoothstep(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)


def clamp(v, lim):
    return max(-lim, min(lim, v))


class Walk(Node):
    def __init__(self):
        super().__init__('walk', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('max_vx', 0.10)        # m/s
        self.declare_parameter('max_vy', 0.05)        # m/s
        self.declare_parameter('max_wz', 0.5)         # rad/s
        self.declare_parameter('accel_lin', 0.15)     # m/s^2
        self.declare_parameter('accel_ang', 0.8)      # rad/s^2
        self.declare_parameter('cycle_time', 1.2)     # s
        self.declare_parameter('step_height', 0.04)   # m
        self.declare_parameter('height', 0.26)        # m
        self.declare_parameter('cmd_timeout', 0.5)    # s without a command before stopping
        self.declare_parameter('settle', 2.5)         # s to reach the neutral stand first
        # Day 11 feedback
        self.declare_parameter('balance', True)       # attitude loop on/off
        self.declare_parameter('heading_hold', True)  # heading loop on/off
        self.declare_parameter('kp_att', 0.8)
        self.declare_parameter('kd_att', 0.08)
        self.declare_parameter('att_limit', 0.12)     # rad
        self.declare_parameter('att_rate', 1.5)       # rad/s
        self.declare_parameter('kp_yaw', 1.2)
        self.declare_parameter('yaw_limit', 0.25)     # rad/s
        self.declare_parameter('heading_error_limit', 0.5)  # rad, stops the error winding up

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.max_v = (g('max_vx'), g('max_vy'), g('max_wz'))
        self.acc = (g('accel_lin'), g('accel_lin'), g('accel_ang'))
        self.T = g('cycle_time')
        self.h = g('step_height')
        self.height = g('height')
        self.timeout = g('cmd_timeout')
        self.settle = g('settle')
        self.balance = g('balance')
        self.heading_hold = g('heading_hold')
        self.kp_att, self.kd_att = g('kp_att'), g('kd_att')
        self.att_limit, self.att_rate = g('att_limit'), g('att_rate')
        self.kp_yaw, self.yaw_limit = g('kp_yaw'), g('yaw_limit')
        self.heading_error_limit = g('heading_error_limit')
        self.neutral = body_pose_joints(height=self.height)

        self.target = (0.0, 0.0, 0.0)
        self.cmd = [0.0, 0.0, 0.0]       # smoothed command actually used
        self.last_cmd_time = -1e9
        self.phase = 0.0
        self.lift = 0.0
        self.start = None
        self.t0 = None
        self.last_tick = None
        self.last_log = 0.0
        self.last_err = 0.0
        # IMU state
        self.roll = self.pitch = 0.0
        self.omega = (0.0, 0.0, 0.0)
        self.have_imu = False
        self.heading = 0.0               # integrated gyro yaw
        self.heading_ref = 0.0           # integrated COMMANDED yaw
        self.tilt_cmd = [0.0, 0.0]       # the counter-tilt actually applied, rate limited
        self.yaw_fix = 0.0               # the heading loop's turn-rate correction

        sensor_qos = QoSProfile(depth=10)
        sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.pub = self.create_publisher(Float64MultiArray, '/leg_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, sensor_qos)
        self.create_timer(0.01, self.tick)  # 100 Hz
        self.get_logger().info(
            f'Walk: listening on /cmd_vel. Limits: vx {self.max_v[0]} m/s, vy {self.max_v[1]} m/s, '
            f'wz {self.max_v[2]} rad/s. Balance {"on" if self.balance else "OFF"}, '
            f'heading hold {"on" if self.heading_hold else "OFF"}. Waiting for /joint_states...')

    def on_imu(self, msg):
        q = msg.orientation
        self.roll, self.pitch, _ = quaternion_to_rpy(q.x, q.y, q.z, q.w)
        self.omega = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        if not self.have_imu:
            self.have_imu = True
            self.get_logger().info('IMU connected.')

    def on_joints(self, msg):
        if self.start is not None:
            return
        pos = dict(zip(msg.name, msg.position))
        if not all(j in pos for j in JOINT_ORDER):
            return
        if ros_now(self) == 0.0:
            return            # the clock has not started yet; wait for /clock
        self.start = [pos[j] for j in JOINT_ORDER]
        self.t0 = ros_now(self)
        self.get_logger().info('Standing up...')

    def on_cmd(self, msg):
        raw = (clamp(msg.linear.x, self.max_v[0]), clamp(msg.linear.y, self.max_v[1]),
               clamp(msg.angular.z, self.max_v[2]))
        self.target = limit_command(*raw, cycle_time=self.T)
        self.last_cmd_time = ros_now(self)

    def tick(self):
        if self.start is None:
            return
        now = ros_now(self)
        t = now - self.t0
        dt = 0.01 if self.last_tick is None else min(now - self.last_tick, 0.05)
        self.last_tick = now

        if t < self.settle:                                     # 1. settle into the stand
            s = smoothstep(t / self.settle)
            self.pub.publish(Float64MultiArray(
                data=[a + (b - a) * s for a, b in zip(self.start, self.neutral)]))
            self.heading = self.heading_ref = 0.0
            return

        # 2. what the dog has been asked to do
        target = self.target if now - self.last_cmd_time < self.timeout else (0.0, 0.0, 0.0)
        self.cmd = [rate_limit(c, tg, a * dt) for c, tg, a in zip(self.cmd, target, self.acc)]

        # 3. feedback
        self.heading += self.omega[2] * dt                       # where the dog actually points
        self.heading_ref += self.cmd[2] * dt                     # where it was told to point
        if self.heading_hold and self.have_imu:
            err = clamp(wrap_angle(self.heading_ref - self.heading), self.heading_error_limit)
            self.heading_ref = self.heading + err                # anti-windup: keep the error bounded
            self.yaw_fix = heading_correction(err, self.kp_yaw, self.yaw_limit)
        else:
            self.heading_ref = self.heading
            self.yaw_fix = 0.0

        if self.balance and self.have_imu:
            want = attitude_correction(self.roll, self.pitch, self.omega[0], self.omega[1],
                                       self.kp_att, self.kd_att, self.att_limit)
        else:
            want = (0.0, 0.0)
        self.tilt_cmd = [rate_limit(c, w, self.att_rate * dt) for c, w in zip(self.tilt_cmd, want)]

        # 4. build the pose
        steps = foot_steps(self.cmd[0], self.cmd[1], self.cmd[2] + self.yaw_fix, cycle_time=self.T)
        moving = max(max(abs(sx), abs(sy)) for sx, sy in steps.values()) > 1e-4
        self.lift = rate_limit(self.lift, 1.0 if moving else 0.0, 2.0 * dt)
        if self.lift > 0.0:
            self.phase = (self.phase + dt / self.T) % 1.0

        try:
            cmd = walk_joints(self.phase, steps, self.lift, self.height, self.h,
                              roll=self.tilt_cmd[0], pitch=self.tilt_cmd[1])
        except ValueError as e:
            if now - self.last_err > 1.0:
                self.last_err = now
                self.get_logger().error(f'Unreachable pose, skipping: {e}')
            return
        self.pub.publish(Float64MultiArray(data=cmd))

        if now - self.last_log > 2.0 and (moving or self.lift > 0.0):
            self.last_log = now
            self.get_logger().info(
                f'cmd vx {self.cmd[0]:+.3f} vy {self.cmd[1]:+.3f} wz {self.cmd[2]:+.2f}  '
                f'tilt meas r{math.degrees(self.roll):+5.1f} p{math.degrees(self.pitch):+5.1f} deg  '
                f'fix r{math.degrees(self.tilt_cmd[0]):+5.1f} p{math.degrees(self.tilt_cmd[1]):+5.1f} deg  '
                f'heading err {math.degrees(wrap_angle(self.heading_ref - self.heading)):+5.1f} deg '
                f'-> wz fix {self.yaw_fix:+.2f}'
                + ('' if self.have_imu else '  [no IMU: open loop]'))


def main():
    rclpy.init()
    node = Walk()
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

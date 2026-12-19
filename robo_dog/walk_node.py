"""walk: drive the dog with /cmd_vel (geometry_msgs/Twist), using the trot.

    ros2 run robo_dog walk
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.08}}"
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.4}}"

linear.x forward (m/s), linear.y sideways (m/s), angular.z turn rate (rad/s, positive = left).
Commands are clamped to the limits below, then smoothed by an acceleration limit so that the feet
never see a sudden jump. If no command arrives for `cmd_timeout` seconds the dog stops by itself.
Do not run it together with stand, body_demo, crawl or trot (they publish the same joint commands).
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from robo_dog.body import body_pose_joints
from robo_dog.kinematics import JOINT_ORDER
from robo_dog.walk import foot_steps, limit_command, rate_limit, walk_joints


def smoothstep(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)


def clamp(v, lim):
    return max(-lim, min(lim, v))



def ros_now(node):
    """Seconds from the node's clock. With use_sim_time this is Gazebo's clock, which starts at 0."""
    return node.get_clock().now().nanoseconds * 1e-9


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

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.max_v = (g('max_vx'), g('max_vy'), g('max_wz'))
        self.acc = (g('accel_lin'), g('accel_lin'), g('accel_ang'))
        self.T = g('cycle_time')
        self.h = g('step_height')
        self.height = g('height')
        self.timeout = g('cmd_timeout')
        self.settle = g('settle')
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

        self.pub = self.create_publisher(Float64MultiArray, '/leg_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(0.01, self.tick)  # 100 Hz
        self.get_logger().info(
            f'Walk: listening on /cmd_vel. Limits: vx {self.max_v[0]} m/s, vy {self.max_v[1]} m/s, '
            f'wz {self.max_v[2]} rad/s. Waiting for /joint_states...')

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
            self.pub.publish(Float64MultiArray(data=[a + (b - a) * s for a, b in zip(self.start, self.neutral)]))
            return

        target = self.target if now - self.last_cmd_time < self.timeout else (0.0, 0.0, 0.0)
        self.cmd = [rate_limit(c, tg, a * dt) for c, tg, a in zip(self.cmd, target, self.acc)]
        steps = foot_steps(*self.cmd, cycle_time=self.T)
        moving = max(max(abs(sx), abs(sy)) for sx, sy in steps.values()) > 1e-4
        self.lift = rate_limit(self.lift, 1.0 if moving else 0.0, 2.0 * dt)
        if self.lift > 0.0:
            self.phase = (self.phase + dt / self.T) % 1.0

        try:
            cmd = walk_joints(self.phase, steps, self.lift, self.height, self.h)
        except ValueError as e:
            if now - self.last_err > 1.0:
                self.last_err = now
                self.get_logger().error(f'Unreachable pose, skipping: {e}')
            return
        self.pub.publish(Float64MultiArray(data=cmd))

        if now - self.last_log > 2.0 and (moving or self.lift > 0.0):
            self.last_log = now
            self.get_logger().info(f'cmd vx {self.cmd[0]:+.3f} vy {self.cmd[1]:+.3f} wz {self.cmd[2]:+.2f}  '
                                   f'lift {self.lift:.2f}')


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

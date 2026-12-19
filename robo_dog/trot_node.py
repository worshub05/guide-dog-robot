"""trot: stand up, then trot forward (diagonal leg pairs together), then stop and hold.

Usage (on a freshly started simulation, WITHOUT stand, body_demo or crawl running):
    ros2 run robo_dog trot
    ros2 run robo_dog trot --ros-args -p cycle_time:=1.4 -p step_length:=0.04   # gentler
    ros2 run robo_dog trot --ros-args -p cycles:=4

The trot is not statically stable (see trot.py), so if the dog rocks or falls, slow it down with a
longer cycle_time or a shorter step_length. Ramp in/out is the same idea as in the crawl.
"""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from robo_dog.body import body_pose_joints
from robo_dog.gait import body_speed
from robo_dog.kinematics import JOINT_ORDER
from robo_dog.trot import DUTY, roll_estimate, trot_joints


def smoothstep(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)



def ros_now(node):
    """Seconds from the node's clock. With use_sim_time this is Gazebo's clock, which starts at 0."""
    return node.get_clock().now().nanoseconds * 1e-9


class Trot(Node):
    def __init__(self):
        super().__init__('trot', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('step_length', 0.06)   # m
        self.declare_parameter('step_height', 0.04)   # m
        self.declare_parameter('cycle_time', 1.2)     # s per full cycle
        self.declare_parameter('height', 0.26)        # m
        self.declare_parameter('cycles', 10.0)        # full-strength cycles
        self.declare_parameter('ramp_cycles', 2.0)    # cycles to ramp in, and again to ramp out
        self.declare_parameter('settle', 2.5)         # s to reach the neutral stand first

        self.L = self.get_parameter('step_length').value
        self.h = self.get_parameter('step_height').value
        self.T = self.get_parameter('cycle_time').value
        self.height = self.get_parameter('height').value
        self.cycles = self.get_parameter('cycles').value
        self.ramp_cycles = max(self.get_parameter('ramp_cycles').value, 1e-6)
        self.settle = self.get_parameter('settle').value
        self.total = 2.0 * self.ramp_cycles + self.cycles
        self.neutral = body_pose_joints(height=self.height)

        self.start = None
        self.t0 = None
        self.finished = False
        self.last_log = 0.0
        self.last_err = 0.0

        self.pub = self.create_publisher(Float64MultiArray, '/leg_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_timer(0.01, self.tick)  # 100 Hz
        v = body_speed(self.L, DUTY, self.T)
        self.get_logger().info(
            f'Trot: step {self.L * 100:.0f} cm, lift {self.h * 100:.0f} cm, cycle {self.T:.2f} s '
            f'-> about {v * 100:.1f} cm/s at full strength, {self.cycles:.0f} full cycles '
            f'({self.total * self.T:.0f} s). Estimated tilt per two-foot phase: '
            f'{roll_estimate(self.T) * 57.3:.1f} deg. Waiting for /joint_states...')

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

    def tick(self):
        if self.start is None:
            return
        now = ros_now(self) - self.t0

        if now < self.settle:                                   # 1. settle into the stand
            s = smoothstep(now / self.settle)
            cmd = [a + (b - a) * s for a, b in zip(self.start, self.neutral)]
        else:
            cyc = (now - self.settle) / self.T
            if cyc >= self.total:                               # 3. done: hold the neutral stand
                if not self.finished:
                    self.finished = True
                    self.get_logger().info('Done. Holding the neutral stand (Ctrl+C to stop).')
                self.pub.publish(Float64MultiArray(data=self.neutral))
                return
            ramp = smoothstep(cyc / self.ramp_cycles) * smoothstep((self.total - cyc) / self.ramp_cycles)
            try:                                                # 2. trot
                cmd = trot_joints(cyc % 1.0, self.L, self.h, self.height, ramp)
            except ValueError as e:
                if now - self.last_err > 1.0:
                    self.last_err = now
                    self.get_logger().error(f'Unreachable pose, skipping: {e}')
                return
            if now - self.last_log > 2.0:
                self.last_log = now
                self.get_logger().info(f'cycle {cyc:5.1f}/{self.total:.0f}  strength {ramp:4.2f}')
        self.pub.publish(Float64MultiArray(data=cmd))


def main():
    rclpy.init()
    node = Trot()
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

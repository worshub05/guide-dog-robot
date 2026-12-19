"""body_demo: stand up, then roll, pitch, yaw, rise/fall and shift the body with feet planted.

Usage:
    ros2 run robo_dog body_demo
    ros2 run robo_dog body_demo --ros-args -p amp:=0.5      # half-size movements
Run it INSTEAD of `stand` (both publish leg commands), on a freshly started simulation.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from robo_dog.body import body_pose_joints
from robo_dog.kinematics import JOINT_ORDER

# name, argument that moves, amplitude (rad or m)
MOVES = [
    ('roll', 'roll', 0.15),
    ('pitch', 'pitch', 0.15),
    ('yaw', 'yaw', 0.25),
    ('height', 'dz', 0.03),
    ('forward-back', 'dx', 0.04),
    ('side-to-side', 'dy', 0.03),
]
PERIOD = 4.0  # seconds per sine cycle
CYCLES = 2    # cycles per move



def ros_now(node):
    """Seconds from the node's clock. With use_sim_time this is Gazebo's clock, which starts at 0."""
    return node.get_clock().now().nanoseconds * 1e-9


class BodyDemo(Node):
    def __init__(self):
        super().__init__('body_demo', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('height', 0.26)
        self.declare_parameter('amp', 1.0)
        self.declare_parameter('settle', 2.5)  # seconds to reach the neutral stand

        self.height = self.get_parameter('height').value
        self.amp = self.get_parameter('amp').value
        self.settle = self.get_parameter('settle').value
        self.neutral = body_pose_joints(height=self.height)
        self.start = None
        self.t0 = None
        self.last_move = None

        self.pub = self.create_publisher(Float64MultiArray, '/leg_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_timer(0.01, self.tick)
        self.get_logger().info('Waiting for /joint_states...')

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
        self.get_logger().info('Standing up, then moving the body with the feet planted...')

    def tick(self):
        if self.start is None:
            return
        t = ros_now(self) - self.t0
        if t < self.settle:
            s = t / self.settle
            s = s * s * (3 - 2 * s)
            cmd = [a + (b - a) * s for a, b in zip(self.start, self.neutral)]
        else:
            t -= self.settle
            span = PERIOD * CYCLES
            idx = int(t // span) % len(MOVES)
            name, arg, amp = MOVES[idx]
            phase = (t % span) / PERIOD * 2.0 * math.pi
            value = amp * self.amp * math.sin(phase)
            if name != self.last_move:
                self.last_move = name
                self.get_logger().info(f'Move: {name} (amplitude {amp * self.amp:.3f})')
            try:
                cmd = body_pose_joints(height=self.height, **{arg: value})
            except ValueError as e:
                self.get_logger().error(f'Unreachable pose, skipping: {e}')
                return
        self.pub.publish(Float64MultiArray(data=cmd))


def main():
    rclpy.init()
    node = BodyDemo()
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

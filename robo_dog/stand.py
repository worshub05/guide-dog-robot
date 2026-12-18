"""stand: move all 12 joints smoothly from where they are to a standing pose, then hold it.

Usage:
    ros2 run robo_dog stand                         # default height 0.26 m
    ros2 run robo_dog stand --ros-args -p height:=0.20
    ros2 run robo_dog stand --ros-args -p height:=0.24 -p width:=0.04   # wider stance
"""
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from robo_dog.kinematics import JOINT_ORDER, stand_pose


class Stand(Node):
    def __init__(self):
        super().__init__('stand')
        self.declare_parameter('height', 0.26)   # metres from hip to foot
        self.declare_parameter('width', 0.0)     # extra sideways foot spread in metres
        self.declare_parameter('duration', 2.0)  # seconds to reach the pose

        height = self.get_parameter('height').value
        self.duration = self.get_parameter('duration').value
        width = self.get_parameter('width').value
        self.target = stand_pose(height, width=width)
        self.start = None
        self.t0 = None
        self.done = False

        self.pub = self.create_publisher(Float64MultiArray, '/leg_controller/commands', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_timer(0.01, self.tick)  # 100 Hz
        self.get_logger().info(
            f'Target: height {height:.2f} m, width {width:.2f} m -> hip {self.target[0]:.3f}, '
            f'thigh {self.target[1]:.3f}, calf {self.target[2]:.3f} rad. '
            'Waiting for /joint_states...')

    def on_joints(self, msg):
        if self.start is not None:
            return
        pos = dict(zip(msg.name, msg.position))
        if not all(j in pos for j in JOINT_ORDER):
            return
        self.start = [pos[j] for j in JOINT_ORDER]
        self.t0 = time.monotonic()
        self.get_logger().info('Got joint states, standing up...')

    def tick(self):
        if self.start is None:
            return
        s = min(1.0, (time.monotonic() - self.t0) / self.duration)
        s = s * s * (3 - 2 * s)  # smoothstep: starts and ends gently
        cmd = [a + (b - a) * s for a, b in zip(self.start, self.target)]
        self.pub.publish(Float64MultiArray(data=cmd))
        if s >= 1.0 and not self.done:
            self.done = True
            self.get_logger().info('Standing. Holding the pose (Ctrl+C to stop).')


def main():
    rclpy.init()
    node = Stand()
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

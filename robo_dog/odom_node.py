"""odom: estimate where the dog is from its legs and its IMU, and publish /odom + TF.

    ros2 run robo_dog odom

Subscribes to /joint_states (leg angles and speeds) and /imu (gyro + orientation), and publishes
nav_msgs/Odometry on /odom plus the odom -> base_link transform, which is what Nav2 and SLAM expect.

What comes from where:
  * forward / sideways / vertical speed : the legs (see odometry.py)
  * roll and pitch                      : the IMU's orientation, which is referenced to gravity
  * yaw                                 : the gyro's z rate, integrated
  * position                            : the body velocity rotated into the world and integrated
Yaw and position are dead reckoning, so both drift. That is normal and is why SLAM (Day 16) exists.
Without /imu the node still runs: it falls back to a level body and no turning.
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster

from robo_dog.kinematics import JOINT_ORDER
from robo_dog.odometry import (body_height, body_velocity, quaternion_to_rpy, rotate_to_world,
                               rpy_to_quaternion)



def ros_now(node):
    """Seconds from the node's clock. With use_sim_time this is Gazebo's clock, which starts at 0."""
    return node.get_clock().now().nanoseconds * 1e-9


class Odom(Node):
    def __init__(self):
        super().__init__('odom', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('publish_rate', 50.0)      # Hz
        self.declare_parameter('contact_band', 0.015)     # m
        self.declare_parameter('contact_vz', 0.01)        # m/s
        self.declare_parameter('use_imu_yaw', False)      # True = trust the IMU's own yaw (sim only)
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('publish_tf', True)

        g = self.get_parameter
        self.band = g('contact_band').value
        self.vz_max = g('contact_vz').value
        self.use_imu_yaw = g('use_imu_yaw').value
        self.frame_id = g('frame_id').value
        self.child_frame_id = g('child_frame_id').value
        self.publish_tf = g('publish_tf').value

        self.x = self.y = self.z = 0.0
        self.yaw = 0.0
        self.roll = self.pitch = 0.0
        self.omega = (0.0, 0.0, 0.0)
        self.have_imu = False
        self.vel = (0.0, 0.0, 0.0)
        self.stance = []
        self.last_state_time = None
        self.distance = 0.0
        self.last_log = ros_now(self)

        sensor_qos = QoSProfile(depth=10)
        sensor_qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.vel_pub = self.create_publisher(Twist, '/odom/body_velocity', 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, sensor_qos)
        self.create_timer(1.0 / g('publish_rate').value, self.publish)
        self.get_logger().info('Odom: waiting for /joint_states (and /imu if it is bridged)...')

    def on_imu(self, msg):
        q = msg.orientation
        roll, pitch, yaw = quaternion_to_rpy(q.x, q.y, q.z, q.w)
        self.roll, self.pitch = roll, pitch
        if self.use_imu_yaw:
            self.yaw = yaw
        self.omega = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        if not self.have_imu:
            self.have_imu = True
            self.get_logger().info('IMU connected.')

    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        vel = dict(zip(msg.name, msg.velocity)) if msg.velocity else {}
        if not all(j in pos for j in JOINT_ORDER):
            return
        angles = [pos[j] for j in JOINT_ORDER]
        velocities = [vel.get(j, 0.0) for j in JOINT_ORDER]

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_state_time is None else stamp - self.last_state_time
        self.last_state_time = stamp
        if dt <= 0.0 or dt > 0.2:        # first message, or a gap: measure speed but do not integrate
            dt = 0.0

        self.vel, self.stance = body_velocity(angles, velocities, self.omega, self.band, self.vz_max)
        self.z = body_height(angles, self.stance, self.roll, self.pitch, self.yaw)

        if not self.use_imu_yaw:
            self.yaw += self.omega[2] * dt
        vx, vy, _ = rotate_to_world(self.vel, self.roll, self.pitch, self.yaw)
        self.x += vx * dt
        self.y += vy * dt
        self.distance += math.hypot(vx, vy) * dt

        now = ros_now(self)
        if now - self.last_log > 5.0:
            self.last_log = now
            self.get_logger().info(
                f'v ({self.vel[0]:+.3f}, {self.vel[1]:+.3f}) m/s  pos ({self.x:+.2f}, {self.y:+.2f}) m  '
                f'yaw {math.degrees(self.yaw):+.0f} deg  z {self.z:.3f} m  path {self.distance:.2f} m  '
                f'stance {"".join(sorted(self.stance)) or "-"}'
                + ('' if self.have_imu else '  [no IMU]'))

    def publish(self):
        if self.last_state_time is None:
            return
        qx, qy, qz, qw = rpy_to_quaternion(self.roll, self.pitch, self.yaw)
        stamp = self.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = self.child_frame_id
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = self.z
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.vel[0]
        odom.twist.twist.linear.y = self.vel[1]
        odom.twist.twist.linear.z = self.vel[2]
        odom.twist.twist.angular.x = self.omega[0]
        odom.twist.twist.angular.y = self.omega[1]
        odom.twist.twist.angular.z = self.omega[2]
        # Rough, honest covariances: leg odometry is decent on speed and poor on absolute position.
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.05
        odom.pose.covariance[35] = 0.10
        odom.twist.covariance[0] = odom.twist.covariance[7] = 0.01
        odom.twist.covariance[35] = 0.02
        self.pub.publish(odom)

        twist = Twist()
        twist.linear.x, twist.linear.y, twist.linear.z = self.vel
        twist.angular.z = self.omega[2]
        self.vel_pub.publish(twist)

        if self.tf is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.frame_id
            t.child_frame_id = self.child_frame_id
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = self.z
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = Odom()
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

"""Leg odometry (pure maths, no ROS): work out how fast the body is moving from the legs.

Principle: a foot that is planted does not move in the world. If the body moves with linear velocity v
and angular velocity w, and the foot sits at p in the body frame, then the foot's world velocity is

    v + w x p + p_dot = 0        (p_dot = how the foot moves in the body frame, from the joints)

so from any ONE planted foot we can read off the body velocity in the body frame:

    v = -p_dot - w x p

p comes from forward kinematics, p_dot from the joint velocities through the leg Jacobian, and w from
the IMU's gyro. Each stance leg gives its own estimate; we average them. A slipping foot breaks the
assumption, which is exactly why odometry drifts.

Stance detection without contact sensors uses two physical facts: a foot bearing load is near the
lowest foot, and it is neither rising nor falling. So a leg counts as stance when it is within `band`
metres of the lowest foot AND its vertical speed in the body frame is below `vz_max`. The second test
matters: a foot that has just lifted is still low but already swinging forward, and counting it drags
the estimate down (it costs 22% of the speed with the height test alone).
"""
import math

from robo_dog.body import hip_position
from robo_dog.kinematics import JOINT_ORDER, LEGS, SIDE, leg_fk_3d

CONTACT_BAND = 0.015  # m, how far above the lowest foot a foot may be and still count as stance
CONTACT_VZ = 0.01     # m/s, how fast a stance foot may move vertically in the body frame
EPS = 1e-6            # step for the numerical Jacobian


def split_joints(values):
    """A list of 12 values in JOINT_ORDER -> {leg: (hip, thigh, calf)}."""
    if len(values) != len(JOINT_ORDER):
        raise ValueError(f'expected {len(JOINT_ORDER)} values, got {len(values)}')
    return {leg: tuple(values[3 * i:3 * i + 3]) for i, leg in enumerate(LEGS)}


def foot_position(leg, q):
    """Foot position (x, y, z) in the BODY frame for one leg's joint angles."""
    hx, hy, hz = hip_position(leg)
    fx, fy, fz = leg_fk_3d(q[0], q[1], q[2], SIDE[leg])
    return hx + fx, hy + fy, hz + fz


def leg_jacobian(leg, q):
    """d(foot position)/d(joint angles), a 3x3 list of columns, by central difference."""
    cols = []
    for i in range(3):
        qp = list(q)
        qm = list(q)
        qp[i] += EPS
        qm[i] -= EPS
        pp = foot_position(leg, qp)
        pm = foot_position(leg, qm)
        cols.append(tuple((a - b) / (2 * EPS) for a, b in zip(pp, pm)))
    return cols


def foot_velocity(leg, q, dq):
    """How the foot moves in the body frame (m/s), from the joint velocities."""
    cols = leg_jacobian(leg, q)
    return tuple(sum(cols[i][axis] * dq[i] for i in range(3)) for axis in range(3))


def _cross(w, p):
    return (w[1] * p[2] - w[2] * p[1],
            w[2] * p[0] - w[0] * p[2],
            w[0] * p[1] - w[1] * p[0])


def stance_legs(positions, foot_vels, band=CONTACT_BAND, vz_max=CONTACT_VZ):
    """Which legs are bearing load: low enough AND not moving vertically.

    Falls back to the single lowest foot if the two tests reject everything (which can happen with
    noisy joint velocities), because the dog is always standing on something.
    """
    lowest = min(p[2] for p in positions.values())
    stance = [leg for leg in LEGS
              if positions[leg][2] <= lowest + band and abs(foot_vels[leg][2]) < vz_max]
    if stance:
        return stance
    return [min(LEGS, key=lambda leg: positions[leg][2])]


def body_velocity(angles, velocities, omega=(0.0, 0.0, 0.0),
                  band=CONTACT_BAND, vz_max=CONTACT_VZ):
    """Body-frame velocity (vx, vy, vz) and the stance legs it was averaged over.

    angles and velocities are 12-element lists in JOINT_ORDER; omega is the gyro reading (rad/s).
    """
    q = split_joints(angles)
    dq = split_joints(velocities)
    positions = {leg: foot_position(leg, q[leg]) for leg in LEGS}
    foot_vels = {leg: foot_velocity(leg, q[leg], dq[leg]) for leg in LEGS}
    stance = stance_legs(positions, foot_vels, band, vz_max)

    total = [0.0, 0.0, 0.0]
    for leg in stance:
        wxp = _cross(omega, positions[leg])
        for axis in range(3):
            total[axis] += -foot_vels[leg][axis] - wxp[axis]
    n = len(stance)
    return tuple(c / n for c in total), stance


def rotate_to_world(v, roll, pitch, yaw):
    """Turn a body-frame vector into the world frame with R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    R = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
         [-sp, cp * sr, cp * cr]]
    return tuple(sum(R[i][j] * v[j] for j in range(3)) for i in range(3))


def quaternion_to_rpy(x, y, z, w):
    """Quaternion -> (roll, pitch, yaw) in radians."""
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    sp = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(sp)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def rpy_to_quaternion(roll, pitch, yaw):
    """(roll, pitch, yaw) -> quaternion (x, y, z, w)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


FOOT_R = 0.02  # m, foot sphere radius, must match foot_r in the URDF


def body_height(angles, stance, roll=0.0, pitch=0.0, yaw=0.0, foot_r=FOOT_R):
    """How high the body sits above the ground (m), from the stance feet.

    The feet are rotated into the world frame first, so a tilted body still gives the right height.
    """
    q = split_joints(angles)
    drops = []
    for leg in stance:
        p = rotate_to_world(foot_position(leg, q[leg]), roll, pitch, yaw)
        drops.append(-p[2])
    return sum(drops) / len(drops) + foot_r

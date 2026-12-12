"""Leg kinematics for robo_dog (no ROS needed, so it can be unit-tested anywhere).

Each leg is a 2-link arm in its own side view (the x-z plane):
    thigh: length L1, angle q1 about the y axis
    calf:  length L2, angle q2 relative to the thigh
Zero angles = leg hangs straight down. Positive angle about y swings the foot backward.

Foot position in the thigh-joint frame (x forward, z up):
    x = -L1*sin(q1) - L2*sin(q1 + q2)
    z = -L1*cos(q1) - L2*cos(q1 + q2)
"""
import math

L1 = 0.18  # thigh length (m), must match thigh_l in the URDF
L2 = 0.18  # calf length (m), must match calf_l in the URDF

LEGS = ['FL', 'FR', 'RL', 'RR']
# Same order as config/controllers.yaml
JOINT_ORDER = [f'{leg}_{part}_joint' for leg in LEGS for part in ('hip', 'thigh', 'calf')]


def leg_fk(q1, q2):
    """Forward kinematics: joint angles -> foot (x, z)."""
    x = -L1 * math.sin(q1) - L2 * math.sin(q1 + q2)
    z = -L1 * math.cos(q1) - L2 * math.cos(q1 + q2)
    return x, z


def leg_ik(x, z):
    """Inverse kinematics: foot (x, z) -> joint angles (q1, q2), knee pointing backward.

    Raises ValueError if the foot is out of reach.
    """
    d = math.hypot(x, z)
    if d > L1 + L2 - 1e-6 or d < abs(L1 - L2) + 1e-6:
        raise ValueError(f'foot ({x:.3f}, {z:.3f}) is out of reach (distance {d:.3f} m)')

    # Law of cosines gives the knee angle. Negative = knee bends backward, like a dog's.
    c = (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    q2 = -math.acos(max(-1.0, min(1.0, c)))

    # phi: direction from hip to foot, measured from straight down (positive = backward).
    phi = math.atan2(-x, -z)
    # The thigh sits off that line by the angle the bent knee creates.
    q1 = phi - math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    return q1, q2


def stand_pose(height=0.26, x_offset=0.0):
    """All 12 joint angles for standing with feet `height` metres below the hips."""
    q1, q2 = leg_ik(x_offset, -height)
    pose = []
    for _ in LEGS:
        pose += [0.0, q1, q2]  # hip, thigh, calf
    return pose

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

L1 = 0.18       # thigh length (m), must match thigh_l in the URDF
L2 = 0.18       # calf length (m), must match calf_l in the URDF
HIP_OUT = 0.06  # thigh sits this far outside the hip axis (m), must match hip_out in the URDF

LEGS = ['FL', 'FR', 'RL', 'RR']
SIDE = {'FL': 1, 'FR': -1, 'RL': 1, 'RR': -1}  # +1 left (y > 0), -1 right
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


def leg_fk_3d(q0, q1, q2, side):
    """Full leg forward kinematics: (hip, thigh, calf) angles -> foot (x, y, z) in the hip frame.

    side is +1 for a left leg and -1 for a right leg. The planar leg (thigh and calf) sits
    HIP_OUT to the side of the hip axis, and the hip angle q0 rotates all of it about the x axis.
    """
    d = side * HIP_OUT
    x_l, z_l = leg_fk(q1, q2)
    y = math.cos(q0) * d - math.sin(q0) * z_l
    z = math.sin(q0) * d + math.cos(q0) * z_l
    return x_l, y, z


def leg_ik_3d(x, y, z, side):
    """Full leg inverse kinematics: foot (x, y, z) in the hip frame -> (q0, q1, q2).

    Step 1: in the y-z plane the foot is at distance sqrt(y^2 + z^2) from the hip axis, and the
            planar leg's own depth is z_l = -sqrt(y^2 + z^2 - d^2) (d is the sideways offset).
    Step 2: the hip angle is the angle of the foot minus the angle of the planar leg.
    Step 3: the planar leg (x, z_l) is the 2-link problem we already solved.
    """
    d = side * HIP_OUT
    r2 = y * y + z * z - d * d
    if r2 <= 1e-9:
        raise ValueError(f'foot ({x:.3f}, {y:.3f}, {z:.3f}) is too close to the hip axis')
    z_l = -math.sqrt(r2)
    q0 = math.atan2(z, y) - math.atan2(z_l, d)
    q1, q2 = leg_ik(x, z_l)
    return q0, q1, q2


def stand_pose(height=0.26, x_offset=0.0, width=0.0):
    """All 12 joint angles for standing with feet `height` metres below the hips.

    width: extra sideways distance (m) each foot is placed outward from straight below the hip.
    """
    pose = []
    for leg in LEGS:
        side = SIDE[leg]
        pose += list(leg_ik_3d(x_offset, side * (HIP_OUT + width), -height, side))
    return pose

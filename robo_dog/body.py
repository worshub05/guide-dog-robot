"""Body pose control: move the trunk while the four feet stay planted on the ground.

Frames: the "world" frame is the trunk frame when the dog stands still at its nominal pose,
so the planted feet sit at fixed world points P_nominal. If the trunk then moves to position t
with orientation R (roll, pitch, yaw), each foot is seen from the trunk at
    p_body = R^T (P_nominal - t)
and from the hip (the leg's own frame, axes parallel to the trunk) at
    p_hip = p_body - hip_position
The 3D leg IK of kinematics.py turns p_hip into the three joint angles.
"""
import math

from robo_dog.kinematics import HIP_OUT, LEGS, SIDE, leg_ik_3d

HIP_X = 0.17  # hip distance from trunk centre, forward/back (m), must match hip_x in the URDF
HIP_Y = 0.06  # hip distance from trunk centre, sideways (m), must match hip_y in the URDF


def hip_position(leg):
    """Hip joint position in the trunk frame."""
    sx = 1 if leg[0] == 'F' else -1
    return (sx * HIP_X, SIDE[leg] * HIP_Y, 0.0)


def rotation(roll, pitch, yaw):
    """Rotation matrix R = Rz(yaw) * Ry(pitch) * Rx(roll), as a 3x3 list of lists."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _mul_t(R, v):
    """R^T * v (transpose of R times vector v)."""
    return tuple(sum(R[j][i] * v[j] for j in range(3)) for i in range(3))


def nominal_feet(height=0.26, width=0.0, x_offset=0.0):
    """Planted foot positions in the nominal trunk frame, one (x, y, z) per leg."""
    feet = {}
    for leg in LEGS:
        hx, hy, hz = hip_position(leg)
        feet[leg] = (hx + x_offset, hy + SIDE[leg] * (HIP_OUT + width), hz - height)
    return feet


def feet_in_hip_frames(roll=0.0, pitch=0.0, yaw=0.0, dx=0.0, dy=0.0, dz=0.0,
                       height=0.26, width=0.0, foot_offsets=None):
    """Foot position seen from each hip when the trunk is at the given pose.

    By default the feet are planted at their nominal places. foot_offsets (optional) maps a leg
    name to an (x, y, z) offset added to that foot's place, which is how a gait moves the feet.
    """
    R = rotation(roll, pitch, yaw)
    t = (dx, dy, dz)
    out = {}
    for leg, p in nominal_feet(height, width).items():
        if foot_offsets and leg in foot_offsets:
            p = tuple(p[i] + foot_offsets[leg][i] for i in range(3))
        p_body = _mul_t(R, tuple(p[i] - t[i] for i in range(3)))
        h = hip_position(leg)
        out[leg] = tuple(p_body[i] - h[i] for i in range(3))
    return out


def body_pose_joints(roll=0.0, pitch=0.0, yaw=0.0, dx=0.0, dy=0.0, dz=0.0,
                     height=0.26, width=0.0, foot_offsets=None):
    """12 joint angles (order of JOINT_ORDER) for a trunk pose (feet planted unless foot_offsets).

    roll, pitch, yaw in radians; dx, dy, dz = trunk shift in metres (dz > 0 raises the body).
    Raises ValueError if any foot would be out of reach.
    """
    angles = []
    for leg, p in feet_in_hip_frames(roll, pitch, yaw, dx, dy, dz, height, width,
                                     foot_offsets).items():
        try:
            angles += list(leg_ik_3d(p[0], p[1], p[2], SIDE[leg]))
        except ValueError as e:
            raise ValueError(f'{leg}: {e}') from None
    return angles

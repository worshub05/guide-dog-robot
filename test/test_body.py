import math

import pytest

from robo_dog.body import (HIP_X, body_pose_joints, feet_in_hip_frames, hip_position,
                           nominal_feet, rotation)
from robo_dog.kinematics import JOINT_ORDER, LEGS, SIDE, leg_fk_3d, stand_pose


def _matvec(R, v):
    return tuple(sum(R[i][j] * v[j] for j in range(3)) for i in range(3))


def test_neutral_pose_equals_stand_pose():
    a = body_pose_joints(height=0.26)
    b = stand_pose(0.26)
    assert a == pytest.approx(b, abs=1e-12)


def test_rotation_is_orthonormal_and_identity_at_zero():
    R = rotation(0.0, 0.0, 0.0)
    assert R == [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    R = rotation(0.2, -0.1, 0.3)
    for i in range(3):
        for j in range(3):
            dot = sum(R[i][k] * R[j][k] for k in range(3))
            assert dot == pytest.approx(1.0 if i == j else 0.0, abs=1e-12)


@pytest.mark.parametrize('pose', [
    dict(roll=0.15),
    dict(pitch=-0.12),
    dict(yaw=0.25),
    dict(dz=0.03),
    dict(dx=0.04, dy=-0.03),
    dict(roll=0.1, pitch=0.08, yaw=-0.2, dx=0.02, dy=0.01, dz=-0.02),
])
def test_feet_stay_planted(pose):
    """Joint angles -> forward kinematics -> back to world must give the original foot points."""
    q = body_pose_joints(**pose)
    R = rotation(pose.get('roll', 0.0), pose.get('pitch', 0.0), pose.get('yaw', 0.0))
    t = (pose.get('dx', 0.0), pose.get('dy', 0.0), pose.get('dz', 0.0))
    nominal = nominal_feet(0.26)
    for i, leg in enumerate(LEGS):
        q0, q1, q2 = q[3 * i:3 * i + 3]
        fh = leg_fk_3d(q0, q1, q2, SIDE[leg])
        hip = hip_position(leg)
        body = tuple(fh[k] + hip[k] for k in range(3))
        world = tuple(a + b for a, b in zip(_matvec(R, body), t))
        assert world == pytest.approx(nominal[leg], abs=1e-9)


def test_raising_body_lowers_feet_relative_to_hips():
    feet = feet_in_hip_frames(dz=0.03)
    for leg in LEGS:
        assert feet[leg][2] == pytest.approx(-0.29, abs=1e-12)


def test_roll_left_up_changes_left_and_right_legs_oppositely():
    feet = feet_in_hip_frames(roll=0.15)
    # positive roll (right-hand rule about x) lifts the left side (y > 0): the left legs extend
    assert feet['FL'][2] < feet['FR'][2]


def test_pitch_changes_front_and_rear_by_the_expected_amount():
    p, h = 0.15, 0.26
    feet = feet_in_hip_frames(pitch=p)
    # z seen from the hip: -h*cos(p) -/+ HIP_X*sin(p) (front/rear), so it differs from -h by
    front = HIP_X * math.sin(p) + h * (1 - math.cos(p))
    rear = -HIP_X * math.sin(p) + h * (1 - math.cos(p))
    assert feet['FL'][2] - -h == pytest.approx(front, abs=1e-9)
    assert feet['RL'][2] - -h == pytest.approx(rear, abs=1e-9)
    assert front > 0 > rear  # opposite directions


def test_unreachable_pose_raises_with_leg_name():
    with pytest.raises(ValueError, match='FL|FR|RL|RR'):
        body_pose_joints(dz=0.2)


def test_hip_positions_match_urdf_numbers():
    assert hip_position('FL') == (HIP_X, 0.06, 0.0)
    assert hip_position('RR') == (-HIP_X, -0.06, 0.0)
    assert len(JOINT_ORDER) == 12

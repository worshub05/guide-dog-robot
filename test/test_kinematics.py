import math

import pytest

from robo_dog.kinematics import L1, L2, leg_fk, leg_ik, stand_pose


@pytest.mark.parametrize('x,z', [(0.0, -0.26), (0.05, -0.25), (-0.06, -0.22), (0.0, -0.34), (0.1, -0.15)])
def test_ik_then_fk_returns_same_foot(x, z):
    q1, q2 = leg_ik(x, z)
    fx, fz = leg_fk(q1, q2)
    assert fx == pytest.approx(x, abs=1e-9)
    assert fz == pytest.approx(z, abs=1e-9)


def test_knee_bends_backward():
    q1, q2 = leg_ik(0.0, -0.26)
    assert q2 < 0          # calf folds forward relative to thigh
    assert q1 > 0          # thigh swings back, so the knee points backward
    knee_x = -L1 * math.sin(q1)
    assert knee_x < 0


def test_out_of_reach():
    with pytest.raises(ValueError):
        leg_ik(0.0, -(L1 + L2 + 0.01))


def test_stand_pose_has_12_joints():
    pose = stand_pose(0.26)
    assert len(pose) == 12
    assert pose[0] == 0.0  # hips straight

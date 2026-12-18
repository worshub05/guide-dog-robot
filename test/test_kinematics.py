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


# ---- Day 3: full 3D leg ----
from robo_dog.kinematics import HIP_OUT, LEGS, SIDE, leg_fk_3d, leg_ik_3d  # noqa: E402


@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('x,y,z', [
    (0.0, 0.06, -0.26),
    (0.05, 0.10, -0.25),
    (-0.06, 0.08, -0.22),
    (0.0, 0.14, -0.24),
    (0.04, 0.03, -0.28),
])
def test_ik3d_then_fk3d_returns_same_foot(side, x, y, z):
    yy = side * y
    q0, q1, q2 = leg_ik_3d(x, yy, z, side)
    fx, fy, fz = leg_fk_3d(q0, q1, q2, side)
    assert fx == pytest.approx(x, abs=1e-9)
    assert fy == pytest.approx(yy, abs=1e-9)
    assert fz == pytest.approx(z, abs=1e-9)


def test_straight_down_means_hip_zero():
    for side in (1, -1):
        q0, _, _ = leg_ik_3d(0.0, side * HIP_OUT, -0.26, side)
        assert q0 == pytest.approx(0.0, abs=1e-12)


def test_wider_stance_opens_hips_symmetrically():
    left = leg_ik_3d(0.0, HIP_OUT + 0.04, -0.26, 1)[0]
    right = leg_ik_3d(0.0, -(HIP_OUT + 0.04), -0.26, -1)[0]
    assert left > 0 and right < 0
    assert left == pytest.approx(-right, abs=1e-12)


def test_stand_pose_width_zero_matches_day1():
    pose = stand_pose(0.26)
    assert pose[0] == pytest.approx(0.0, abs=1e-12)
    assert pose[1] == pytest.approx(0.7640, abs=1e-3)
    assert pose[2] == pytest.approx(-1.5280, abs=1e-3)


def test_stand_pose_feet_land_where_asked():
    pose = stand_pose(0.24, width=0.04)
    for i, leg in enumerate(LEGS):
        q0, q1, q2 = pose[3 * i:3 * i + 3]
        x, y, z = leg_fk_3d(q0, q1, q2, SIDE[leg])
        assert (x, z) == pytest.approx((0.0, -0.24), abs=1e-9)
        assert y == pytest.approx(SIDE[leg] * (HIP_OUT + 0.04), abs=1e-9)


def test_foot_too_close_to_hip_axis():
    with pytest.raises(ValueError):
        leg_ik_3d(0.0, 0.0, 0.0, 1)

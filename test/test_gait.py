import math

import pytest

from robo_dog.gait import body_speed, foot_offset, leg_joints_at
from robo_dog.kinematics import LEGS

L, H, D = 0.08, 0.04, 0.75
LIMITS = [(-0.8, 0.8), (-1.6, 2.6), (-2.7, 0.0)]  # hip, thigh, calf (from the URDF)


def test_stance_is_a_straight_line_on_the_ground():
    for p in (0.0, 0.2, 0.5, 0.7):
        dx, dz = foot_offset(p, L, H, D)
        assert dz == 0.0
        assert dx == pytest.approx(L / 2 - L * p / D)


def test_stance_covers_exactly_one_step_length():
    start = foot_offset(0.0, L, H, D)[0]
    end = foot_offset(D - 1e-12, L, H, D)[0]
    assert start - end == pytest.approx(L, abs=1e-9)


def test_swing_starts_at_the_back_and_ends_at_the_front():
    assert foot_offset(D, L, H, D) == pytest.approx((-L / 2, 0.0), abs=1e-12)
    dx, dz = foot_offset(1.0 - 1e-12, L, H, D)
    assert (dx, dz) == pytest.approx((L / 2, 0.0), abs=1e-9)


def test_swing_peak_height_is_step_height_in_the_middle():
    mid = D + (1 - D) / 2
    assert foot_offset(mid, L, H, D)[1] == pytest.approx(H, abs=1e-12)
    zs = [foot_offset(p / 1000, L, H, D)[1] for p in range(1000)]
    assert max(zs) == pytest.approx(H, abs=1e-6)
    assert min(zs) >= 0.0  # never digs into the ground


def test_cycle_is_continuous_and_periodic():
    assert foot_offset(0.0, L, H, D) == pytest.approx(foot_offset(1.0, L, H, D), abs=1e-12)
    eps = 1e-6
    for p in [i / 400 for i in range(401)] + [D, 1.0]:
        a = foot_offset(p, L, H, D)
        b = foot_offset(p + eps, L, H, D)
        assert abs(a[0] - b[0]) < 1e-4 and abs(a[1] - b[1]) < 1e-4


@pytest.mark.parametrize('boundary', [0.0, D])
def test_velocity_is_continuous_at_lift_off_and_touch_down(boundary):
    eps = 1e-6

    def vel(p):
        a = foot_offset(p - eps, L, H, D)
        b = foot_offset(p + eps, L, H, D)
        return ((b[0] - a[0]) / (2 * eps), (b[1] - a[1]) / (2 * eps))

    before = vel(boundary - 5e-6)
    after = vel(boundary + 5e-6)
    assert before[0] == pytest.approx(after[0], rel=1e-3)   # horizontal speed matches
    assert before[1] == pytest.approx(0.0, abs=1e-3)        # vertical speed is zero
    assert after[1] == pytest.approx(0.0, abs=1e-3)


def test_foot_speed_in_stance_is_minus_body_speed():
    cycle = 0.8
    v = body_speed(L, D, cycle)
    assert v == pytest.approx(0.08 / (0.75 * 0.8))
    dx1, _ = foot_offset(0.30, L, H, D)
    dx2, _ = foot_offset(0.31, L, H, D)
    assert (dx2 - dx1) / (0.01 * cycle) == pytest.approx(-v, rel=1e-9)


def test_whole_cycle_is_reachable_and_within_joint_limits_for_all_legs():
    for duty in (0.5, 0.75):
        for leg in LEGS:
            for i in range(400):
                q = leg_joints_at(leg, i / 400, 0.10, 0.05, duty)
                for val, (lo, hi) in zip(q, LIMITS):
                    assert lo <= val <= hi


@pytest.mark.parametrize('bad', [0.0, 1.0, -0.1, 1.5])
def test_bad_duty_rejected(bad):
    with pytest.raises(ValueError):
        foot_offset(0.2, L, H, bad)

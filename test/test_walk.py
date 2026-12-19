import itertools

import pytest

from robo_dog.kinematics import stand_pose
from robo_dog.trot import DUTY, trot_joints
from robo_dog.walk import (CYCLE_TIME, S_MAX, foot_steps, leg_xy, limit_command, rate_limit,
                           walk_joints)

LIMITS = [(-0.8, 0.8), (-1.6, 2.6), (-2.7, 0.0)]
PHASES = [i / 20 for i in range(20)]


def test_zero_command_is_exactly_the_neutral_stand_at_any_phase():
    steps = foot_steps(0, 0, 0)
    for p in PHASES:
        assert walk_joints(p, steps, 0.0) == pytest.approx(stand_pose(0.26), abs=1e-12)


def test_straight_walk_reproduces_the_day7_trot():
    step = 0.06
    vx = step / (DUTY * CYCLE_TIME)
    steps = foot_steps(vx, 0, 0)
    for p in PHASES:
        assert walk_joints(p, steps, 1.0) == pytest.approx(trot_joints(p, step, 0.04), abs=1e-9)


def test_forward_command_gives_equal_steps_on_every_leg():
    steps = foot_steps(0.1, 0, 0)
    assert all(s == pytest.approx((0.1 * DUTY * CYCLE_TIME, 0.0)) for s in steps.values())


def test_turning_left_shortens_the_left_steps_and_lengthens_the_right_ones():
    steps = foot_steps(0.06, 0, 0.4)
    assert steps['FL'][0] < steps['FR'][0]
    assert steps['RL'][0] < steps['RR'][0]


def test_pure_rotation_steps_match_the_formula():
    wz = 0.4
    steps = foot_steps(0, 0, wz)
    for leg, (sx, sy) in steps.items():
        x, y = leg_xy(leg)
        assert sx == pytest.approx(-wz * y * DUTY * CYCLE_TIME)
        assert sy == pytest.approx(wz * x * DUTY * CYCLE_TIME)
    # left turn: front feet are pushed sideways to the left-back of travel, rear ones the opposite way
    assert steps['FL'][1] > 0 > steps['RL'][1]


def test_sideways_command_gives_sideways_steps_only():
    steps = foot_steps(0, 0.05, 0)
    assert all(sx == 0 and sy == pytest.approx(0.05 * DUTY * CYCLE_TIME) for sx, sy in steps.values())


def test_limit_command_keeps_small_commands_and_scales_large_ones_without_changing_direction():
    assert limit_command(0.05, 0.0, 0.1) == (0.05, 0.0, 0.1)
    vx, vy, wz = 0.3, 0.1, 1.2
    lx, ly, lz = limit_command(vx, vy, wz)
    assert lx / vx == pytest.approx(ly / vy) == pytest.approx(lz / wz)
    worst = max(max(abs(a), abs(b)) for a, b in foot_steps(lx, ly, lz).values())
    assert worst == pytest.approx(S_MAX)


def test_every_allowed_command_is_reachable_and_inside_joint_limits():
    for vx, vy, wz in itertools.product((-0.1, -0.05, 0, 0.05, 0.1), (-0.05, 0, 0.05), (-0.5, -0.25, 0, 0.25, 0.5)):
        steps = foot_steps(*limit_command(vx, vy, wz))
        for p in PHASES:
            for i, v in enumerate(walk_joints(p, steps, 1.0)):
                lo, hi = LIMITS[i % 3]
                assert lo <= v <= hi, (vx, vy, wz, p, i, v)


def test_gait_is_periodic():
    steps = foot_steps(0.05, 0.02, 0.2)
    assert walk_joints(0.0, steps, 1.0) == pytest.approx(walk_joints(1.0, steps, 1.0), abs=1e-12)


def test_rate_limit():
    assert rate_limit(0.0, 1.0, 0.1) == pytest.approx(0.1)
    assert rate_limit(0.0, -1.0, 0.1) == pytest.approx(-0.1)
    assert rate_limit(0.95, 1.0, 0.1) == 1.0
    assert rate_limit(1.0, 1.0, 0.1) == 1.0


def test_lift_scales_the_foot_height_to_zero():
    steps = foot_steps(0.05, 0, 0)
    flat = walk_joints(0.8, steps, 0.0)
    lifted = walk_joints(0.8, steps, 1.0)
    assert flat != pytest.approx(lifted, abs=1e-3)

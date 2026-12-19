import pytest

from robo_dog.kinematics import stand_pose
from robo_dog.trot import (DUTY, foot_offsets, leg_phase, roll_estimate, trot_joints)

L, H = 0.06, 0.04
LIMITS = [(-0.8, 0.8), (-1.6, 2.6), (-2.7, 0.0)]
GRID = [i / 1000 for i in range(1000)]
DIAGONALS = ({'FL', 'RR'}, {'FR', 'RL'})


def on_ground(t, ramp=1.0):
    return {leg for leg, (_, _, dz) in foot_offsets(t, L, H, ramp).items() if dz == 0.0}


def test_diagonal_legs_move_together():
    for t in GRID:
        fo = foot_offsets(t, L, H)
        assert fo['FL'] == fo['RR']
        assert fo['FR'] == fo['RL']


def test_pairs_are_half_a_cycle_apart():
    assert leg_phase('FR', 0.0) == pytest.approx(0.5)
    assert foot_offsets(0.5, L, H)['FR'] == pytest.approx(foot_offsets(0.0, L, H)['FL'])


def test_always_at_least_one_full_diagonal_pair_on_the_ground():
    for t in GRID:
        g = on_ground(t)
        assert any(d <= g for d in DIAGONALS), (t, g)


def test_there_are_short_four_foot_moments_each_cycle():
    four = sum(1 for t in GRID if len(on_ground(t)) == 4) / len(GRID)
    assert four == pytest.approx(2 * (DUTY - 0.5), abs=0.02)


def test_never_fewer_than_two_feet_on_the_ground():
    assert all(len(on_ground(t)) >= 2 for t in GRID)


def test_ramp_zero_is_exactly_the_neutral_stand():
    for t in (0.0, 0.3, 0.77):
        assert trot_joints(t, L, H, ramp=0.0) == pytest.approx(stand_pose(0.26), abs=1e-12)


def test_cycle_is_periodic():
    assert trot_joints(0.0, L, H) == pytest.approx(trot_joints(1.0, L, H), abs=1e-12)


def test_all_joints_stay_within_limits():
    for t in GRID:
        for i, v in enumerate(trot_joints(t, L, H)):
            lo, hi = LIMITS[i % 3]
            assert lo <= v <= hi


def test_joint_speed_is_reasonable_for_a_one_second_cycle():
    worst = 0.0
    for i in range(1000):
        a, b = trot_joints(i / 1000, L, H), trot_joints(i / 1000 + 0.001, L, H)
        worst = max(worst, max(abs(x - y) for x, y in zip(a, b)) / 0.001)  # rad per cycle
    assert worst < 4.0  # rad/s at a 1 s cycle


def test_tilt_estimate_grows_with_slower_cycles_and_is_small_at_default():
    assert roll_estimate(1.0) < roll_estimate(2.0)
    assert roll_estimate(1.0) < 0.1  # under about 6 degrees
    assert roll_estimate(1.0, com_error=0.0) == 0.0

import pytest

from robo_dog.crawl import (DUTY, LEG_OFFSETS, crawl_joints, foot_offsets, leg_phase,
                            margin_to_polygon, stability_margin, sway_shift)
from robo_dog.kinematics import LEGS, stand_pose

L, H = 0.05, 0.04
LIMITS = [(-0.8, 0.8), (-1.6, 2.6), (-2.7, 0.0)]
GRID = [i / 1000 for i in range(1000)]


def lifted_legs(t, ramp=1.0):
    return [leg for leg, (_, _, dz) in foot_offsets(t, L, H, ramp).items() if dz >= 0.002]


def test_at_most_one_foot_is_in_the_air_at_any_time():
    assert all(len(lifted_legs(t)) <= 1 for t in GRID)
    assert any(len(lifted_legs(t)) == 1 for t in GRID)


def test_every_leg_swings_once_per_cycle_in_the_expected_order():
    order = []
    for t in GRID:
        for leg in lifted_legs(t):
            if not order or order[-1] != leg:
                order.append(leg)
    assert order == ['RR', 'FR', 'RL', 'FL']


def test_each_leg_is_on_the_ground_for_exactly_the_duty_fraction():
    for leg in LEGS:
        ground = sum(1 for t in GRID if foot_offsets(t, L, H)[leg][2] == 0.0)
        assert ground / len(GRID) == pytest.approx(DUTY, abs=0.01)


def test_without_sway_the_dog_is_on_the_edge_of_tipping():
    assert min(stability_margin(t, L, H, gain=0.0) for t in GRID) < 0.002


def test_with_sway_there_is_always_a_safe_margin():
    assert min(stability_margin(t, L, H) for t in GRID) > 0.012


@pytest.mark.parametrize('ramp', [0.1, 0.3, 0.6, 1.0])
def test_margin_stays_positive_while_ramping_in_and_out(ramp):
    assert min(stability_margin(t, L, H, ramp=ramp) for t in GRID) > 0.0


def test_ramp_zero_is_exactly_the_neutral_stand():
    for t in (0.0, 0.3, 0.77):
        assert crawl_joints(t, L, H, ramp=0.0) == pytest.approx(stand_pose(0.26), abs=1e-12)


def test_cycle_is_periodic():
    assert crawl_joints(0.0, L, H) == pytest.approx(crawl_joints(1.0, L, H), abs=1e-12)


def test_all_joints_stay_within_limits_over_the_cycle():
    for t in GRID:
        q = crawl_joints(t, L, H)
        for i, val in enumerate(q):
            lo, hi = LIMITS[i % 3]
            assert lo <= val <= hi


def test_joint_angles_change_smoothly_at_100_hz_with_a_5_second_cycle():
    step = 0.01 / 5.0
    worst = 0.0
    for i in range(1000):
        a = crawl_joints(i / 1000, L, H)
        b = crawl_joints(i / 1000 + step, L, H)
        worst = max(worst, max(abs(x - y) for x, y in zip(a, b)))
    assert worst < 0.03  # radians per 10 ms


def test_sway_moves_away_from_the_lifting_foot():
    # RR (rear right) swings during global phase 0 to 0.25, so the body shifts forward and to the left
    sx, sy = sway_shift(0.125)
    assert sx > 0 and sy > 0
    # global phase 0.125 is the middle of RR's swing: DUTY + 0.125 in that leg's own cycle
    assert leg_phase('RR', 0.125) == pytest.approx(DUTY + 0.125)


def test_margin_to_polygon_basics():
    square = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert margin_to_polygon((0.5, 0.5), square) == pytest.approx(0.5)
    assert margin_to_polygon((0.1, 0.5), square) == pytest.approx(0.1)
    assert margin_to_polygon((1.5, 0.5), square) < 0
    assert margin_to_polygon((0.5, 0.5), [(0, 0), (1, 0)]) == -1.0

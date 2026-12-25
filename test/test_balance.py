import itertools
import math

import pytest

from robo_dog.balance import (ATT_LIMIT, KD_ATT, KP_ATT, YAW_DEADBAND, YAW_LIMIT,
                              attitude_correction, clamp, heading_correction, rate_limit,
                              wrap_angle)
from robo_dog.walk import foot_steps, limit_command, walk_joints

LIMITS = [(-0.8, 0.8), (-1.6, 2.6), (-2.7, 0.0)]
PHASES = [i / 20 for i in range(20)]


def test_a_level_body_asks_for_no_correction():
    assert attitude_correction(0.0, 0.0, 0.0, 0.0) == (0.0, 0.0)


def test_the_correction_opposes_the_measured_tilt():
    """A body rolled to the right must command a left-roll, which extends the right legs."""
    r, p = attitude_correction(0.10, 0.0)
    assert r == pytest.approx(-KP_ATT * 0.10)
    assert p == 0.0
    r, p = attitude_correction(0.0, -0.10)
    assert r == 0.0
    assert p == pytest.approx(KP_ATT * 0.10)


def test_the_rate_term_uses_the_gyro_and_also_opposes():
    still = attitude_correction(0.05, 0.0, 0.0, 0.0)[0]
    falling = attitude_correction(0.05, 0.0, 0.2, 0.0)[0]
    assert falling < still                      # tipping faster -> push back harder
    assert falling == pytest.approx(-(KP_ATT * 0.05 + KD_ATT * 0.2))
    # with the Day 12 gains a fast tip reaches the clamp, which is the point of having one
    assert attitude_correction(0.05, 0.0, 1.0, 0.0)[0] == pytest.approx(-ATT_LIMIT)


def test_the_correction_is_clamped_so_the_legs_stay_reachable():
    for roll in (0.5, 1.5, -0.5, -1.5):
        r, _ = attitude_correction(roll, 0.0)
        assert abs(r) <= ATT_LIMIT + 1e-12
    assert attitude_correction(5.0, 0.0)[0] == pytest.approx(-ATT_LIMIT)


def test_the_correction_grows_with_the_error_until_it_clamps():
    out = [abs(attitude_correction(a, 0.0)[0]) for a in (0.02, 0.05, 0.10, 0.14)]
    assert out == sorted(out)


def test_heading_correction_sign_deadband_and_clamp():
    assert heading_correction(0.0) == 0.0
    assert heading_correction(YAW_DEADBAND / 2) == 0.0      # ignore errors under about a degree
    assert heading_correction(0.1) > 0                      # reference is to the left -> turn left
    assert heading_correction(-0.1) < 0
    assert heading_correction(3.0) == pytest.approx(YAW_LIMIT)
    assert heading_correction(-3.0) == pytest.approx(-YAW_LIMIT)


def test_heading_correction_takes_the_short_way_round():
    """An error of 350 degrees is really 10 degrees the other way."""
    assert heading_correction(math.radians(350)) < 0
    assert heading_correction(math.radians(350)) == pytest.approx(
        heading_correction(math.radians(-10)))


@pytest.mark.parametrize('a,expected', [(0.0, 0.0), (math.pi, -math.pi), (3 * math.pi, -math.pi),
                                        (-0.5, -0.5), (2 * math.pi + 0.3, 0.3)])
def test_wrap_angle(a, expected):
    assert wrap_angle(a) == pytest.approx(expected)


def test_clamp_and_rate_limit():
    assert clamp(5, 1) == 1 and clamp(-5, 1) == -1 and clamp(0.5, 1) == 0.5
    assert rate_limit(0.0, 1.0, 0.1) == pytest.approx(0.1)
    assert rate_limit(0.0, -1.0, 0.1) == pytest.approx(-0.1)
    assert rate_limit(0.95, 1.0, 0.1) == 1.0


def test_zero_tilt_reproduces_the_open_loop_gait_of_day_8():
    steps = foot_steps(0.08, 0, 0)
    for p in PHASES:
        assert walk_joints(p, steps, 1.0, roll=0.0, pitch=0.0) == pytest.approx(
            walk_joints(p, steps, 1.0), abs=1e-12)


def test_a_commanded_roll_extends_the_legs_on_the_expected_side():
    """This fixes the SIGN of the whole attitude loop, so it must not silently change."""
    from robo_dog.body import feet_in_hip_frames
    level = feet_in_hip_frames()
    rolled = feet_in_hip_frames(roll=0.10)
    length = lambda p: math.sqrt(sum(c * c for c in p))  # noqa: E731
    assert length(rolled['FL']) > length(level['FL'])    # positive roll lengthens the LEFT legs
    assert length(rolled['RL']) > length(level['RL'])
    assert length(rolled['FR']) < length(level['FR'])
    assert length(rolled['RR']) < length(level['RR'])


def test_every_command_stays_reachable_with_the_largest_correction_applied():
    for vx, vy, wz in itertools.product((-0.1, 0, 0.05, 0.1), (-0.05, 0, 0.05), (-0.5, 0, 0.5)):
        steps = foot_steps(*limit_command(vx, vy, wz))
        for roll, pitch in itertools.product((-ATT_LIMIT, 0, ATT_LIMIT), (-ATT_LIMIT, 0, ATT_LIMIT)):
            for p in PHASES:
                q = walk_joints(p, steps, 1.0, roll=roll, pitch=pitch)
                for i, v in enumerate(q):
                    lo, hi = LIMITS[i % 3]
                    assert lo <= v <= hi, (vx, vy, wz, roll, pitch, p, i, v)


def test_the_attitude_loop_settles_a_tilted_body_in_a_simple_model():
    """Crude plant: angular acceleration = A * (commanded tilt) + a constant disturbance.

    Proportional control cannot remove a constant disturbance, so a residual tilt is expected; what is
    being checked is that the loop converges instead of oscillating or running away.
    """
    for A in (8.0, 15.0, 30.0):
        roll, w, dt = 0.15, 0.0, 0.01
        history = []
        for _ in range(1200):
            c, _ = attitude_correction(roll, 0.0, w, 0.0)
            w += (A * c + 0.6) * dt
            roll += w * dt
            history.append(roll)
        tail = history[-200:]
        assert abs(history[-1]) < 0.15                       # better than where it started
        assert max(tail) - min(tail) < 0.01                  # settled, not oscillating

import math

import pytest

from robo_dog.crawl import crawl_joints
from robo_dog.gait import body_speed
from robo_dog.kinematics import JOINT_ORDER, LEGS, stand_pose
from robo_dog.odometry import (body_height, body_velocity, foot_position, foot_velocity,
                               leg_jacobian, quaternion_to_rpy, rotate_to_world, rpy_to_quaternion,
                               split_joints, stance_legs)
from robo_dog.walk import CYCLE_TIME, foot_steps, walk_joints

ZERO = [0.0] * 12


def sample(joints_at, cycle_time, dt=0.005):
    """Walk one cycle, returning (angles, numeric joint velocities) at each step."""
    out = []
    n = int(cycle_time / dt)
    for i in range(n):
        a = joints_at((i * dt / cycle_time) % 1.0)
        b = joints_at(((i + 1) * dt / cycle_time) % 1.0)
        out.append((a, [(y - x) / dt for x, y in zip(a, b)]))
    return out


def mean_velocity(samples):
    vs = [body_velocity(a, d)[0] for a, d in samples]
    return tuple(sum(v[i] for v in vs) / len(vs) for i in range(3))


def test_standing_still_measures_no_motion():
    v, stance = body_velocity(stand_pose(0.26), ZERO)
    assert v == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)
    assert sorted(stance) == sorted(LEGS)


def test_body_height_matches_the_commanded_stand():
    for h in (0.20, 0.26, 0.30):
        assert body_height(stand_pose(h), LEGS) == pytest.approx(h + 0.02, abs=1e-9)


def test_split_joints_rejects_the_wrong_length():
    with pytest.raises(ValueError):
        split_joints([0.0] * 11)
    assert split_joints(list(range(12)))['FR'] == (3, 4, 5)


def test_jacobian_matches_a_finite_difference_of_the_foot_position():
    q = (0.1, 0.9, -1.8)
    cols = leg_jacobian('FL', q)
    h = 1e-5
    for i in range(3):
        qp, qm = list(q), list(q)
        qp[i] += h
        qm[i] -= h
        pp, pm = foot_position('FL', qp), foot_position('FL', qm)
        for axis in range(3):
            assert cols[i][axis] == pytest.approx((pp[axis] - pm[axis]) / (2 * h), abs=1e-6)


@pytest.mark.parametrize('cmd', [(0.08, 0, 0), (0.05, 0, 0.4), (0, 0.04, 0), (-0.06, 0, 0),
                                 (0.06, 0.03, -0.3)])
def test_odometry_recovers_the_commanded_velocity_from_a_slip_free_trot(cmd):
    steps = foot_steps(*cmd)
    vs = []
    for a, d in sample(lambda p: walk_joints(p, steps, 1.0), CYCLE_TIME):
        vs.append(body_velocity(a, d, (0, 0, cmd[2]))[0])
    mean = tuple(sum(v[i] for v in vs) / len(vs) for i in range(3))
    assert mean[0] == pytest.approx(cmd[0], abs=1e-3)
    assert mean[1] == pytest.approx(cmd[1], abs=1e-3)


def test_odometry_recovers_the_crawl_speed():
    mean = mean_velocity(sample(lambda p: crawl_joints(p, 0.05, 0.04), 5.0))
    assert mean[0] == pytest.approx(body_speed(0.05, 0.75, 5.0), abs=1e-3)
    assert mean[1] == pytest.approx(0.0, abs=1e-6)


def test_stance_set_sizes_match_each_gait():
    steps = foot_steps(0.08, 0, 0)
    trot = {len(body_velocity(a, d)[1]) for a, d in sample(lambda p: walk_joints(p, steps, 1.0), CYCLE_TIME)}
    crawl = {len(body_velocity(a, d)[1]) for a, d in sample(lambda p: crawl_joints(p, 0.05, 0.04), 5.0)}
    assert trot == {2, 4}
    assert crawl == {3, 4}


def test_the_vertical_speed_test_is_what_makes_it_accurate():
    """Height alone wrongly counts a foot that has just lifted, losing about a fifth of the speed."""
    steps = foot_steps(0.08, 0, 0)
    samples = sample(lambda p: walk_joints(p, steps, 1.0), CYCLE_TIME)
    loose = [body_velocity(a, d, vz_max=1e9)[0][0] for a, d in samples]
    assert sum(loose) / len(loose) == pytest.approx(0.062, abs=0.003)
    tight = [body_velocity(a, d)[0][0] for a, d in samples]
    assert sum(tight) / len(tight) == pytest.approx(0.080, abs=1e-3)


def test_stance_falls_back_to_the_lowest_foot_when_both_tests_reject_everything():
    q = split_joints(stand_pose(0.26))
    positions = {leg: foot_position(leg, q[leg]) for leg in LEGS}
    positions['FL'] = (positions['FL'][0], positions['FL'][1], positions['FL'][2] - 0.001)
    fast = {leg: (0.0, 0.0, 5.0) for leg in LEGS}
    assert stance_legs(positions, fast) == ['FL']


def test_turning_on_the_spot_with_planted_feet_reads_as_no_linear_motion():
    """A body spinning about its own centre: the feet must move in the body frame to stay put."""
    q = stand_pose(0.26)
    wz = 0.5
    qs = split_joints(q)
    dq = []
    for leg in LEGS:
        p = foot_position(leg, qs[leg])
        want = (wz * p[1], -wz * p[0], 0.0)            # -(w x p)
        cols = leg_jacobian(leg, qs[leg])
        # solve the 3x3 system cols^T * dq = want by Cramer's rule
        m = [[cols[c][r] for c in range(3)] for r in range(3)]
        det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
               - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
               + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
        sol = []
        for c in range(3):
            mm = [row[:] for row in m]
            for r in range(3):
                mm[r][c] = want[r]
            d = (mm[0][0] * (mm[1][1] * mm[2][2] - mm[1][2] * mm[2][1])
                 - mm[0][1] * (mm[1][0] * mm[2][2] - mm[1][2] * mm[2][0])
                 + mm[0][2] * (mm[1][0] * mm[2][1] - mm[1][1] * mm[2][0]))
            sol.append(d / det)
        dq += sol
    v, _ = body_velocity(q, dq, (0.0, 0.0, wz))
    assert v == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)


def test_rotate_to_world():
    assert rotate_to_world((1, 0, 0), 0, 0, math.pi / 2) == pytest.approx((0, 1, 0), abs=1e-12)
    assert rotate_to_world((1, 0, 0), 0, 0, 0) == pytest.approx((1, 0, 0), abs=1e-12)


@pytest.mark.parametrize('rpy', [(0, 0, 0), (0.1, -0.2, 1.3), (-0.3, 0.4, -2.0)])
def test_quaternion_round_trip(rpy):
    assert quaternion_to_rpy(*rpy_to_quaternion(*rpy)) == pytest.approx(rpy, abs=1e-12)

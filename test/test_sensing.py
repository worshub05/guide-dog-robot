import math

import pytest

from robo_dog.crawl import stability_margin
from robo_dog.dog_body import (COM_OFFSET_X, COM_OFFSET_X_NO_SENSORS, SENSOR_PARTS, TOTAL_MASS,
                               centre_of_mass)
from robo_dog.sensing import (CAMERA_TILT, CAMERA_VFOV, NECK_TILT_MAX, NECK_TILT_MIN, camera_height,
                              floor_view, floor_view_with_neck, lidar_height,
                              lidar_min_visible_height, max_safe_speed, neck_floor_range,
                              stopping_distance)

GRID = [i / 500 for i in range(500)]


def test_sensors_sit_where_the_urdf_puts_them():
    assert camera_height() == pytest.approx(0.41)
    assert lidar_height() == pytest.approx(0.50)


def test_the_camera_cannot_see_the_floor_right_in_front_of_it():
    """The number that sets a safe walking speed: everything nearer than this is invisible."""
    near, far = floor_view()
    assert near == pytest.approx(0.41, abs=0.01)
    assert far == float('inf')        # the top ray is above horizontal, so it never meets the floor


def test_tilting_the_camera_down_shrinks_the_blind_zone():
    angles = [math.radians(d) for d in (0, 10, 15, 25)]
    nears = [floor_view(tilt_down=a)[0] for a in angles]
    assert nears == sorted(nears, reverse=True)
    assert floor_view(tilt_down=0.0)[0] == pytest.approx(0.71, abs=0.01)


def test_a_level_camera_sees_the_horizon_and_a_steep_one_does_not():
    assert floor_view(tilt_down=0.0)[1] == float('inf')
    near, far = floor_view(tilt_down=math.radians(45))
    assert far < 10.0                 # looking down steeply, even the top ray hits the floor


def test_the_neck_can_sweep_from_under_its_chin_to_over_two_metres():
    closest, furthest = neck_floor_range()
    assert closest <= 0.0             # fully down, it sees the floor beneath its own head
    assert furthest == pytest.approx(2.19, abs=0.05)
    assert floor_view_with_neck(0.0)[0] == pytest.approx(floor_view()[0])


def test_neck_tilt_limits_are_the_right_way_round():
    assert NECK_TILT_MIN < 0 < NECK_TILT_MAX                       # negative looks up
    assert floor_view_with_neck(NECK_TILT_MAX)[0] < floor_view_with_neck(NECK_TILT_MIN)[0]


def test_a_2d_lidar_is_blind_to_low_obstacles_at_every_distance():
    """Not a limitation of this LiDAR: a limitation of scanning in a plane."""
    assert lidar_min_visible_height() == pytest.approx(0.50)
    assert lidar_min_visible_height(height=0.2) == pytest.approx(0.2)


def test_stopping_distance_grows_faster_than_speed():
    d = [stopping_distance(v) for v in (0.08, 0.15, 0.30, 0.50)]
    assert d == sorted(d)
    assert d[0] == pytest.approx(0.061, abs=0.002)
    assert d[3] / d[0] > 4 * (0.50 / 0.08) / 4        # quadratic term dominates at speed


def test_the_blind_zone_is_not_what_limits_the_current_speed():
    """At 0.08 m/s the dog stops in 6 cm inside a 44 cm blind zone: the gait is the limit, not sight."""
    assert max_safe_speed() == pytest.approx(0.29, abs=0.02)
    assert stopping_distance(0.08) < floor_view()[0] / 5


def test_max_safe_speed_agrees_with_stopping_distance():
    v = max_safe_speed(sight_distance=1.0)
    assert stopping_distance(v) == pytest.approx(1.0, abs=1e-6)


def test_the_sensors_fit_inside_the_day_13_mass_budget():
    total, com = centre_of_mass(with_sensors=True)
    assert total == pytest.approx(TOTAL_MASS, abs=1e-9)
    assert sum(m for _, m, _ in SENSOR_PARTS) == pytest.approx(0.31, abs=1e-9)
    assert com[0] == pytest.approx(COM_OFFSET_X, abs=1e-4)
    # the camera's 60 g on the head moved it forward; the LiDAR at x=0 moved it not at all
    assert com[0] > COM_OFFSET_X_NO_SENSORS
    assert com[0] - COM_OFFSET_X_NO_SENSORS == pytest.approx(0.06 * 0.425 / TOTAL_MASS, abs=2e-4)


def test_the_crawl_margin_survives_the_sensor_payload():
    worst = min(stability_margin(t, 0.05, 0.04, com_x=COM_OFFSET_X) for t in GRID)
    assert worst == pytest.approx(0.0127, abs=0.001)
    assert worst > 0.012              # the Day 13 target


def test_the_head_payload_budget_is_now_nearly_spent():
    """Day 13 had about 0.1 kg of room on the head. The camera took 0.06 kg of it.

    Anything more on the head from here needs compensating mass at the tail, which is what a real
    quadruped designer does and the reason robots have tails they never wag.
    """
    def offset_after(extra_kg, at_x=0.425):
        return COM_OFFSET_X + extra_kg * at_x / TOTAL_MASS

    margin = lambda c: min(stability_margin(t, 0.05, 0.04, com_x=c) for t in GRID)  # noqa: E731
    assert margin(offset_after(0.03)) > 0.012        # a little more still fits
    assert margin(offset_after(0.15)) < 0.012        # much more does not

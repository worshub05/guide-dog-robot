import math

import pytest

from robo_dog.home import (DOG_WIDTH, DOOR_WIDTH, FURNITURE, HANDLER_WIDTH, LIDAR_PLANE, PLACES,
                           ROOMS, WALL_SPECS, WALL_THICK, X_MAX, X_MIN, Y_MAX, Y_MIN, doorways,
                           footprint, inside_furniture, inside_house, lidar_invisible_furniture,
                           overlaps, pair_clearance, room_of, visible_to_lidar, wall_segments)
from robo_dog.sensing import lidar_height


def test_the_lidar_plane_matches_the_real_sensor_height():
    """If the LiDAR moves, the list of furniture it cannot see changes, so these must agree."""
    assert LIDAR_PLANE == pytest.approx(lidar_height(), abs=1e-9)


def test_every_doorway_fits_a_dog_and_a_handler_together():
    """The constraint that matters indoors: a gap the dog fits is not a gap the PAIR fits."""
    assert pair_clearance() == pytest.approx(max(DOG_WIDTH, HANDLER_WIDTH) + 0.15)
    assert len(doorways()) == 5
    for _, _, _, width in doorways():
        assert width >= pair_clearance(), 'a doorway is too narrow for the pair'
    assert DOOR_WIDTH - pair_clearance() == pytest.approx(0.10, abs=0.001)


def test_no_furniture_overlaps_any_other():
    for i, a in enumerate(FURNITURE):
        for b in FURNITURE[i + 1:]:
            assert not overlaps(footprint(a), footprint(b)), f'{a[0]} overlaps {b[0]}'


def test_all_furniture_is_inside_the_rooms_not_in_the_walls():
    """Inside the outer extent is not enough: the walls are 0.12 m thick and have inner faces."""
    half = WALL_THICK / 2
    for item in FURNITURE:
        x0, y0, x1, y1 = footprint(item)
        assert X_MIN + half <= x0 and x1 <= X_MAX - half, f'{item[0]} is in an east-west wall'
        assert Y_MIN + half <= y0 and y1 <= Y_MAX - half, f'{item[0]} is in a north-south wall'


def test_no_furniture_sits_in_a_wall():
    for item in FURNITURE:
        fx0, fy0, fx1, fy1 = footprint(item)
        for axis, fixed, lo, hi in wall_segments():
            if axis == 'h':
                wall = (lo, fixed - WALL_THICK / 2, hi, fixed + WALL_THICK / 2)
            else:
                wall = (fixed - WALL_THICK / 2, lo, fixed + WALL_THICK / 2, hi)
            assert not overlaps((fx0, fy0, fx1, fy1), wall), f'{item[0]} is inside a wall'


def test_no_furniture_blocks_a_doorway():
    """A blocked door makes a room unreachable, which no amount of clever navigation fixes."""
    for axis, fixed, centre, width in doorways():
        if axis == 'h':
            gap = (centre - width / 2, fixed - 0.5, centre + width / 2, fixed + 0.5)
        else:
            gap = (fixed - 0.5, centre - width / 2, fixed + 0.5, centre + width / 2)
        for item in FURNITURE:
            assert not overlaps(footprint(item), gap), f'{item[0]} blocks a doorway'


def test_every_named_place_is_somewhere_the_dog_could_stand():
    for name, (x, y, yaw) in PLACES.items():
        assert inside_house(x, y), f'{name} is outside the house'
        assert room_of(x, y) is not None, f'{name} is in no room'
        assert inside_furniture(x, y) is None, f'{name} is inside the {inside_furniture(x, y)}'
        assert -math.pi <= yaw <= math.pi, f'{name} has an out-of-range yaw'


def test_named_places_have_room_for_the_dog_around_them():
    """Standing ON a free point is not enough: the dog is 0.40 m long and 0.32 m wide."""
    for name, (x, y, _) in PLACES.items():
        blocker = inside_furniture(x, y, margin=max(DOG_WIDTH, 0.40) / 2)
        assert blocker is None, f'{name} is within half a dog of the {blocker}'


def test_every_room_has_a_named_place_in_it():
    rooms_with_places = {room_of(x, y) for x, y, _ in PLACES.values()}
    assert set(ROOMS) <= rooms_with_places, f'no named place in {set(ROOMS) - rooms_with_places}'


def test_the_rooms_tile_the_house_without_overlapping():
    names = list(ROOMS)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ax0, ay0, ax1, ay1 = ROOMS[a]
            bx0, by0, bx1, by1 = ROOMS[b]
            # rooms may share an edge, so overlap is only real if it has area
            assert not (ax0 < bx1 - 1e-9 and bx0 < ax1 - 1e-9
                        and ay0 < by1 - 1e-9 and by0 < ay1 - 1e-9), f'{a} overlaps {b}'
    assert sum((x1 - x0) * (y1 - y0) for x0, y0, x1, y1 in ROOMS.values()) == pytest.approx(
        (X_MAX - X_MIN) * (Y_MAX - Y_MIN))


def test_some_furniture_is_deliberately_invisible_to_the_lidar():
    """The point of the house: SLAM's map will be incomplete in ways we can name in advance."""
    invisible = lidar_invisible_furniture()
    assert set(invisible) == {'coffee_table', 'bed', 'shoe_box'}
    for item in FURNITURE:
        assert visible_to_lidar(item) == (item[3] >= LIDAR_PLANE)


def test_the_invisible_furniture_is_tall_enough_to_matter():
    """Something the LiDAR misses is only interesting if the dog could trip on it."""
    heights = {name: h for name, _, _, h in FURNITURE}
    for name in lidar_invisible_furniture():
        assert heights[name] >= 0.10, f'{name} is too low to be a hazard'
        assert heights[name] < LIDAR_PLANE


def test_walls_enclose_the_house_except_at_doors():
    """Total wall length must equal the uncut length less the door gaps."""
    total = sum(hi - lo for _, _, lo, hi in wall_segments())
    uncut = sum(hi - lo for _, _, lo, hi, _ in WALL_SPECS)
    assert total == pytest.approx(uncut - len(doorways()) * DOOR_WIDTH, abs=1e-9)
    assert total == pytest.approx(44.55, abs=0.01)


def test_the_corridor_is_wide_enough_to_walk_down():
    x0, y0, x1, y1 = ROOMS['corridor']
    assert (y1 - y0) >= pair_clearance() + 0.3

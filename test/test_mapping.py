import math

import pytest

from robo_dog.home import DOG_WIDTH, DOOR_WIDTH, HANDLER_WIDTH, X_MAX, X_MIN, Y_MAX, Y_MIN
from robo_dog.mapping import (DOG_LENGTH, MAP_MARGIN, RESOLUTION, cells, coarsest_usable_resolution,
                              dog_radius, expected_doorway_gaps, expected_wall_length,
                              free_width_through, map_size, must_not_appear, pair_radius, passable)


def test_the_pair_is_what_has_to_fit_not_the_dog():
    """The handler is wider than the dog, so inflating by the dog's radius would be optimistic."""
    assert dog_radius() == pytest.approx(math.hypot(DOG_LENGTH, DOG_WIDTH) / 2, abs=1e-9)
    assert pair_radius() == pytest.approx(HANDLER_WIDTH / 2, abs=1e-9)
    assert pair_radius() > dog_radius()


def test_a_doorway_survives_inflation_but_only_just():
    free = free_width_through(DOOR_WIDTH, pair_radius())
    assert free == pytest.approx(0.25, abs=0.001)
    assert passable(DOOR_WIDTH, pair_radius())
    assert cells(free) == 5


def test_a_narrower_door_would_close_entirely():
    """0.60 m is a real cupboard-door width, and the pair simply does not fit."""
    assert free_width_through(0.60, pair_radius()) == pytest.approx(0.0, abs=1e-9)
    assert not passable(0.60, pair_radius())
    assert not passable(0.55, pair_radius())


def test_the_resolution_is_chosen_by_the_doorway_not_by_default():
    """The finest feature that must survive sets the cell size."""
    assert coarsest_usable_resolution() == pytest.approx(0.0833, abs=0.001)
    assert passable(DOOR_WIDTH, pair_radius(), resolution=0.05)
    assert passable(DOOR_WIDTH, pair_radius(), resolution=0.08)
    assert not passable(DOOR_WIDTH, pair_radius(), resolution=0.10)
    assert RESOLUTION < coarsest_usable_resolution()


def test_finer_resolution_never_closes_a_gap_that_a_coarser_one_opened():
    for r in (0.01, 0.02, 0.05):
        assert passable(DOOR_WIDTH, pair_radius(), resolution=r)


def test_the_map_covers_the_house_with_a_margin():
    w, h = map_size()
    assert w == cells(X_MAX - X_MIN + 2 * MAP_MARGIN)
    assert h == cells(Y_MAX - Y_MIN + 2 * MAP_MARGIN)
    assert (w, h) == (200, 160)


def test_the_map_must_show_every_doorway():
    gaps = expected_doorway_gaps()
    assert len(gaps) == 5
    for _, _, _, width in gaps:
        assert width == pytest.approx(DOOR_WIDTH)


def test_the_scan_can_see_every_wall():
    """Every wall is 2.4 m, well above the 0.50 m scan plane, so none of it is excused."""
    assert expected_wall_length() == pytest.approx(44.55, abs=0.01)


def test_three_things_must_be_absent_from_the_map():
    """A map that contains these would mean the scan is not the plane we think it is."""
    assert set(must_not_appear()) == {'coffee_table', 'bed', 'shoe_box'}

import math

import pytest

from robo_dog.crawl import stability_margin
from robo_dog.dog_body import (COM_OFFSET_X, COM_OFFSET_X_NO_HEAD, HEAD_PARTS, TOTAL_MASS,
                               centre_of_mass, leg_parts)
from robo_dog.kinematics import JOINT_ORDER

GRID = [i / 500 for i in range(500)]


def test_total_mass_is_unchanged_by_adding_the_head():
    """The trunk gave up exactly what the head, neck and tail weigh, so the dog still masses 12.4 kg."""
    with_head, _ = centre_of_mass(with_head=True)
    without, _ = centre_of_mass(with_head=False)
    assert with_head == pytest.approx(TOTAL_MASS, abs=1e-9)
    assert without == pytest.approx(TOTAL_MASS, abs=1e-9)
    assert sum(m for _, m, _ in HEAD_PARTS) == pytest.approx(1.39, abs=1e-9)


def test_there_is_a_mass_entry_for_every_leg_link():
    assert len(leg_parts()) == len(JOINT_ORDER)       # 4 legs x 3 links


def test_the_dog_was_rear_biased_before_it_had_a_head():
    """The finding that made this day matter: the legs put the mass behind the trunk centre."""
    _, com = centre_of_mass(with_head=False)
    assert com[0] == pytest.approx(COM_OFFSET_X_NO_HEAD, abs=1e-4)
    assert com[0] < -0.02                              # 22 mm behind centre


def test_the_head_pulls_the_centre_of_mass_forward_to_nearly_centred():
    _, com = centre_of_mass(with_head=True)
    assert com[0] == pytest.approx(COM_OFFSET_X, abs=1e-4)
    assert abs(com[0]) < 0.006                         # within 6 mm of the trunk centre
    _, before = centre_of_mass(with_head=False)
    assert com[0] - before[0] == pytest.approx(0.026, abs=0.001)    # moved forward 26 mm


def test_the_dog_is_left_right_symmetric():
    for with_head in (False, True):
        _, com = centre_of_mass(with_head=with_head)
        assert com[1] == pytest.approx(0.0, abs=1e-12)


def test_a_lower_stand_does_not_move_the_centre_of_mass_sideways():
    for height in (0.20, 0.26, 0.30):
        _, com = centre_of_mass(height=height)
        assert com[1] == pytest.approx(0.0, abs=1e-12)


def test_day_6_overstated_the_crawl_margin_by_assuming_the_com_was_centred():
    """Day 6 claimed 16 mm. With the real pre-head centre of mass it was about 3 mm: on the edge."""
    assumed = min(stability_margin(t, 0.05, 0.04, com_x=0.0) for t in GRID)
    real_before = min(stability_margin(t, 0.05, 0.04, com_x=COM_OFFSET_X_NO_HEAD) for t in GRID)
    assert assumed == pytest.approx(0.0162, abs=0.001)
    assert real_before < 0.005
    assert real_before > 0.0                           # it did not actually fall over, but barely


def test_the_head_restores_the_crawl_margin():
    real_after = min(stability_margin(t, 0.05, 0.04, com_x=COM_OFFSET_X) for t in GRID)
    assert real_after == pytest.approx(0.0139, abs=0.001)
    assert real_after > 0.012


def test_the_margin_defaults_to_the_measured_centre_of_mass():
    """A caller who passes nothing must get the honest number, not the Day 6 assumption."""
    for t in (0.0, 0.3, 0.77):
        assert stability_margin(t, 0.05, 0.04) == pytest.approx(
            stability_margin(t, 0.05, 0.04, com_x=COM_OFFSET_X), abs=1e-12)


def test_the_margin_is_best_with_a_CENTRED_centre_of_mass_not_a_forward_one():
    """Corrects the obvious wrong reading of this day: forward is not good, centred is.

    The support polygon is symmetric front to back, so the margin peaks at zero offset and falls away
    equally in both directions. The head helps because it moves the mass TOWARDS the centre.
    """
    margin = lambda c: min(stability_margin(t, 0.05, 0.04, com_x=c) for t in GRID)  # noqa: E731
    assert margin(0.0) > margin(0.010) and margin(0.0) > margin(-0.010)
    assert margin(0.010) == pytest.approx(margin(-0.010), abs=1e-6)     # symmetric
    assert margin(0.040) < 0 and margin(-0.040) < 0                     # too far either way: it tips


def test_the_head_sensor_payload_is_budgeted():
    """Day 14 puts a camera and a LiDAR on this head, and there is not much room for them.

    Mass added at the head moves the centre of mass forward by (mass * 0.31 / 12.4) metres, and the
    margin needs |offset| under about 6 mm to stay above 12 mm. From the current +3.9 mm that leaves
    roughly 0.1 kg. More than that needs the tail made heavier to compensate.
    """
    def offset_after(extra_kg, at_x=0.31):
        return COM_OFFSET_X + extra_kg * at_x / TOTAL_MASS

    assert offset_after(0.10) == pytest.approx(0.0064, abs=0.0005)
    margin = lambda c: min(stability_margin(t, 0.05, 0.04, com_x=c) for t in GRID)  # noqa: E731
    assert margin(offset_after(0.10)) > 0.011          # 100 g is affordable
    assert margin(offset_after(0.40)) < 0.008          # 400 g is not

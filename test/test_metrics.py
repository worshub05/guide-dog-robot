import math

import pytest

from robo_dog.metrics import (ORDER, Running, csv_header, csv_row, format_summary, is_complete,
                              lateral_deviation, path_length, should_start, straight_line_distance,
                              summarise, wrap_angle)


def test_running_statistics_against_hand_computed_values():
    r = Running()
    for x in (1.0, -3.0, 2.0, -1.0):
        r.push(x)
    assert r.n == 4
    assert r.mean == pytest.approx(-0.25)
    assert r.rms == pytest.approx(math.sqrt((1 + 9 + 4 + 1) / 4))
    assert r.peak == pytest.approx(3.0)
    assert r.span == pytest.approx(5.0)


def test_running_is_safe_when_empty():
    r = Running()
    assert (r.n, r.mean, r.rms, r.peak, r.span) == (0, 0.0, 0.0, 0.0, 0.0)


def test_peak_catches_the_negative_side():
    r = Running()
    for x in (0.1, -0.9, 0.2):
        r.push(x)
    assert r.peak == pytest.approx(0.9)


def test_path_and_straight_line_distance():
    square = [(0, 0), (1, 0), (1, 1)]
    assert path_length(square) == pytest.approx(2.0)
    assert straight_line_distance(square) == pytest.approx(math.sqrt(2))
    assert path_length([(0, 0)]) == 0.0
    assert straight_line_distance([(0, 0)]) == 0.0


def test_a_straight_walk_has_no_lateral_deviation():
    rms, peak = lateral_deviation([(i * 0.1, 0.0) for i in range(20)])
    assert rms == pytest.approx(0.0, abs=1e-12)
    assert peak == pytest.approx(0.0, abs=1e-12)


def test_a_veering_walk_shows_up_as_lateral_deviation():
    """The whole point of this metric: forward distance alone would look fine here."""
    veer = [(i * 0.1, i * 0.1) for i in range(11)]      # 45 degrees off
    rms, peak = lateral_deviation(veer)
    assert peak == pytest.approx(1.0 / math.sqrt(2) * math.sqrt(2), abs=1e-9)
    assert rms > 0.5


def test_lateral_deviation_respects_the_commanded_heading():
    """Walking north is perfect if north is what was asked for."""
    north = [(0.0, i * 0.1) for i in range(20)]
    rms, _ = lateral_deviation(north, heading=math.pi / 2)
    assert rms == pytest.approx(0.0, abs=1e-12)
    rms_wrong, _ = lateral_deviation(north, heading=0.0)
    assert rms_wrong > 0.5


@pytest.mark.parametrize('a,expected', [(0.0, 0.0), (3 * math.pi, -math.pi), (2 * math.pi + 0.3, 0.3)])
def test_wrap_angle(a, expected):
    assert wrap_angle(a) == pytest.approx(expected)


def build():
    roll, pitch, gyro = Running(), Running(), Running()
    for x in (0.01, -0.02, 0.015):
        roll.push(x)
        pitch.push(x / 2)
        gyro.push(abs(x) * 10)
    pts = [(i * 0.1, 0.0) for i in range(31)]
    return summarise(roll, pitch, gyro, pts, 0.05, 0.0, 30.0)


def test_summary_has_every_key_and_sane_units():
    s = build()
    assert set(s) == set(ORDER)
    assert s['distance_m'] == pytest.approx(3.0)
    assert s['speed_mps'] == pytest.approx(0.1)
    assert s['heading_err_deg'] == pytest.approx(math.degrees(0.05))
    assert s['roll_peak_deg'] == pytest.approx(math.degrees(0.02))
    assert s['lateral_rms_m'] == pytest.approx(0.0, abs=1e-12)


def test_summary_formats_and_round_trips_to_csv():
    s = build()
    text = format_summary(s)
    assert len(text.splitlines()) == len(ORDER)
    header = csv_header().split(',')
    row = csv_row('try1', s).split(',')
    assert header[0] == 'label' and row[0] == 'try1'
    assert len(header) == len(row) == len(ORDER) + 1
    assert float(row[header.index('distance_m')]) == pytest.approx(3.0, abs=1e-3)


def test_a_run_is_measured_against_the_heading_it_started_with():
    """The sweep runs several walks back to back, so run 2 does not start pointing along world x."""
    walk = [(i * 0.1 * math.cos(1.0), i * 0.1 * math.sin(1.0)) for i in range(20)]  # straight, at 1 rad
    roll = Running().push(0.0)
    s = summarise(roll, Running().push(0.0), Running().push(0.0), walk, 1.0, 1.0, 20.0, heading=1.0)
    assert s['lateral_rms_m'] == pytest.approx(0.0, abs=1e-9)
    assert s['heading_err_deg'] == pytest.approx(0.0, abs=1e-9)
    wrong = summarise(roll, Running().push(0.0), Running().push(0.0), walk, 1.0, 1.0, 20.0, heading=0.0)
    assert wrong['lateral_rms_m'] > 0.5      # judged against world x it looks like a bad veer


def test_recording_waits_for_the_clock_as_well_as_for_motion():
    """The Day 10 bug again: a start time latched at clock zero ends the run instantly."""
    assert should_start(0.08, clock=1798212109.0, threshold=0.03) is True
    assert should_start(0.08, clock=0.0, threshold=0.03) is False      # clock not started yet
    assert should_start(0.001, clock=1798212109.0, threshold=0.03) is False


def test_completion_rejects_an_impossible_elapsed_time():
    assert is_complete(10.0, 25.0) is False
    assert is_complete(25.0, 25.0) is True
    with pytest.raises(ValueError):
        is_complete(1798212109.0, 25.0)      # what a zero start time produces
    with pytest.raises(ValueError):
        is_complete(-1.0, 25.0)

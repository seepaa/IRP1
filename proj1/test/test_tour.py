"""Tests for the pure tour logic in proj1.tour (no ROS needed)."""

import math

import pytest

from proj1.tour import from_start_frame
from proj1.tour import load_tour
from proj1.tour import Point
from proj1.tour import save_tour
from proj1.tour import should_auto_mark
from proj1.tour import should_drop_breadcrumb
from proj1.tour import Stop
from proj1.tour import to_start_frame
from proj1.tour import Tour
from proj1.tour import tour_from_dict


def test_first_breadcrumb_always_dropped():
    """The path starts where recording starts."""
    assert should_drop_breadcrumb(None, Point(3.0, 4.0), 0.25)


def test_breadcrumb_spacing():
    """Drop only once the robot has moved at least the spacing."""
    last = Point(0.0, 0.0)
    assert not should_drop_breadcrumb(last, Point(0.1, 0.1), 0.25)
    assert should_drop_breadcrumb(last, Point(0.15, 0.2), 0.25)  # 0.25 m
    assert should_drop_breadcrumb(last, Point(1.0, 0.0), 0.25)


def test_save_and_load_round_trip(tmp_path):
    """A saved tour loads back unchanged, creating missing folders."""
    tour = Tour(
        frame='odom',
        breadcrumbs=[Point(0.0, 0.0), Point(0.25, 0.0)],
        stops=[Stop('stop_1', 0.25, 0.0, 1.57, 1)],
    )
    path = save_tour(tour, str(tmp_path / 'new_folder' / 'tour.json'))
    assert load_tour(path) == tour


def test_start_frame_ahead_and_left():
    """From a start facing +y in odom, +y is ahead and -x is to the left."""
    start = (1.0, 2.0, math.pi / 2)
    assert to_start_frame(1.0, 3.0, math.pi / 2, *start) == pytest.approx(
        (1.0, 0.0, 0.0))
    assert to_start_frame(0.0, 2.0, math.pi, *start) == pytest.approx(
        (0.0, 1.0, math.pi / 2))


def test_start_frame_same_tour_from_two_starts():
    """The same drive from two different odom start poses gives one path."""
    # Start A at the origin facing +x, start B somewhere else facing 80 deg.
    # In both cases the robot drives 2 m straight, then 1 m to its left.
    a = (0.0, 0.0, 0.0)
    b = (-6.0, 4.0, math.radians(80))

    def drive(start, ahead, left):
        x0, y0, yaw0 = start
        return (x0 + ahead * math.cos(yaw0) - left * math.sin(yaw0),
                y0 + ahead * math.sin(yaw0) + left * math.cos(yaw0))

    for ahead, left in [(2.0, 0.0), (2.0, 1.0)]:
        xa, ya = drive(a, ahead, left)
        xb, yb = drive(b, ahead, left)
        assert to_start_frame(xa, ya, 0.0, *a)[:2] == pytest.approx(
            (ahead, left))
        assert to_start_frame(xb, yb, 0.0, *b)[:2] == pytest.approx(
            (ahead, left))


def test_from_start_frame_undoes_to_start_frame():
    """A point converted to the start frame and back lands where it was."""
    start = (-6.0, 4.0, math.radians(80))
    for x, y in [(0.0, 0.0), (-4.2, 6.1), (-7.5, 2.0)]:
        ahead, left, _ = to_start_frame(x, y, 0.0, *start)
        assert from_start_frame(ahead, left, *start) == pytest.approx((x, y))


def test_old_tour_files_load_as_odom():
    """A tour saved before relative_to_start existed is plain odom."""
    tour = tour_from_dict({'frame': 'odom', 'breadcrumbs': [], 'stops': []})
    assert tour.relative_to_start is False


def test_auto_mark_on_stop_key_after_moving():
    """A zero command marks a stop once the robot is far enough away."""
    start = Point(0.0, 0.0)
    assert should_auto_mark(0.0, 0.0, start, Point(1.0, 0.0), 0.25)


def test_auto_mark_ignores_motion_commands():
    """Driving or turning keys never mark a stop."""
    start = Point(0.0, 0.0)
    assert not should_auto_mark(0.1, 0.0, start, Point(1.0, 0.0), 0.25)
    assert not should_auto_mark(0.0, 0.5, start, Point(1.0, 0.0), 0.25)


def test_auto_mark_no_duplicate_at_same_spot():
    """A second zero command near the last stop is ignored."""
    last_stop = Point(1.0, 0.0)
    assert not should_auto_mark(0.0, 0.0, last_stop, Point(1.1, 0.0), 0.25)

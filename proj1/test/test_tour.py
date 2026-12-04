"""Tests for the pure tour logic in proj1.tour (no ROS needed)."""

from proj1.tour import load_tour
from proj1.tour import Point
from proj1.tour import save_tour
from proj1.tour import should_drop_breadcrumb
from proj1.tour import Stop
from proj1.tour import Tour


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

"""Tests for proj1.tour_follower (no ROS needed)."""

from proj1.go_to_point import Pose2D
from proj1.tour import Point
from proj1.tour import Stop
from proj1.tour import Tour
from proj1.tour_follower import FollowerConfig
from proj1.tour_follower import FollowState
from proj1.tour_follower import TourEvent
from proj1.tour_follower import TourFollower

CONFIG = FollowerConfig(crumb_tolerance=0.15, stop_tolerance=0.10,
                        pause_duration=10.0, skip_window=4)


def straight_tour(n, stop_indexes=()):
    """Breadcrumbs every 0.25 m along +x, with stops at the given indexes."""
    crumbs = [Point(0.25 * i, 0.0) for i in range(n)]
    stops = [Stop(f'stop_{k + 1}', crumbs[i].x, 0.0, 0.0, i)
             for k, i in enumerate(stop_indexes)]
    return Tour('odom', crumbs, stops)


def at(x, y=0.0):
    """Return a pose at (x, y) facing +x."""
    return Pose2D(x, y, 0.0)


def test_empty_tour_is_done():
    """Nothing to follow: done at once, no motion."""
    follower = TourFollower(Tour('odom'), CONFIG)
    step = follower.step(at(0.0), 0.0)
    assert follower.state is FollowState.DONE
    assert step.command.linear == 0.0


def test_reached_crumb_steers_at_next_in_same_step():
    """At breadcrumb 0, the same step already drives toward breadcrumb 1."""
    follower = TourFollower(straight_tour(4), CONFIG)
    step = follower.step(at(0.0), 0.0)
    assert follower.index == 1
    assert step.command.linear > 0.0
    assert step.event is TourEvent.NONE


def test_pauses_at_stop_then_continues():
    """Arrive at a stop, hold for pause_duration, then move on."""
    follower = TourFollower(straight_tour(4, stop_indexes=[2]), CONFIG)
    step = follower.step(at(0.5), 0.0)
    assert step.event is TourEvent.ARRIVED_AT_STOP
    assert step.stop.name == 'stop_1'
    assert follower.state is FollowState.PAUSED

    still = follower.step(at(0.5), 9.9)
    assert still.command.linear == 0.0 and still.command.angular == 0.0

    moving = follower.step(at(0.5), 10.0)
    assert follower.state is FollowState.FOLLOWING
    assert follower.index == 3
    assert moving.command.linear > 0.0


def test_stop_uses_tighter_tolerance():
    """0.12 m away counts for a breadcrumb but not for a stop."""
    crumb = TourFollower(straight_tour(3), CONFIG)
    crumb.index = 2
    assert crumb.step(at(0.38), 0.0).event is TourEvent.TOUR_DONE

    stop = TourFollower(straight_tour(3, stop_indexes=[2]), CONFIG)
    stop.index = 2
    assert stop.step(at(0.38), 0.0).event is TourEvent.NONE


def test_tour_done_after_last_crumb():
    """Reaching the last breadcrumb ends the tour exactly once."""
    follower = TourFollower(straight_tour(2), CONFIG)
    assert follower.step(at(0.25), 0.0).event is TourEvent.TOUR_DONE
    assert follower.state is FollowState.DONE
    assert follower.step(at(0.25), 1.0).event is TourEvent.NONE


def test_tour_ending_on_a_stop_finishes_after_pause():
    """If the last breadcrumb is a stop, the tour ends when the pause does."""
    follower = TourFollower(straight_tour(2, stop_indexes=[1]), CONFIG)
    follower.index = 1
    assert follower.step(at(0.25), 0.0).event is TourEvent.ARRIVED_AT_STOP
    assert follower.step(at(0.25), 10.0).event is TourEvent.TOUR_DONE


def test_skip_ahead_when_pushed_forward():
    """Pushed past two breadcrumbs: target the closest one, not go back."""
    follower = TourFollower(straight_tour(8), CONFIG)
    follower.step(at(0.68, 0.3), 0.0)
    assert follower.index == 3          # crumb at x=0.75 is closest


def test_skip_ahead_never_passes_a_stop():
    """Even when a later breadcrumb is closer, the stop is visited first."""
    follower = TourFollower(straight_tour(8, stop_indexes=[2]), CONFIG)
    follower.step(at(1.0, 0.3), 0.0)
    assert follower.index == 2


def test_skip_ahead_limited_to_window():
    """A breadcrumb beyond skip_window is ignored even if it is closest."""
    follower = TourFollower(straight_tour(10), CONFIG)
    follower.step(at(2.0, 0.5), 0.0)
    assert follower.index == 4          # 0 + skip_window

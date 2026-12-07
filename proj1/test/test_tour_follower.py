"""Tests for proj1.tour_follower (no ROS needed)."""

import math

from proj1.go_to_point import Pose2D
from proj1.perception import ScanSummary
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


# --- Recovery: blocked path and detour ------------------------------------

def scan(front=5.0, left=5.0, right=5.0):
    """A ScanSummary with the given sector distances (m)."""
    return ScanSummary(front=front, left=left, right=right)


def test_no_scan_means_never_blocked():
    """Without a scan the follower keeps driving (old behavior)."""
    follower = TourFollower(straight_tour(6), CONFIG)
    assert follower.step(at(0.0), 0.0).command.linear > 0.0


def test_stops_when_something_is_close_ahead():
    """A person 0.4 m ahead: stop and report BLOCKED."""
    follower = TourFollower(straight_tour(6), CONFIG)
    step = follower.step(at(0.0), 0.0, scan(front=0.4))
    assert step.event is TourEvent.BLOCKED
    assert follower.state is FollowState.BLOCKED
    assert step.command.linear == 0.0 and step.command.angular == 0.0


def test_resumes_only_after_clear_time():
    """A brief clear gap is not enough; a steady one resumes the tour."""
    follower = TourFollower(straight_tour(6), CONFIG)
    follower.step(at(0.0), 0.0, scan(front=0.4))
    follower.step(at(0.0), 1.0, scan())            # clear starts
    assert follower.step(at(0.0), 1.5, scan()).command.linear == 0.0
    step = follower.step(at(0.0), 2.0, scan())     # clear for 1.0 s
    assert step.event is TourEvent.RESUMED
    assert step.command.linear > 0.0


def test_blocked_again_restarts_clear_timer():
    """Clear, then blocked again, then clear: the 1 s starts over."""
    follower = TourFollower(straight_tour(6), CONFIG)
    follower.step(at(0.0), 0.0, scan(front=0.4))
    follower.step(at(0.0), 1.0, scan())
    follower.step(at(0.0), 1.5, scan(front=0.4))
    follower.step(at(0.0), 2.0, scan())
    assert follower.step(at(0.0), 2.5, scan()).command.linear == 0.0


def test_detour_after_waiting_goes_to_freer_side():
    """Blocked for detour_after: detour to the side with more room."""
    follower = TourFollower(straight_tour(10), CONFIG)
    follower.step(at(0.0), 0.0, scan(front=0.4, left=0.5, right=3.0))
    step = follower.step(at(0.0), 10.0,
                         scan(front=0.4, left=0.5, right=3.0))
    assert step.event is TourEvent.DETOUR
    assert follower.state is FollowState.DETOUR
    target = follower.detour_target
    assert target.y < 0.0                          # right side (more room)
    assert target.x > 0.25                         # further along the path


def test_detour_reached_rejoins_path():
    """At the detour point the follower goes back to the breadcrumbs."""
    follower = TourFollower(straight_tour(10), CONFIG)
    follower.step(at(0.0), 0.0, scan(front=0.4, right=3.0))
    follower.step(at(0.0), 10.0, scan(front=0.4, right=3.0))
    target = follower.detour_target
    step = follower.step(at(target.x, target.y), 12.0, scan())
    assert follower.state is FollowState.FOLLOWING
    assert step.event is TourEvent.RESUMED


def test_max_detours_then_keep_waiting():
    """After max_detours on one leg, the robot waits instead."""
    config = FollowerConfig(detour_after=10.0, max_detours=1)
    follower = TourFollower(straight_tour(10), config)
    follower.step(at(0.0), 0.0, scan(front=0.4))
    follower.step(at(0.0), 10.0, scan(front=0.4))        # detour 1
    follower.step(at(0.0), 11.0, scan(front=0.25))       # blocked again
    step = follower.step(at(0.0), 30.0, scan(front=0.4))
    assert follower.state is FollowState.BLOCKED
    assert step.event is TourEvent.NONE


def test_detour_never_aims_past_next_stop():
    """The detour point is beside the next stop at the furthest."""
    follower = TourFollower(straight_tour(10, stop_indexes=[2]), CONFIG)
    follower.step(at(0.0), 0.0, scan(front=0.4))
    follower.step(at(0.0), 10.0, scan(front=0.4))
    assert math.isclose(follower.detour_target.x, 0.5)   # stop at x=0.5


def test_detour_starts_while_person_still_ahead():
    """The person is still 0.4 m ahead when the detour begins: keep going."""
    follower = TourFollower(straight_tour(10), CONFIG)
    room_right = scan(front=0.4, left=0.5, right=3.0)
    follower.step(at(0.0), 0.0, room_right)
    follower.step(at(0.0), 10.0, room_right)
    step = follower.step(at(0.0), 10.1, room_right)
    assert follower.state is FollowState.DETOUR
    assert step.command.angular < 0.0            # turning right, around


def test_detour_stops_if_someone_steps_right_in_front():
    """During a detour, something within 0.3 m still stops the robot."""
    follower = TourFollower(straight_tour(10), CONFIG)
    follower.step(at(0.0), 0.0, scan(front=0.4))
    follower.step(at(0.0), 10.0, scan(front=0.4))
    step = follower.step(at(0.0), 10.1, scan(front=0.25))
    assert follower.state is FollowState.BLOCKED
    assert step.event is TourEvent.BLOCKED


# Party check. ``group`` is the distance to someone on the path behind:
# a number when someone follows, inf when nobody, None when unknown.
NOBODY = math.inf


def test_unknown_group_never_waits():
    """Without a group reading the follower keeps driving (old behavior)."""
    follower = TourFollower(straight_tour(20), CONFIG)
    follower.step(at(0.0), 0.0)
    step = follower.step(at(0.0), 30.0)
    assert step.command.linear > 0.0


def test_group_following_keeps_driving():
    """Someone 1 m behind on the path: no waiting."""
    follower = TourFollower(straight_tour(20), CONFIG)
    follower.step(at(0.0), 0.0, group=1.0)
    step = follower.step(at(0.0), 10.0, group=1.0)
    assert follower.state is FollowState.FOLLOWING
    assert step.command.linear > 0.0


def test_waits_after_nobody_follows_for_3_s():
    """Short gaps are fine; 3 s with nobody behind stops the robot."""
    follower = TourFollower(straight_tour(20), CONFIG)
    follower.step(at(0.0), 0.0, group=1.0)
    assert follower.step(at(0.0), 2.9, group=NOBODY).command.linear > 0.0
    step = follower.step(at(0.0), 3.0, group=NOBODY)
    assert step.event is TourEvent.WAITING_FOR_GROUP
    assert follower.state is FollowState.WAITING
    assert step.command.linear == 0.0 and step.command.angular == 0.0


def test_resumes_when_group_catches_up():
    """Someone back on the path ends the wait."""
    follower = TourFollower(straight_tour(20), CONFIG)
    follower.step(at(0.0), 0.0, group=1.0)
    follower.step(at(0.0), 3.0, group=NOBODY)
    assert follower.step(at(0.0), 5.0, group=NOBODY).command.linear == 0.0
    assert follower.step(at(0.0), 6.0, group=1.2).command.linear == 0.0
    step = follower.step(at(0.0), 7.0, group=1.0)     # back for 1 s
    assert step.event is TourEvent.GROUP_CAUGHT_UP
    assert step.command.linear > 0.0


def test_brief_reading_does_not_end_the_wait():
    """Someone lingering at the edge of the range flickers in and out."""
    follower = TourFollower(straight_tour(20), CONFIG)
    follower.step(at(0.0), 0.0, group=1.0)
    follower.step(at(0.0), 3.0, group=NOBODY)          # waiting
    follower.step(at(0.0), 4.0, group=1.45)            # seen once
    follower.step(at(0.0), 4.5, group=NOBODY)          # gone again
    step = follower.step(at(0.0), 5.2, group=1.45)     # seen again
    assert follower.state is FollowState.WAITING
    assert step.command.linear == 0.0


def test_gives_up_after_20_s_until_next_stop():
    """After 20 s the robot carries on and does not wait again this leg."""
    follower = TourFollower(straight_tour(20, stop_indexes=[10]), CONFIG)
    follower.step(at(0.0), 0.0, group=1.0)
    follower.step(at(0.0), 3.0, group=NOBODY)
    step = follower.step(at(0.0), 23.0, group=NOBODY)
    assert step.event is TourEvent.GROUP_LOST
    assert step.command.linear > 0.0
    step = follower.step(at(0.0), 40.0, group=NOBODY)
    assert follower.state is FollowState.FOLLOWING
    assert step.command.linear > 0.0
    # Reaching the stop re-arms the check for the next leg.
    follower.index = 10
    step = follower.step(at(2.5), 41.0, group=NOBODY)
    assert step.event is TourEvent.ARRIVED_AT_STOP
    assert follower.party_given_up is False


def test_no_waiting_during_stop_pause():
    """The group may wander at a stop; the 3 s only count while driving."""
    follower = TourFollower(straight_tour(20, stop_indexes=[2]), CONFIG)
    follower.step(at(0.5), 0.0, group=1.0)                # at the stop
    assert follower.state is FollowState.PAUSED
    follower.step(at(0.5), 9.0, group=NOBODY)
    step = follower.step(at(0.5), 10.0, group=NOBODY)     # pause over
    assert follower.state is FollowState.FOLLOWING
    assert step.command.linear > 0.0


def test_path_behind_needs_enough_driving():
    """No path to check until the robot has driven the requested length."""
    follower = TourFollower(straight_tour(20), CONFIG)
    assert follower.path_behind(at(0.0), 1.5) is None
    follower.index = 8                                    # at x = 2.0
    path = follower.path_behind(at(1.9), 1.5)
    assert path[0] == Point(1.9, 0.0)
    assert path[1] == Point(1.75, 0.0)
    assert path[-1].x <= 1.9 - 1.5 + 1e-9

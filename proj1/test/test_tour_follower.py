"""Tests for proj1.tour_follower (no ROS needed)."""

import math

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


# --- Recovery: blocked path and detour ------------------------------------
# Obstacles are (x, y) points in the robot frame: x ahead, y left. With the
# robot facing +x from the origin, that is also the tour frame.

def thing(x, y=0.0):
    """Return a small object (a person's legs) centred at (x, y)."""
    return [(x + dx, y + dy) for dx in (-0.05, 0.0, 0.05)
            for dy in (-0.05, 0.0, 0.05)]


def chair(cx, cy, size=0.45, spacing=0.05):
    """Points on the outline of a square chair seen from above."""
    n = int(round(size / spacing))
    half = size / 2.0
    pts = []
    for k in range(n + 1):
        t = -half + k * spacing
        pts += [(cx + t, cy - half), (cx + t, cy + half),
                (cx - half, cy + t), (cx + half, cy + t)]
    return pts


def to_robot(pose, world_points):
    """World points as the robot at ``pose`` sees them."""
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return [((x - pose.x) * c + (y - pose.y) * s,
             -(x - pose.x) * s + (y - pose.y) * c) for x, y in world_points]


CLEAR = []


def test_no_obstacles_means_never_blocked():
    """Without points the follower keeps driving (old behavior)."""
    follower = TourFollower(straight_tour(6), CONFIG)
    assert follower.step(at(0.0), 0.0).command.linear > 0.0
    assert follower.step(at(0.0), 0.1, CLEAR).command.linear > 0.0


def test_stops_when_something_is_close_ahead():
    """A person 0.4 m ahead: stop and report BLOCKED."""
    follower = TourFollower(straight_tour(6), CONFIG)
    step = follower.step(at(0.0), 0.0, thing(0.4))
    assert step.event is TourEvent.BLOCKED
    assert follower.state is FollowState.BLOCKED
    assert step.command.linear == 0.0 and step.command.angular == 0.0


def test_something_the_body_would_clip_counts():
    """
    Stop for something the robot's body would clip.

    0.4 m ahead and 0.2 m to the side is outside the old 20 degree cone but
    still in the robot's way.
    """
    follower = TourFollower(straight_tour(6), CONFIG)
    assert follower.step(at(0.0), 0.0, [(0.4, 0.2)]).event is (
        TourEvent.BLOCKED)


def test_things_beside_the_lane_are_ignored():
    """A table 0.5 m to the side does not stop the tour."""
    follower = TourFollower(straight_tour(6), CONFIG)
    step = follower.step(at(0.0), 0.0, thing(0.4, 0.5) + thing(0.4, -0.5))
    assert follower.state is FollowState.FOLLOWING
    assert step.command.linear > 0.0


def test_resumes_only_after_clear_time():
    """A brief clear gap is not enough; a steady one resumes the tour."""
    follower = TourFollower(straight_tour(6), CONFIG)
    follower.step(at(0.0), 0.0, thing(0.4))
    follower.step(at(0.0), 1.0, CLEAR)            # clear starts
    assert follower.step(at(0.0), 1.5, CLEAR).command.linear == 0.0
    step = follower.step(at(0.0), 2.0, CLEAR)     # clear for 1.0 s
    assert step.event is TourEvent.RESUMED
    assert step.command.linear > 0.0


def test_resume_needs_margin_beyond_block_distance():
    """Something just past 0.5 m does not count as clear (no flicker)."""
    follower = TourFollower(straight_tour(6), CONFIG)
    follower.step(at(0.0), 0.0, thing(0.4))
    follower.step(at(0.0), 1.0, [(0.58, 0.0)])
    step = follower.step(at(0.0), 3.0, [(0.58, 0.0)])
    assert follower.state is FollowState.BLOCKED
    assert step.command.linear == 0.0


def test_blocked_again_restarts_clear_timer():
    """Clear, then blocked again, then clear: the 1 s starts over."""
    follower = TourFollower(straight_tour(6), CONFIG)
    follower.step(at(0.0), 0.0, thing(0.4))
    follower.step(at(0.0), 1.0, CLEAR)
    follower.step(at(0.0), 1.5, thing(0.4))
    follower.step(at(0.0), 2.0, CLEAR)
    assert follower.step(at(0.0), 2.5, CLEAR).command.linear == 0.0


def test_goes_around_after_waiting():
    """Still blocked after detour_after: turn away to go around."""
    follower = TourFollower(straight_tour(12), CONFIG)
    obstacle = chair(0.6, 0.0)
    follower.step(at(0.0), 0.0, obstacle)
    assert follower.step(at(0.0), 4.9, obstacle).command.linear == 0.0
    step = follower.step(at(0.0), 5.0, obstacle)
    assert step.event is TourEvent.DETOUR
    assert follower.state is FollowState.DETOUR
    assert step.command.angular != 0.0


def test_goes_to_the_side_with_room():
    """Wall close on the left: go round on the right."""
    follower = TourFollower(straight_tour(12), CONFIG)
    obstacle = chair(0.6, 0.0) + [(x / 10, 0.45) for x in range(0, 15)]
    follower.step(at(0.0), 0.0, obstacle)
    step = follower.step(at(0.0), 5.0, obstacle)
    assert step.command.angular < 0.0              # turning right


def test_keeps_to_the_side_it_chose():
    """A symmetric chair does not make it dither left and right."""
    follower = TourFollower(straight_tour(12), CONFIG)
    obstacle = chair(0.7, 0.0)
    follower.step(at(0.0), 0.0, obstacle)
    first = follower.step(at(0.0), 5.0, obstacle).command.angular
    for k in range(1, 10):
        angular = follower.step(at(0.0), 5.0 + 0.1 * k, obstacle)
        assert angular.command.angular * first >= 0.0


def test_blocked_again_soon_goes_around_without_waiting():
    """Resumed, then blocked again within reblock_window: no second wait."""
    follower = TourFollower(straight_tour(12), CONFIG)
    follower.step(at(0.0), 0.0, thing(0.4))
    follower.step(at(0.0), 1.0, CLEAR)
    follower.step(at(0.0), 2.0, CLEAR)                 # resumed
    step = follower.step(at(0.0), 4.0, chair(0.6, 0.0))
    assert step.event is TourEvent.DETOUR


def test_rejoins_when_the_way_to_the_path_is_open():
    """Past the obstacle with a clear line to the rejoin crumb: back on."""
    follower = TourFollower(straight_tour(12), CONFIG)
    obstacle = chair(0.6, 0.0)
    follower.step(at(0.0), 0.0, obstacle)
    follower.step(at(0.0), 5.0, obstacle)
    goal = follower.detour_goal
    beside = Pose2D(1.2, -0.5, 0.0)          # just past the chair
    step = follower.step(beside, 8.0, to_robot(beside, obstacle))
    assert step.event is TourEvent.RESUMED
    assert follower.state is FollowState.FOLLOWING
    assert follower.index >= goal


def test_rejoin_never_past_next_stop():
    """The rejoin crumb is the next stop at the furthest."""
    follower = TourFollower(straight_tour(12, stop_indexes=[3]), CONFIG)
    follower.step(at(0.0), 0.0, chair(0.6, 0.0))
    follower.step(at(0.0), 5.0, chair(0.6, 0.0))
    assert follower.detour_goal == 3


def test_rejoin_moves_on_if_something_sits_on_it():
    """Chair on the rejoin crumb itself: aim at a crumb past it."""
    follower = TourFollower(straight_tour(16), CONFIG)
    obstacle = chair(1.0, 0.0)                         # on crumb 4 (x=1.0)
    follower.index = 1
    follower.step(at(0.5), 0.0, to_robot(at(0.5), obstacle))
    follower.step(at(0.5), 5.0, to_robot(at(0.5), obstacle))
    assert follower.crumbs[follower.detour_goal].x >= 1.5


def test_boxed_in_holds_then_waits_again():
    """Nowhere to go: stay stopped, and after detour_timeout wait again."""
    follower = TourFollower(straight_tour(12), CONFIG)
    ring = [(0.32 * math.cos(a / 10), 0.32 * math.sin(a / 10))
            for a in range(63)]
    follower.step(at(0.0), 0.0, ring)
    step = follower.step(at(0.0), 5.0, ring)
    assert step.command.linear == 0.0 and step.command.angular == 0.0
    step = follower.step(at(0.0), 36.0, ring)
    assert follower.state is FollowState.BLOCKED
    assert step.event is TourEvent.BLOCKED


def drive(follower, world_obstacles, pose, seconds, dt=0.1):
    """Simulate the robot following commands; return poses and events."""
    poses, events = [], []
    t = 0.0
    while t < seconds and follower.state is not FollowState.DONE:
        step = follower.step(pose, t, to_robot(pose, world_obstacles))
        events.append(step.event)
        v, w = step.command.linear, step.command.angular
        yaw = pose.yaw + w * dt
        pose = Pose2D(pose.x + v * math.cos(yaw) * dt,
                      pose.y + v * math.sin(yaw) * dt, yaw)
        poses.append(pose)
        t += dt
    return poses, events


def clearance(poses, world_obstacles):
    """Closest any obstacle point came to the robot's centre."""
    return min(math.hypot(p.x - x, p.y - y)
               for p in poses for x, y in world_obstacles)


def test_simulated_chair_on_the_path_is_driven_around():
    """
    Drive around a chair in the middle of a 4 m leg.

    End to end: the robot waits, goes round without touching it, and
    finishes the tour.
    """
    follower = TourFollower(straight_tour(17), CONFIG)
    obstacle = chair(2.0, 0.0)
    poses, events = drive(follower, obstacle, at(0.0), 120.0)
    assert follower.state is FollowState.DONE
    assert TourEvent.DETOUR in events
    assert clearance(poses, obstacle) > 0.2        # robot radius ~0.17


def test_simulated_chair_half_on_the_path():
    """A chair off to one side, half in the lane: still gets past."""
    follower = TourFollower(straight_tour(17), CONFIG)
    obstacle = chair(2.0, 0.25)
    poses, _ = drive(follower, obstacle, at(0.0), 120.0)
    assert follower.state is FollowState.DONE
    assert clearance(poses, obstacle) > 0.2


def test_simulated_corridor_between_two_chairs():
    """Two chairs with a gap the robot fits through: no detour needed."""
    follower = TourFollower(straight_tour(17), CONFIG)
    obstacle = chair(2.0, 0.6) + chair(2.0, -0.6)
    poses, events = drive(follower, obstacle, at(0.0), 120.0)
    assert follower.state is FollowState.DONE
    assert TourEvent.BLOCKED not in events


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

"""
Tour follower: decide where to drive next along a recorded tour.

Pure Python with no ROS imports, so it can be tested with plain pytest. The
tour runner node calls ``TourFollower.step`` once per cycle with the robot's
pose and the current time, sends the returned command on ``/nav_cmd``, and
reacts to the returned event (for example by playing a chime).

The follower is a small state machine:

* FOLLOWING: drive to breadcrumbs in order with ``go_to_point``. A stop's
  breadcrumb uses the tighter ``stop_tolerance``.
* PAUSED: reached a stop; hold still for ``pause_duration`` seconds.
* BLOCKED: something is within ``block_distance`` in the robot's lane:
  the strip ``half_width`` either side of the line to the next breadcrumb,
  so anything the robot's body would hit counts, not just what is dead
  ahead. Stop and wait, since it is usually a person who will move. Resume
  once the lane has been clear out to ``block_distance + release_margin``
  for ``clear_time`` seconds (the margin stops it flickering between
  blocked and clear when something sits right at the limit).
* DETOUR: still blocked after ``detour_after`` seconds (a chair will not
  move), or blocked again within ``reblock_window`` seconds of resuming
  (no point waiting twice for the same thing). Steer around it: aim at the
  breadcrumb ``detour_ahead`` steps along (moved further on if something
  sits on it, never past the next stop) and drive along the open lane
  closest to that direction (``proj1.perception.free_heading``), sticking
  to the side it first chose. As soon as the straight lane to that
  breadcrumb is open, rejoin the tour there. If it is boxed in, or still
  going around after ``detour_timeout`` seconds, it stops and goes back to
  BLOCKED, so it waits ``detour_after`` and tries again rather than
  wandering off.
* WAITING: nobody has been on the path behind for ``party_absent_after``
  seconds while driving between stops. Stop until someone has been back on
  the path for ``party_resume_after`` seconds (so a person lingering at the
  edge of the range does not make the robot stop and go), or give up after
  ``party_give_up_after`` seconds and carry on without checking again until
  the next stop.
* DONE: passed the last breadcrumb.

The party check needs ``group``, the distance to the closest person on the
path behind (see ``proj1.perception.group_distance`` and ``path_behind``):
a finite number means someone is following, ``inf`` means nobody, and None
means unknown (no scan, or not yet far enough into the tour), which never
makes the robot wait.

The blocked check needs ``obstacles``: lidar returns (plus anything the
runner remembers bumping into) as (x, y) points in the robot frame, x
ahead and y left. With None, the follower behaves as if the way is always
clear. The tour runner stops early (``block_distance``, 0.5 m), so the
controller's own escape and avoid (1 ft) stay as the safety net
underneath.

If obstacle avoidance pushes the robot off the path, the follower skips
ahead to a closer breadcrumb within ``skip_window``, but never past the next
stop, so stops are never missed. The window keeps a tour that loops back
near itself from taking a shortcut across the loop.

Time is passed in (seconds) rather than read from a clock, so tests can
control it.
"""

from dataclasses import dataclass
from dataclasses import field
from enum import Enum
import math

from proj1.go_to_point import go_to_point
from proj1.go_to_point import GoToPointConfig
from proj1.go_to_point import NavCommand
from proj1.perception import free_heading
from proj1.perception import lane_clearance
from proj1.perception import wrap
from proj1.tour import Point


class FollowState(Enum):
    """What the follower is doing."""

    FOLLOWING = 'following'
    PAUSED = 'paused'
    BLOCKED = 'blocked'
    DETOUR = 'detour'
    WAITING = 'waiting'
    DONE = 'done'


class TourEvent(Enum):
    """Something worth reacting to that happened during one step."""

    NONE = 'none'
    ARRIVED_AT_STOP = 'arrived_at_stop'
    TOUR_DONE = 'tour_done'
    BLOCKED = 'blocked'          # stopped for something in the way
    DETOUR = 'detour'            # gave up waiting, driving around
    RESUMED = 'resumed'          # way clear again, back on the path
    WAITING_FOR_GROUP = 'waiting_for_group'  # nobody following, stopped
    GROUP_CAUGHT_UP = 'group_caught_up'      # someone back, driving on
    GROUP_LOST = 'group_lost'                # gave up waiting, driving on


@dataclass
class FollowerConfig:
    """Tuning for ``TourFollower``. The node fills these from ROS parameters."""

    crumb_tolerance: float = 0.15    # m, reach distance for breadcrumbs
    stop_tolerance: float = 0.10     # m, reach distance for stops
    pause_duration: float = 5.0      # s, time spent at each stop
    skip_window: int = 4             # breadcrumbs looked ahead when off path
    half_width: float = 0.3          # m, robot radius (0.17) plus margin
    block_distance: float = 0.5      # m, stop when something is this close
    release_margin: float = 0.15     # m, extra room needed to resume
    clear_time: float = 1.0          # s, way must stay clear this long
    detour_after: float = 5.0        # s blocked before driving around
    reblock_window: float = 10.0     # s; blocked again this soon: go around
    detour_ahead: int = 4            # breadcrumbs past the blockage
    detour_lookahead: float = 0.6    # m of open lane needed to drive on
    detour_min_lookahead: float = 0.35   # m, accepted when nothing better
    detour_rejoin: float = 1.0       # m of open lane to the rejoin crumb
    detour_timeout: float = 30.0     # s going around before waiting again
    party_absent_after: float = 3.0      # s nobody behind before waiting
    party_resume_after: float = 1.0      # s someone back before resuming
    party_give_up_after: float = 20.0    # s waiting before carrying on
    steering: GoToPointConfig = field(default_factory=GoToPointConfig)


@dataclass
class FollowStep:
    """The result of one ``TourFollower.step`` call."""

    command: NavCommand
    event: TourEvent = TourEvent.NONE
    stop: object = None     # the tour.Stop for ARRIVED_AT_STOP, else None


STOPPED = NavCommand(0.0, 0.0, False)


def _distance(a, b):
    """Return the distance between two objects with ``x`` and ``y``."""
    return math.hypot(a.x - b.x, a.y - b.y)


class TourFollower:
    """Step through a tour's breadcrumbs, pausing at each stop."""

    def __init__(self, tour, config):
        """Start at the first breadcrumb; an empty tour is already done."""
        self.crumbs = tour.breadcrumbs
        self.config = config
        self.stop_at = {s.breadcrumb_index: s for s in tour.stops}
        self.index = 0
        self.pause_end = None
        self.blocked_since = None
        self.clear_since = None
        self.resumed_at = None      # when the robot last drove on
        self.detour_goal = None     # breadcrumb index to rejoin at
        self.detour_since = None
        self.detour_side = 0        # +1 going round on the left, -1 right
        self.detours_used = 0       # this leg, for the log
        self.group_seen = None      # last time someone was following
        self.waiting_since = None
        self.back_since = None      # while waiting: someone back since
        self.party_given_up = False  # gave up on this leg; reset at a stop
        self.state = (FollowState.FOLLOWING if self.crumbs
                      else FollowState.DONE)

    def step(self, pose, now, obstacles=None, group=None):
        """
        Return the FollowStep for the robot at ``pose`` at time ``now``.

        ``obstacles`` is a list of (x, y) points in the robot frame (x
        ahead, y left), or None to skip the blocked check. ``group`` is the distance to the
        closest person on the path behind (``inf`` for nobody, None for
        unknown); None skips the party check.
        """
        if self.state is FollowState.DONE:
            return FollowStep(STOPPED)
        if self.state is FollowState.PAUSED:
            # The group gathers at a stop; only count absence while driving.
            self.group_seen = now
            if now < self.pause_end:
                return FollowStep(STOPPED)
            # Pause over: leave the stop's breadcrumb and carry on.
            self.state = FollowState.FOLLOWING
            if not self._advance():
                return FollowStep(STOPPED, TourEvent.TOUR_DONE)
        if self.state is FollowState.WAITING:
            return self._wait_for_group(pose, now, group)
        if self.state is not FollowState.FOLLOWING:
            # Blocked or detouring: the group may bunch up or spread out.
            self.group_seen = now
        if self.state is FollowState.BLOCKED:
            return self._wait_blocked(pose, now, obstacles)
        if self.state is FollowState.DETOUR:
            return self._drive_detour(pose, now, obstacles)
        if obstacles is not None:
            self._skip_ahead(pose)
            if (self._clearance(pose, obstacles, self.index)
                    < self.config.block_distance):
                return self._start_blocked(pose, now, obstacles)
        if self._group_left_behind(now, group):
            self.state = FollowState.WAITING
            self.waiting_since = now
            self.back_since = None
            return FollowStep(STOPPED, TourEvent.WAITING_FOR_GROUP)
        return self._follow(pose, now)

    def path_behind(self, pose, length):
        """
        Return the path just driven, newest first, or None if too short.

        The path starts at the robot and runs back through the breadcrumbs
        already passed until it is at least ``length`` metres long. Before
        the robot has driven that far there is nothing to check against.
        """
        path = [Point(pose.x, pose.y)]
        total = 0.0
        for i in range(self.index - 1, -1, -1):
            total += _distance(path[-1], self.crumbs[i])
            path.append(self.crumbs[i])
            if total >= length:
                return path
        return None

    def _group_left_behind(self, now, group):
        """Return True once nobody has followed for party_absent_after s."""
        if group is None or math.isfinite(group) or self.group_seen is None:
            self.group_seen = now
            return False
        if self.party_given_up:
            return False
        return now - self.group_seen >= self.config.party_absent_after

    def _wait_for_group(self, pose, now, group):
        """Stay stopped until someone is steadily back, or give up."""
        if group is None or math.isfinite(group):
            if self.back_since is None:
                self.back_since = now
            if now - self.back_since < self.config.party_resume_after:
                return FollowStep(STOPPED)
            event = TourEvent.GROUP_CAUGHT_UP
        elif now - self.waiting_since >= self.config.party_give_up_after:
            event = TourEvent.GROUP_LOST
            self.party_given_up = True
        else:
            self.back_since = None   # a brief reading does not count
            return FollowStep(STOPPED)
        self.state = FollowState.FOLLOWING
        self.group_seen = now
        step = self._follow(pose, now)
        if step.event is TourEvent.NONE:
            step.event = event
        return step

    def _goal_angle(self, pose, index):
        """
        Return angle (robot frame) and distance to a crumb 0.3 m or more on.

        Breadcrumbs closer than that (often the one being reached) give a
        jumpy direction, so look further along, but never past a stop.
        """
        last = self._next_stop_index()
        i = index
        while i < last and _distance(pose, self.crumbs[i]) < 0.3:
            i += 1
        target = self.crumbs[i]
        heading = math.atan2(target.y - pose.y, target.x - pose.x)
        return wrap(heading - pose.yaw), _distance(pose, target)

    def lane_ahead(self, pose, obstacles):
        """Open distance (m) in the robot's lane toward the next crumb."""
        return self._clearance(pose, obstacles, self.index)

    def _clearance(self, pose, obstacles, index):
        """Open distance in the robot's lane toward breadcrumb ``index``."""
        angle, _ = self._goal_angle(pose, index)
        return lane_clearance(obstacles, angle, self.config.half_width)

    def _start_blocked(self, pose, now, obstacles):
        """Stop for something in the way, or go around if it is back."""
        if (self.resumed_at is not None
                and now - self.resumed_at < self.config.reblock_window):
            return self._start_detour(pose, now, obstacles)
        self.state = FollowState.BLOCKED
        self.blocked_since = now
        self.clear_since = None
        return FollowStep(STOPPED, TourEvent.BLOCKED)

    def _resume(self, pose, now):
        """Drive on along the breadcrumbs, reporting RESUMED."""
        self.state = FollowState.FOLLOWING
        self.resumed_at = now
        step = self._follow(pose, now)
        if step.event is TourEvent.NONE:
            step.event = TourEvent.RESUMED
        return step

    def _wait_blocked(self, pose, now, obstacles):
        """Wait while blocked; resume when clear, or start a detour."""
        if obstacles is None:
            clear = True    # scans stopped: nothing to wait for
        else:
            self._skip_ahead(pose)
            clear = self._clearance(pose, obstacles, self.index) >= (
                self.config.block_distance + self.config.release_margin)
        if clear:
            if self.clear_since is None:
                self.clear_since = now
            # Require a steady clear spell so a person shifting their
            # weight does not make the robot lurch forward and stop again.
            if now - self.clear_since >= self.config.clear_time:
                return self._resume(pose, now)
            return FollowStep(STOPPED)
        self.clear_since = None
        if now - self.blocked_since >= self.config.detour_after:
            return self._start_detour(pose, now, obstacles)
        return FollowStep(STOPPED)

    def _start_detour(self, pose, now, obstacles):
        """Begin steering around whatever is in the way."""
        self.detours_used += 1
        self.detour_goal = min(self.index + self.config.detour_ahead,
                               self._next_stop_index())
        self.detour_since = now
        self.detour_side = 0
        self.state = FollowState.DETOUR
        step = self._drive_detour(pose, now, obstacles)
        if step.event is TourEvent.NONE:
            step.event = TourEvent.DETOUR
        return step

    def _goal_occupied(self, pose, obstacles):
        """Return True if something sits on the detour's rejoin crumb."""
        goal = self.crumbs[self.detour_goal]
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        dx, dy = goal.x - pose.x, goal.y - pose.y
        gx, gy = dx * c + dy * s, -dx * s + dy * c     # robot frame
        return any(math.hypot(x - gx, y - gy) < self.config.half_width
                   for x, y in obstacles)

    def _drive_detour(self, pose, now, obstacles):
        """Steer along the open lane nearest the rejoin crumb."""
        if obstacles is None:
            self.index = self.detour_goal   # scans stopped: just rejoin
            return self._resume(pose, now)
        # Something on the rejoin crumb itself: aim further along.
        last = self._next_stop_index()
        while self.detour_goal < last and self._goal_occupied(pose, obstacles):
            self.detour_goal += 1
        goal_angle, goal_distance = self._goal_angle(pose, self.detour_goal)
        open_to_goal = lane_clearance(
            obstacles, goal_angle, self.config.half_width)
        if (goal_distance <= 2.0 * self.config.crumb_tolerance
                or open_to_goal >= min(goal_distance,
                                       self.config.detour_rejoin)):
            # Straight line to the rejoin crumb is open: back on the tour.
            self.index = max(self.index, self.detour_goal)
            return self._resume(pose, now)
        if now - self.detour_since > self.config.detour_timeout:
            self.resumed_at = None
            return self._start_blocked(pose, now, obstacles)
        heading = None
        for length in (self.config.detour_lookahead,
                       self.config.detour_min_lookahead):
            heading = free_heading(obstacles, goal_angle, length,
                                   self.config.half_width, self.detour_side)
            if heading is not None:
                break
        if heading is None:
            return FollowStep(STOPPED)      # boxed in: hold until timeout
        if not self.detour_side and abs(wrap(heading - goal_angle)) > 0.05:
            self.detour_side = 1 if wrap(heading - goal_angle) > 0 else -1
        # Steer at a point 1 m out along the chosen lane.
        world = pose.yaw + heading
        aim = Point(pose.x + math.cos(world), pose.y + math.sin(world))
        command = go_to_point(pose, aim, 0.0, self.config.steering)
        return FollowStep(command)

    def _next_stop_index(self):
        """Index of the next stop's breadcrumb, or the last breadcrumb."""
        ahead = [i for i in self.stop_at if i >= self.index]
        return min(ahead) if ahead else len(self.crumbs) - 1

    def _follow(self, pose, now):
        """Drive toward the current breadcrumb, moving on as each is reached."""
        self._skip_ahead(pose)
        # Loop so reaching a breadcrumb steers at the next one in the same
        # cycle, instead of sending one stopped command per breadcrumb.
        while True:
            stop = self.stop_at.get(self.index)
            tolerance = (self.config.stop_tolerance if stop
                         else self.config.crumb_tolerance)
            command = go_to_point(pose, self.crumbs[self.index], tolerance,
                                  self.config.steering)
            if not command.reached:
                return FollowStep(command)
            if stop:
                self.state = FollowState.PAUSED
                self.pause_end = now + self.config.pause_duration
                self.detours_used = 0
                self.party_given_up = False
                return FollowStep(STOPPED, TourEvent.ARRIVED_AT_STOP, stop)
            if not self._advance():
                return FollowStep(STOPPED, TourEvent.TOUR_DONE)

    def _advance(self):
        """Move to the next breadcrumb; return False when the tour is over."""
        self.index += 1
        if self.index >= len(self.crumbs):
            self.state = FollowState.DONE
            return False
        return True

    def _skip_ahead(self, pose):
        """Jump to a closer breadcrumb ahead, never past the next stop."""
        limit = min(self.index + self.config.skip_window,
                    self._next_stop_index())
        best = self.index
        best_distance = _distance(pose, self.crumbs[self.index])
        for i in range(self.index + 1, limit + 1):
            d = _distance(pose, self.crumbs[i])
            if d < best_distance:
                best, best_distance = i, d
        self.index = best

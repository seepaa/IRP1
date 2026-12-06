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
* DONE: passed the last breadcrumb.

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


class FollowState(Enum):
    """What the follower is doing."""

    FOLLOWING = 'following'
    PAUSED = 'paused'
    DONE = 'done'


class TourEvent(Enum):
    """Something worth reacting to that happened during one step."""

    NONE = 'none'
    ARRIVED_AT_STOP = 'arrived_at_stop'
    TOUR_DONE = 'tour_done'


@dataclass
class FollowerConfig:
    """Tuning for ``TourFollower``. The node fills these from ROS parameters."""

    crumb_tolerance: float = 0.15    # m, reach distance for breadcrumbs
    stop_tolerance: float = 0.10     # m, reach distance for stops
    pause_duration: float = 10.0     # s, time spent at each stop
    skip_window: int = 4             # breadcrumbs looked ahead when off path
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
        self.state = (FollowState.FOLLOWING if self.crumbs
                      else FollowState.DONE)

    def step(self, pose, now):
        """Return the FollowStep for the robot at ``pose`` at time ``now``."""
        if self.state is FollowState.DONE:
            return FollowStep(STOPPED)
        if self.state is FollowState.PAUSED:
            if now < self.pause_end:
                return FollowStep(STOPPED)
            # Pause over: leave the stop's breadcrumb and carry on.
            self.state = FollowState.FOLLOWING
            if not self._advance():
                return FollowStep(STOPPED, TourEvent.TOUR_DONE)
        return self._follow(pose, now)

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
                    len(self.crumbs) - 1)
        stops_ahead = [i for i in self.stop_at if i >= self.index]
        if stops_ahead:
            limit = min(limit, min(stops_ahead))
        best = self.index
        best_distance = _distance(pose, self.crumbs[self.index])
        for i in range(self.index + 1, limit + 1):
            d = _distance(pose, self.crumbs[i])
            if d < best_distance:
                best, best_distance = i, d
        self.index = best

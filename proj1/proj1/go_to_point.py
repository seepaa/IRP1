"""
Go-to-point steering: turn a robot pose and a target into a velocity command.

Pure Python with no ROS imports, so it can be tested with plain pytest. The
tour runner calls ``go_to_point`` once per cycle with the next breadcrumb or
stop and sends the result to the reactive controller on ``/nav_cmd``.

Steering blends turning and driving: the turn rate is proportional to the
heading error (capped at ``max_turn``), and the forward speed shrinks as the
heading error grows, reaching zero at ``max_heading_error``. So the robot
drives straight at a target ahead, curves toward one off to the side, and
turns in place toward one behind it.
"""

from dataclasses import dataclass
import math


@dataclass
class Pose2D:
    """A robot pose in the tour frame: position (m) and heading (rad)."""

    x: float
    y: float
    yaw: float


@dataclass
class GoToPointConfig:
    """Tuning for ``go_to_point``. The node fills these from ROS parameters."""

    max_speed: float = 0.1                      # m/s, forward when on course
    max_turn: float = 0.5                       # rad/s, turn rate cap
    turn_gain: float = 1.5                      # rad/s per rad of error
    max_heading_error: float = math.radians(60)  # no forward motion past this


@dataclass
class NavCommand:
    """The result of one steering step."""

    linear: float       # forward speed (m/s)
    angular: float      # turn rate (rad/s), positive turns left
    reached: bool       # True when within tolerance: move to the next target


def wrap_angle(angle):
    """Wrap an angle to [-pi, pi) so the robot never turns the long way."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def heading_error(pose, target):
    """Return the angle from the robot's heading to the target (rad)."""
    bearing = math.atan2(target.y - pose.y, target.x - pose.x)
    return wrap_angle(bearing - pose.yaw)


def go_to_point(pose, target, tolerance, config):
    """
    Return the NavCommand that steers ``pose`` toward ``target``.

    ``target`` is anything with ``x`` and ``y`` (a ``tour.Point`` or
    ``tour.Stop``). Within ``tolerance`` metres the target counts as reached
    and the command is zero, so the caller can pick the next target.
    """
    distance = math.hypot(target.x - pose.x, target.y - pose.y)
    if distance <= tolerance:
        return NavCommand(0.0, 0.0, True)

    error = heading_error(pose, target)
    angular = max(-config.max_turn,
                  min(config.max_turn, config.turn_gain * error))
    # Scale speed down linearly with heading error so the robot does not
    # drive off sideways while it is still turning toward the target.
    on_course = max(0.0, 1.0 - abs(error) / config.max_heading_error)
    return NavCommand(config.max_speed * on_course, angular, False)

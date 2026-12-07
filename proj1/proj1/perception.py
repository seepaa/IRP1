"""
Scan perception for the tour: how much room is around the robot.

Pure Python with no ROS imports, so it can be tested with plain pytest. The
tour runner passes in the raw lidar ranges and gets back the closest return
in four sectors of the robot's own frame (0 rad = straight ahead, positive =
left): front, left, right and rear. The tour follower uses ``front`` to
notice a blocked path, ``left`` and ``right`` to pick a detour side, and
``rear`` to check that the group is following.

The lidar on a TurtleBot 4 is mounted rotated, so every beam angle is
shifted by ``yaw_offset`` (from TF) before it is sorted into a sector.
Angles in ``blanked`` are ignored, for parts of the robot (such as the
sensor tower posts) that the lidar always sees.
"""

from dataclasses import dataclass
from dataclasses import field
import math


@dataclass
class SectorConfig:
    """Sector sizes (rad) and angles to ignore, in the robot frame."""

    front_half_angle: float = math.radians(20)
    side_min_angle: float = math.radians(30)    # side sector starts here
    side_max_angle: float = math.radians(90)    # and ends here
    rear_half_angle: float = math.radians(30)
    # (start, end) angle pairs in the robot frame (rad) to ignore.
    blanked: list = field(default_factory=list)


@dataclass
class ScanSummary:
    """Closest valid return (m) in each sector; ``inf`` when none."""

    front: float = math.inf
    left: float = math.inf
    right: float = math.inf
    rear: float = math.inf


def wrap(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def is_blanked(angle, blanked):
    """Return True if ``angle`` lies inside any (start, end) pair."""
    for start, end in blanked:
        lo, hi = wrap(start), wrap(end)
        if lo <= hi:
            if lo <= angle <= hi:
                return True
        elif angle >= lo or angle <= hi:   # pair wraps across +/-pi
            return True
    return False


def summarize_scan(ranges, angle_min, angle_increment, range_min,
                   range_max, yaw_offset, config):
    """Return a ScanSummary for one lidar scan."""
    summary = ScanSummary()
    for i, r in enumerate(ranges):
        if not (range_min < r < range_max):
            continue   # inf, nan, or outside the sensor's valid range
        angle = wrap(angle_min + i * angle_increment + yaw_offset)
        if is_blanked(angle, config.blanked):
            continue
        a = abs(angle)
        if a <= config.front_half_angle:
            summary.front = min(summary.front, r)
        elif config.side_min_angle <= a <= config.side_max_angle:
            if angle > 0:
                summary.left = min(summary.left, r)
            else:
                summary.right = min(summary.right, r)
        elif a >= math.pi - config.rear_half_angle:
            summary.rear = min(summary.rear, r)
    return summary

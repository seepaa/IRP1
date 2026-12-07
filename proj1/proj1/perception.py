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

``group_distance`` is the party check: the closest lidar return that lies on
the path the robot just drove (within ``corridor`` of it). That path was
free when the robot drove through it, so tables and chairs beside it are
never counted; anything on it now is someone following.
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


def distance_to_segment(px, py, a, b):
    """Return the distance from point (px, py) to the segment a-b."""
    dx = b.x - a.x
    dy = b.y - a.y
    length_sq = dx * dx + dy * dy
    if length_sq == 0.0:
        return math.hypot(px - a.x, py - a.y)
    t = ((px - a.x) * dx + (py - a.y) * dy) / length_sq
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (a.x + t * dx), py - (a.y + t * dy))


def group_distance(ranges, angle_min, angle_increment, range_min,
                   range_max, yaw_offset, pose, path, corridor,
                   max_distance, blanked=()):
    """
    Return the range (m) of the closest return on ``path``, or ``inf``.

    ``pose`` is the robot's pose and ``path`` the points it just drove
    through (newest first), both in the tour frame. A return counts only if
    it is behind the robot (more than 90 degrees from straight ahead),
    within ``max_distance`` of it, and within ``corridor`` of the path, so
    furniture beside the path and people in front are ignored.
    """
    closest = math.inf
    if len(path) < 2:
        return closest
    for i, r in enumerate(ranges):
        if not (range_min < r < range_max) or r > max_distance:
            continue
        angle = wrap(angle_min + i * angle_increment + yaw_offset)
        if abs(angle) < math.pi / 2 or is_blanked(angle, blanked):
            continue
        # The return's position in the tour frame.
        px = pose.x + r * math.cos(pose.yaw + angle)
        py = pose.y + r * math.sin(pose.yaw + angle)
        if any(distance_to_segment(px, py, a, b) <= corridor
               for a, b in zip(path, path[1:])):
            closest = min(closest, r)
    return closest

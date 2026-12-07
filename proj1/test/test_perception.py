"""Tests for proj1.perception (no ROS needed)."""

import math

from proj1.go_to_point import Pose2D
from proj1.perception import group_distance
from proj1.perception import ScanSummary
from proj1.perception import SectorConfig
from proj1.perception import summarize_scan
from proj1.tour import Point

CONFIG = SectorConfig()


def scan_with(hits, n=360):
    """A 360-beam scan (1 deg apart from 0) with given {degree: range}."""
    ranges = [math.inf] * n
    for deg, r in hits.items():
        ranges[deg % n] = r
    return ranges


def summarize(ranges, yaw_offset=0.0, config=CONFIG):
    """Summarize a scan from ``scan_with`` (valid range 0.15 to 12 m)."""
    return summarize_scan(ranges, 0.0, math.radians(1), 0.15, 12.0,
                          yaw_offset, config)


def test_empty_scan_is_all_clear():
    """No returns: every sector is infinitely far."""
    assert summarize(scan_with({})) == ScanSummary()


def test_sectors():
    """Returns ahead, left, right and behind land in the right sector."""
    s = summarize(scan_with({0: 0.4, 60: 1.0, 300: 2.0, 180: 0.8}))
    assert (s.front, s.left, s.right, s.rear) == (0.4, 1.0, 2.0, 0.8)


def test_closest_return_wins():
    """Each sector keeps its closest return."""
    s = summarize(scan_with({5: 0.9, 355: 0.6}))
    assert s.front == 0.6


def test_yaw_offset_rotates_beams():
    """A lidar mounted 90 deg left sees 'ahead' at its own -90 deg beam."""
    s = summarize(scan_with({270: 0.4}), yaw_offset=math.radians(90))
    assert s.front == 0.4


def test_invalid_ranges_ignored():
    """Too close (robot body), too far, and nan are not obstacles."""
    s = summarize(scan_with({0: 0.05, 1: 50.0, 2: float('nan')}))
    assert s.front == math.inf


def test_blanked_angles_ignored():
    """A tower post the lidar always sees behind the robot is ignored."""
    config = SectorConfig(blanked=[(math.radians(170), math.radians(175))])
    s = summarize(scan_with({172: 0.2, 185: 1.1}), config=config)
    assert s.rear == 1.1


def test_blanked_pair_across_pi():
    """A blanked pair can wrap across +/-180 deg."""
    config = SectorConfig(blanked=[(math.radians(175), math.radians(-175))])
    s = summarize(scan_with({178: 0.2, 182: 0.3}), config=config)
    assert s.rear == math.inf


# Party check: robot at (2, 0) facing +x, having driven along +x from 0.
ROBOT = Pose2D(2.0, 0.0, 0.0)
PATH_BEHIND = [Point(2.0, 0.0), Point(1.0, 0.0), Point(0.0, 0.0)]


def group(ranges, path=PATH_BEHIND, blanked=()):
    """group_distance with a 0.4 m corridor and a 1.5 m limit."""
    return group_distance(ranges, 0.0, math.radians(1), 0.15, 12.0, 0.0,
                          ROBOT, path, 0.4, 1.5, blanked)


def test_person_on_path_behind_counts():
    """Someone 1 m straight behind, on the path just driven."""
    assert group(scan_with({180: 1.0})) == 1.0


def test_furniture_beside_path_ignored():
    """A chair 1 m away but 0.7 m off to the side of the path."""
    # Beam 135 deg: (2 - 0.71, 0.71), about 0.7 m left of the path.
    assert group(scan_with({135: 1.0})) == math.inf


def test_person_too_far_back_ignored():
    """Someone on the path but 2 m back is beyond the 1.5 m limit."""
    assert group(scan_with({180: 2.0})) == math.inf


def test_person_in_front_never_counts():
    """A person just ahead is near the path's end but is not following."""
    assert group(scan_with({0: 0.3})) == math.inf


def test_no_path_behind_yet():
    """At the very start there is no driven path to check against."""
    assert group(scan_with({180: 1.0}), path=[Point(2.0, 0.0)]) == math.inf


def test_group_check_respects_blanked_angles():
    """A tower post right behind the robot is not a person."""
    blanked = [(math.radians(178), math.radians(182))]
    assert group(scan_with({180: 0.3}), blanked=blanked) == math.inf

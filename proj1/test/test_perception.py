"""Tests for proj1.perception (no ROS needed)."""

import math

from proj1.perception import ScanSummary
from proj1.perception import SectorConfig
from proj1.perception import summarize_scan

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

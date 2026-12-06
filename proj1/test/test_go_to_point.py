"""Tests for proj1.go_to_point (no ROS needed)."""

import math

from proj1.go_to_point import go_to_point
from proj1.go_to_point import GoToPointConfig
from proj1.go_to_point import heading_error
from proj1.go_to_point import Pose2D
from proj1.go_to_point import wrap_angle
from proj1.tour import Point

CONFIG = GoToPointConfig(max_speed=0.1, max_turn=0.5, turn_gain=1.5,
                         max_heading_error=math.radians(60))
TOLERANCE = 0.10


def test_wrap_angle_takes_short_way():
    """270 degrees left is the same as 90 degrees right."""
    assert math.isclose(wrap_angle(math.radians(270)), math.radians(-90))
    assert math.isclose(wrap_angle(math.radians(-270)), math.radians(90))


def test_heading_error_across_the_pi_boundary():
    """Facing just left of straight back, a target just right of it is close."""
    pose = Pose2D(0.0, 0.0, math.radians(179))
    target = Point(-1.0, -0.035)                 # bearing about -178 deg
    assert abs(heading_error(pose, target)) < math.radians(5)


def test_target_ahead_drives_straight():
    """Full speed and no turn when facing the target."""
    cmd = go_to_point(Pose2D(0.0, 0.0, 0.0), Point(1.0, 0.0),
                      TOLERANCE, CONFIG)
    assert math.isclose(cmd.linear, CONFIG.max_speed)
    assert math.isclose(cmd.angular, 0.0, abs_tol=1e-9)
    assert not cmd.reached


def test_target_left_curves_left_and_slows():
    """A target 30 deg left: turn left, drive at reduced speed."""
    target = Point(math.cos(math.radians(30)), math.sin(math.radians(30)))
    cmd = go_to_point(Pose2D(0.0, 0.0, 0.0), target, TOLERANCE, CONFIG)
    assert cmd.angular > 0.0
    assert 0.0 < cmd.linear < CONFIG.max_speed


def test_target_behind_turns_in_place():
    """Past max_heading_error: no forward motion, turn rate capped."""
    cmd = go_to_point(Pose2D(0.0, 0.0, 0.0), Point(-1.0, 0.1),
                      TOLERANCE, CONFIG)
    assert cmd.linear == 0.0
    assert math.isclose(abs(cmd.angular), CONFIG.max_turn)


def test_within_tolerance_is_reached_and_stops():
    """Inside the tolerance the target is reached and the command is zero."""
    cmd = go_to_point(Pose2D(0.0, 0.0, 1.0), Point(0.05, 0.05),
                      TOLERANCE, CONFIG)
    assert cmd.reached
    assert cmd.linear == 0.0 and cmd.angular == 0.0

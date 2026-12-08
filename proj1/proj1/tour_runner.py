"""
Tour runner: drive a recorded tour by sending commands on ``/nav_cmd``.

Loads a tour saved by the tour recorder, then at ``rate_hz`` reads the
robot's pose from TF and asks ``TourFollower`` (see ``proj1.tour_follower``)
what to do. The answer goes to the reactive controller on ``/nav_cmd``; the
controller decides whether to use it, so the bump halt and obstacle
avoidance always win. This node never publishes ``/cmd_vel``.

At each stop the node logs how far the robot ended up from the recorded
spot and appends a row to ``results_path`` (CSV), for the stop-accuracy
results. After the last breadcrumb it keeps sending zero commands, so the
robot stays parked instead of wandering.

The tour starts as soon as the node runs. Start the robot where the tour was
recorded from (for example a tape mark), facing the same way. Tours saved
``relative_to_start`` are followed relative to the robot's pose when this
node starts, so odometry does not need resetting and the robot may be
carried back to the mark. Older tours are in plain ``odom``, which resets
when the robot reboots, so those only work in the session they were
recorded in.

Recovery (``recover_blocked``, on by default): the node turns each lidar
scan into points in the robot frame (``proj1.perception.scan_points``) and
passes them to the follower, which stops for something within
``block_distance`` in the robot's lane, resumes when the lane has been
clear for ``clear_time``, and steers around it after ``detour_after``
seconds (see ``proj1.tour_follower``). Bumps are remembered: the spot just
in front of the bumper is added to the points for ``bump_memory``
seconds, so after the controller backs away the follower steers around
something the lidar cannot see (for example a low chair rail) instead of
driving into it again. Every blocked, detour and resume event is logged
and appended to ``events_path`` (CSV), for the failure table. If no scan
has arrived for ``scan_timeout`` seconds the follower gets no points and
keeps driving; the controller stops the robot when its own scans go
stale.

Party check (``party_check``, on by default): once the robot has driven
``party_distance`` into a leg, each cycle looks for a lidar return on the
path just driven (within ``party_corridor`` of it) and within
``party_distance`` behind. Furniture and other robots beside the path are
not counted. If nobody is there for ``party_absent_after`` seconds while
driving between stops, the robot stops and waits; after
``party_give_up_after`` seconds it carries on. These events go to the same
events CSV.

Parameters:
    tour_path (str, '~/tours/tour.json'): tour file to run.
    results_path (str, '~/tours/results.csv'): stop accuracy log.
    base_frame (str, 'base_link'): the robot's body frame.
    rate_hz (float, 10.0): control rate.
    crumb_tolerance (float, 0.15): m, reach distance for breadcrumbs.
    stop_tolerance (float, 0.10): m, reach distance for stops.
    pause_duration (float, 5.0): s, pause at each stop.
    skip_window (int, 4): breadcrumbs looked ahead when off the path.
    max_speed (float, 0.12): m/s, forward speed when on course.
    max_turn (float, 0.5): rad/s, turn rate cap.
    turn_gain (float, 1.5): rad/s per rad of heading error.
    max_heading_error_deg (float, 60.0): no forward motion past this.
    recover_blocked (bool, True): stop, wait and detour for blockages.
    events_path (str, '~/tours/events.csv'): recovery event log.
    half_width (float, 0.3): m, half the lane the robot needs.
    block_distance (float, 0.5): m, stop when something is this close in
        the lane.
    release_margin (float, 0.15): m more room needed to resume.
    clear_time (float, 1.0): s, way must stay clear this long to resume.
    detour_after (float, 5.0): s blocked before steering around.
    reblock_window (float, 10.0): s; blocked again this soon after
        resuming means steer around at once.
    detour_ahead (int, 4): breadcrumbs past the blockage to rejoin at.
    detour_lookahead (float, 0.6): m of open lane wanted while going round.
    detour_timeout (float, 30.0): s going around before waiting again.
    bump_memory (float, 60.0): s a bumped spot counts as an obstacle.
    scan_timeout (float, 0.5): s, older scans are ignored.
    front_half_angle_deg (float, 20.0): front sector half width.
    side_min_angle_deg (float, 30.0), side_max_angle_deg (float, 90.0):
        side sectors.
    rear_half_angle_deg (float, 30.0): rear sector half width.
    blanked_angles_deg (float list, empty): (start, end) pairs in the
        robot frame to ignore, e.g. ``[170.0, 175.0, -175.0, -170.0]``.
    log_sectors (bool, False): log the sector distances every 2 s, for
        checking the lidar on the robot.
    party_check (bool, True): wait when nobody follows.
    party_distance (float, 1.5): m, how far behind someone may be.
    party_corridor (float, 0.4): m each side of the path that counts.
    party_absent_after (float, 3.0): s nobody behind before waiting.
    party_resume_after (float, 1.0): s someone must be back to resume.
    party_give_up_after (float, 20.0): s waiting before carrying on.
    chimes (bool, True): play the chimes in ``proj1.chimes`` (tour
        start, uh oh, follow me, continuing, tour done).

Subscribes:
    /scan (sensor_msgs/LaserScan): with ``recover_blocked`` or
        ``party_check``.

Publishes:
    /nav_cmd (geometry_msgs/Twist): suggested motion for the controller.
    /cmd_audio (irobot_create_msgs/AudioNoteVector): chimes.
    /tour/path, /tour/stops: the tour being run, in the odom frame, for
        RViz (see ``proj1.tour_markers``), once a second from the start.

Example::

    ros2 run proj1 tour_runner
    ros2 run proj1 tour_runner --ros-args -p pause_duration:=10.0
"""

import csv
from datetime import datetime
import math
import os

from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from irobot_create_msgs.msg import AudioNote
from irobot_create_msgs.msg import AudioNoteVector
from irobot_create_msgs.msg import HazardDetection
from irobot_create_msgs.msg import HazardDetectionVector
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener

from proj1.chimes import chime_for_event
from proj1.chimes import CHIMES
from proj1.chimes import split_seconds
from proj1.go_to_point import GoToPointConfig
from proj1.go_to_point import Pose2D
from proj1.occupancy_mapper import yaw_from_quaternion
from proj1.perception import group_distance
from proj1.perception import scan_points
from proj1.perception import SectorConfig
from proj1.perception import summarize_scan
from proj1.reactive_node import lookup_sensor_transform
from proj1.tour import from_start_frame
from proj1.tour import load_tour
from proj1.tour import to_start_frame
from proj1.tour_follower import FollowerConfig
from proj1.tour_follower import TourEvent
from proj1.tour_follower import TourFollower
from proj1.tour_markers import TourDrawer

RESULTS_HEADER = ['time', 'stop', 'recorded_x', 'recorded_y',
                  'reached_x', 'reached_y', 'error_m']
EVENTS_HEADER = ['time', 'event', 'next_stop', 'front_m', 'x', 'y']
RECOVERY_EVENTS = (TourEvent.BLOCKED, TourEvent.DETOUR, TourEvent.RESUMED,
                   TourEvent.WAITING_FOR_GROUP, TourEvent.GROUP_CAUGHT_UP,
                   TourEvent.GROUP_LOST)


def append_row(path, header, row):
    """Append ``row`` to a CSV file, writing ``header`` if it is new."""
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    new_file = not os.path.exists(path)
    with open(path, 'a', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(header)
        writer.writerow(row)


class TourRunner(Node):
    """Feed TF poses to a TourFollower and publish its commands."""

    def __init__(self):
        """Declare parameters, load the tour, create TF, publisher, timer."""
        super().__init__('tour_runner')

        tour_path = self.declare_parameter(
            'tour_path', '~/tours/tour.json').value
        self.results_path = os.path.expanduser(self.declare_parameter(
            'results_path', '~/tours/results.csv').value)
        self.base_frame = self.declare_parameter(
            'base_frame', 'base_link').value
        rate = self.declare_parameter('rate_hz', 10.0).value
        config = FollowerConfig(
            crumb_tolerance=self.declare_parameter(
                'crumb_tolerance', 0.15).value,
            stop_tolerance=self.declare_parameter(
                'stop_tolerance', 0.10).value,
            pause_duration=self.declare_parameter(
                'pause_duration', 5.0).value,
            skip_window=self.declare_parameter('skip_window', 4).value,
            half_width=self.declare_parameter('half_width', 0.3).value,
            block_distance=self.declare_parameter(
                'block_distance', 0.5).value,
            release_margin=self.declare_parameter(
                'release_margin', 0.15).value,
            clear_time=self.declare_parameter('clear_time', 1.0).value,
            detour_after=self.declare_parameter('detour_after', 5.0).value,
            reblock_window=self.declare_parameter(
                'reblock_window', 10.0).value,
            detour_ahead=self.declare_parameter('detour_ahead', 4).value,
            detour_lookahead=self.declare_parameter(
                'detour_lookahead', 0.6).value,
            detour_timeout=self.declare_parameter(
                'detour_timeout', 30.0).value,
            party_absent_after=self.declare_parameter(
                'party_absent_after', 3.0).value,
            party_resume_after=self.declare_parameter(
                'party_resume_after', 1.0).value,
            party_give_up_after=self.declare_parameter(
                'party_give_up_after', 20.0).value,
            steering=GoToPointConfig(
                max_speed=self.declare_parameter('max_speed', 0.12).value,
                max_turn=self.declare_parameter('max_turn', 0.5).value,
                turn_gain=self.declare_parameter('turn_gain', 1.5).value,
                max_heading_error=math.radians(self.declare_parameter(
                    'max_heading_error_deg', 60.0).value)),
        )

        self.recover_blocked = self.declare_parameter(
            'recover_blocked', True).value
        self.party_check = self.declare_parameter('party_check', True).value
        self.party_distance = self.declare_parameter(
            'party_distance', 1.5).value                         # m
        self.party_corridor = self.declare_parameter(
            'party_corridor', 0.4).value                         # m
        self.events_path = os.path.expanduser(self.declare_parameter(
            'events_path', '~/tours/events.csv').value)
        self.scan_timeout = self.declare_parameter(
            'scan_timeout', 0.5).value                           # s
        self.log_sectors = self.declare_parameter(
            'log_sectors', False).value
        self.chimes = self.declare_parameter('chimes', True).value
        self.bump_memory = self.declare_parameter(
            'bump_memory', 60.0).value                           # s
        # Declared by type so the default can be an empty list.
        blanked_deg = self.declare_parameter(
            'blanked_angles_deg', Parameter.Type.DOUBLE_ARRAY).value or []
        if len(blanked_deg) % 2:
            raise ValueError('blanked_angles_deg needs (start, end) pairs')
        blanked = [(math.radians(blanked_deg[i]),
                    math.radians(blanked_deg[i + 1]))
                   for i in range(0, len(blanked_deg), 2)]
        self.sectors = SectorConfig(
            front_half_angle=math.radians(self.declare_parameter(
                'front_half_angle_deg', 20.0).value),
            side_min_angle=math.radians(self.declare_parameter(
                'side_min_angle_deg', 30.0).value),
            side_max_angle=math.radians(self.declare_parameter(
                'side_max_angle_deg', 90.0).value),
            rear_half_angle=math.radians(self.declare_parameter(
                'rear_half_angle_deg', 30.0).value),
            blanked=blanked)

        # Fail loudly at start rather than drive with no tour.
        tour = load_tour(tour_path)
        self.fixed_frame = tour.frame
        self.relative_to_start = tour.relative_to_start
        self.start = None   # Pose2D in fixed_frame when the tour started
        self.follower = TourFollower(tour, config)
        self.start_time = None
        self.start_chime_pending = False
        self.stops = tour.stops
        self.crumbs = tour.breadcrumbs

        # Latest scan summary and when it arrived (None until a scan).
        self.scan = None
        self.scan_time = None
        self.raw_scan = None    # latest LaserScan, for the party check
        self.points = []        # latest scan as robot-frame (x, y) points
        self.bumps = []         # (x, y, time) bumped spots in fixed_frame
        self.bump_pressed = False
        self.odom_pose = None   # latest pose in fixed_frame
        self.lidar_yaw = None   # lidar mounting angle from TF, cached

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_pub = self.create_publisher(Twist, '/nav_cmd', 10)
        self.audio_pub = self.create_publisher(
            AudioNoteVector, '/cmd_audio', 10)
        if self.recover_blocked or self.party_check:
            self.create_subscription(
                LaserScan, '/scan', self.scan_callback,
                qos_profile_sensor_data)
        if self.recover_blocked:
            self.create_subscription(
                HazardDetectionVector, '/hazard_detection',
                self.hazard_callback, qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self.control_loop)
        self.drawer = TourDrawer(self)
        self.create_timer(1.0, self.draw)

        self.get_logger().info(
            f'Loaded {tour_path}: {len(tour.breadcrumbs)} breadcrumbs, '
            f'{len(tour.stops)} stops, frame {self.fixed_frame}; '
            f'blocked-path recovery '
            f'{"on" if self.recover_blocked else "off"}, party check '
            f'{"on" if self.party_check else "off"}')

    def draw(self):
        """Timer: draw the tour on the map in RViz, once the start is known."""
        if self.start is None:
            return

        def to_odom(x, y):
            if not self.relative_to_start:
                return (x, y)
            return from_start_frame(
                x, y, self.start.x, self.start.y, self.start.yaw)

        points = [to_odom(p.x, p.y) for p in self.crumbs]
        stops = [(s.name, *to_odom(s.x, s.y)) for s in self.stops]
        self.drawer.publish(self.fixed_frame, points, stops)

    def lookup_pose(self):
        """Return the robot's Pose2D in the tour frame, or None."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.fixed_frame, self.base_frame, Time())
        except TransformException:
            return None
        t = tf.transform
        return Pose2D(t.translation.x, t.translation.y,
                      yaw_from_quaternion(t.rotation))

    def scan_callback(self, msg):
        """Summarize a scan into front/left/right/rear distances."""
        if self.lidar_yaw is None:
            tf = lookup_sensor_transform(
                self.tf_buffer, self.base_frame, msg.header.frame_id)
            if tf is None:
                self.get_logger().warn(
                    f'No TF {self.base_frame} <- {msg.header.frame_id} '
                    'yet; ignoring scans', throttle_duration_sec=5.0)
                return
            self.lidar_yaw = yaw_from_quaternion(tf.transform.rotation)
        self.scan = summarize_scan(
            msg.ranges, msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max, self.lidar_yaw, self.sectors)
        self.raw_scan = msg
        self.points = scan_points(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
            msg.range_max, self.lidar_yaw, 2.0, self.sectors.blanked)
        self.scan_time = self.now_seconds()
        if self.log_sectors:
            s = self.scan
            self.get_logger().info(
                f'Sectors (m): front {s.front:.2f}, left {s.left:.2f}, '
                f'right {s.right:.2f}, rear {s.rear:.2f}',
                throttle_duration_sec=2.0)

    def hazard_callback(self, msg):
        """Remember where the bumper hit something, once per bump."""
        pressed = any(d.type == HazardDetection.BUMP for d in msg.detections)
        if pressed and not self.bump_pressed and self.odom_pose is not None:
            # A short line across the front of the bumper, in fixed_frame,
            # so it stays put while the robot backs away and turns.
            p = self.odom_pose
            c, s = math.cos(p.yaw), math.sin(p.yaw)
            now = self.now_seconds()
            for lateral in (-0.12, 0.0, 0.12):
                self.bumps.append((p.x + 0.25 * c - lateral * s,
                                   p.y + 0.25 * s + lateral * c, now))
            self.get_logger().info('Bump: steering around this spot')
        self.bump_pressed = pressed

    def obstacles(self, scan, now):
        """Lidar points plus remembered bumps, robot frame, or None."""
        if not self.recover_blocked or scan is None:
            return None
        self.bumps = [b for b in self.bumps
                      if now - b[2] <= self.bump_memory]
        p = self.odom_pose
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        bumped = [((bx - p.x) * c + (by - p.y) * s,
                   -(bx - p.x) * s + (by - p.y) * c)
                  for bx, by, _ in self.bumps]
        return self.points + bumped

    def fresh_scan(self, now):
        """Return the latest scan summary, or None if it is too old."""
        if self.scan is None or now - self.scan_time > self.scan_timeout:
            return None
        return self.scan

    def group_behind(self, pose, scan):
        """Distance to someone on the path behind, inf, or None (unknown)."""
        if not self.party_check or scan is None:
            return None
        path = self.follower.path_behind(pose, self.party_distance)
        if path is None:
            return None
        msg = self.raw_scan
        return group_distance(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
            msg.range_max, self.lidar_yaw, pose, path, self.party_corridor,
            self.party_distance, self.sectors.blanked)

    def now_seconds(self):
        """Return the node clock's time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def control_loop(self):
        """Timer: step the follower and publish its command."""
        pose = self.lookup_pose()
        if pose is None:
            # Publish nothing: /nav_cmd times out in the controller, which
            # then falls back to its own behaviors (cognizant failure).
            self.get_logger().warn(
                f'No TF {self.fixed_frame} -> {self.base_frame}; '
                'not steering', throttle_duration_sec=5.0)
            return
        now = self.now_seconds()
        self.odom_pose = pose
        if self.start_time is None:
            self.start_time = now
            self.start = pose
            self.get_logger().info(
                'Tour started' + (' (relative to this start pose)'
                                  if self.relative_to_start else ''))
            self.start_chime_pending = self.chimes
        if self.start_chime_pending:
            self.play_start_chime(now)
        if self.relative_to_start:
            pose = Pose2D(*to_start_frame(
                pose.x, pose.y, pose.yaw,
                self.start.x, self.start.y, self.start.yaw))

        fresh = self.fresh_scan(now)
        if (self.recover_blocked or self.party_check) and fresh is None:
            self.get_logger().warn(
                'No recent /scan; blocked-path and party checks paused',
                throttle_duration_sec=5.0)
        scan = fresh if self.recover_blocked else None
        group = self.group_behind(pose, fresh)
        if self.log_sectors and group is not None:
            self.get_logger().info(
                f'Group behind on path (m): {group:.2f}',
                throttle_duration_sec=2.0)
        obstacles = self.obstacles(scan, now)
        step = self.follower.step(pose, now, obstacles, group)
        if step.event is TourEvent.ARRIVED_AT_STOP:
            self.record_stop(step.stop, pose)
        elif step.event is TourEvent.TOUR_DONE:
            self.get_logger().info(
                f'Tour done in {now - self.start_time:.1f} s; parked')
        elif step.event in RECOVERY_EVENTS:
            self.record_event(step.event, pose, obstacles)
        self.play_chime(step.event)

        msg = Twist()
        msg.linear.x = step.command.linear
        msg.angular.z = step.command.angular
        self.nav_pub.publish(msg)

    def play_start_chime(self, now):
        """
        Play the tour-start chime once the robot's speaker is listening.

        Waits for a /cmd_audio subscriber, since a chime published before
        discovery finishes is lost; gives up 5 s after the start.
        """
        if self.audio_pub.get_subscription_count() > 0:
            self.play_notes(CHIMES['follow_me'])   # quack quack
        elif now - self.start_time < 5.0:
            return
        else:
            self.get_logger().warn('No /cmd_audio subscriber; no start chime')
        self.start_chime_pending = False

    def play_chime(self, event):
        """Play the chime for ``event`` on the robot's speaker, if any."""
        notes = chime_for_event(event) if self.chimes else None
        if notes:
            self.play_notes(notes)

    def play_notes(self, notes):
        """Publish ``notes`` on /cmd_audio, cutting off any chime playing."""
        msg = AudioNoteVector()
        msg.append = False      # cut off any chime still playing
        for note in notes:
            sec, nanosec = split_seconds(note.duration)
            msg.notes.append(AudioNote(
                frequency=note.frequency,
                max_runtime=Duration(sec=sec, nanosec=nanosec)))
        self.audio_pub.publish(msg)

    def record_stop(self, stop, pose):
        """Log and save how far the robot stopped from the recorded spot."""
        error = math.hypot(pose.x - stop.x, pose.y - stop.y)
        self.get_logger().info(
            f'Arrived at {stop.name}: error {error * 100:.1f} cm; pausing')
        try:
            append_row(self.results_path, RESULTS_HEADER, [
                datetime.now().isoformat(timespec='seconds'), stop.name,
                f'{stop.x:.3f}', f'{stop.y:.3f}',
                f'{pose.x:.3f}', f'{pose.y:.3f}', f'{error:.3f}'])
        except OSError as err:
            # Losing a results row must not stop the tour.
            self.get_logger().error(f'Could not write results: {err}')

    def next_stop_name(self):
        """Name of the stop the robot is heading to, or 'end'."""
        for stop in self.stops:
            if stop.breadcrumb_index >= self.follower.index:
                return stop.name
        return 'end'

    def record_event(self, event, pose, obstacles):
        """Log a recovery event and append it to the events CSV."""
        # Open distance in the robot's lane toward the next breadcrumb.
        front = (self.follower.lane_ahead(pose, obstacles)
                 if obstacles is not None else math.inf)
        messages = {
            TourEvent.BLOCKED: f'Path blocked ({front:.2f} m ahead); waiting',
            TourEvent.DETOUR: (
                f'Going around it (detour {self.follower.detours_used} '
                'this leg)'),
            TourEvent.RESUMED: 'Way clear; resuming the tour',
            TourEvent.WAITING_FOR_GROUP: (
                'Nobody following for '
                f'{self.follower.config.party_absent_after:.0f} s; '
                'waiting for the group'),
            TourEvent.GROUP_CAUGHT_UP: 'Group caught up; continuing',
            TourEvent.GROUP_LOST: (
                'Nobody came back after '
                f'{self.follower.config.party_give_up_after:.0f} s; '
                'continuing without waiting until the next stop'),
        }
        self.get_logger().info(messages[event])
        try:
            append_row(self.events_path, EVENTS_HEADER, [
                datetime.now().isoformat(timespec='seconds'), event.value,
                self.next_stop_name(), f'{front:.2f}',
                f'{pose.x:.3f}', f'{pose.y:.3f}'])
        except OSError as err:
            self.get_logger().error(f'Could not write events: {err}')


def main(args=None):
    """Run the tour runner node."""
    rclpy.init(args=args)
    node = TourRunner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

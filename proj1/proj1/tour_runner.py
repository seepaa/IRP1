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

Parameters:
    tour_path (str, '~/tours/tour.json'): tour file to run.
    results_path (str, '~/tours/results.csv'): stop accuracy log.
    base_frame (str, 'base_link'): the robot's body frame.
    rate_hz (float, 10.0): control rate.
    crumb_tolerance (float, 0.15): m, reach distance for breadcrumbs.
    stop_tolerance (float, 0.10): m, reach distance for stops.
    pause_duration (float, 10.0): s, pause at each stop.
    skip_window (int, 4): breadcrumbs looked ahead when off the path.
    max_speed (float, 0.1): m/s, forward speed when on course.
    max_turn (float, 0.5): rad/s, turn rate cap.
    turn_gain (float, 1.5): rad/s per rad of heading error.
    max_heading_error_deg (float, 60.0): no forward motion past this.

Publishes:
    /nav_cmd (geometry_msgs/Twist): suggested motion for the controller.

Example::

    ros2 run proj1 tour_runner
    ros2 run proj1 tour_runner --ros-args -p pause_duration:=5.0
"""

import csv
from datetime import datetime
import math
import os

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener

from proj1.go_to_point import GoToPointConfig
from proj1.go_to_point import Pose2D
from proj1.occupancy_mapper import yaw_from_quaternion
from proj1.tour import load_tour
from proj1.tour import to_start_frame
from proj1.tour_follower import FollowerConfig
from proj1.tour_follower import TourEvent
from proj1.tour_follower import TourFollower

RESULTS_HEADER = ['time', 'stop', 'recorded_x', 'recorded_y',
                  'reached_x', 'reached_y', 'error_m']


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
                'pause_duration', 10.0).value,
            skip_window=self.declare_parameter('skip_window', 4).value,
            steering=GoToPointConfig(
                max_speed=self.declare_parameter('max_speed', 0.1).value,
                max_turn=self.declare_parameter('max_turn', 0.5).value,
                turn_gain=self.declare_parameter('turn_gain', 1.5).value,
                max_heading_error=math.radians(self.declare_parameter(
                    'max_heading_error_deg', 60.0).value)),
        )

        # Fail loudly at start rather than drive with no tour.
        tour = load_tour(tour_path)
        self.fixed_frame = tour.frame
        self.relative_to_start = tour.relative_to_start
        self.start = None   # Pose2D in fixed_frame when the tour started
        self.follower = TourFollower(tour, config)
        self.start_time = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_pub = self.create_publisher(Twist, '/nav_cmd', 10)
        self.create_timer(1.0 / rate, self.control_loop)

        self.get_logger().info(
            f'Loaded {tour_path}: {len(tour.breadcrumbs)} breadcrumbs, '
            f'{len(tour.stops)} stops, frame {self.fixed_frame}')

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
        if self.start_time is None:
            self.start_time = now
            self.start = pose
            self.get_logger().info(
                'Tour started' + (' (relative to this start pose)'
                                  if self.relative_to_start else ''))
        if self.relative_to_start:
            pose = Pose2D(*to_start_frame(
                pose.x, pose.y, pose.yaw,
                self.start.x, self.start.y, self.start.yaw))

        step = self.follower.step(pose, now)
        if step.event is TourEvent.ARRIVED_AT_STOP:
            self.record_stop(step.stop, pose)
        elif step.event is TourEvent.TOUR_DONE:
            self.get_logger().info(
                f'Tour done in {now - self.start_time:.1f} s; parked')

        msg = Twist()
        msg.linear.x = step.command.linear
        msg.angular.z = step.command.angular
        self.nav_pub.publish(msg)

    def record_stop(self, stop, pose):
        """Log and save how far the robot stopped from the recorded spot."""
        error = math.hypot(pose.x - stop.x, pose.y - stop.y)
        self.get_logger().info(
            f'Arrived at {stop.name}: error {error * 100:.1f} cm; pausing')
        try:
            folder = os.path.dirname(self.results_path)
            if folder:
                os.makedirs(folder, exist_ok=True)
            new_file = not os.path.exists(self.results_path)
            with open(self.results_path, 'a', newline='',
                      encoding='utf-8') as f:
                writer = csv.writer(f)
                if new_file:
                    writer.writerow(RESULTS_HEADER)
                writer.writerow([
                    datetime.now().isoformat(timespec='seconds'), stop.name,
                    f'{stop.x:.3f}', f'{stop.y:.3f}',
                    f'{pose.x:.3f}', f'{pose.y:.3f}', f'{error:.3f}'])
        except OSError as err:
            # Losing a results row must not stop the tour.
            self.get_logger().error(f'Could not write results: {err}')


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

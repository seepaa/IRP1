"""
Tour recorder: remember the path and stops while the robot is driven.

Drive the robot (teleop or the reactive controller) with this node running.
It looks up the robot's pose in TF and drops a breadcrumb each time the
robot has moved ``breadcrumb_spacing`` metres. Calling ``~/mark_stop``
records the current pose as the next stop; ``~/save_tour`` writes everything
to ``tour_path`` as JSON (format in ``proj1.tour``).

With ``mark_on_stop_key`` (on by default), pressing the keyboard's stop key
(``k``) also marks a stop: the recorder listens to ``/teleop_cmd`` and marks
one on a zero command, if the robot is at least ``min_stop_spacing`` from
the last stop (or the start). This only happens while the recorder runs.

Everything is stored relative to the robot's pose when recording starts
(x straight ahead, y to the left), so start the recorder with the robot on
the start mark. The tour runner must start on the same mark, facing the
same way.

The recorder only listens. It never publishes motion commands.

Parameters:
    fixed_frame (str, 'odom'): frame the tour is recorded in.
    base_frame (str, 'base_link'): the robot's body frame.
    breadcrumb_spacing (float, 0.25): metres between breadcrumbs.
    sample_rate_hz (float, 10.0): how often the pose is checked.
    tour_path (str, '~/tours/tour.json'): where ``~/save_tour`` writes.
    mark_on_stop_key (bool, True): mark a stop when ``k`` is pressed.
    min_stop_spacing (float, 0.25): m, closest a ``k`` stop can be to the
        last stop or the start.
    stamped (bool, True): ``/teleop_cmd`` is TwistStamped; match the
        controller's ``stamped`` setting.

Subscribes:
    /teleop_cmd (TwistStamped or Twist): only with ``mark_on_stop_key``.

Publishes (once a second, for RViz; see ``proj1.tour_markers``):
    /tour/path, /tour/stops: the route recorded so far, in the odom frame.

Services (std_srvs/Trigger):
    ~/mark_stop: add a stop at the current pose.
    ~/save_tour: write the tour file; the reply message gives the path.

Example::

    ros2 run proj1 tour_recorder
    ros2 service call /tour_recorder/mark_stop std_srvs/srv/Trigger
    ros2 service call /tour_recorder/save_tour std_srvs/srv/Trigger
"""

from geometry_msgs.msg import Twist
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener

from proj1.occupancy_mapper import yaw_from_quaternion
from proj1.tour import from_start_frame
from proj1.tour import Point
from proj1.tour import save_tour
from proj1.tour import should_auto_mark
from proj1.tour import should_drop_breadcrumb
from proj1.tour import Stop
from proj1.tour import to_start_frame
from proj1.tour import Tour
from proj1.tour_markers import TourDrawer


class TourRecorder(Node):
    """Record breadcrumbs and stops from TF; save them on request."""

    def __init__(self):
        """Declare parameters, then create the TF listener, timer, services."""
        super().__init__('tour_recorder')

        self.fixed_frame = self.declare_parameter(
            'fixed_frame', 'odom').value
        self.base_frame = self.declare_parameter(
            'base_frame', 'base_link').value
        self.spacing = self.declare_parameter(
            'breadcrumb_spacing', 0.25).value                    # m
        sample_rate = self.declare_parameter(
            'sample_rate_hz', 10.0).value
        self.tour_path = self.declare_parameter(
            'tour_path', '~/tours/tour.json').value
        mark_on_stop_key = self.declare_parameter(
            'mark_on_stop_key', True).value
        self.min_stop_spacing = self.declare_parameter(
            'min_stop_spacing', 0.25).value                      # m
        self.stamped = self.declare_parameter('stamped', True).value

        self.tour = Tour(frame=self.fixed_frame, relative_to_start=True)
        self.start = None   # (x, y, yaw) in fixed_frame when recording began
        self.pose = None    # latest (Point, yaw) from the start, None until TF

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_timer(1.0 / sample_rate, self.sample_pose)
        self.drawer = TourDrawer(self)
        self.create_timer(1.0, self.draw)
        self.create_service(Trigger, '~/mark_stop', self.mark_stop)
        self.create_service(Trigger, '~/save_tour', self.save)
        if mark_on_stop_key:
            cmd_type = TwistStamped if self.stamped else Twist
            self.create_subscription(
                cmd_type, '/teleop_cmd', self.teleop_callback, 10)

        self.get_logger().info(
            f'Recording tour in {self.fixed_frame}, breadcrumb every '
            f'{self.spacing} m. Call ~/mark_stop and ~/save_tour'
            + (', or press k to mark a stop.' if mark_on_stop_key else '.'))

    def lookup_pose(self):
        """Return the robot's (Point, yaw) in the fixed frame, or None."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.fixed_frame, self.base_frame, Time())
        except TransformException:
            return None
        t = tf.transform
        return (Point(t.translation.x, t.translation.y),
                yaw_from_quaternion(t.rotation))

    def draw(self):
        """Timer: draw the route recorded so far in RViz."""
        if self.start is None:
            return
        sx, sy, syaw = self.start
        points = [from_start_frame(p.x, p.y, sx, sy, syaw)
                  for p in self.tour.breadcrumbs]
        stops = [(s.name, *from_start_frame(s.x, s.y, sx, sy, syaw))
                 for s in self.tour.stops]
        self.drawer.publish(self.fixed_frame, points, stops)

    def sample_pose(self):
        """Timer: update the pose and drop a breadcrumb when far enough."""
        pose = self.lookup_pose()
        if pose is None:
            self.get_logger().warn(
                f'No TF {self.fixed_frame} -> {self.base_frame} yet',
                throttle_duration_sec=5.0)
            return
        point, yaw = pose
        if self.start is None:
            self.start = (point.x, point.y, yaw)
            self.get_logger().info('Start pose set; tour is relative to it')
        x, y, yaw = to_start_frame(point.x, point.y, yaw, *self.start)
        pose = (Point(x, y), yaw)
        self.pose = pose
        last = self.tour.breadcrumbs[-1] if self.tour.breadcrumbs else None
        if should_drop_breadcrumb(last, pose[0], self.spacing):
            self.tour.breadcrumbs.append(pose[0])

    def add_stop(self):
        """Add a stop at the current pose; return its description."""
        point, yaw = self.pose
        # Always drop a breadcrumb here so the path passes exactly through
        # the stop, even if the robot moved less than the spacing.
        self.tour.breadcrumbs.append(point)
        stop = Stop(name=f'stop_{len(self.tour.stops) + 1}',
                    x=point.x, y=point.y, yaw=yaw,
                    breadcrumb_index=len(self.tour.breadcrumbs) - 1)
        self.tour.stops.append(stop)
        message = (f'{stop.name} at ({stop.x:.2f}, {stop.y:.2f}), '
                   f'yaw {stop.yaw:.2f} rad')
        self.get_logger().info(f'Marked {message}')
        return message

    def mark_stop(self, request, response):
        """Service: add a stop at the current pose."""
        if self.pose is None:
            response.success = False
            response.message = 'No pose yet: is TF being published?'
            return response
        response.success = True
        response.message = self.add_stop()
        return response

    def teleop_callback(self, msg):
        """Mark a stop when the stop key is pressed far enough from the last."""
        if self.pose is None:
            return
        twist = msg.twist if self.stamped else msg
        # Measured in the start frame, where the start is (0, 0).
        last = (self.tour.stops[-1] if self.tour.stops
                else Point(0.0, 0.0))
        if should_auto_mark(twist.linear.x, twist.angular.z, last,
                            self.pose[0], self.min_stop_spacing):
            self.add_stop()

    def save(self, request, response):
        """Service: write the tour to ``tour_path``."""
        try:
            path = save_tour(self.tour, self.tour_path)
        except OSError as err:
            response.success = False
            response.message = f'Could not save: {err}'
            return response
        response.success = True
        response.message = (
            f'Saved {len(self.tour.stops)} stops and '
            f'{len(self.tour.breadcrumbs)} breadcrumbs to {path}')
        self.get_logger().info(response.message)
        return response


def main(args=None):
    """Run the tour recorder node."""
    rclpy.init(args=args)
    node = TourRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

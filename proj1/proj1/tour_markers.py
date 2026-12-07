"""
Draw a tour in RViz: the breadcrumb path and the labelled stops.

Used by the tour recorder (the route appears as it is driven) and the tour
runner (the route being followed). Both publish in the odom frame, the same
frame as ``/map``, so the route sits on the map.

Topics (latched, so RViz gets the latest drawing whenever it opens):
    /tour/path (nav_msgs/Path): the breadcrumbs in order.
    /tour/stops (visualization_msgs/MarkerArray): a sphere and a name per
        stop.
"""

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class TourDrawer:
    """Publish a tour's path and stops for RViz on behalf of a node."""

    def __init__(self, node):
        """Create the two latched publishers on ``node``."""
        self.node = node
        self.path_pub = node.create_publisher(Path, '/tour/path', LATCHED)
        self.stops_pub = node.create_publisher(
            MarkerArray, '/tour/stops', LATCHED)

    def publish(self, frame, points, stops):
        """
        Publish the drawing.

        ``points`` is a list of (x, y) in ``frame``; ``stops`` a list of
        (name, x, y) in ``frame``.
        """
        stamp = self.node.get_clock().now().to_msg()
        path = Path()
        path.header.frame_id = frame
        path.header.stamp = stamp
        for x, y in points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for i, (name, x, y) in enumerate(stops):
            dot = Marker()
            dot.header = path.header
            dot.ns = 'stops'
            dot.id = i
            dot.type = Marker.SPHERE
            dot.pose.position.x = float(x)
            dot.pose.position.y = float(y)
            dot.pose.position.z = 0.1
            dot.pose.orientation.w = 1.0
            dot.scale.x = dot.scale.y = dot.scale.z = 0.25
            dot.color.r, dot.color.g, dot.color.b, dot.color.a = (
                1.0, 0.48, 0.1, 1.0)
            label = Marker()
            label.header = path.header
            label.ns = 'stop_names'
            label.id = i
            label.type = Marker.TEXT_VIEW_FACING
            label.text = name
            label.pose.position.x = float(x)
            label.pose.position.y = float(y)
            label.pose.position.z = 0.5
            label.pose.orientation.w = 1.0
            label.scale.z = 0.25
            label.color.r = label.color.g = label.color.b = 1.0
            label.color.a = 1.0
            markers.markers.extend([dot, label])
        self.stops_pub.publish(markers)

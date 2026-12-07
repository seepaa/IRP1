"""
Tour data and file format, shared by the tour recorder and tour runner.

Pure Python with no ROS imports, so it can be tested with plain pytest.

A tour is a path of breadcrumbs (points dropped every few centimetres
while the robot is driven) plus the stops where the guide pauses. Each stop
remembers the index of the breadcrumb at that spot, so a runner following
the breadcrumbs knows where to pause. JSON layout::

    {
      "frame": "odom",
      "relative_to_start": true,
      "breadcrumbs": [{"x": 0.0, "y": 0.0}, ...],
      "stops": [{"name": "stop_1", "x": 1.2, "y": 0.4, "yaw": 1.57,
                 "breadcrumb_index": 5}, ...]
    }

With ``relative_to_start`` the points are measured from the robot's pose
when recording began (x straight ahead, y to the left), not from the odom
origin. Odometry is not reset between runs (``/reset_pose`` on the Create 3
does not reset the heading), so a runner that converts its own poses the
same way can start anywhere, as long as it starts on the same spot facing
the same way. Older tour files without the field are in plain odom.
"""

from dataclasses import asdict
from dataclasses import dataclass
from dataclasses import field
import json
import math
import os


@dataclass
class Point:
    """A breadcrumb position in the tour frame (metres)."""

    x: float
    y: float


@dataclass
class Stop:
    """A named place where the tour pauses."""

    name: str
    x: float
    y: float
    yaw: float              # heading when the stop was marked (rad)
    breadcrumb_index: int   # breadcrumb recorded at this stop


@dataclass
class Tour:
    """A recorded tour: the path driven and the stops along it."""

    frame: str
    breadcrumbs: list[Point] = field(default_factory=list)
    stops: list[Stop] = field(default_factory=list)
    relative_to_start: bool = False  # points measured from the start pose


def distance(a, b):
    """Return the straight-line distance between two points (x, y)."""
    return math.hypot(a.x - b.x, a.y - b.y)


def should_drop_breadcrumb(last, current, spacing):
    """
    Return True when ``current`` is far enough from the last breadcrumb.

    ``last`` is None before the first breadcrumb, which is always dropped so
    the path starts where the recording started.
    """
    return last is None or distance(last, current) >= spacing


def should_auto_mark(linear, angular, last_mark, current, min_spacing):
    """
    Return True when a keyboard command should mark a stop.

    The stop key (``k`` in teleop_twist_keyboard) sends zero speed and zero
    turn. It marks a stop only if the robot is at least ``min_spacing`` from
    ``last_mark`` (the last stop, or the start), so repeated zero commands
    at one spot never make duplicate stops.
    """
    if linear != 0.0 or angular != 0.0:
        return False
    return distance(last_mark, current) >= min_spacing


def to_start_frame(x, y, yaw, start_x, start_y, start_yaw):
    """
    Return pose (x, y, yaw) as seen from the start pose.

    The result's x is the distance straight ahead of the start pose, y the
    distance to its left, and yaw the heading relative to the start
    heading, wrapped to (-pi, pi].
    """
    dx = x - start_x
    dy = y - start_y
    c = math.cos(start_yaw)
    s = math.sin(start_yaw)
    rel_yaw = yaw - start_yaw
    return (c * dx + s * dy, -s * dx + c * dy,
            math.atan2(math.sin(rel_yaw), math.cos(rel_yaw)))


def from_start_frame(x, y, start_x, start_y, start_yaw):
    """
    Return a point given relative to the start pose in the odom frame.

    The reverse of ``to_start_frame`` for positions: ``x`` is metres ahead
    of the start pose and ``y`` metres to its left. Used to draw a tour on
    the map.
    """
    c = math.cos(start_yaw)
    s = math.sin(start_yaw)
    return (start_x + c * x - s * y, start_y + s * x + c * y)


def tour_to_dict(tour):
    """Convert a Tour to plain dicts and lists for JSON."""
    return asdict(tour)


def tour_from_dict(data):
    """Build a Tour from the dict produced by ``tour_to_dict``."""
    return Tour(
        frame=data['frame'],
        breadcrumbs=[Point(**p) for p in data['breadcrumbs']],
        stops=[Stop(**s) for s in data['stops']],
        relative_to_start=data.get('relative_to_start', False),
    )


def save_tour(tour, path):
    """Write a tour to ``path`` as JSON, creating folders as needed."""
    path = os.path.expanduser(path)
    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(tour_to_dict(tour), f, indent=2)
    return path


def load_tour(path):
    """Read a tour written by ``save_tour``."""
    with open(os.path.expanduser(path), encoding='utf-8') as f:
        return tour_from_dict(json.load(f))

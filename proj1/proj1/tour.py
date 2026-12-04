"""
Tour data and file format, shared by the tour recorder and tour runner.

Pure Python with no ROS imports, so it can be tested with plain pytest.

A tour is a path of breadcrumbs (points dropped every few centimetres
while the robot is driven) plus the stops where the guide pauses. Each stop
remembers the index of the breadcrumb at that spot, so a runner following
the breadcrumbs knows where to pause. JSON layout::

    {
      "frame": "odom",
      "breadcrumbs": [{"x": 0.0, "y": 0.0}, ...],
      "stops": [{"name": "stop_1", "x": 1.2, "y": 0.4, "yaw": 1.57,
                 "breadcrumb_index": 5}, ...]
    }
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


def tour_to_dict(tour):
    """Convert a Tour to plain dicts and lists for JSON."""
    return asdict(tour)


def tour_from_dict(data):
    """Build a Tour from the dict produced by ``tour_to_dict``."""
    return Tour(
        frame=data['frame'],
        breadcrumbs=[Point(**p) for p in data['breadcrumbs']],
        stops=[Stop(**s) for s in data['stops']],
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

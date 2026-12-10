"""The operator UI's Defend button and the mapping guard scenario (mapping_guard.py), without ROS.

    /mapping_guard/command   operator UI -> mapping_guard   defend this map area

    {"command": "defend", "area": {"circle": {"centre": [n, e], "radius_m": r}}}
    {"command": "defend", "area": {"points": [[n, e], ...]}}

The area is the operator's map area (world NED, like explore/area.py). The defenders hold
slots spread evenly on its outline: a circle as it is, a polygon as the circle round its
centroid through its farthest corner (the surveillance patrol flies circles), so they are
never inside the area that is being mapped.
"""
import json
import math

TOPIC = '/mapping_guard/command'
MIN_RADIUS_M = 10.0  # the defenders need some room between them


def defend_command(points=(), circle=None) -> str:
    """The JSON for a map area: circle (north, east, radius_m) or polygon [(north, east), ...]."""
    if circle:
        area = {'circle': {'centre': [circle[0], circle[1]], 'radius_m': circle[2]}}
    elif points:
        area = {'points': [list(p) for p in points]}
    else:
        raise ValueError('Draw and send a map area first')
    return json.dumps({'command': 'defend', 'area': area})


def centroid(points) -> tuple[float, float]:
    """The area centroid of a simple polygon (the mean of the corners if it has no area)."""
    a = cx = cy = 0.0
    for (x0, y0), (x1, y1) in zip(points, [*points[1:], points[0]]):
        cross = x0 * y1 - x1 * y0
        a += cross
        cx += (x0 + x1) * cross
        cy += (y0 + y1) * cross
    if abs(a) < 1e-9:
        return (sum(p[0] for p in points) / len(points), sum(p[1] for p in points) / len(points))
    return (cx / (3 * a), cy / (3 * a))


def guard_circle(area: dict) -> tuple[tuple[float, float], float]:
    """((north, east), radius_m) of the circle the defenders hold for a map area. Raises
    ValueError on a bad area."""
    circle, points = area.get('circle'), area.get('points')
    try:
        if circle:
            centre = (float(circle['centre'][0]), float(circle['centre'][1]))
            radius = float(circle['radius_m'])
        elif points and len(points) >= 3:
            pts = [(float(p[0]), float(p[1])) for p in points]
            centre = centroid(pts)
            radius = max(math.hypot(n - centre[0], e - centre[1]) for n, e in pts)
        else:
            raise ValueError
    except (TypeError, ValueError, KeyError, IndexError):
        raise ValueError('The area must be a circle {"centre": [n, e], "radius_m": r} or '
                         'points [[n, e], ...] (at least 3)') from None
    if not all(math.isfinite(v) for v in (*centre, radius)):
        raise ValueError('The area must be finite')
    return centre, max(radius, MIN_RADIUS_M)


def parse(text: str) -> tuple[tuple[float, float], float]:
    """The guard circle of a defend command. Raises ValueError if it is not one."""
    try:
        data = json.loads(text)
    except json.JSONDecodeError:
        raise ValueError('The command is not JSON') from None
    if not isinstance(data, dict) or data.get('command') != 'defend' \
            or not isinstance(data.get('area'), dict):
        raise ValueError('Expected {"command": "defend", "area": {...}}')
    return guard_circle(data['area'])

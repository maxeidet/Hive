"""The surveillance arc: where the drones hold their points and which slice each one sweeps.

Pure math on (x, y, z) tuples in the swarm world frame (NED: x north, y east, z down),
like formation.py. Angles are degrees from the threat heading, positive to the right.
Nothing here knows that ROS 2 or PX4 exist.
"""
import math
from collections.abc import Sequence

from swarm_backend.swarm.formation import Point

DEFAULT_ARC_DEG = 90.0
FULL_CIRCLE_DEG = 360.0  # an arc this wide is the whole circle


def is_full_circle(arc_deg: float) -> bool:
    return arc_deg >= FULL_CIRCLE_DEG


def slot_angles(n: int, arc_deg: float = DEFAULT_ARC_DEG) -> list[float]:
    """The angle of each of `n` slots: the centre of each of `n` equal slices of the arc
    (-30, 0, 30 for three slots on 90 degrees)."""
    if n < 1:
        raise ValueError('An arc needs at least one slot')
    width = arc_deg / n
    return [(i - (n - 1) / 2) * width for i in range(n)]


def arc_points(center: Point, heading: float, radius: float, n: int,
               arc_deg: float = DEFAULT_ARC_DEG) -> list[Point]:
    """Hold points for `n` drones on a horizontal arc of `radius` around `center`, at the
    same height as `center`. `heading` is the threat heading, radians from north."""
    cx, cy, cz = center
    points = []
    for angle in slot_angles(n, arc_deg):
        direction = heading + math.radians(angle)
        points.append((cx + radius * math.cos(direction), cy + radius * math.sin(direction), cz))
    return points


def sectors(slots: Sequence[int], arc_deg: float = DEFAULT_ARC_DEG,
            n: int | None = None) -> dict[int, tuple[float, float]]:
    """Split the arc among the drones still watching it, in slot order.

    Returns slot -> (from, to) in degrees from the threat heading. Three slots give 30
    degrees each; when the middle one is gone the two others get 45 each (option A: nobody
    moves, the sweeps widen).

    On the full circle (`n`, the number of slots, is then needed) the edges lie midway
    between neighbouring slots still watching, going round: a gap left by a drone that
    went off is shared by its two neighbours only, instead of every sector shifting round
    the ring. A sector may then reach past +-180 (e.g. 150..210); that is the same
    direction as -150, and the sweep and aim only use it through cos and sin."""
    ordered = sorted(slots)
    if not ordered:
        return {}
    if is_full_circle(arc_deg):
        if n is None:
            raise ValueError('sectors on the full circle need n, the number of slots')
        if not all(0 <= s < n for s in ordered):
            raise ValueError(f'slots {ordered} are not all in 0..{n - 1}')
        angles = slot_angles(n, arc_deg)
        if len(ordered) == 1:
            a = angles[ordered[0]]
            return {ordered[0]: (a - 180.0, a + 180.0)}
        out = {}
        for k, slot in enumerate(ordered):
            a = angles[slot]
            before = (a - angles[ordered[k - 1]]) % 360.0
            after = (angles[ordered[(k + 1) % len(ordered)]] - a) % 360.0
            out[slot] = (a - before / 2, a + after / 2)
        return out
    width = arc_deg / len(ordered)
    return {slot: (-arc_deg / 2 + k * width, -arc_deg / 2 + (k + 1) * width)
            for k, slot in enumerate(ordered)}


def facing_deg(threat_heading_deg: float, slot_angle: float, arc_deg: float,
               outward: bool = False) -> float:
    """Which way (degrees from north) a defender holds its nose, and so where its attack
    searches. By default every drone faces the threat heading. `outward` (and always on
    the full circle) each faces straight out from the base, along its own slot, so the
    gimbal only turns across its sector instead of far round from the nose (up to 180
    degrees, behind the drone, on the circle)."""
    out = outward or is_full_circle(arc_deg)
    return threat_heading_deg + (slot_angle if out else 0.0)


def aim_bearing_deg(drone: Point, base: tuple[float, float], heading: float, phi_deg: float,
                    aim_distance: float) -> float:
    """The direction (degrees from north) from a drone to the point `aim_distance` from the
    base in direction `phi_deg` off the threat heading (`heading`, radians). Sectors are
    angles seen from the base, so a drone that sits on the arc aims its camera at that
    point rather than along `phi_deg`."""
    direction = heading + math.radians(phi_deg)
    north = base[0] + aim_distance * math.cos(direction) - drone[0]
    east = base[1] + aim_distance * math.sin(direction) - drone[1]
    return math.degrees(math.atan2(east, north))

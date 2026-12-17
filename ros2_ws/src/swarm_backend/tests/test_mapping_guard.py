"""The mapping guard scenario (scenarios/mapping_guard.py): the Defend command's circle, and the
defenders and the hostile in the fast simulation on a circle the operator drew."""
import json
import math

import pytest

from swarm_backend.config import load_config
from swarm_backend.evaluation.attack_scenario import Inbound, inbound_path
from swarm_backend.scenarios import common, guard_command, mapping_guard
from swarm_backend.scenarios.sim_surveillance import SimSurveillance
from swarm_backend.scenarios.surveillance import Options

CONFIG = load_config(common.PKG / mapping_guard.CONFIG)


def test_circle_is_kept():
    text = guard_command.defend_command(circle=(10.0, -20.0, 35.0))
    assert json.loads(text)['command'] == 'defend'
    assert guard_command.parse(text) == ((10.0, -20.0), 35.0)


def test_polygon_gets_the_circle_through_its_farthest_corner():
    square = [(0, 0), (0, 60), (40, 60), (40, 0)]
    centre, radius = guard_command.parse(guard_command.defend_command(points=square))
    assert centre == pytest.approx((20.0, 30.0))
    assert radius == pytest.approx(math.hypot(20, 30))


def test_small_area_gets_room_for_the_defenders():
    _, radius = guard_command.guard_circle({'circle': {'centre': [0, 0], 'radius_m': 3}})
    assert radius == guard_command.MIN_RADIUS_M


@pytest.mark.parametrize('bad', ['nope', '{"command": "start"}', '{"command": "defend", "area": {}}',
                                 '{"command": "defend", "area": {"points": [[0, 0], [1, 1]]}}'])
def test_bad_commands(bad):
    with pytest.raises(ValueError):
        guard_command.parse(bad)


def test_no_area_no_command():
    with pytest.raises(ValueError):
        guard_command.defend_command()


def test_defenders_spread_evenly_on_the_drawn_outline_and_hit_the_hostile():
    centre, radius = (30.0, -50.0), 55.0
    config = mapping_guard.guard_config(CONFIG, centre, radius)
    w = SimSurveillance(config, Options(detector='fake'), quiet=True)
    w.setup()
    slots = [w.patrols[i].patrol.slot_point for i in w.ids]
    for x, y, _ in slots:
        assert math.hypot(x - centre[0], y - centre[1]) == pytest.approx(radius, abs=0.01)
    bearings = sorted(math.degrees(math.atan2(y - centre[1], x - centre[0])) % 360 for x, y, _ in slots)
    gaps = [(b - a) % 360 for a, b in zip(bearings, bearings[1:] + bearings[:1])]
    assert gaps == pytest.approx([90.0] * 4)
    scenario = Inbound(speed=3.0, start_m=radius + mapping_guard.HOSTILE_BEYOND_M)
    path, _ = inbound_path(scenario, w.surv.base_position, slots[0][2], w.heading)
    flight = w.fly(path.points[0], path.points[1], scenario.speed)
    assert flight.killer is not None

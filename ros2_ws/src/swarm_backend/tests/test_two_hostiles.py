"""Two hostiles in one run in the 3-defender scene: surveillance2.yaml, SurveillanceWorld.fly_wave."""
import math

import pytest

from swarm_backend.config import load_config
from swarm_backend.scenarios import common
from swarm_backend.scenarios.sim_surveillance import SimSurveillance
from swarm_backend.scenarios.surveillance import Leg, Options
from tests.test_scenarios import head_on, world

TWO = load_config(common.PKG / 'scenarios' / 'surveillance2.yaml')
ONE = load_config(common.PKG / common.SURVEILLANCE_CONFIG)


def test_hostile_ids():
    assert SimSurveillance(TWO, Options(detector='fake', hostiles=2), quiet=True).hostile_ids == (4, 5)
    assert SimSurveillance(ONE, Options(detector='fake'), quiet=True).hostile_ids == (4,)


def two_world(cls=SimSurveillance):
    w = cls(TWO, Options(detector='fake', hostiles=2), quiet=True)
    w.setup()
    return w


def leg(w, hostile_id, bearing_deg, speed=4.0, out_m=300.0):
    """From `out_m` out at `bearing_deg` off the threat heading, at the defenders' height,
    straight at the base (world NED)."""
    b = w.heading + math.radians(bearing_deg)
    alt = w.patrols[w.ids[0]].patrol.slot_point[2]
    bx, by = w.surv.base_position
    return Leg(hostile_id, ((bx + out_m * math.cos(b), by + out_m * math.sin(b), alt),
                            (bx, by, alt)), speed)


def test_two_hostiles_both_hit():
    w = two_world()
    flight = w.fly_wave([leg(w, 4, -30.0), leg(w, 5, 30.0)])
    assert list(flight.hostiles) == [4, 5]
    assert all(r.killer is not None and r.hit_t is not None for r in flight.hostiles.values()), \
        [(h, min(j.closest for j in r.judges.values())) for h, r in flight.hostiles.items()]


def test_two_defenders_sent():
    w = two_world()
    flight = w.fly_wave([leg(w, 4, -30.0), leg(w, 5, 30.0)])
    killers = [r.killer for r in flight.hostiles.values()]
    assert None not in killers and killers[0] != killers[1]


def test_hostiles_placed_together():
    # Every hostile goes to place_hostiles at once (the Gazebo backend prepares them in
    # parallel: check-two spent 85 s placing the second hostile after the first).
    calls = []

    class Spy(SimSurveillance):
        def place_hostiles(self, placements):
            calls.append([p[0] for p in placements])
            super().place_hostiles(placements)

    w = two_world(Spy)
    w.fly_wave([leg(w, 4, -30.0), leg(w, 5, 30.0)])
    assert calls == [[4, 5]]


def test_fly_one_hostile_still_hits():
    w = world()
    scenario, start, goal = head_on(w)
    flight = w.fly(start, goal, scenario.speed)
    assert flight.killer is not None
    assert flight.hit_time(flight.killer) == pytest.approx(flight.hostiles[4].hit_t)

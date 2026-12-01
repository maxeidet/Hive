"""scenarios/scaled.yaml: twelve defenders on the whole circle, hostiles 13-18."""
import math
from pathlib import Path

import pytest

from swarm_backend.config import load_config
from swarm_backend.evaluation.arc_eval import slots
from swarm_backend.swarm.arc import sectors, slot_angles

SCALED = Path(__file__).resolve().parent.parent / 'scenarios' / 'scaled.yaml'
SURVEILLANCE = SCALED.with_name('surveillance.yaml')


@pytest.fixture(scope='module')
def config():
    return load_config(SCALED)


def test_twelve_defenders_on_the_whole_circle(config):
    s = config.surveillance
    assert s.drone_ids == tuple(range(1, 13))
    assert s.arc_deg == 360.0
    assert slot_angles(len(s.drone_ids), s.arc_deg) == pytest.approx(
        [-165 + 30 * k for k in range(12)])


def test_slots_are_thirty_degrees_apart_all_the_way_round(config):
    # No two slots on the same direction: the first and last are 30 degrees apart across
    # 180, like every other pair of neighbours.
    angles = slot_angles(12, 360.0)
    gaps = [(angles[(k + 1) % 12] - angles[k]) % 360 for k in range(12)]
    assert gaps == pytest.approx([30.0] * 12)


def test_sectors_cover_the_circle_without_overlap(config):
    split = sectors(range(12), config.surveillance.arc_deg, 12)
    edges = [split[k] for k in range(12)]
    assert edges[0][0] == -180.0 and edges[-1][1] == 180.0
    assert all(edges[k][1] == pytest.approx(edges[k + 1][0]) for k in range(11))
    for k, angle in enumerate(slot_angles(12, 360.0)):
        lo, hi = split[k]
        assert lo < angle < hi  # each defender's own direction is inside its sector


def test_defenders_start_on_the_ground_below_their_slots(config):
    s = config.surveillance
    for drone_id, (north, east, _) in zip(s.drone_ids, slots(s)):
        n, e, d = config.drone(drone_id).spawn_ned
        assert math.isclose(n, north, abs_tol=1e-3) and math.isclose(e, east, abs_tol=1e-3)
        assert d == 0.0


def test_six_hostiles_parked_in_the_camp_apart_from_each_other(config):
    assert config.hostile_ids == (13, 14, 15, 16, 17, 18)
    assert config.attack.target_id == 13
    parked = [config.drone(i).spawn_ned for i in config.hostile_ids]
    base = config.drone(0).spawn_ned
    assert all(math.dist(p, base) <= 7.0 for p in parked)  # hive_base's free camp circle
    assert min(math.dist(a, b) for i, a in enumerate(parked) for b in parked[i + 1:]) >= 4.0


def test_everything_but_the_drones_and_the_arc_is_surveillance_yaml(config):
    base = load_config(SURVEILLANCE)
    same = lambda a, b, *skip: {k: v for k, v in vars(a).items() if k not in skip} == {  # noqa: E731
        k: v for k, v in vars(b).items() if k not in skip}
    assert same(config.surveillance, base.surveillance, 'drone_ids', 'arc_deg')
    assert same(config.attack, base.attack, 'target_id', 'target_ids')
    assert config.intercept == base.intercept
    assert config.detect == base.detect


def test_the_defenders_render_only_the_images_the_detectors_take(config):
    import yaml
    from swarm_backend.scenarios.baseline_eval import DEFAULT_DETECT_RATE
    raw = {d['id']: d.get('model') for d in yaml.safe_load(SCALED.read_text())['drones']}
    assert {raw[i] for i in config.surveillance.drone_ids} == {'gz_x500_gimbal_cam20'}
    airframe = SCALED.parents[4] / 'worlds' / 'models' / 'x500_gimbal_cam20' / 'airframe'
    assert airframe.read_text().strip() == '4019'  # PX4's x500_gimbal airframe (its gimbal)
    import sys
    sys.path.insert(0, str(SCALED.parents[4] / 'docker'))
    import drone_collisions
    assert drone_collisions.CAMERA_RATE_HZ == DEFAULT_DETECT_RATE

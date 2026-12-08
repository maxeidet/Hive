"""scenarios/scaled.yaml: six defenders on a half circle facing out, hostiles 7-12."""
import math
import sys
from pathlib import Path

import pytest
import yaml

from swarm_backend.config import load_config
from swarm_backend.evaluation.arc_eval import slots
from swarm_backend.swarm.arc import facing_deg, sectors, slot_angles

SCALED = Path(__file__).resolve().parent.parent / 'scenarios' / 'scaled.yaml'
SURVEILLANCE = SCALED.with_name('surveillance.yaml')
REPO = SCALED.parents[4]


@pytest.fixture(scope='module')
def config():
    return load_config(SCALED)


def test_six_defenders_on_a_half_circle_facing_north(config):
    s = config.surveillance
    assert s.drone_ids == (1, 2, 3, 4, 5, 6)
    assert s.arc_deg == 180.0 and s.threat_heading_deg == 0.0
    assert slot_angles(len(s.drone_ids), s.arc_deg) == pytest.approx([-75, -45, -15, 15, 45, 75])


def test_sectors_cover_the_half_circle_thirty_degrees_each(config):
    split = sectors(range(6), config.surveillance.arc_deg, 6)
    # Flat lists: pytest.approx() does not take nested (lo, hi) pairs since pytest 8.
    assert [v for k in range(6) for v in split[k]] == pytest.approx(
        [v for k in range(6) for v in (-90 + 30 * k, -60 + 30 * k)])
    for k, angle in enumerate(slot_angles(6, 180.0)):
        lo, hi = split[k]
        assert lo < angle < hi  # each defender's own direction is inside its sector


def test_every_defender_faces_straight_out(config):
    s = config.surveillance
    assert s.face_outward
    for angle in slot_angles(6, s.arc_deg):
        assert facing_deg(s.threat_heading_deg, angle, s.arc_deg, s.face_outward) == angle


def test_defenders_start_on_the_ground_below_their_slots(config):
    s = config.surveillance
    for drone_id, (north, east, _) in zip(s.drone_ids, slots(s)):
        n, e, d = config.drone(drone_id).spawn_ned
        assert math.isclose(n, north, abs_tol=1e-3) and math.isclose(e, east, abs_tol=1e-3)
        assert d == 0.0


def test_six_hostiles_parked_in_the_camp_apart_from_each_other(config):
    assert config.hostile_ids == (7, 8, 9, 10, 11, 12)
    assert config.attack.target_id == 7
    parked = [config.drone(i).spawn_ned for i in config.hostile_ids]
    base = config.drone(0).spawn_ned
    assert all(math.dist(p, base) <= 7.0 for p in parked)  # hive_base's free camp circle
    assert min(math.dist(a, b) for i, a in enumerate(parked) for b in parked[i + 1:]) >= 4.0


def test_the_hostiles_are_the_camera_free_hostile_model():
    raw = {d['id']: d.get('model') for d in yaml.safe_load(SCALED.read_text())['drones']}
    assert {raw[i] for i in load_config(SCALED).hostile_ids} == {'gz_x500_hostile'}


def test_everything_but_the_drones_and_the_arc_is_surveillance_yaml(config):
    base = load_config(SURVEILLANCE)
    same = lambda a, b, *skip: {k: v for k, v in vars(a).items() if k not in skip} == {  # noqa: E731
        k: v for k, v in vars(b).items() if k not in skip}
    assert same(config.surveillance, base.surveillance,
                'drone_ids', 'arc_deg', 'face_outward', 'reserve', 'resweep_delay_s')
    assert same(config.attack, base.attack, 'target_id', 'target_ids')
    assert config.intercept == base.intercept
    assert config.detect == base.detect
    assert not base.surveillance.face_outward  # the arc keeps facing the threat


def test_scaled_uses_no_reserve_and_zero_resweep_delay(config):
    assert config.surveillance.reserve == 0
    assert config.surveillance.resweep_delay_s == 0.0


def test_the_defenders_render_only_the_images_the_detectors_take(config):
    from swarm_backend.scenarios.baseline_eval import DEFAULT_DETECT_RATE
    raw = {d['id']: d.get('model') for d in yaml.safe_load(SCALED.read_text())['drones']}
    assert {raw[i] for i in config.surveillance.drone_ids} == {'gz_x500_gimbal_cam20'}
    airframe = REPO / 'worlds' / 'models' / 'x500_gimbal_cam20' / 'airframe'
    assert airframe.read_text().strip() == '4019'  # PX4's x500_gimbal airframe (its gimbal)
    sys.path.insert(0, str(REPO / 'docker'))
    import drone_collisions
    assert drone_collisions.CAMERA_RATE_HZ == DEFAULT_DETECT_RATE

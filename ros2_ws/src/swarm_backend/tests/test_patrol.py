"""A defender on the arc (swarm/patrol.py), on a simulated drone and hand-made detections."""
import math

import pytest
from test_attack import SimDrone

from swarm_backend.config import AttackConfig, SurveillanceConfig
from swarm_backend.intercept.attack import AttackAction, DetectionInbox
from swarm_backend.swarm.base_station import Mode, Order
from swarm_backend.swarm.patrol import PatrolAction

STEP = 0.1
CONFIG = SurveillanceConfig()


def make(slot=1, **changes):
    clock = [0.0]
    drone = SimDrone(2, (0.0, 5.0, 0.0))
    inbox = DetectionInbox()
    config = SurveillanceConfig(**changes) if changes else CONFIG
    patrol = PatrolAction(drone, inbox, AttackConfig(), config, slot, lambda: clock[0])
    patrol.start()
    return patrol, drone, inbox, clock


def run(patrol, drone, clock, seconds, inbox=None, message=None):
    for _ in range(round(seconds / STEP)):
        clock[0] = round(clock[0] + STEP, 6)
        if message is not None:
            inbox.put_position(message, clock[0], clock[0])
        drone.advance(STEP)
        patrol.step()


def test_the_slot_is_on_the_arc_at_the_patrol_height():
    patrol, *_ = make(slot=1)
    assert patrol.slot_point == pytest.approx((60.0, 0.0, -20.0))  # middle, due north
    left, *_ = make(slot=0)
    assert math.hypot(*left.slot_point[:2]) == pytest.approx(60.0)
    assert left.slot_point[1] < 0  # left of north is west


def test_start_sends_the_drone_to_its_slot_facing_the_threat():
    patrol, drone, *_ = make(slot=2)
    assert drone.command == pytest.approx(patrol.slot_point)
    assert drone.yaw == 0.0


def test_the_aim_point_sweeps_across_the_sector_and_back():
    patrol, drone, inbox, clock = make()
    patrol.apply(Order(2, Mode.PATROL, sector=(-15.0, 15.0), may_start=False))
    seen = set()
    for _ in range(40):
        run(patrol, drone, clock, 0.1)
        seen.add(round(patrol._phi))
    assert min(seen) <= -14 and max(seen) >= 14
    assert drone.gimbal_aim is not None


def test_a_confirmed_detection_is_reported_with_its_world_position():
    patrol, drone, inbox, clock = make()
    patrol.apply(Order(2, Mode.PATROL, sector=(-15.0, 15.0), may_start=False))
    drone.position = (60.0, 0.0, -20.0)
    run(patrol, drone, clock, 1.0, inbox, (20.0, 5.0, 0.0))
    sightings = patrol.take_sightings()
    assert len(sightings) >= 10
    assert sightings[0].position == pytest.approx((80.0, 5.0, -20.0))
    assert not sightings[0].confirmed and sightings[-1].confirmed
    assert patrol.mode is Mode.PATROL  # not allowed to start by itself
    assert patrol.take_sightings() == []


def test_a_sighting_in_patrol_sends_sighting_and_does_not_start_an_engagement():
    patrol, drone, inbox, clock = make()
    patrol.apply(Order(2, Mode.PATROL, sector=(-15.0, 15.0), may_start=True))
    run(patrol, drone, clock, 0.3, inbox, (20.0, 5.0, 0.0))
    assert patrol.mode is Mode.PATROL
    assert len(patrol.take_sightings()) == 3
    assert drone.mode != 'velocity'


def test_a_detection_in_return_gives_a_sighting_unless_friendly():
    patrol, drone, inbox, clock = make()
    drone.position = (120.0, 0.0, -20.0)
    patrol.apply(Order(2, Mode.ENGAGE, 'T1'))
    patrol.apply(Order(2, Mode.RETURN))
    assert patrol.mode is Mode.RETURN
    # A detection at another defender's position is ignored.
    patrol.note_friend(3, (140.0, 5.0, -20.0), now=clock[0])
    run(patrol, drone, clock, 0.2, inbox, (20.0, 5.0, 0.0))
    assert patrol.take_sightings() == []
    # A detection of a hostile (away from neighbours) in RETURN is reported.
    run(patrol, drone, clock, 1.0, inbox, (30.0, 0.0, 0.0))
    sightings = patrol.take_sightings()
    assert len(sightings) == 10
    assert sightings[-1].confirmed
    assert patrol.mode is Mode.RETURN


def test_hold_sweeps_but_neither_reports_nor_attacks():
    patrol, drone, inbox, clock = make()
    patrol.apply(Order(2, Mode.PATROL, sector=(-15.0, 15.0), may_start=True))
    patrol.hold = True
    phi = patrol._phi
    run(patrol, drone, clock, 2.0, inbox, (20.0, 5.0, 0.0))
    assert patrol.mode is Mode.PATROL and patrol.take_sightings() == []
    assert patrol._phi != phi  # still sweeping
    patrol.hold = False  # the run starts: what it sees now counts, from the first image
    run(patrol, drone, clock, 0.3, inbox, (20.0, 5.0, 0.0))
    assert patrol.mode is Mode.PATROL
    assert not patrol.take_sightings()[0].confirmed


def test_an_engage_order_starts_the_attack_and_repeats_do_nothing():
    patrol, drone, inbox, clock = make()
    order = Order(2, Mode.ENGAGE, 'T1')
    patrol.apply(order)
    attack = patrol.attack
    patrol.apply(order)
    assert patrol.mode is Mode.ENGAGE and patrol.attack is attack


def test_contact_is_reported_once():
    patrol, drone, inbox, clock = make()
    patrol.apply(Order(2, Mode.ENGAGE, 'T1'))
    run(patrol, drone, clock, 1.0, inbox, (2.0, 0.0, 0.0))
    assert [e.kind for e in patrol.take_events()] == ['contact']


def test_a_target_never_seen_again_is_reported_lost():
    patrol, drone, inbox, clock = make()
    patrol.apply(Order(2, Mode.ENGAGE, 'T1'))
    run(patrol, drone, clock, 4.0)
    assert [e.kind for e in patrol.take_events()] == ['target_lost']


def test_return_flies_back_to_the_slot_and_reports_it():
    patrol, drone, inbox, clock = make()
    drone.position = (90.0, 10.0, -20.0)
    patrol.apply(Order(2, Mode.ENGAGE, 'T1'))
    patrol.apply(Order(2, Mode.RETURN))
    assert patrol.mode is Mode.RETURN
    assert drone.command == pytest.approx(patrol.slot_point)
    run(patrol, drone, clock, 20.0)
    assert patrol.mode is Mode.PATROL
    assert [e.kind for e in patrol.take_events()] == ['returned']


def test_status_gives_the_distance_from_the_base():
    patrol, drone, *_ = make()
    drone.position = (30.0, 40.0, -20.0)
    status = patrol.status()
    assert status.distance_m == pytest.approx(50.0) and status.mode is Mode.PATROL


def test_orders_for_other_drones_are_ignored():
    patrol, *_ = make()
    patrol.apply(Order(3, Mode.ENGAGE, 'T1'))
    assert patrol.mode is Mode.PATROL


def test_a_detection_from_before_the_patrol_started_starts_nothing():
    # The detector runs during take-off; what it saw then is still in the inbox.
    clock = [5.0]
    drone = SimDrone(2, (0.0, 5.0, 0.0))
    inbox = DetectionInbox()
    inbox.put_position((3.0, 0.0, 1.0), 4.9, 4.9)
    patrol = PatrolAction(drone, inbox, AttackConfig(), CONFIG, 1, lambda: clock[0])
    patrol.start()
    patrol.apply(Order(2, Mode.PATROL, sector=(-15.0, 15.0), may_start=True))
    run(patrol, drone, clock, 1.0)
    assert patrol.mode is Mode.PATROL and patrol.take_sightings() == []


def test_an_old_detection_is_not_a_sighting():
    patrol, drone, inbox, clock = make()
    patrol.apply(Order(2, Mode.PATROL, sector=(-15.0, 15.0), may_start=True))
    run(patrol, drone, clock, 3.0)
    inbox.put_position((20.0, 5.0, 0.0), 0.5, 0.5)  # arrives late: 2.5 s old
    run(patrol, drone, clock, 0.3)
    assert patrol.mode is Mode.PATROL and patrol.take_sightings() == []


def test_a_detection_where_another_defender_is_is_friendly():
    patrol, drone, inbox, clock = make()
    drone.position = (60.0, 0.0, -20.0)
    patrol.note_friend(3, (52.0, 31.0, -20.0), now=1.0)
    patrol.note_friend(2, (60.0, 0.0, -20.0), now=1.0)  # itself: ignored
    assert patrol.is_friendly((-6.0, 29.0, 1.0), now=2.0)  # 3 m from drone 3
    assert not patrol.is_friendly((20.0, 5.0, -10.0), now=2.0)  # the hostile, out ahead
    assert not patrol.is_friendly((-6.0, 29.0, 1.0), now=10.0)  # drone 3's position is stale
    assert patrol.status().position == pytest.approx((60.0, 0.0, -20.0))


def test_on_an_arc_every_drone_and_its_attack_search_face_the_threat():
    patrol, drone, *_ = make(slot=0)
    assert drone.yaw == 0.0
    assert patrol.attack_config.search_heading_deg == 0.0


RING = dict(drone_ids=tuple(range(1, 13)), arc_deg=360.0, arc_radius=150.0)


def test_on_the_full_circle_each_drone_faces_straight_out_from_the_base():
    _, drone, *_ = make(slot=0, **RING)  # -165 deg: south, a little west
    assert drone.yaw == pytest.approx(math.radians(-165.0))
    east, drone, _, clock = make(slot=9, **RING)  # +105 deg
    assert drone.yaw == pytest.approx(math.radians(105.0))
    # Looking out across its own sector, the gimbal turns only a little from the nose.
    east.apply(Order(2, Mode.PATROL, sector=(90.0, 120.0), may_start=False))
    run(east, drone, clock, 2.0)
    _, yaw = drone.gimbal_aim
    assert abs(yaw) < 30.0


def test_on_the_full_circle_the_attack_searches_outward():
    made = []
    clock = [0.0]
    drone = SimDrone(2, (0.0, 5.0, 0.0))
    inbox = DetectionInbox()

    def make_attack(guard, attack):
        made.append(attack)
        return AttackAction(drone, inbox, attack, lambda: clock[0], guard=guard)
    patrol = PatrolAction(drone, inbox, AttackConfig(), SurveillanceConfig(**RING), 6,
                          lambda: clock[0], make_attack=make_attack)
    patrol.start()
    patrol.apply(Order(2, Mode.ENGAGE, 'A'))
    assert made[0].search_heading_deg == pytest.approx(15.0)  # slot 6 sits at +15 deg


def test_with_face_outward_an_arc_drone_faces_along_its_slot_too():
    half = dict(drone_ids=tuple(range(1, 7)), arc_deg=180.0, arc_radius=150.0, face_outward=True)
    patrol, drone, *_ = make(slot=0, **half)  # -75 deg
    assert drone.yaw == pytest.approx(math.radians(-75.0))
    assert patrol.attack_config.search_heading_deg == pytest.approx(-75.0)


def test_patrol_forwards_non_friendly_tracks_and_fills_origin():
    from swarm_backend.swarm.messages import TrackObservation, TracksMsg

    clock = [1.0]
    drone = SimDrone(2, (60.0, 0.0, -40.0))
    patrol = PatrolAction(drone, DetectionInbox(), AttackConfig(), CONFIG, 1, lambda: clock[0],
                          report_tracks=True)
    patrol.start()
    patrol.note_friend(3, (60.0, 30.0, -40.0), now=1.0)
    msg = TracksMsg(2, 1.0, (
        TrackObservation(1, (0.0, 1.0, 0.0), 30.0, 9.0, True),  # on friend 3
        TrackObservation(2, (1.0, 0.0, 0.0), 100.0, 30.0, True),  # hostile
    ), origin=None)
    patrol.observe_tracks(msg, 1.0)
    forwarded = patrol.take_tracks()
    assert len(forwarded) == 1
    assert forwarded[0].origin == pytest.approx((60.0, 0.0, -40.0))
    assert [t.track_id for t in forwarded[0].tracks] == [2]
    assert patrol.take_sightings() == []  # no duplicate SightingMsg when report_tracks=True
    patrol.hold = True
    patrol.observe_tracks(msg, 1.1)
    assert patrol.take_tracks() == []


def test_engage_with_target_position_searches_toward_predicted_position():
    patrol, drone, inbox, clock = make()
    drone.position = (60.0, 0.0, -40.0)
    patrol.apply(Order(
        2, Mode.ENGAGE, 'T1',
        target_position=(120.0, 60.0, -40.0),
        target_velocity=(-4.0, 0.0, 0.0),
        stamp=0.0,
    ))
    run(patrol, drone, clock, 0.2)
    assert drone.mode == 'velocity'
    vx, vy, _ = drone.command
    assert vx > 0 and vy > 0  # flying toward (120, 60, -40) from (60, 0, -40)
    assert drone.gimbal_aim is not None


def test_observe_tracks_filters_distant_friendly_even_with_large_range_error():
    from swarm_backend.swarm.messages import TrackObservation, TracksMsg

    clock = [1.0]
    drone = SimDrone(1, (0.0, 0.0, -40.0))
    patrol = PatrolAction(drone, DetectionInbox(), AttackConfig(), CONFIG, 0, lambda: clock[0],
                          report_tracks=True)
    patrol.start()
    # Friendly drone 2 is 100 m north; box-size range reports 140 m (40 m error > FRIENDLY_GATE_M),
    # which would have slipped past Euclidean matching without the LOS friendly_for check.
    patrol.note_friend(2, (0.0, 100.0, -40.0), now=1.0)
    msg = TracksMsg(1, 1.0, (
        TrackObservation(1, (0.0, 1.0, 0.0), 140.0, 12.0, True),
        TrackObservation(2, (1.0, 0.0, 0.0), 140.0, 12.0, True),
    ), origin=None)
    patrol.observe_tracks(msg, 1.0)
    forwarded = patrol.take_tracks()
    assert len(forwarded) == 1
    assert [t.track_id for t in forwarded[0].tracks] == [2]

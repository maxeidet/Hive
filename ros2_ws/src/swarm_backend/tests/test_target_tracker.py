"""Tests for the base-station multi-target line-of-sight tracker (swarm/target_tracker.py)."""
import math

import pytest

from swarm_backend.config import SurveillanceConfig
from swarm_backend.swarm.base_station import Mode
from swarm_backend.swarm.dispatcher import Dispatcher
from swarm_backend.swarm.messages import TrackObservation, TracksMsg
from swarm_backend.swarm.target_tracker import TargetTracker


def _obs(track_id: int, origin, target, range_scale: float = 1.0, range_std_frac: float = 0.3):
    delta = tuple(target[i] - origin[i] for i in range(3))
    true_range = math.hypot(*delta)
    direction = tuple(c / true_range for c in delta)
    est_range = true_range * range_scale
    return TrackObservation(track_id, direction, est_range, max(2.0, range_std_frac * est_range))


def test_two_defenders_seeing_one_hostile_with_30pct_range_errors_make_one_track():
    tracker = TargetTracker(expiry_s=5.0)
    d1_pos = (60.0, -106.0, -40.0)
    d2_pos = (60.0, 106.0, -40.0)
    hostile = (250.0, 0.0, -40.0)

    t1 = tracker.update(TracksMsg(1, 1.0, (_obs(5, d1_pos, hostile, range_scale=0.7),), d1_pos))
    t2 = tracker.update(TracksMsg(2, 1.05, (_obs(8, d2_pos, hostile, range_scale=1.3),), d2_pos))

    assert len(tracker.tracks) == 1
    assert t1[0].target_id == t2[0].target_id
    track = t2[0]
    assert set(track.seen_by) == {1, 2}
    assert track.drone_track_ids == {1: 5, 2: 8}


def test_two_hostiles_20m_apart_seen_by_one_defender_make_two_tracks():
    tracker = TargetTracker(expiry_s=5.0)
    d_pos = (50.0, 0.0, -40.0)
    h1 = (200.0, -10.0, -40.0)
    h2 = (200.0, 10.0, -40.0)

    # Both in the same image
    res = tracker.update(TracksMsg(1, 1.0, (
        _obs(1, d_pos, h1),
        _obs(2, d_pos, h2),
    ), d_pos))
    assert len(res) == 2 and len(tracker.tracks) == 2
    ids_first = {t.target_id for t in res}

    # Seen again on subsequent frames (even separately) they stay two distinct tracks
    res_a = tracker.update(TracksMsg(1, 1.2, (_obs(1, d_pos, h1),), d_pos))
    res_b = tracker.update(TracksMsg(1, 1.4, (_obs(2, d_pos, h2),), d_pos))
    assert {res_a[0].target_id, res_b[0].target_id} == ids_first


def test_velocity_converges_within_a_few_seconds():
    tracker = TargetTracker(expiry_s=5.0)
    d1_pos = (106.0, -106.0, -40.0)
    d2_pos = (106.0, 106.0, -40.0)
    p0 = (300.0, 0.0, -40.0)
    true_v = (-4.0, 1.0, 0.0)

    for k in range(25):  # 5 seconds at 5 Hz
        t = k * 0.2
        p = tuple(p0[i] + true_v[i] * t for i in range(3))
        tracker.update(TracksMsg(1, t, (_obs(1, d1_pos, p, range_scale=0.85),), d1_pos))
        tracker.update(TracksMsg(2, t + 0.05, (_obs(3, d2_pos, p, range_scale=1.15),), d2_pos))

    assert len(tracker.tracks) == 1
    track = next(iter(tracker.tracks.values()))
    assert math.dist(track.position, tuple(p0[i] + true_v[i] * 4.85 for i in range(3))) < 3.0
    assert math.dist(track.velocity, true_v) < 0.8


def test_crossing_lines_of_sight_give_a_better_position_than_either_report():
    tracker = TargetTracker(expiry_s=5.0)
    d1_pos = (60.0, -106.0, -40.0)
    d2_pos = (60.0, 106.0, -40.0)
    hostile = (250.0, 0.0, -40.0)

    obs1 = _obs(1, d1_pos, hostile, range_scale=0.7)
    obs2 = _obs(2, d2_pos, hostile, range_scale=1.35)
    raw1 = tuple(d1_pos[i] + obs1.range_m * obs1.direction[i] for i in range(3))
    raw2 = tuple(d2_pos[i] + obs2.range_m * obs2.direction[i] for i in range(3))

    tracker.update(TracksMsg(1, 1.0, (obs1,), d1_pos))
    tracker.update(TracksMsg(2, 1.1, (obs2,), d2_pos))

    track = next(iter(tracker.tracks.values()))
    err_crossed = math.dist(track.position, hostile)
    assert err_crossed < 1.0
    assert err_crossed < math.dist(raw1, hostile)
    assert err_crossed < math.dist(raw2, hostile)


def test_track_expires_and_time_to_base_computes_inbound_eta():
    tracker = TargetTracker(expiry_s=5.0, base_position=(0.0, 0.0))
    d1_pos = (106.0, -106.0, -40.0)
    d2_pos = (106.0, 106.0, -40.0)
    p0 = (200.0, 0.0, -40.0)
    v = (-4.0, 0.0, 0.0)

    for k in range(10):
        t = k * 0.2
        p = tuple(p0[i] + v[i] * t for i in range(3))
        tracker.update(TracksMsg(1, t, (_obs(1, d1_pos, p),), d1_pos))
        tracker.update(TracksMsg(2, t + 0.05, (_obs(2, d2_pos, p),), d2_pos))

    track = next(iter(tracker.tracks.values()))
    eta = track.time_to_base((0.0, 0.0), 1.85)
    # At t=1.85, x ~ 192.6 m moving at -4 m/s -> ~48.15 s
    assert eta == pytest.approx(192.6 / 4.0, rel=0.1)

    assert tracker.prune(6.8) == []
    assert tracker.prune(6.9) == [track.target_id]
    assert tracker.tracks == {}


def test_dispatcher_on_tracks_assigns_one_defender_when_two_see_the_same_target():
    cfg = SurveillanceConfig(drone_ids=(1, 2, 3), reserve=0)
    d = Dispatcher(cfg)
    d.start(0.0)
    d1_pos = (60.0, -45.0, -40.0)
    d2_pos = (60.0, 45.0, -40.0)
    hostile = (220.0, 0.0, -40.0)

    orders1 = d.on_tracks(TracksMsg(1, 1.0, (_obs(4, d1_pos, hostile, range_scale=0.7),), d1_pos), 1.0)
    orders2 = d.on_tracks(TracksMsg(2, 1.05, (_obs(7, d2_pos, hostile, range_scale=1.3),), d2_pos), 1.05)

    assert len(d.tracker.tracks) == 1
    assert [o for o in orders1 if o.mode is Mode.ENGAGE][0].drone_id == 1
    assert [o for o in orders2 if o.mode is Mode.ENGAGE] == []
    assert d.station.drones[2].mode is Mode.PATROL


def test_short_range_hostile_with_range_error_and_motion_stays_one_track():
    tracker = TargetTracker(expiry_s=5.0)
    d1 = (144.9, -38.8, -40.0)
    d2 = (106.0, -106.0, -40.0)
    hostile = (195.0, -60.0, -40.0)

    # First sighting at ~55 m with -40% range error, second from another defender at ~80 m (+40%)
    tracker.update(TracksMsg(1, 1.0, (_obs(1, d1, hostile, range_scale=0.60),), d1))
    tracker.update(TracksMsg(2, 1.05, (_obs(2, d2, hostile, range_scale=1.40),), d2))
    assert len(tracker.tracks) == 1

    # Flying close past the hostile (15 m -> 6 m) keeps the same track
    for k in range(1, 6):
        t = 1.05 + 0.2 * k
        d1_close = (hostile[0] - 15.0 + 2.5 * k, hostile[1] - 4.0, -40.0)
        tracker.update(TracksMsg(1, t, (_obs(1, d1_close, hostile),), d1_close))
    assert len(tracker.tracks) == 1


def test_dispatcher_keeps_actively_engaged_tracks_past_expiry_until_unengaged():
    cfg = SurveillanceConfig(drone_ids=(1, 2), reserve=0, track_expiry_s=5.0)
    d = Dispatcher(cfg)
    d.start(0.0)
    d1_pos = (60.0, -40.0, -40.0)
    d.on_tracks(TracksMsg(1, 1.0, (_obs(1, d1_pos, (160.0, -40.0, -40.0)),), d1_pos), 1.0)
    tid = next(iter(d.tracker.tracks))
    assert d.station.targets[tid].owners == [1]

    # Defender keeps reporting status while the track goes unseen for 7 s (> track_expiry_s=5 s).
    # tick must NOT drop an engaged track while a defender is flying to intercept it.
    d.station.on_status(1, 100.0, 4.0)
    d.last_heard[1] = 4.0
    d.last_heard[1] = 7.5
    orders = d.tick(8.0)
    assert tid in d.tracker.tracks
    assert tid in d.station.targets
    assert all(o.mode is not Mode.RETURN for o in orders)

    # Once the defender loses the target, station releases it and the next tick expires the stale track.
    d.station.on_target_lost(1, 8.1)
    assert tid not in d.station.targets
    assert tid in d.tracker.tracks
    d.tick(8.2)
    assert tid not in d.tracker.tracks

import math

import pytest

from swarm_backend.detect.detectors import Detection
from swarm_backend.detect.live import TargetLock, best_target, offset_topic
from swarm_backend.detect.tracking import Track


def track(id_, score, confirmed=True, seen=True):
    detection = Detection(100, 100, 6, 6, score) if seen else None
    return Track(id_, (103, 103), detection, confirmed=confirmed)


def test_publishes_the_confirmed_track_with_the_highest_score():
    tracks = [track(1, 80), track(2, 120), track(3, 200, confirmed=False)]
    assert best_target(tracks).id == 2


def test_nothing_without_a_confirmed_track_seen_in_this_image():
    assert best_target([track(1, 80, confirmed=False), track(2, 90, seen=False)]) is None
    assert best_target([]) is None


# --- --lock (TargetLock) ------------------------------------------------------------

def bearing(deg):
    """A world direction `deg` degrees east of north, level."""
    return (math.cos(math.radians(deg)), math.sin(math.radians(deg)), 0.0)


def lock_tracks(*specs):
    """Tracks from (id, score, bearing deg, seen), and their directions."""
    tracks, where = [], {}
    for id_, score, deg, seen in specs:
        tracks.append(track(id_, score, seen=seen))
        where[id_] = bearing(deg)
    return tracks, lambda t, predicted: where[t.id]


def test_lock_takes_the_best_target_first():
    tracks, direction = lock_tracks((1, 80, -20, True), (2, 120, 20, True))
    lock = TargetLock()
    assert lock.update(tracks, 0.0, direction).id == 2
    assert lock.locked_id == 2 and 'T2 locked' in lock.event


def test_lock_stays_on_its_drone_when_another_scores_higher():
    lock = TargetLock()
    lock.update(*_with(lock_tracks((1, 80, -20, True)), 0.0))
    tracks, direction = lock_tracks((1, 80, -20, True), (2, 300, 20, True))
    assert lock.update(tracks, 0.1, direction).id == 1
    assert lock.event is None


def test_lock_hands_over_to_a_new_id_on_the_same_drone():
    lock = TargetLock()
    lock.update(*_with(lock_tracks((1, 80, -20, True)), 0.0))
    # T1 lost (ByteTrack predicts it on at -19 deg), the same drone comes back as T5 at
    # -18 deg, the other drone T2 scores higher 40 deg away.
    tracks, direction = lock_tracks((1, 80, -19, False), (5, 70, -18, True), (2, 300, 20, True))
    assert lock.update(tracks, 0.3, direction).id == 5
    assert lock.locked_id == 5 and 'handover' in lock.event


def test_lock_is_silent_through_a_short_gap_then_moves_on():
    lock = TargetLock(timeout=1.0)
    lock.update(*_with(lock_tracks((1, 80, -20, True)), 0.0))
    tracks, direction = lock_tracks((1, 80, -20, False), (2, 300, 20, True))
    assert lock.update(tracks, 0.5, direction) is None  # T2 is far from where T1 should be
    assert lock.locked_id == 1
    assert lock.update(tracks, 1.2, direction).id == 2  # 1.2 s unseen: released
    assert 'T1 released' in lock.event and 'T2 locked' in lock.event


def test_lock_released_when_the_tracker_drops_it_and_nothing_is_there():
    lock = TargetLock(timeout=1.0)
    lock.update(*_with(lock_tracks((1, 80, -20, True)), 0.0))
    assert lock.update([], 0.5, lambda t, p: None) is None and lock.locked_id == 1
    assert lock.update([], 2.0, lambda t, p: None) is None and lock.locked_id is None


def test_lock_gate_widens_while_unseen_but_never_reaches_the_other_drone():
    lock = TargetLock()
    assert lock.gate(0.0) == 4.0
    assert lock.gate(0.5) == 6.5
    assert lock.gate(10.0) == 10.0  # capped: scenario 2's hostiles are ~40 deg apart


def test_lock_without_directions_still_holds_and_times_out():
    lock = TargetLock(timeout=1.0)
    lock.update([track(1, 80)], 0.0, lambda t, p: None)
    assert lock.update([track(1, 80, seen=False), track(2, 300)], 0.5,
                       lambda t, p: None) is None
    assert lock.update([track(2, 300)], 1.5, lambda t, p: None).id == 2


def test_assigned_lock_picks_target_in_order_even_when_other_scores_higher():
    lock = TargetLock(assign_gate_deg=15.0)
    # Defender at origin; target T1 is at +20 deg (score 80), T2 is at -20 deg (score 300).
    lock.set_assignment(
        target_id='T1',
        position=(100.0 * math.cos(math.radians(20)), 100.0 * math.sin(math.radians(20)), 0.0),
        velocity=(0.0, 0.0, 0.0),
        stamp=0.0,
    )
    tracks, direction = lock_tracks((1, 80, 20, True), (2, 300, -20, True))
    picked = lock.update(tracks, 0.1, direction, own_position=(0.0, 0.0, 0.0))
    assert picked is not None and picked.id == 1
    assert lock.update(tracks, 0.2, direction, own_position=(0.0, 0.0, 0.0)).id == 1


def test_assigned_lock_for_drone_not_in_view_does_not_lock_onto_another():
    lock = TargetLock(assign_gate_deg=15.0)
    # Assigned target is at +30 deg (not in view); unrelated target at -20 deg scores 300.
    lock.set_assignment(
        target_id='T1',
        position=(100.0 * math.cos(math.radians(30)), 100.0 * math.sin(math.radians(30)), 0.0),
        velocity=(0.0, 0.0, 0.0),
        stamp=0.0,
    )
    tracks, direction = lock_tracks((2, 300, -20, True))
    assert lock.update(tracks, 0.1, direction, own_position=(0.0, 0.0, 0.0)) is None
    assert lock.locked_id is None


def test_assigned_lock_uses_track_id_and_resets_when_target_changes():
    lock = TargetLock(assign_gate_deg=15.0)
    lock.set_assignment(target_id='T1', track_id=1)
    tracks, direction = lock_tracks((1, 50, 20, True), (2, 300, -20, True))
    assert lock.update(tracks, 0.1, direction, own_position=(0.0, 0.0, 0.0)).id == 1
    # Reassigned to a different target_id T2 at -20 deg: releases T1's track and locks onto T2.
    lock.set_assignment(
        target_id='T2',
        position=(100.0 * math.cos(math.radians(-20)), 100.0 * math.sin(math.radians(-20)), 0.0),
        stamp=0.2,
    )
    assert lock.update(tracks, 0.2, direction, own_position=(0.0, 0.0, 0.0)).id == 2


def _with(tracks_and_direction, stamp):
    tracks, direction = tracks_and_direction
    return tracks, stamp, direction


def test_topic_names_follow_the_drones_namespace():
    assert offset_topic(2, 'target_offset') == '/px4_2/detection/target_offset'
    assert offset_topic(0, 'target_offset') == '/detection/target_offset'  # drone 0: no prefix


def test_a_gimbal_turn_keeps_the_track_when_matching_by_world_direction():
    import math

    from swarm_backend.detect.camera import BOX_SIZE_M, CameraModel
    from swarm_backend.detect.live import directions, world_confirmer
    from swarm_backend.detect.orientation import camera_axes

    camera = CameraModel()
    target = (math.cos(0.2), 0.0, -math.sin(0.2))  # a still target, north and a bit up
    confirmer = world_confirmer(k=3, gate_deg=10)
    pixel_jumps = []
    for i, yaw_deg in enumerate((0, 6, 12)):  # the gimbal turns 6 degrees between images
        h = math.radians(yaw_deg) / 2
        axes = camera_axes((math.cos(h), 0.0, 0.0, math.sin(h)), earth_frame=True)
        forward, right, down = axes
        depth = sum(a * b for a, b in zip(target, forward))
        u = camera.cx + camera.f * sum(a * b for a, b in zip(target, right)) / depth
        v = camera.cy + camera.f * sum(a * b for a, b in zip(target, down)) / depth
        box = Detection(round(u) - 3, round(v) - 3, 6, 6, 100.0)
        pixel_jumps.append(u)
        tracks = confirmer.update(directions([box], camera, axes), [box])
    assert pixel_jumps[0] - pixel_jumps[1] > 20  # in pixels it jumped past the 20 px gate
    assert len(tracks) == 1 and tracks[0].confirmed  # in the world it stayed one track


# --- ByteTrack in the live detector ----------------------------------------------------

def _args(argv):
    import argparse

    from swarm_backend.detect import detectors
    from swarm_backend.detect.live import add_tracker_options

    parser = argparse.ArgumentParser()
    parser.add_argument('--detector', default='baseline')
    parser.add_argument('--k', type=int, default=3)
    detectors.add_options(parser)
    add_tracker_options(parser)
    return parser.parse_args(argv)


def test_confirmer_is_still_the_default():
    from swarm_backend.detect.live import make_tracker

    assert make_tracker(_args([]), []) is None


def test_bytetrack_with_the_baseline_lowers_its_contrast_to_low():
    from swarm_backend.detect.live import TRACK_SCORES, make_tracker

    argv = ['--tracker', 'bytetrack']
    args = _args(argv)
    tracker = make_tracker(args, argv)
    high, low, new = TRACK_SCORES['baseline']
    s = tracker.settings
    assert (s.high, s.low, s.new, s.k) == (high, low, new, 3)
    assert args.contrast == low  # the detector now reports the weak candidates too
    argv = ['--tracker', 'bytetrack', '--contrast', '45', '--high', '70']
    args = _args(argv)
    tracker = make_tracker(args, argv)
    assert args.contrast == 45 and tracker.settings.high == 70  # given: kept


def test_bytetrack_with_yolo_lowers_its_confidence_to_low():
    from swarm_backend.detect.live import TRACK_SCORES, make_tracker

    argv = ['--detector', 'yolo', '--tracker', 'bytetrack']
    args = _args(argv)
    tracker = make_tracker(args, argv)
    assert args.conf == TRACK_SCORES['yolo'][1] == tracker.settings.low  # 0.1, not 0.25
    argv = ['--detector', 'yolo', '--tracker', 'bytetrack', '--conf', '0.3']
    args = _args(argv)
    make_tracker(args, argv)
    assert args.conf == 0.3  # given: kept
    argv = ['--detector', 'yolo']
    args = _args(argv)
    assert make_tracker(args, argv) is None and args.conf == 0.25  # the Confirmer: unchanged


def test_live_bytetrack_follows_a_target_while_the_gimbal_turns():
    from swarm_backend.detect.bytetrack import ByteTracker, Settings
    from swarm_backend.detect.camera import BOX_SIZE_M, CameraModel
    from swarm_backend.detect.fake_detections import camera_axes
    from swarm_backend.detect.kalman import rotation_homography, warp
    from swarm_backend.detect.live import LiveDetector

    live = LiveDetector.__new__(LiveDetector)  # without ROS: only the tracking part
    live.tracker, live._last_axes = ByteTracker(Settings(high=60, low=30, new=60)), None
    camera = CameraModel()
    still = camera_axes(0.0, 10.0)
    for i, yaw in enumerate([0, 3, 6, 9, 12, 15]):  # 3 degrees (~22 px) per image
        axes = camera_axes(yaw, 10.0)
        u, v = warp(rotation_homography(camera, still, axes), 700.0, 300.0)
        tracks, matching = live._byte_track([Detection(round(u) - 3, round(v) - 3, 6, 6, 80.0)],
                                            camera, axes)
        assert matching == ('pixels' if i == 0 else 'pixels+gimbal')
    assert [t.id for t in tracks if t.confirmed] == [1]


def test_annotate_draws_bytetrack_tracks_with_lost_ones():
    import numpy as np

    from swarm_backend.detect.bytetrack import ByteTracker, Settings, State
    from swarm_backend.detect.live import Result, annotate

    tracker = ByteTracker(Settings(k=2, high=60, low=30, new=60))
    for i in range(3):
        tracker.update([Detection(100 + 5 * i, 100, 6, 6, 80.0)])
    tracker.update([])
    assert tracker.tracks[0].state == State.LOST
    img = np.full((240, 320, 3), 200, np.uint8)
    out = annotate(img, Result(0.0, 320, 240, [], list(tracker.tracks), None, 1.0))
    assert out.shape == img.shape and (out != img).any()  # the lost box was drawn


def test_birds_are_kept_out_of_tracking_and_drawn_green():
    import numpy as np

    from swarm_backend.detect.live import BIRD, Result, annotate, result_record, split_birds

    drone = Detection(50, 50, 8, 8, 0.7)
    bird = Detection(200, 100, 10, 6, 0.6, 'bird')
    boxes, birds = split_birds([drone, bird])
    assert boxes == [drone] and birds == [bird]
    img = np.full((240, 320, 3), 200, np.uint8)
    out = annotate(img, Result(0.0, 320, 240, boxes, [], None, 1.0, birds=birds))
    assert (out[bird.y - 6, bird.x:bird.x + 10] == BIRD).all()  # the green frame above it
    rec = result_record(Result(0.0, 320, 240, boxes, [], None, 1.0, birds=birds))
    assert len(rec['raw']) == 1 and len(rec['birds']) == 1  # the replay sees drones only


def test_a_track_on_a_friendly_drone_is_marked_and_kept_from_the_lock():
    """The hivemind says drone 0 is parked on the base, below the defender (drone 1): the
    box that points at it is friendly after CONFIRM_FRAMES images, and stays friendly while
    unseen; the other one is not."""
    import numpy as np

    from swarm_backend.detect.camera import BOX_SIZE_M, CameraModel
    from swarm_backend.detect.live import FRIEND, LiveDetector, Result, annotate
    from swarm_backend.detect.tracking import Track
    from swarm_backend.swarm.friendlies import (CONFIRM_FRAMES, Friendly, FriendlyBook,
                                               FriendlyMarks)

    camera = CameraModel()
    # Camera 30 m up, looking north and 45 deg down: drone 0 at 30 m north on the ground
    # is straight ahead, in the middle of the image.
    s = math.sqrt(0.5)
    axes = ((s, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, s))  # forward, right, down
    me, parked = (0.0, 0.0, -30.0), (30.0, 0.0, 0.0)
    live = LiveDetector.__new__(LiveDetector)
    live.drone_id, live.detector_name, live.friendly = 1, 'yolo', {}
    live.friend_marks, live.px4 = FriendlyMarks(), None
    live.friend_book = FriendlyBook()
    live.friend_book.update(5.0, [Friendly(0, parked, (0.0, 0.0, 0.0)),
                                  Friendly(1, me, (0.0, 0.0, 0.0))])
    width = round(camera.f * BOX_SIZE_M / math.dist(me, parked))  # a drone's box at that distance
    on_friend = Track(1, (camera.cx, camera.height / 2))
    on_friend.detection = Detection(round(camera.cx - width / 2),
                                    round(camera.height / 2 - width / 2), width, width, 0.9)
    elsewhere = Track(2, (200.0, 100.0))
    elsewhere.detection = Detection(196, 96, 8, 8, 0.5)
    for i in range(CONFIRM_FRAMES):
        assert live.friendly == {}  # not yet: one image could be wrong
        live._mark_friendlies([on_friend, elsewhere], camera, axes, 5.05 + 0.01 * i)
    assert live.friendly == {1: 0}
    on_friend.detection = None  # unseen for a while: still friendly
    live._mark_friendlies([on_friend, elsewhere], camera, axes, 5.2)
    assert live.friendly == {1: 0}
    live._mark_friendlies([elsewhere], camera, axes, 5.3)  # its track is gone
    assert live.friendly == {}

    img = np.full((camera.height, camera.width, 3), 200, np.uint8)
    on_friend.detection = Detection(600, 300, 10, 10, 0.9)
    out = annotate(img, Result(0.0, camera.width, camera.height, [], [on_friend], None, 1.0,
                               friendly={1: 0}))
    assert (out[300 - 6, 600:610] == FRIEND).all()  # drawn blue, not red


def test_a_neighbour_on_the_arc_is_measured_as_a_friendly_and_held_back_until_marked():
    """Drone 2 hovers 77 m east, level with the camera: its box is the size of one of our
    drones there (FRIENDLY_BOX_SIZE_M), which with the hostile's size (BOX_SIZE_M) reads
    about 40% too near; measured as a friendly it fits. In the images before the mark it is
    a suspect: in no target's way, and never a target itself."""
    from swarm_backend.detect.camera import BOX_SIZE_M, FRIENDLY_BOX_SIZE_M, CameraModel
    from swarm_backend.detect.live import LiveDetector
    from swarm_backend.detect.tracking import Track
    from swarm_backend.swarm.friendlies import (CONFIRM_FRAMES, RANGE_FACTOR, Friendly,
                                               FriendlyBook, FriendlyMarks)

    camera = CameraModel()
    axes = ((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # looking east, level
    me, neighbour = (0.0, 0.0, -40.0), (0.0, 77.0, -40.0)
    live = LiveDetector.__new__(LiveDetector)
    live.drone_id, live.detector_name, live.friendly, live.suspect = 1, 'yolo', {}, {}
    live.friend_marks, live.px4 = FriendlyMarks(), None
    live.friend_book = FriendlyBook()
    live.friend_book.update(5.0, [Friendly(1, me, (0.0, 0.0, 0.0)),
                                  Friendly(2, neighbour, (0.0, 0.0, 0.0))])
    width = camera.f * FRIENDLY_BOX_SIZE_M / 77.0
    track = Track(7, (camera.cx, camera.cy))
    track.detection = Detection(camera.cx - width / 2, camera.cy - width / 2, width, width, 0.9)
    hostile_size = camera.range_from_detection('yolo', width, width)
    assert hostile_size == pytest.approx(77.0 * BOX_SIZE_M / FRIENDLY_BOX_SIZE_M)
    assert hostile_size < 77.0 / RANGE_FACTOR * 1.3  # the old check's margin was nearly gone
    for i in range(CONFIRM_FRAMES - 1):
        live._mark_friendlies([track], camera, axes, 5.05 + 0.01 * i)
        assert live.friendly == {} and live.suspect == {7: 2}  # fits, not marked yet
    live._mark_friendlies([track], camera, axes, 5.1)
    assert live.friendly == {7: 2} and live.suspect == {}


def test_without_the_hivemind_nothing_is_friendly():
    from swarm_backend.detect.camera import BOX_SIZE_M, CameraModel
    from swarm_backend.detect.live import LiveDetector
    from swarm_backend.detect.tracking import Track
    from swarm_backend.swarm.friendlies import FriendlyBook, FriendlyMarks

    live = LiveDetector.__new__(LiveDetector)
    live.drone_id, live.detector_name, live.friendly = 1, 'yolo', {}
    live.friend_marks, live.px4 = FriendlyMarks(), None
    live.friend_book = FriendlyBook()
    live.suspect = {1: 0}  # left from an earlier image
    track = Track(1, (640.0, 360.0))
    track.detection = Detection(636, 356, 8, 8, 0.9)
    live._mark_friendlies([track], CameraModel(), ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
                                                  (0.0, 0.0, 1.0)), 1.0)
    assert live.friendly == {} and live.suspect == {}


def test_the_own_position_is_moved_to_the_image_time_with_px4():
    """The defender flies 15 m/s north; the broadcast has its position 0.1 s before the
    image. Predicting with velocity gets 1.5 m; PX4's odometry says it moved 1.2 m (it
    braked), and that is what counts. Without PX4 the velocity does."""
    from swarm_backend.detect.live import LiveDetector
    from swarm_backend.swarm.friendlies import Friendly, FriendlyBook

    class Px4:
        def moved(self, since, until):
            assert (since, until) == (10.0, 10.1)
            return (1.2, 0.0, 0.0)

    live = LiveDetector.__new__(LiveDetector)
    live.drone_id = 1
    live.friend_book = FriendlyBook()
    live.friend_book.update(10.05, [Friendly(1, (0.0, 0.0, -30.0), (15.0, 0.0, 0.0), 10.0)])
    live.px4 = Px4()
    assert live.own_position(10.1) == pytest.approx((1.2, 0.0, -30.0))
    live.px4 = None
    assert live.own_position(10.1) == pytest.approx((1.5, 0.0, -30.0))
    assert live.own_position(20.0) is None  # too old


def test_a_hostile_that_inherits_a_friendly_track_is_released():
    """ByteTrack hands drone 0's track id to a hostile elsewhere: after RELEASE_FRAMES
    images that fit no friendly it is not friendly any more, and the lock may take it."""
    from swarm_backend.detect.camera import BOX_SIZE_M, CameraModel
    from swarm_backend.detect.live import LiveDetector
    from swarm_backend.detect.tracking import Track
    from swarm_backend.swarm.friendlies import (CONFIRM_FRAMES, RELEASE_FRAMES, Friendly,
                                               FriendlyBook, FriendlyMarks)

    camera = CameraModel()
    s = math.sqrt(0.5)
    axes = ((s, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, s))
    me, parked = (0.0, 0.0, -30.0), (30.0, 0.0, 0.0)
    live = LiveDetector.__new__(LiveDetector)
    live.drone_id, live.detector_name, live.friendly = 1, 'yolo', {}
    live.friend_marks, live.px4 = FriendlyMarks(), None
    live.friend_book = FriendlyBook()
    live.friend_book.update(5.0, [Friendly(0, parked, (0.0, 0.0, 0.0)),
                                  Friendly(1, me, (0.0, 0.0, 0.0))])
    width = round(camera.f * BOX_SIZE_M / math.dist(me, parked))
    track = Track(1, (camera.cx, camera.height / 2))
    track.detection = Detection(round(camera.cx - width / 2),
                                round(camera.height / 2 - width / 2), width, width, 0.9)
    t = 5.0
    for _ in range(CONFIRM_FRAMES):
        t += 0.05
        live._mark_friendlies([track], camera, axes, t)
    assert live.friendly == {1: 0}
    track.detection = Detection(196, 96, 8, 8, 0.9)  # now on a hostile up in the corner
    for _ in range(RELEASE_FRAMES - 1):
        t += 0.05
        live._mark_friendlies([track], camera, axes, t)
        assert live.friendly == {1: 0}
    live._mark_friendlies([track], camera, axes, t + 0.05)
    assert live.friendly == {}


# --- the debug image: drawn only when it is used ------------------------------------

def debug_detector(subscribers, save=None, last_save=0.0):
    """A LiveDetector with just what _debug_and_save needs: a fake debug publisher with
    `subscribers` subscriptions, and annotate counted."""
    from types import SimpleNamespace

    from swarm_backend.detect.live import LiveDetector

    live = LiveDetector.__new__(LiveDetector)
    live.sent = []
    live._debug_pub = SimpleNamespace(get_subscription_count=lambda: subscribers,
                                      publish=live.sent.append)
    live._Image = SimpleNamespace
    live.save, live.save_every, live._last_save = save, 1.0, last_save
    return live


def debug_call(live, monkeypatch, stamp=10.0):
    import numpy as np

    import swarm_backend.detect.live as live_module

    drawn = []
    monkeypatch.setattr(live_module, 'annotate', lambda img, result: drawn.append(1) or img)
    img = np.zeros((4, 6, 3), np.uint8)
    live._debug_and_save(camera_message(), img, None, stamp)
    return drawn


def camera_message():
    from types import SimpleNamespace
    return SimpleNamespace(header='the camera image header')


def test_no_viewer_no_save_draws_and_sends_nothing(monkeypatch):
    live = debug_detector(subscribers=0)
    assert debug_call(live, monkeypatch) == [] and live.sent == []


def test_a_viewer_gets_the_annotated_image(monkeypatch):
    live = debug_detector(subscribers=1)
    assert debug_call(live, monkeypatch) == [1]
    (msg,) = live.sent
    assert (msg.height, msg.width, msg.encoding, msg.step) == (4, 6, 'rgb8', 18)
    assert msg.header == 'the camera image header' and len(msg.data) == 4 * 6 * 3


def test_save_draws_without_a_viewer_and_only_when_due(monkeypatch, tmp_path):
    live = debug_detector(subscribers=0, save=tmp_path, last_save=9.5)
    assert debug_call(live, monkeypatch, stamp=10.0) == []  # not due: 0.5 s < save_every
    assert debug_call(live, monkeypatch, stamp=11.0) == [1]
    assert live.sent == [] and len(list(tmp_path.glob('*_boxes.png'))) == 1


def test_publish_tracks_sends_only_confirmed_non_friendly_tracks_at_tracks_rate():
    from types import SimpleNamespace

    from swarm_backend.detect.camera import CameraModel
    from swarm_backend.detect.live import MIN_RANGE_STD_M, LiveDetector
    from swarm_backend.swarm.friendlies import Friendly, FriendlyBook
    from swarm_backend.swarm.messages import decode_tracks

    camera = CameraModel()
    axes = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))  # looking north, level
    live = LiveDetector.__new__(LiveDetector)
    live.drone_id, live.detector_name = 1, 'yolo'
    live.tracks_rate_hz, live._last_tracks = 5.0, -math.inf
    live.friendly, live.suspect = {2: 0}, {3: 4}
    live.friend_book = FriendlyBook()
    live.friend_book.update(1.0, [Friendly(1, (60.0, 0.0, -40.0), (0.0, 0.0, 0.0))])
    live.px4 = None
    sent = []
    live._String = lambda data: data
    live._tracks_pub = SimpleNamespace(publish=sent.append)

    t_confirmed = Track(1, (640.0, 360.0), Detection(636, 356, 8, 8, 0.9), confirmed=True)
    t_friendly = Track(2, (500.0, 360.0), Detection(496, 356, 8, 8, 0.9), confirmed=True)
    t_suspect = Track(3, (700.0, 360.0), Detection(696, 356, 8, 8, 0.9), confirmed=True)
    t_tentative = Track(4, (400.0, 360.0), Detection(396, 356, 8, 8, 0.5), confirmed=False)
    t_confirmed_2 = Track(5, (800.0, 360.0), Detection(796, 356, 10, 10, 0.8), confirmed=True)

    filtered = [t for t in [t_confirmed, t_friendly, t_suspect, t_tentative, t_confirmed_2]
                if t.id not in live.friendly and t.id not in live.suspect]
    live._publish_tracks(filtered, camera, axes, 1.0)
    assert len(sent) == 1
    decoded = decode_tracks(sent[0])
    assert decoded.drone_id == 1 and decoded.stamp == 1.0
    assert decoded.origin == pytest.approx((60.0, 0.0, -40.0))
    assert [o.track_id for o in decoded.tracks] == [1, 5]
    assert decoded.tracks[0].direction == pytest.approx((1.0, 0.0, 0.0), abs=1e-2)
    assert decoded.tracks[0].range_std_m == pytest.approx(
        max(MIN_RANGE_STD_M, 0.3 * decoded.tracks[0].range_m))

    # Rate-limited: 0.05 s later (< 0.2 s) sends nothing; 0.2 s later sends again.
    live._publish_tracks(filtered, camera, axes, 1.05)
    assert len(sent) == 1
    live._publish_tracks(filtered, camera, axes, 1.2)
    assert len(sent) == 2


def test_patrol_order_does_not_enable_target_lock_without_lock_flag():
    from swarm_backend.detect.live import LiveDetector
    from swarm_backend.swarm.base_station import Mode, Order

    live = LiveDetector.__new__(LiveDetector)
    live.lock = None
    live._apply_order(Order(1, Mode.PATROL, sector=(-15.0, 15.0), may_start=True))
    live._apply_order(Order(1, Mode.RETURN))
    assert live.lock is None

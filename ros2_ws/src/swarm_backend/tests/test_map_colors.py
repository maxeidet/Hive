"""Matching photos, scans and poses in explore/map_colors.py (no ROS, no Gazebo)."""
import math

import numpy as np
import pytest

from swarm_backend.explore.map_colors import CAMERA_POS, Matcher, leaf_sizes

LEVEL = (0.0, 0.0, 0.0, 1.0)
HALF_TURN = (0.0, 0.0, 1.0, 0.0)  # camera_link at rest: its -x is the drone's nose
K = (100.0, 100.0, 50.0, 50.0)


def poses(m, until, turn=0.0, tilt=0.0):
    for i in range(int(round(until / 0.02)) + 1):
        t = i * 0.02
        half = math.pi / 2 + turn * t / 2
        m.add_pose(t, (0, 0, 10), (math.sin(tilt / 2), 0, 0, math.cos(tilt / 2)), {
            'camera_link': ((0.1, 0, 0), (0, 0, math.sin(half), math.cos(half))),
            'lidar_link': ((0.1, 0, 0), LEVEL)})


def photo(rgb=(10, 200, 30)):
    return np.full((100, 100, 3), rgb, np.uint8)


AHEAD = np.array([[20., 0, 0]], np.float32)  # in the lidar's frame


def test_point_ahead_gets_the_photos_colour():
    m = Matcher(K)
    poses(m, 2.0)
    m.add_photo(1.0, photo())
    points, rgb = m.colors(1.0, AHEAD)
    assert points == pytest.approx(np.array([[20.1, 0, 10]])) and rgb.tolist() == [[10, 200, 30]]


def test_left_and_right_are_not_swapped():
    m, img = Matcher(K), photo((0, 0, 0))
    img[:, :50] = (255, 0, 0)  # left half of the photo
    poses(m, 2.0)
    m.add_photo(1.0, img)
    _, rgb = m.colors(1.0, np.array([[20., 4, 0], [20., -4, 0]], np.float32))
    assert rgb.tolist() == [[255, 0, 0], [0, 0, 0]]


def test_behind_the_camera_infinite_or_missing_points_are_left_out():
    m = Matcher(K)
    poses(m, 2.0)
    m.add_photo(1.0, photo())
    bad = np.array([[-20, 0, 0], [np.inf, 0, 0], [np.nan, 0, 0], [0.2, 0, 0]], np.float32)
    assert len(m.colors(1.0, bad)[0]) == 0


def test_skipped_without_a_photo_at_that_time():
    m = Matcher(K)
    poses(m, 2.0)
    assert m.colors(1.0, AHEAD) is None
    m.add_photo(1.2, photo())
    assert m.colors(1.0, AHEAD) is None


def test_skipped_while_the_gimbal_turns_or_the_drone_tilts():
    for kind in ({'turn': math.radians(40)}, {'tilt': math.radians(10)}):
        m = Matcher(K)
        poses(m, 2.0, **kind)
        m.add_photo(1.0, photo())
        assert m.colors(1.0, AHEAD) is None, kind


def test_skipped_without_poses():
    m = Matcher(K)
    m.add_photo(1.0, photo())
    assert m.colors(1.0, AHEAD) is None


def test_a_reset_world_is_forgotten():
    m = Matcher(K)
    poses(m, 2.0)
    m.add_photo(1.9, photo())
    m.add_photo(0.1, photo())
    assert m.colors(1.9, AHEAD) is None


def test_leaf_sizes_from_centres():
    c = np.array([[.125, .125, -.375], [.25, .25, .75], [.5, 1.5, -.5]])
    assert leaf_sizes(c, .25).tolist() == [.25, .5, 1.0]

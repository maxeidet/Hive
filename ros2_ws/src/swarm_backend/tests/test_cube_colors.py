"""Cube colours: pixels, averages, changes and the binary format (no ROS)."""
import numpy as np
import pytest

from swarm_backend.explore.cube_colors import (
    ColorTable, CubeSet, decode, encode, exposed, height_color, nearest_in_block, pair, project,
    split_cubes)

K, SIZE, EYE = (100.0, 100.0, 50.0, 50.0), (100, 100), np.eye(3)  # looks along +x


def test_project_centre_and_left():
    u, v, d = project(np.array([[10., 0, 0], [10, 1, 0], [10, 0, 1], [-5, 0, 0], [1, 9, 0]]),
                      (0, 0, 0), EYE, K, SIZE)
    assert (u[0], v[0], d[0]) == pytest.approx((50, 50, 10))
    assert u[1] == pytest.approx(40) and v[2] == pytest.approx(40)  # left: smaller u, up: smaller v
    assert np.isnan(d[3]) and np.isnan(d[4])


def test_project_camera_moved_and_looking_down():
    # forward = down, left = world +y, up = world +x
    down = np.array([[0., 0, 1], [0, 1, 0], [-1, 0, 0]])
    u, v, d = project(np.array([[5., 5, 0], [6, 5, 0]]), (5, 5, 10), down, K, SIZE)
    assert (u[0], v[0], d[0]) == pytest.approx((50, 50, 10))
    assert v[1] == pytest.approx(40)


def test_hidden_points_are_dropped():
    u, v = np.array([10., 11, 40]), np.array([10., 11, 40])
    assert nearest_in_block(u, v, np.array([5., 9, 9])).tolist() == [True, False, True]
    assert nearest_in_block(u, v, np.array([5., 5.3, np.nan])).tolist() == [True, True, False]


def test_nearest_in_block_without_visible_points():
    nan = np.array([np.nan])
    assert nearest_in_block(nan, nan, nan).tolist() == [False]


def test_pair_within_60_ms():
    assert pair(1.0, [0.95, 1.03, 1.2]) == 1
    assert pair(1.0, [0.9, 1.07]) is None and pair(1.0, []) is None


def test_table_averages_per_cube():
    t = ColorTable()
    t.add(np.array([[.1, .1, .1], [.2, .2, .2], [-.1, .1, .1]]),
          np.array([[100, 0, 0], [200, 0, 0], [0, 9, 0]]))
    rgb, seen = t.get(np.array([[0, 0, 0], [-1, 0, 0], [5, 5, 5]], np.int16))
    assert rgb[0].tolist() == [150, 0, 0] and rgb[1].tolist() == [0, 9, 0]
    assert seen.tolist() == [True, True, False]
    t.clear()
    assert not t.get(np.array([[0, 0, 0]], np.int16))[1].any()


def test_table_follows_later_looks():
    t, p = ColorTable(), np.array([[.1, .1, .1]])
    for _ in range(500):
        t.add(p, np.array([[0, 0, 0]]))
    for _ in range(200):
        t.add(p, np.array([[200, 200, 200]]))
    assert t.get(np.array([[0, 0, 0]], np.int16))[0][0, 0] > 180


def test_split_cubes():
    # One 0.5 m leaf centred at (0.25, 0.25, 0.25) is 8 cubes; a 0.25 m one is itself.
    keys = split_cubes(np.array([[.25, .25, .25], [2.125, -.125, .125]]), np.array([.5, .25]), .25)
    assert len(keys) == 9
    assert {tuple(k) for k in keys} == {(x, y, z) for x in (0, 1) for y in (0, 1) for z in (0, 1)} \
        | {(8, -1, 0)}


def test_only_open_cubes():
    block = np.array([[x, y, z] for x in range(3) for y in range(3) for z in range(3)], np.int16)
    assert len(exposed(block)) == 26
    assert len(exposed(np.zeros((0, 3), np.int16))) == 0


def test_height_color():
    assert height_color(np.array([-5., 0, 20, 99])).tolist() == [
        [70, 90, 120], [70, 90, 120], [170, 160, 100], [170, 160, 100]]


def test_updates_and_return_of_a_cube():
    t, s, a, b = ColorTable(), CubeSet(), [0, 0, 0], [4, 0, 0]
    t.add(np.array([[.1, .1, .1]]), np.array([[9, 8, 7]]))
    d = decode(s.update(np.array([a, b], np.int16), t))
    assert d.reset and d.version == 1 and sorted(d.seen.tolist()) == [False, True]
    assert s.update(np.array([a, b], np.int16), t) is None
    assert decode(s.update(np.array([b], np.int16), t)).removed.tolist() == [a]
    d = decode(s.update(np.array([a, b], np.int16), t))
    assert d.changed.tolist() == [a] and d.rgb.tolist() == [[9, 8, 7]] and not d.reset


def test_only_visible_colour_changes_are_sent():
    t, s, p = ColorTable(), CubeSet(), np.array([[.1, .1, .1]])
    a = np.array([[0, 0, 0]], np.int16)
    assert not decode(s.update(a, t)).seen.any()
    t.add(p, np.array([[100, 100, 100]]))
    d = decode(s.update(a, t))
    assert d.seen.all() and d.rgb.tolist() == [[100, 100, 100]]
    t.add(p, np.array([[104, 104, 104]]))  # average 102
    assert s.update(a, t) is None


def test_first_colour_equal_to_the_height_colour_is_sent():
    t, s = ColorTable(), CubeSet()
    a = np.array([[0, 0, 0]], np.int16)
    grey = decode(s.update(a, t)).rgb
    t.add(np.array([[.1, .1, .1]]), grey)
    assert decode(s.update(a, t)).seen.all()


def test_no_photos_gives_height_colours():
    d = decode(CubeSet().update(np.array([[0, 0, 80]], np.int16), ColorTable()))  # 20 m up
    assert d.rgb.tolist() == [[170, 160, 100]] and not d.seen.any()


def test_full_is_everything():
    s = CubeSet()
    s.update(np.array([[0, 0, 0], [4, 0, 0]], np.int16), ColorTable())
    d = decode(s.full())
    assert d.reset and len(d.changed) == 2 and d.version == s.version


def test_decode_rejects_damage():
    good = encode(3, False, np.zeros((1, 3), np.int16), np.zeros((1, 3), np.uint8),
                  np.ones(1, bool), np.zeros((0, 3), np.int16))
    assert len(good) == 4 + 4 + 1 + 4 + 4 + 10
    for bad in (good[:-1], b'XXXX' + good[4:], b''):
        with pytest.raises(ValueError):
            decode(bad)


def test_large_map_is_fast_enough():
    import time
    keys = np.unique(np.random.default_rng(1).integers(-200, 200, (100000, 3)).astype(np.int16), axis=0)
    t, s = ColorTable(), CubeSet()
    t.add((keys + .5) * .25, np.full((len(keys), 3), 80))
    start = time.monotonic()
    s.update(keys, t)
    assert time.monotonic() - start < 2.0


def test_seed_replaces_the_table_with_saved_colours():
    table = ColorTable(0.25)
    table.add(np.array([[5.1, 5.1, 5.1]]), np.array([[1, 2, 3]]))
    table.seed(np.array([[0, 0, 0], [1, 0, 0], [0, 0, 0]], np.int16),
               np.array([[10, 20, 30], [40, 50, 60], [99, 99, 99]], np.uint8))
    rgb, seen = table.get(np.array([[0, 0, 0], [1, 0, 0], [20, 20, 20]]))
    assert seen.tolist() == [True, True, False]  # the earlier cube is gone
    assert rgb[:2].tolist() == [[10, 20, 30], [40, 50, 60]]  # a duplicate key keeps its first

"""The operator UI server's copy of the cubes."""
import numpy as np

from swarm_backend.explore.cube_colors import decode, encode
from swarm_backend.ui.cubes import LOG, CubeStore


def msg(reset, changed, removed=(), v=1):
    n = len(changed)
    return encode(v, reset, np.array(changed, np.int16).reshape(-1, 3), np.zeros((n, 3), np.uint8),
                  np.ones(n, bool), np.array(removed, np.int16).reshape(-1, 3))


def test_new_page_gets_everything_then_changes():
    s = CubeStore()
    s.apply(msg(True, [[0, 0, 0]]))
    s.apply(msg(False, [[1, 0, 0]], v=2))
    d = decode(s.since(0))
    assert d.reset and len(d.changed) == 2
    s.apply(msg(False, [[2, 0, 0]], [[0, 0, 0]], v=3))
    e = decode(s.since(d.version))
    assert not e.reset and e.changed.tolist() == [[2, 0, 0]] and e.removed.tolist() == [[0, 0, 0]]
    assert len(decode(s.since(e.version)).changed) == 0


def test_new_run_clears_an_open_page():
    s = CubeStore()
    s.apply(msg(True, [[0, 0, 0]]))
    v = decode(s.since(0)).version
    s.apply(msg(True, [[7, 0, 0]]))
    d = decode(s.since(v))
    assert d.reset and d.changed.tolist() == [[7, 0, 0]]


def test_the_empty_start_of_a_new_run_clears_an_open_page():
    s = CubeStore()
    s.apply(msg(True, [[0, 0, 0]], v=9))
    v = decode(s.since(0)).version
    s.apply(msg(True, [], v=0))
    d = decode(s.since(v))
    assert len(d.changed) == 0 and (d.reset or d.removed.tolist() == [[0, 0, 0]])


def test_missed_update_waits_for_the_full_set():
    s = CubeStore()
    s.apply(msg(True, [[0, 0, 0]]))
    s.apply(msg(False, [[9, 0, 0]], v=4))
    assert len(decode(s.since(0)).changed) == 1
    s.apply(msg(True, [[0, 0, 0], [9, 0, 0]], v=5))
    assert len(decode(s.since(0)).changed) == 2


def test_repeated_full_set_does_not_reset_an_open_page():
    s = CubeStore()
    s.apply(msg(True, [[0, 0, 0]], v=4))
    v = decode(s.since(0)).version
    s.apply(msg(True, [[0, 0, 0]], v=4))
    d = decode(s.since(v))
    assert not d.reset and d.version == v and len(d.changed) == 0


def test_a_late_full_set_is_dropped_after_newer_updates():
    s = CubeStore()
    s.apply(msg(True, [[0, 0, 0]], v=4))
    s.apply(msg(False, [[1, 0, 0]], v=5))
    s.apply(msg(True, [[0, 0, 0], [1, 0, 0]], v=5))
    assert len(decode(s.since(0)).changed) == 2


def test_a_page_too_far_behind_or_from_an_earlier_server_starts_over():
    s = CubeStore()
    s.apply(msg(True, [[0, 0, 0]]))
    v = decode(s.since(0)).version
    for i in range(LOG + 1):
        s.apply(msg(False, [[i, 1, 0]], v=2 + i))
    assert decode(s.since(v)).reset
    assert decode(s.since(v + 10 ** 6)).reset
    assert len(decode(s.since(v)).changed) == LOG + 2


def test_cube_changed_then_removed_is_only_removed():
    s = CubeStore()
    s.apply(msg(True, [[0, 0, 0]]))
    v = decode(s.since(0)).version
    s.apply(msg(False, [[1, 0, 0]], v=2))
    s.apply(msg(False, [], [[1, 0, 0]], v=3))
    d = decode(s.since(v))
    assert len(d.changed) == 0 and d.removed.tolist() == [[1, 0, 0]]


def test_damaged_messages_are_ignored():
    s = CubeStore()
    s.apply(b'nonsense')
    assert len(decode(s.since(0)).changed) == 0


def _saved(tmp_path, keys, rgb, seen):
    path = tmp_path / 'map_colors.npz'
    np.savez_compressed(path, resolution=0.25, keys=np.array(keys, np.int16).reshape(-1, 3),
                        rgb=np.array(rgb, np.uint8).reshape(-1, 3), seen=np.array(seen, bool))
    return path


def test_the_saved_map_is_shown_before_any_run(tmp_path):
    s = CubeStore()
    v = decode(s.since(0)).version
    path = _saved(tmp_path, [[0, 0, 0], [1, 2, 3]], [[200, 10, 20], [70, 90, 120]], [True, False])
    assert s.load(path) == 2
    d = decode(s.since(v))  # an open page gets the whole map
    assert d.reset and sorted(d.changed.tolist()) == [[0, 0, 0], [1, 2, 3]]
    at = d.changed.tolist().index([0, 0, 0])
    assert d.rgb[at].tolist() == [200, 10, 20] and d.seen.tolist()[at]


def test_a_run_that_starts_replaces_the_saved_map(tmp_path):
    s = CubeStore()
    s.load(_saved(tmp_path, [[0, 0, 0], [5, 0, 0]], [[1, 1, 1], [2, 2, 2]], [True, True]))
    v = decode(s.since(0)).version
    # The run starts from the same file and sends it with what it has added.
    s.apply(msg(True, [[0, 0, 0], [5, 0, 0], [6, 0, 0]]))
    d = decode(s.since(v))
    assert not d.reset and len(d.changed) == 3 and not len(d.removed)
    # A run with a fresh map starts empty, which clears it.
    s2 = CubeStore()
    s2.load(_saved(tmp_path, [[0, 0, 0]], [[1, 1, 1]], [True]))
    s2.apply(msg(True, [], v=0))
    assert not len(decode(s2.since(0)).changed)


def test_a_bad_saved_map_raises_and_changes_nothing(tmp_path):
    import pytest
    s = CubeStore()
    s.apply(msg(True, [[0, 0, 0]]))
    bad = tmp_path / 'bad.npz'
    bad.write_bytes(b'not numpy')
    with pytest.raises((OSError, ValueError)):
        s.load(bad)
    with pytest.raises(ValueError):
        s.load(_saved(tmp_path, [[0, 0, 0], [1, 0, 0]], [[1, 1, 1]], [True]))
    assert len(decode(s.since(0)).changed) == 1

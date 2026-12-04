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

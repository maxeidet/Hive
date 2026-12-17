"""The operator UI server's copy of the 3D map's cubes (explore/map_colors.py sends them)."""
from __future__ import annotations

import threading
import time

import numpy as np

from swarm_backend.explore.cube_colors import decode, encode, id_keys, key_ids

LOG = 120  # changes kept; a page further behind gets everything

Cubes = dict  # cube id -> (r, g, b, seen)


def _pack(version: int, reset: bool, changed: Cubes, removed) -> bytes:
    values = np.array(list(changed.values()), np.uint8).reshape(-1, 4)
    return encode(version, reset, id_keys(np.array(list(changed), np.int64)), values[:, :3],
                  values[:, 3].astype(bool), id_keys(np.array(list(removed), np.int64)))


class CubeStore:
    """apply() takes the node's messages, since() answers a page with what it lacks. Versions
    here are the store's own: they start at the time of day, so a page from before a restart of
    the server never matches by chance."""

    def __init__(self):
        self._lock = threading.Lock()
        self._cubes: Cubes = {}
        self._log: list[tuple[int, Cubes, set]] = []  # (version, changed, removed)
        self._version = int(time.time())
        self._from = self._version  # pages older than this get everything
        self._node_version: int | None = None

    def load(self, path) -> int:
        """Show the cubes a mapping run saved (explore/map_colors.py save()), so the last map
        is there before any run sends its own. A run that starts later sends its full set,
        which replaces these. The number of cubes; raises OSError, KeyError or ValueError on a
        file that cannot be read."""
        with np.load(path) as saved:
            keys, rgb, seen = saved['keys'], saved['rgb'], saved['seen']
        if not len(keys) == len(rgb) == len(seen):
            raise ValueError('keys, rgb and seen differ in length')
        rows = np.column_stack([np.asarray(rgb, np.uint8).reshape(-1, 3),
                                np.asarray(seen, bool)]).astype(int).tolist()
        cubes = {i: tuple(v) for i, v in zip(key_ids(keys).tolist(), rows)}
        with self._lock:
            self._cubes = cubes
            self._version += 1
            self._log.clear()
            self._from = self._version  # every page gets the whole map
        return len(cubes)

    def clear(self) -> None:
        """Show no cubes (the operator started a blank map)."""
        with self._lock:
            self._cubes = {}
            self._version += 1
            self._log.clear()
            self._from = self._version

    def apply(self, data: bytes) -> None:
        try:
            d = decode(data)
        except ValueError:
            return
        rows = np.column_stack([d.rgb, d.seen]).astype(int).tolist()
        new = {i: tuple(v) for i, v in zip(key_ids(d.changed).tolist(), rows)}
        with self._lock:
            if d.reset:
                new_run = self._node_version is not None and d.version <= self._node_version
                if new_run and d.version == self._node_version and new == self._cubes:
                    return
                changed = {i: v for i, v in new.items() if self._cubes.get(i) != v}
                removed = set(self._cubes) - set(new)
                self._node_version = d.version
                if not changed and not removed:
                    return
                self._cubes = new
                self._version += 1
                if new_run:
                    self._log.clear()
                    self._from = self._version
                    return
            else:
                if self._node_version is None or d.version != self._node_version + 1:
                    return  # missed some: the next full set brings everything
                self._node_version = d.version
                changed, removed = new, set(key_ids(d.removed).tolist())
                self._cubes.update(changed)
                for i in removed:
                    self._cubes.pop(i, None)
                self._version += 1
            self._log.append((self._version, changed, removed))
            for version, _, _ in self._log[:-LOG]:
                self._from = version
            del self._log[:-LOG]

    def since(self, version: int) -> bytes:
        """What a page at `version` needs to catch up."""
        with self._lock:
            if not self._from <= version <= self._version:
                return _pack(self._version, True, self._cubes, ())
            changed, removed = {}, set()
            for v, new, gone in self._log:
                if v > version:
                    changed.update(new)
                    removed -= set(new)
                    for i in gone:
                        changed.pop(i, None)
                    removed |= gone
            return _pack(self._version, False, changed, removed)

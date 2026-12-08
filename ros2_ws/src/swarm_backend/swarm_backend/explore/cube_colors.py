"""Colours for the cubes of the 3D map: the maths behind map_colors.py, without ROS.

A cube's key is floor(point / resolution) as three int16, in the world frame (ENU). The
binary format (encode/decode) is what map_colors.py publishes and the operator page reads."""
from __future__ import annotations

import struct
from dataclasses import dataclass

import numpy as np

RESOLUTION = 0.25  # m, mapping.DEFAULT_RESOLUTION
MAGIC = b'HC1\0'
HEADER = struct.Struct('<4sIBII')  # magic, version, reset, changed, removed
CUBE = np.dtype([('key', '<i2', 3), ('rgb', 'u1', 3), ('seen', 'u1')])  # 10 bytes
LOW, HIGH, HIGH_Z = np.array([70, 90, 120]), np.array([170, 160, 100]), 20.0  # height colours
MIN_CHANGE = 8  # smaller colour changes are not worth sending
MAX_WEIGHT = 50.0  # looks a cube's average remembers, so later ones still count


# --- points and photos -------------------------------------------------------------------

def project(points: np.ndarray, cam_pos, cam_rot: np.ndarray, k, size):
    """(u, v, depth) of world points in a photo. Columns of cam_rot: the camera's forward, left
    and up in the world. depth is nan for points behind the camera or outside the photo."""
    p = (np.asarray(points, float) - np.asarray(cam_pos, float)) @ cam_rot
    fx, fy, cx, cy = k
    depth = p[:, 0].copy()
    depth[depth <= 0.1] = np.nan
    u, v = cx - fx * p[:, 1] / depth, cy - fy * p[:, 2] / depth
    with np.errstate(invalid='ignore'):
        outside = ~((u >= 0) & (u < size[0]) & (v >= 0) & (v < size[1]))
    depth[outside] = np.nan
    return u, v, depth


def nearest_in_block(u, v, depth, block: int = 8, slack: float = 0.5) -> np.ndarray:
    """True for points at most `slack` metres behind the nearest point in their pixel block:
    the ones the camera sees too, not those behind something."""
    keep = ~np.isnan(depth)
    if not keep.any():
        return keep
    cells = np.stack([u[keep] // block, v[keep] // block], axis=1).astype(np.int64)
    _, cell = np.unique(cells, axis=0, return_inverse=True)
    cell = cell.reshape(-1)
    nearest = np.full(cell.max() + 1, np.inf)
    np.minimum.at(nearest, cell, depth[keep])
    keep[keep] = depth[keep] <= nearest[cell] + slack
    return keep


def pair(stamp: float, stamps, limit: float = 0.06) -> int | None:
    """Index of the stamp nearest to `stamp`, None if none is within `limit` seconds."""
    if not len(stamps):
        return None
    gaps = np.abs(np.asarray(stamps, float) - stamp)
    i = int(gaps.argmin())
    return i if gaps[i] <= limit else None


# --- cubes -------------------------------------------------------------------------------

def key_ids(keys: np.ndarray) -> np.ndarray:
    """One int64 per key."""
    k = np.asarray(keys, np.int64).reshape(-1, 3) + 32768
    return (k[:, 0] << 32) | (k[:, 1] << 16) | k[:, 2]


def id_keys(ids: np.ndarray) -> np.ndarray:
    ids = np.asarray(ids, np.int64)
    return (np.stack([ids >> 32, (ids >> 16) & 0xFFFF, ids & 0xFFFF], axis=1) - 32768).astype(np.int16)


def point_keys(points: np.ndarray, resolution: float = RESOLUTION) -> np.ndarray:
    return np.floor(np.asarray(points, float) / resolution).astype(np.int16)


def split_cubes(centres: np.ndarray, sizes: np.ndarray, resolution: float = RESOLUTION) -> np.ndarray:
    """Keys of the cubes inside octree leaves, which may be 2, 4, ... cubes wide."""
    out = [np.zeros((0, 3), np.int16)]
    counts = np.maximum(1, np.rint(np.asarray(sizes) / resolution).astype(int))
    for n in np.unique(counts):
        c = np.asarray(centres, float)[counts == n]
        low = np.rint(c / resolution - n / 2).astype(int)
        steps = np.stack(np.meshgrid(*[np.arange(n)] * 3, indexing='ij'), axis=-1).reshape(-1, 3)
        out.append((low[:, None] + steps).reshape(-1, 3).astype(np.int16))
    return np.concatenate(out)


def exposed(keys: np.ndarray) -> np.ndarray:
    """Keys with at least one of the 6 neighbours missing."""
    keys = np.asarray(keys, np.int16).reshape(-1, 3)
    ids = key_ids(keys)
    sorted_ids = np.sort(ids)
    inside = np.ones(len(ids), bool)
    for step in (1, 1 << 16, 1 << 32):
        inside &= _among(ids + step, sorted_ids) & _among(ids - step, sorted_ids)
    return keys[~inside]


def _among(values: np.ndarray, sorted_ids: np.ndarray) -> np.ndarray:
    at = np.minimum(np.searchsorted(sorted_ids, values), len(sorted_ids) - 1)
    return sorted_ids[at] == values if len(sorted_ids) else np.zeros(len(values), bool)


def height_color(z: np.ndarray) -> np.ndarray:
    f = np.clip(np.asarray(z, float) / HIGH_Z, 0.0, 1.0)[:, None]
    return np.rint(LOW + f * (HIGH - LOW)).astype(np.uint8)


class ColorTable:
    """The average camera colour of each cube."""

    def __init__(self, resolution: float = RESOLUTION):
        self.resolution = resolution
        self.clear()

    def clear(self) -> None:
        self._ids = np.zeros(0, np.int64)  # sorted
        self._mean = np.zeros((0, 3))
        self._weight = np.zeros(0)

    def add(self, points: np.ndarray, rgb: np.ndarray) -> None:
        """The points of one scan and their colours. A scan counts as one look."""
        if not len(points):
            return
        ids, cell, n = np.unique(key_ids(point_keys(points, self.resolution)),
                                 return_inverse=True, return_counts=True)
        mean = np.zeros((len(ids), 3))
        np.add.at(mean, cell.reshape(-1), np.asarray(rgb, float))
        mean /= n[:, None]
        new = ids[~np.isin(ids, self._ids)]
        if len(new):
            order = np.argsort(np.concatenate([self._ids, new]))
            self._ids = np.concatenate([self._ids, new])[order]
            self._mean = np.concatenate([self._mean, np.zeros((len(new), 3))])[order]
            self._weight = np.concatenate([self._weight, np.zeros(len(new))])[order]
        at = np.searchsorted(self._ids, ids)
        w = np.minimum(self._weight[at] + 1.0, MAX_WEIGHT)
        self._mean[at] += (mean - self._mean[at]) / w[:, None]
        self._weight[at] = w

    def seed(self, keys: np.ndarray, rgb: np.ndarray) -> None:
        """Start from colours saved by an earlier run (keys and rgb of the cubes the camera saw),
        each counted as a full set of looks, so new looks change them slowly. Replaces what the
        table held."""
        ids, first = np.unique(key_ids(np.asarray(keys, np.int64).reshape(-1, 3)),
                               return_index=True)
        self._ids = ids
        self._mean = np.asarray(rgb, float).reshape(-1, 3)[first]
        self._weight = np.full(len(ids), float(MAX_WEIGHT))

    def get(self, keys: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """(colours, whether the camera has seen the cube) of each key."""
        ids = key_ids(keys)
        rgb, seen = np.zeros((len(ids), 3), np.uint8), np.zeros(len(ids), bool)
        if len(self._ids):
            at = np.minimum(np.searchsorted(self._ids, ids), len(self._ids) - 1)
            seen = self._ids[at] == ids
            rgb[seen] = np.rint(self._mean[at[seen]]).astype(np.uint8)
        return rgb, seen


# --- changes and their format --------------------------------------------------------------

@dataclass
class Delta:
    version: int
    reset: bool  # drop everything first
    changed: np.ndarray  # keys of new and recoloured cubes
    rgb: np.ndarray
    seen: np.ndarray
    removed: np.ndarray


def encode(version, reset, changed, rgb, seen, removed) -> bytes:
    cubes = np.zeros(len(changed), CUBE)
    cubes['key'], cubes['rgb'], cubes['seen'] = changed, rgb, seen
    return (HEADER.pack(MAGIC, version, bool(reset), len(changed), len(removed))
            + cubes.tobytes() + np.asarray(removed, '<i2').tobytes())


def decode(data: bytes) -> Delta:
    data = bytes(data)
    if len(data) < HEADER.size:
        raise ValueError('too short for a cube message')
    magic, version, reset, changed, removed = HEADER.unpack_from(data)
    if magic != MAGIC or len(data) != HEADER.size + changed * CUBE.itemsize + removed * 6:
        raise ValueError('not a cube message')
    cubes = np.frombuffer(data, CUBE, changed, HEADER.size)
    gone = np.frombuffer(data, '<i2', removed * 3, HEADER.size + changed * CUBE.itemsize)
    return Delta(version, bool(reset), cubes['key'].astype(np.int16), cubes['rgb'].copy(),
                 cubes['seen'].astype(bool), gone.reshape(-1, 3).astype(np.int16))


class CubeSet:
    """The cubes as last sent, and what changed since."""

    def __init__(self, resolution: float = RESOLUTION):
        self.resolution = resolution
        self.version = 0
        self._ids = np.zeros(0, np.int64)  # sorted
        self._rgb = np.zeros((0, 3), np.uint8)
        self._seen = np.zeros(0, bool)

    def update(self, keys: np.ndarray, table: ColorTable) -> bytes | None:
        """The message that brings the receivers to these cubes, None if nothing changed."""
        ids = np.unique(key_ids(exposed(keys)))
        keys = id_keys(ids)
        rgb, seen = table.get(keys)
        rgb[~seen] = height_color((keys[~seen, 2] + 0.5) * self.resolution
                                  if len(keys) else np.zeros(0))
        changed = np.ones(len(ids), bool)
        if len(self._ids):
            at = np.minimum(np.searchsorted(self._ids, ids), len(self._ids) - 1)
            known = self._ids[at] == ids
            same = (np.abs(rgb.astype(int) - self._rgb[at]).max(axis=1) < MIN_CHANGE) \
                & (seen == self._seen[at])
            changed = ~(known & same)
            keep = known & same  # remember what was sent, so small changes add up
            rgb[keep] = self._rgb[at[keep]]
        removed = self._ids[~np.isin(self._ids, ids)]
        if self.version and not changed.any() and not len(removed):
            return None
        first = self.version == 0
        self.version += 1
        self._ids, self._rgb, self._seen = ids, rgb, seen
        return encode(self.version, first, keys[changed], rgb[changed], seen[changed],
                      id_keys(removed))

    def full(self) -> bytes:
        return encode(self.version, True, id_keys(self._ids), self._rgb, self._seen,
                      np.zeros((0, 3), np.int16))

    def arrays(self) -> dict:
        return {'keys': id_keys(self._ids), 'rgb': self._rgb, 'seen': self._seen}

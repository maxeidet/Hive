"""Base-station multi-target tracker (B2 of Engagement and target assignment plan).

Keeps one 6-DOF constant-velocity Kalman track (position and velocity in world NED) per
hostile drone, fed by line-of-sight track observations from all defenders.

  - Matching: anisotropic Mahalanobis gate (tight across the line of sight, wide along
    the box-size distance), plus an angle gate once a track is localized or seen from the
    same viewpoint, and 1-to-1 matching within each image's TracksMsg.
  - Crossing lines of sight: when two defenders report the same track within
    `cross_window_s` (~0.2 s), their 3D ray intersection gives an accurate position
    independent of box-size range error.
  - Expiry: tracks not reported for `expiry_s` are pruned.

Pure Python + numpy, no ROS.
"""
from dataclasses import dataclass, field
import math

import numpy as np

from swarm_backend.swarm.messages import TrackObservation, TracksMsg

Vector3 = tuple[float, float, float]

ACCEL_NOISE = 1.5  # m/s^2: process noise for constant-velocity model
INITIAL_SPEED_STD = 10.0  # m/s: initial velocity uncertainty
BEARING_STD_DEG = 1.1  # deg: 1-sigma angular uncertainty across the line of sight
MIN_PERP_STD_M = 2.0  # m: floor on perpendicular measurement std
GATE_D2 = 12.0  # 3D chi-squared Mahalanobis gate
CROSS_WINDOW_S = 0.25  # max time difference between two defenders' rays to triangulate
MIN_CROSS_ANGLE_DEG = 5.0  # rays must cross by at least this angle
MAX_CROSS_MISS_M = 20.0  # max closest-approach distance between two crossing rays
MIN_CLOSING_SPEED = 0.1  # m/s: slower than this, time_to_base is infinite


def _unit(v: Vector3) -> Vector3:
    n = math.hypot(*v)
    return (1.0, 0.0, 0.0) if n < 1e-9 else tuple(c / n for c in v)


def _angle_deg(a: Vector3, b: Vector3) -> float:
    na, nb = math.hypot(*a), math.hypot(*b)
    if na < 1e-9 or nb < 1e-9:
        return 0.0
    cos = max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b)) / (na * nb)))
    return math.degrees(math.acos(cos))


def measurement_covariance(direction: Vector3, range_m: float, range_std_m: float,
                           bearing_std_deg: float = BEARING_STD_DEG,
                           min_perp_std_m: float = MIN_PERP_STD_M) -> tuple[np.ndarray, float]:
    """3x3 position covariance R: wide along `direction` (range_std_m), tight across it."""
    u = np.asarray(_unit(direction), dtype=float)
    perp_std = max(min_perp_std_m, math.tan(math.radians(bearing_std_deg)) * max(range_m, 1.0))
    proj = np.outer(u, u)
    r = (range_std_m ** 2) * proj + (perp_std ** 2) * (np.eye(3) - proj)
    return r, perp_std


def triangulate_rays(o1: Vector3, u1: Vector3, r1: float,
                     o2: Vector3, u2: Vector3, r2: float,
                     min_angle_deg: float = MIN_CROSS_ANGLE_DEG,
                     max_miss_m: float = MAX_CROSS_MISS_M) -> tuple[Vector3, float] | None:
    """Closest midpoint between two 3D rays (o1 + s1*u1, o2 + s2*u2) and crossing angle (deg).
    Returns None if nearly parallel, behind either camera, inconsistent with box ranges, or miss > max_miss_m."""
    a1 = np.asarray(_unit(u1), float)
    a2 = np.asarray(_unit(u2), float)
    b = float(a1 @ a2)
    denom = 1.0 - b * b
    cross_deg = math.degrees(math.acos(max(-1.0, min(1.0, abs(b)))))
    if cross_deg < min_angle_deg or denom < 1e-6:
        return None
    w0 = np.asarray(o1, float) - np.asarray(o2, float)
    d = float(a1 @ w0)
    e = float(a2 @ w0)
    s1 = (b * e - d) / denom
    s2 = (e - b * d) / denom
    if s1 <= 1.0 or s2 <= 1.0:
        return None
    if not (0.25 * r1 <= s1 <= 3.0 * max(r1, 20.0)) or not (0.25 * r2 <= s2 <= 3.0 * max(r2, 20.0)):
        return None
    p1 = np.asarray(o1, float) + s1 * a1
    p2 = np.asarray(o2, float) + s2 * a2
    miss = float(np.linalg.norm(p1 - p2))
    if miss > max_miss_m:
        return None
    mid = 0.5 * (p1 + p2)
    return (float(mid[0]), float(mid[1]), float(mid[2])), cross_deg


@dataclass
class TrackedTarget:
    target_id: str
    state: np.ndarray  # [x, y, z, vx, vy, vz] NED
    cov: np.ndarray  # 6x6 covariance
    time: float
    confirmed: bool = True
    seen_by: dict[int, float] = field(default_factory=dict)  # drone_id -> first time
    last_seen_by: dict[int, float] = field(default_factory=dict)  # drone_id -> last time
    drone_track_ids: dict[int, int] = field(default_factory=dict)  # drone_id -> ByteTrack id
    last_rays: dict[int, tuple[float, Vector3, Vector3, float, float]] = field(default_factory=dict)
    updates: int = 1
    triangulated: bool = False
    last_received: float = 0.0

    @property
    def position(self) -> Vector3:
        return (float(self.state[0]), float(self.state[1]), float(self.state[2]))

    @property
    def velocity(self) -> Vector3:
        return (float(self.state[3]), float(self.state[4]), float(self.state[5]))

    def predict(self, t: float, accel_noise: float = ACCEL_NOISE) -> tuple[np.ndarray, np.ndarray]:
        """Predicted (state, cov) at time `t`."""
        dt = max(0.0, t - self.time)
        if dt == 0.0:
            return self.state.copy(), self.cov.copy()
        f = np.eye(6)
        f[:3, 3:] = dt * np.eye(3)
        q = accel_noise ** 2 * np.array([[dt ** 3 / 3.0, dt ** 2 / 2.0],
                                         [dt ** 2 / 2.0, dt]])
        noise = np.kron(q, np.eye(3))
        return f @ self.state, f @ self.cov @ f.T + noise

    def estimate(self, t: float) -> tuple[Vector3, Vector3]:
        """Predicted (position, velocity) at time `t`."""
        dt = max(0.0, t - self.time)
        p = self.state[:3] + dt * self.state[3:]
        v = self.state[3:]
        return (float(p[0]), float(p[1]), float(p[2])), (float(v[0]), float(v[1]), float(v[2]))

    def time_to_base(self, base_position: tuple[float, float], t: float) -> float:
        """Horizontal time (s) until reaching `base_position` at predicted velocity, or inf."""
        pos, vel = self.estimate(t)
        dx = pos[0] - base_position[0]
        dy = pos[1] - base_position[1]
        dist = math.hypot(dx, dy)
        if dist < 1e-3:
            return 0.0
        closing = -(dx * vel[0] + dy * vel[1]) / dist
        if closing <= MIN_CLOSING_SPEED:
            return math.inf
        return dist / closing


class TargetTracker:
    """Multi-defender line-of-sight target tracker at the base station."""

    def __init__(self, expiry_s: float = 5.0,
                 base_position: tuple[float, float] = (0.0, 0.0),
                 accel_noise: float = ACCEL_NOISE,
                 bearing_std_deg: float = BEARING_STD_DEG,
                 gate_d2: float = GATE_D2,
                 cross_window_s: float = CROSS_WINDOW_S):
        self.expiry_s = expiry_s
        self.base_position = base_position
        self.accel_noise = accel_noise
        self.bearing_std_deg = bearing_std_deg
        self.gate_d2 = gate_d2
        self.cross_window_s = cross_window_s
        self._tracks: dict[str, TrackedTarget] = {}
        self._count = 0

    @property
    def tracks(self) -> dict[str, TrackedTarget]:
        return self._tracks

    def prune(self, now: float, keep: set[str] | frozenset[str] = ()) -> list[str]:
        """Remove tracks not reported for `expiry_s` (except ids in `keep`) and return
        their target ids."""
        expired = [tid for tid, t in self._tracks.items()
                   if tid not in keep and now - t.last_received > self.expiry_s]
        for tid in expired:
            del self._tracks[tid]
        return expired

    def forget(self, target_id: str) -> None:
        self._tracks.pop(target_id, None)

    def get(self, target_id: str) -> TrackedTarget | None:
        return self._tracks.get(target_id)

    def predict(self, target_id: str, t: float) -> tuple[Vector3, Vector3] | None:
        track = self._tracks.get(target_id)
        return None if track is None else track.estimate(t)

    def update(self, msg: TracksMsg, received: float | None = None,
               keep: set[str] | frozenset[str] = ()) -> list[TrackedTarget]:
        """Associate and filter all observations in `msg`; returns updated/created tracks."""
        rx_time = msg.stamp if received is None else received
        self.prune(rx_time, keep=keep)
        if msg.origin is None or not msg.tracks:
            return []
        origin = tuple(msg.origin)

        # Predict all active tracks to msg.stamp once for matching.
        predicted = {
            tid: track.predict(msg.stamp, self.accel_noise)
            for tid, track in self._tracks.items()
        }

        # Build candidate (priority, d2, obs_idx, tid) edges passing gates.
        candidates = []
        measurements = []
        for idx, obs in enumerate(msg.tracks):
            u = _unit(obs.direction)
            z = np.array([origin[i] + obs.range_m * u[i] for i in range(3)], dtype=float)
            r_mat, perp_std = measurement_covariance(
                u, obs.range_m, obs.range_std_m, self.bearing_std_deg)
            measurements.append((obs, u, z, r_mat, perp_std))

            for tid, track in self._tracks.items():
                p_state, p_cov = predicted[tid]
                s_mat = p_cov[:3, :3] + r_mat
                innov = z - p_state[:3]
                d2 = float(innov @ np.linalg.solve(s_mat, innov))
                if d2 > self.gate_d2:
                    continue
                same_local_id = track.drone_track_ids.get(msg.drone_id) == obs.track_id
                candidates.append((0 if same_local_id else 1, d2, idx, tid))

        # 1-to-1 greedy assignment within this image so two tracks in one image never merge.
        candidates.sort()
        used_obs: set[int] = set()
        used_tracks: set[str] = set()
        assignments: dict[int, str] = {}
        for _, _, idx, tid in candidates:
            if idx in used_obs or tid in used_tracks:
                continue
            used_obs.add(idx)
            used_tracks.add(tid)
            assignments[idx] = tid

        touched: list[TrackedTarget] = []
        for idx, (obs, u, z, r_mat, perp_std) in enumerate(measurements):
            tid = assignments.get(idx)
            if tid is None:
                track = self._create_track(
                    msg.drone_id, msg.stamp, rx_time, origin, obs, u, z, r_mat, perp_std)
            else:
                track = self._update_track(
                    self._tracks[tid], msg.drone_id, msg.stamp, rx_time, origin, obs, u, z,
                    r_mat, perp_std)
            touched.append(track)
        return touched

    def _create_track(self, drone_id: int, stamp: float, rx_time: float, origin: Vector3,
                      obs: TrackObservation, u: Vector3, z: np.ndarray,
                      r_mat: np.ndarray, perp_std: float) -> TrackedTarget:
        self._count += 1
        tid = f'T{self._count}'
        state = np.concatenate([z, np.zeros(3)])
        cov = np.zeros((6, 6))
        cov[:3, :3] = r_mat
        cov[3:, 3:] = (INITIAL_SPEED_STD ** 2) * np.eye(3)
        track = TrackedTarget(
            target_id=tid,
            state=state,
            cov=cov,
            time=stamp,
            confirmed=obs.confirmed,
            seen_by={drone_id: stamp},
            last_seen_by={drone_id: stamp},
            drone_track_ids={drone_id: obs.track_id},
            last_rays={drone_id: (stamp, origin, u, obs.range_m, perp_std)},
            updates=1,
            triangulated=False,
            last_received=rx_time,
        )
        self._tracks[tid] = track
        return track

    def _update_track(self, track: TrackedTarget, drone_id: int, stamp: float, rx_time: float,
                      origin: Vector3, obs: TrackObservation, u: Vector3,
                      z: np.ndarray, r_mat: np.ndarray, perp_std: float) -> TrackedTarget:
        # Check for crossing line of sight with another defender's recent report.
        crossed = None
        for other_id, (o_stamp, o_orig, o_u, o_rng, o_perp) in track.last_rays.items():
            if other_id == drone_id or abs(stamp - o_stamp) > self.cross_window_s:
                continue
            res = triangulate_rays(origin, u, obs.range_m, o_orig, o_u, o_rng)
            if res is not None:
                mid, cross_deg = res
                cross_std = max(
                    MIN_PERP_STD_M,
                    math.hypot(perp_std, o_perp) / math.sin(math.radians(cross_deg)),
                )
                crossed = (mid, cross_std)
                break

        if crossed is not None and not track.triangulated and track.updates <= 2:
            # First triangulation on a fresh track: re-anchor position without inducing a huge
            # velocity spike from the initial biased box-size range.
            mid, cross_std = crossed
            track.state = np.array([mid[0], mid[1], mid[2], 0.0, 0.0, 0.0], dtype=float)
            track.cov = np.zeros((6, 6))
            track.cov[:3, :3] = (cross_std ** 2) * np.eye(3)
            track.cov[3:, 3:] = (INITIAL_SPEED_STD ** 2) * np.eye(3)
            track.time = max(track.time, stamp)
            track.triangulated = True
        else:
            p_state, p_cov = track.predict(stamp, self.accel_noise)
            if crossed is not None:
                mid, cross_std = crossed
                z_use = np.asarray(mid, dtype=float)
                r_use = (cross_std ** 2) * np.eye(3)
                track.triangulated = True
            else:
                z_use = z
                r_use = r_mat
            h = np.hstack([np.eye(3), np.zeros((3, 3))])
            innov = z_use - h @ p_state
            s_mat = h @ p_cov @ h.T + r_use
            gain = p_cov @ h.T @ np.linalg.inv(s_mat)
            track.state = p_state + gain @ innov
            i_kh = np.eye(6) - gain @ h
            track.cov = i_kh @ p_cov @ i_kh.T + gain @ r_use @ gain.T
            track.time = max(track.time, stamp)

        track.confirmed = track.confirmed or obs.confirmed
        track.seen_by.setdefault(drone_id, stamp)
        track.last_seen_by[drone_id] = stamp
        track.drone_track_ids[drone_id] = obs.track_id
        track.last_rays[drone_id] = (stamp, origin, u, obs.range_m, perp_std)
        track.last_received = max(track.last_received, rx_time)
        track.updates += 1
        return track

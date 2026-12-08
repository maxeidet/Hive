"""The messages between the defenders and the base station, as JSON in std_msgs/String.

Plain strings keep us from a new message package for a few small messages. Topics:

  /surveillance/sighting     drone -> base   a target the drone's camera has confirmed
  /surveillance/tracks       drone -> base   every confirmed non-friendly track per image
  /surveillance/status       drone -> base   heartbeat: mode and distance from the base
  /surveillance/event        drone -> base   contact, target_lost or returned
  /surveillance/assignment   base -> drone   PATROL, ENGAGE or RETURN, resent every second

Pure Python, no ROS. Times are not sent on legacy SightingMsg; TracksMsg carries the
image simulation time.
"""
import json
from dataclasses import dataclass

from swarm_backend.swarm.base_station import Mode, Order

SIGHTING_TOPIC = '/surveillance/sighting'
TRACKS_TOPIC = '/surveillance/tracks'
STATUS_TOPIC = '/surveillance/status'
EVENT_TOPIC = '/surveillance/event'
ASSIGNMENT_TOPIC = '/surveillance/assignment'

# 'kill': the attacker destroyed its target and survives (sent by the referee in the
# attack test, which scores hits from Gazebo's true positions)
# 'respawned': a crashed defender was started again and is back on patrol, also one the
# base station counted as lost (sent by the Gazebo scenarios between runs)
EVENT_KINDS = ('contact', 'target_lost', 'returned', 'kill', 'respawned')


@dataclass(frozen=True)
class SightingMsg:
    drone_id: int
    position: tuple[float, float, float]  # the target, world NED
    confirmed: bool


@dataclass(frozen=True)
class TrackObservation:
    track_id: int
    direction: tuple[float, float, float]  # unit vector, world NED
    range_m: float
    range_std_m: float
    confirmed: bool = True


@dataclass(frozen=True)
class TracksMsg:
    drone_id: int
    stamp: float  # simulation time of the image
    tracks: tuple[TrackObservation, ...] = ()
    origin: tuple[float, float, float] | None = None  # camera/defender position, world NED


@dataclass(frozen=True)
class StatusMsg:
    drone_id: int
    mode: Mode
    distance_m: float  # from the base
    position: tuple[float, float, float] | None = None  # the drone, world NED; lets the
    # other defenders ignore detections of it (friendly filter in patrol.py)


@dataclass(frozen=True)
class EventMsg:
    drone_id: int
    kind: str


def encode_sighting(m: SightingMsg) -> str:
    return json.dumps({'drone': m.drone_id, 'position': list(m.position),
                       'confirmed': m.confirmed})


def decode_sighting(text: str) -> SightingMsg:
    d = json.loads(text)
    return SightingMsg(int(d['drone']), tuple(float(v) for v in d['position']),
                       bool(d['confirmed']))


def encode_tracks(m: TracksMsg) -> str:
    payload = {
        'drone': m.drone_id,
        'stamp': m.stamp,
        'tracks': [
            {
                'id': t.track_id,
                'direction': list(t.direction),
                'range_m': t.range_m,
                'range_std_m': t.range_std_m,
                'confirmed': t.confirmed,
            }
            for t in m.tracks
        ],
    }
    if m.origin is not None:
        payload['origin'] = list(m.origin)
    return json.dumps(payload)


def decode_tracks(text: str) -> TracksMsg:
    d = json.loads(text)
    origin = d.get('origin')
    tracks = tuple(
        TrackObservation(
            track_id=int(t['id']),
            direction=tuple(float(v) for v in t['direction']),
            range_m=float(t['range_m']),
            range_std_m=float(t['range_std_m']),
            confirmed=bool(t.get('confirmed', True)),
        )
        for t in d['tracks']
    )
    return TracksMsg(
        drone_id=int(d['drone']),
        stamp=float(d['stamp']),
        tracks=tracks,
        origin=None if origin is None else tuple(float(v) for v in origin),
    )


def encode_status(m: StatusMsg) -> str:
    d = {'drone': m.drone_id, 'mode': m.mode.value, 'distance_m': m.distance_m}
    if m.position is not None:
        d['position'] = list(m.position)
    return json.dumps(d)


def decode_status(text: str) -> StatusMsg:
    d = json.loads(text)
    position = d.get('position')
    return StatusMsg(int(d['drone']), Mode(d['mode']), float(d['distance_m']),
                     None if position is None else tuple(float(v) for v in position))


def encode_event(m: EventMsg) -> str:
    if m.kind not in EVENT_KINDS:
        raise ValueError(f'Unknown event {m.kind!r}; use one of {", ".join(EVENT_KINDS)}')
    return json.dumps({'drone': m.drone_id, 'kind': m.kind})


def decode_event(text: str) -> EventMsg:
    d = json.loads(text)
    if d['kind'] not in EVENT_KINDS:
        raise ValueError(f'Unknown event {d["kind"]!r}')
    return EventMsg(int(d['drone']), d['kind'])


def encode_order(order: Order) -> str:
    payload = {
        'drone': order.drone_id,
        'mode': order.mode.value,
        'target': order.target_id,
        'sector': None if order.sector is None else list(order.sector),
        'may_start': order.may_start,
    }
    if order.target_position is not None:
        payload['target_position'] = list(order.target_position)
    if order.target_velocity is not None:
        payload['target_velocity'] = list(order.target_velocity)
    if order.track_id is not None:
        payload['track_id'] = order.track_id
    if order.stamp is not None:
        payload['stamp'] = order.stamp
    return json.dumps(payload)


def decode_order(text: str) -> Order:
    d = json.loads(text)
    sector = None if d['sector'] is None else (float(d['sector'][0]), float(d['sector'][1]))
    tpos = d.get('target_position')
    tvel = d.get('target_velocity')
    tid = d.get('track_id')
    stamp = d.get('stamp')
    return Order(
        int(d['drone']),
        Mode(d['mode']),
        d['target'],
        sector,
        bool(d.get('may_start', False)),
        None if tpos is None else tuple(float(v) for v in tpos),
        None if tvel is None else tuple(float(v) for v in tvel),
        None if tid is None else int(tid),
        None if stamp is None else float(stamp),
    )

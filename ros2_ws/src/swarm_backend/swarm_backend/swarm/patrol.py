"""One defender in the surveillance plan: hold a point on the arc, sweep the camera across
the sector the base station gave it, report what it sees, and attack when told to.

  PATROL  hold the slot, sweep the sector, report sightings to the base station.
          Engagements start only on an ENGAGE order from the base station.
  ENGAGE  the attack, searching from the slot: the baseline (intercept/attack.py), or
          whatever `make_attack` gives, e.g. the MPC (intercept/mpc_attack.py)
  RETURN  fly back to the slot while still sweeping and reporting sightings, then PATROL

Call step() at the setpoint rate, apply() with each order from the base station, and
collect what to send with take_sightings() and take_events(). No ROS here: it only uses
the Drone interface, like AttackAction.

Two guards against false targets: a detection counts only when it arrived within
STALE_DETECTION_S (the detector runs during take-off, and an old message in the inbox
must not start an attack), and is_friendly() tells the ROS node to drop detections that
are where another defender is (from their status messages), so a defender never attacks
a neighbour on the arc or one flying back to its slot.
"""
import dataclasses
import math
from collections.abc import Callable

from swarm_backend.config import AttackConfig, SurveillanceConfig, Vector3
from swarm_backend.intercept.attack import AttackAction, DetectionInbox, State
from swarm_backend.swarm.base_station import Mode, Order
from swarm_backend.swarm.friendlies import friendly_for
from swarm_backend.swarm.messages import EventMsg, SightingMsg, StatusMsg, TracksMsg
from swarm_backend.px4.drone import Drone, pitch_yaw_deg, wrap_deg
from swarm_backend.swarm.arc import aim_bearing_deg, arc_points, facing_deg, slot_angles

RETURN_TOLERANCE_M = 1.5
STALE_DETECTION_S = 1.0  # no target_position this long and the run of detections is over
ENGAGE_TIMEOUT_S = 3.0  # an attack that has not seen its target by then gives up
HINT_ENGAGE_TIMEOUT_S = 15.0  # max time flying toward a predicted position without seeing it
FRIENDLY_GATE_M = 8.0  # a detection this close to another defender is that defender
FRIENDLY_MAX_AGE_S = 3.0  # positions older than this are not used (status comes at 2 Hz)


class PatrolAction:

    def __init__(self, drone: Drone, inbox: DetectionInbox, attack_config: AttackConfig,
                 config: SurveillanceConfig, slot: int, clock: Callable[[], float | None],
                 make_attack: Callable[[Vector3, AttackConfig], AttackAction] | None = None,
                 report_tracks: bool = False):
        """`slot` counts from the left of the arc (0 .. len(config.drone_ids) - 1).
        `make_attack(guard, attack_config)` gives a fresh attack for each engagement
        (default the baseline's AttackAction; intercept/mpc_attack.make_attack for the
        MPC). The attack_config it gets is this drone's: on the full circle its
        search_heading_deg is the drone's own outward direction (arc.facing_deg), with
        surveillance.face_outward or on the full circle."""
        n = len(config.drone_ids)
        self.slot_angle = slot_angles(n, config.arc_deg)[slot]
        self.heading = math.radians(config.threat_heading_deg)
        # Where the nose points at the slot and where a lost attack searches.
        self.facing = math.radians(facing_deg(config.threat_heading_deg, self.slot_angle,
                                              config.arc_deg, config.face_outward))
        if self.facing != self.heading:
            attack_config = dataclasses.replace(attack_config,
                                                search_heading_deg=math.degrees(self.facing))
        self.make_attack = make_attack or (
            lambda guard, attack: AttackAction(drone, inbox, attack, clock, guard=guard))
        self.drone = drone
        self.inbox = inbox
        self.attack_config = attack_config
        self.config = config
        self.clock = clock
        bx, by = config.base_position
        self.slot_point = arc_points((bx, by, drone.home[2] - config.altitude), self.heading,
                                     config.arc_radius, n, config.arc_deg)[slot]
        self.mode = Mode.PATROL
        self.sector: tuple[float, float] | None = None
        self.may_start = False  # kept for compatibility; engagements start only on ENGAGE order
        # Hold fire: sweep, but neither report nor attack what is seen. The scenarios set
        # it while the hostile drone climbs to its start point and waits there, so nobody
        # attacks it before its run starts.
        self.hold = False
        self.attack: AttackAction | None = None
        self.running = False
        self._phi = self.slot_angle
        self._direction = 1.0
        self._last_step: float | None = None
        self._last_position = None
        self._last_detection = -math.inf
        self._hits = 0
        self._engage_started = 0.0
        self._engage_target_id: str | None = None
        self._has_target_hint = False
        self._hint_at = 0.0
        self._contact_sent = False
        self._lost_sent = False
        self._sightings: list[SightingMsg] = []
        self._tracks: list[TracksMsg] = []
        self._report_tracks = report_tracks
        self._events: list[EventMsg] = []
        self._friends: dict[int, tuple[Vector3, float]] = {}  # id -> (position, when)

    # --- commands -----------------------------------------------------------

    def start(self) -> None:
        self.running = True
        self.mode = Mode.PATROL
        self._last_position = self.inbox.position  # whatever came before is not a sighting
        self._fly_to_slot()

    def stop(self) -> None:
        if self.attack is not None:
            self.attack.stop()
            self.attack = None
        self.running = False

    def apply(self, order: Order) -> None:
        """An order from the base station. Sending the same one again does nothing."""
        if order.drone_id != self.drone.id:
            return
        if order.mode is Mode.PATROL:
            self.sector, self.may_start = order.sector, order.may_start
        elif order.mode is Mode.ENGAGE:
            if self.mode is not Mode.ENGAGE or order.target_id != self._engage_target_id:
                self._begin_engage(order)
            elif order.target_position is not None:
                self._apply_target_hint(order)
        elif order.mode is Mode.RETURN and self.mode is not Mode.RETURN:
            self._begin_return()

    def take_sightings(self) -> list[SightingMsg]:
        out, self._sightings = self._sightings, []
        return out

    def observe_tracks(self, msg: TracksMsg, now: float) -> None:
        """Filter friendly tracks from a detector TracksMsg and queue for the base station."""
        if not self.running or self.hold or self.drone.position is None:
            return
        origin = msg.origin if msg.origin is not None else tuple(self.drone.position)
        fresh_friends = {
            fid: pos for fid, (pos, when) in self._friends.items()
            if now - when <= FRIENDLY_MAX_AGE_S
        }
        ages = {fid: now - when for fid, (_, when) in self._friends.items()
                if fid in fresh_friends}
        kept = []
        for obs in msg.tracks:
            relative = tuple(obs.range_m * c for c in obs.direction)
            if self.is_friendly(relative, now):
                continue
            if fresh_friends and friendly_for(obs.direction, obs.range_m, origin,
                                              fresh_friends, ages) is not None:
                continue
            kept.append(obs)
        if kept:
            self._tracks.append(TracksMsg(self.drone.id, msg.stamp, tuple(kept), origin))

    def take_tracks(self) -> list[TracksMsg]:
        out, self._tracks = self._tracks, []
        return out

    def take_events(self) -> list[EventMsg]:
        out, self._events = self._events, []
        return out

    def status(self) -> StatusMsg | None:
        if self.drone.position is None:
            return None
        bx, by = self.config.base_position
        return StatusMsg(self.drone.id, self.mode,
                         math.hypot(self.drone.position[0] - bx, self.drone.position[1] - by),
                         tuple(self.drone.position))

    def note_friend(self, drone_id: int, position: Vector3, now: float) -> None:
        """Where another defender is (from its status)."""
        if drone_id != self.drone.id:
            self._friends[drone_id] = (tuple(position), now)

    def is_friendly(self, relative: Vector3, now: float) -> bool:
        """Is a detection at `relative` (from this drone, world NED) another defender?"""
        if self.drone.position is None:
            return False
        world = tuple(p + r for p, r in zip(self.drone.position, relative))
        return any(now - when <= FRIENDLY_MAX_AGE_S and math.dist(world, pos) <= FRIENDLY_GATE_M
                   for pos, when in self._friends.values())

    # --- the loop -----------------------------------------------------------

    def step(self) -> None:
        now = self.clock()
        if not self.running or now is None or self.drone.position is None:
            return
        dt = 0.0 if self._last_step is None else max(0.0, now - self._last_step)
        self._last_step = now
        position = self.inbox.position
        fresh = (position is not None and position is not self._last_position
                 and now - position.received <= STALE_DETECTION_S)
        if fresh:
            self._last_position = position
            self._last_detection = now

        if self.mode is Mode.PATROL:
            self._patrol(now, dt, position if fresh else None)
        elif self.mode is Mode.ENGAGE:
            self._engage(now, position if fresh else None)
        elif self.mode is Mode.RETURN:
            self._sweep(dt)
            self._aim()
            self._handle_sighting(now, position if fresh else None)
            if self.drone.reached(RETURN_TOLERANCE_M):
                self.mode = Mode.PATROL
                self._phi, self._hits = self.slot_angle, 0
                self._events.append(EventMsg(self.drone.id, 'returned'))

    # --- modes --------------------------------------------------------------

    def _patrol(self, now: float, dt: float, fresh) -> None:
        self._sweep(dt)
        self._aim()
        self._handle_sighting(now, fresh)

    def _handle_sighting(self, now: float, fresh) -> None:
        if self._report_tracks:
            return
        if fresh is None or self.hold:
            if self.hold or now - self._last_detection > STALE_DETECTION_S:
                self._hits = 0
            return
        if self.is_friendly(fresh.value, now):
            return
        self._hits += 1
        world = tuple(p + r for p, r in zip(self.drone.position, fresh.value))
        self._sightings.append(SightingMsg(
            self.drone.id, world, self._hits >= self.config.confirmed_hits))

    def _engage(self, now: float, fresh) -> None:
        self.attack.step()
        if fresh is not None and not self._contact_sent and (
                math.hypot(*fresh.value) <= self.config.contact_m):
            self._contact_sent = True
            self._events.append(EventMsg(self.drone.id, 'contact'))
        if self._has_target_hint:
            search_timed_out = (
                now - self._hint_at > ENGAGE_TIMEOUT_S
                or now - self._engage_started > HINT_ENGAGE_TIMEOUT_S
            )
        else:
            search_timed_out = now - self._engage_started > ENGAGE_TIMEOUT_S
        gave_up = self.attack.state is State.LOST or (
            self.attack.state is State.SEARCH and search_timed_out)
        if gave_up and not self._lost_sent:
            self._lost_sent = True
            self._events.append(EventMsg(self.drone.id, 'target_lost'))

    def _begin_engage(self, order: Order | None = None) -> None:
        if self.attack is not None:
            self.attack.stop()
        if self.mode is Mode.ENGAGE and order is not None and order.target_id != self._engage_target_id:
            self.inbox.clear()
            self._last_position = None
        self.mode = Mode.ENGAGE
        self._contact_sent = self._lost_sent = False
        self._engage_started = self.clock() or 0.0
        self._engage_target_id = None if order is None else order.target_id
        self._has_target_hint = False
        self._hint_at = self._engage_started
        self.attack = self.make_attack(self.slot_point, self.attack_config)
        if order is not None and order.target_position is not None:
            self._apply_target_hint(order)
        self.attack.start()

    def _apply_target_hint(self, order: Order) -> None:
        self._has_target_hint = True
        self._hint_at = self.clock() or 0.0
        if self.attack is not None and hasattr(self.attack, 'set_target_hint'):
            self.attack.set_target_hint(order.target_position, order.target_velocity, order.stamp)

    def _begin_return(self) -> None:
        if self.attack is not None:
            self.attack.stop()
            self.attack = None
        self.inbox.clear()
        self._last_position = None
        self._hits = 0
        self._engage_target_id = None
        self._has_target_hint = False
        self.mode = Mode.RETURN
        self._fly_to_slot()

    # --- the camera -----------------------------------------------------------

    def _fly_to_slot(self) -> None:
        self.drone.set_position(*self.slot_point, yaw=self.facing)

    def _sweep(self, dt: float) -> None:
        """Move the aim point across the sector, seen from the base; hold the slot's own
        direction while there is no sector (just back, or no order yet)."""
        if self.sector is None:
            self._phi = self.slot_angle
            return
        lo, hi = self.sector
        if hi <= lo:
            self._phi = lo
            return
        self._phi = min(hi, max(lo, self._phi))
        self._phi += self._direction * self.config.sweep_deg_s * dt
        if self._phi >= hi:
            self._phi, self._direction = hi, -1.0
        elif self._phi <= lo:
            self._phi, self._direction = lo, 1.0

    def _aim(self) -> None:
        c = self.config
        bearing = aim_bearing_deg(self.drone.position, c.base_position, self.heading, self._phi,
                                  c.arc_radius + c.aim_beyond_arc)
        nose = (math.degrees(self.facing) if self.drone.attitude is None
                else pitch_yaw_deg(self.drone.attitude)[1])
        try:
            self.drone.aim_gimbal(self.attack_config.search_pitch_deg, wrap_deg(bearing - nose))
        except NotImplementedError:
            pass

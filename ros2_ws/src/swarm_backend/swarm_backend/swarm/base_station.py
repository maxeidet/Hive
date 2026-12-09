"""Bare-minimum base station: hands out patrol sectors and handles lifecycle recalls.

Patrol drones start engagements on their own (`may_start = True`, no central target
tracking, target assignment, or neighbor rotation).

  PATROL  holds its slot and sweeps its sector
  ENGAGE  attacking on its own; recalled only past the leash or on kill / lost / miss
  RETURN  flies back to its slot, then reports `on_returned`
  LOST    gone for good
"""
from dataclasses import dataclass, field
from enum import Enum

from swarm_backend.swarm.arc import DEFAULT_ARC_DEG, sectors

Vector3 = tuple[float, float, float]


class Mode(Enum):
    PATROL = 'patrol'
    ENGAGE = 'engage'
    RETURN = 'return'
    LOST = 'lost'


@dataclass(frozen=True)
class BaseConfig:
    arc_deg: float = DEFAULT_ARC_DEG
    leash_m: float = 1000.0  # an attacker further from the base than this turns back
    close_radius_m: float = 500.0
    reserve: int = 1
    resweep_delay_s: float = 10.0  # wait before a returned drone gets its sector back
    reengage_cooldown_s: float = 3.0
    base_position: tuple[float, float] = (0.0, 0.0)
    defender_speed_mps: float = 6.0
    helpers: bool = False
    switch_penalty_m: float = 25.0
    switch_lock_m: float = 50.0


@dataclass(frozen=True)
class Sighting:
    drone_id: int
    target_id: str
    time: float
    target_range_m: float
    confirmed: bool = False
    target_position: Vector3 | None = None
    target_velocity: Vector3 | None = None
    track_id: int | None = None
    stamp: float | None = None


@dataclass(frozen=True)
class Order:
    drone_id: int
    mode: Mode  # PATROL, ENGAGE or RETURN
    target_id: str | None = None
    sector: tuple[float, float] | None = None
    may_start: bool = True
    target_position: Vector3 | None = None
    target_velocity: Vector3 | None = None
    track_id: int | None = None
    stamp: float | None = None


@dataclass
class _Drone:
    slot: int
    mode: Mode = Mode.PATROL
    target: str | None = None
    back_since: float | None = None
    position: Vector3 | None = None
    distance_m: float | None = None
    cooldowns: dict[str, float] = field(default_factory=dict)


class BaseStation:
    """Minimal arc coordinator: shares patrol sectors and handles RETURN/LOST state."""

    def __init__(self, drone_ids, config: BaseConfig | None = None):
        self.config = config or BaseConfig()
        self.drones = {d: _Drone(slot) for slot, d in enumerate(sorted(drone_ids))}
        self.targets: dict[str, object] = {}
        self._sent_patrol: dict[int, tuple] = {}

    def tick(self, now: float) -> list[Order]:
        """Update patrol sectors (e.g. when a returned drone finishes resweep_delay_s)."""
        return self._finish(now, [])

    def on_sightings(self, sightings: list[Sighting], now: float) -> list[Order]:
        """Bare-minimum base station does not assign targets centrally."""
        return self._finish(now, [])

    def on_status(self, drone_id: int, distance_m: float, now: float,
                  position: Vector3 | None = None,
                  mode: Mode | None = None) -> list[Order]:
        """Track self-started engagements, update distance, and recall past the leash."""
        drone = self.drones[drone_id]
        drone.distance_m = distance_m
        if position is not None:
            drone.position = tuple(position)
        if mode is Mode.ENGAGE and drone.mode is Mode.PATROL:
            drone.mode, drone.back_since = Mode.ENGAGE, None
        orders = []
        if drone.mode is Mode.ENGAGE and distance_m > self.config.leash_m:
            orders = self._recall(drone_id)
        return self._finish(now, orders)

    def on_target_lost(self, drone_id: int, now: float) -> list[Order]:
        drone = self.drones[drone_id]
        orders = self._recall(drone_id) if drone.mode is Mode.ENGAGE else []
        return self._finish(now, orders)

    def on_hit(self, drone_id: int, now: float) -> list[Order]:
        drone = self.drones[drone_id]
        drone.mode, drone.target = Mode.LOST, None
        return self._finish(now, [])

    def on_kill(self, drone_id: int, now: float) -> list[Order]:
        drone = self.drones[drone_id]
        orders = self._recall(drone_id) if drone.mode is Mode.ENGAGE else []
        return self._finish(now, orders)

    def on_miss(self, drone_id: int, drone_alive: bool, target_inbound: bool,
                now: float) -> list[Order]:
        drone = self.drones[drone_id]
        if drone_alive:
            orders = self._recall(drone_id) if drone.mode is Mode.ENGAGE else []
        else:
            drone.mode, drone.target = Mode.LOST, None
            orders = []
        return self._finish(now, orders)

    def on_returned(self, drone_id: int, now: float) -> list[Order]:
        drone = self.drones[drone_id]
        self._sent_patrol.pop(drone_id, None)
        drone.mode, drone.back_since, drone.target = Mode.PATROL, now, None
        return self._finish(now, [])

    def on_respawned(self, drone_id: int, now: float) -> list[Order]:
        drone = self.drones[drone_id]
        self._sent_patrol.pop(drone_id, None)
        drone.mode, drone.back_since, drone.target = Mode.PATROL, None, None
        drone.distance_m = None
        drone.cooldowns.clear()
        return self._finish(now, [])

    def drop_target(self, target_id: str, now: float) -> list[Order]:
        return self._finish(now, [])

    # Internals

    def _patrol_ids(self) -> list[int]:
        return sorted(d for d, drone in self.drones.items() if drone.mode is Mode.PATROL)

    def _recall(self, drone_id: int) -> list[Order]:
        drone = self.drones[drone_id]
        drone.mode, drone.target = Mode.RETURN, None
        return [Order(drone_id, Mode.RETURN)]

    def _patrol_orders(self, now: float) -> list[Order]:
        c = self.config
        patrol = self._patrol_ids()
        sweeping = [d for d in patrol if self.drones[d].back_since is None
                    or now - self.drones[d].back_since >= c.resweep_delay_s]
        split = sectors([self.drones[d].slot for d in sweeping], c.arc_deg, len(self.drones))
        may_start = c.reserve < len(self.drones)
        orders = []
        for d in patrol:
            sector = split.get(self.drones[d].slot) if d in sweeping else None
            key = (sector, may_start)
            if self._sent_patrol.get(d) != key:
                self._sent_patrol[d] = key
                orders.append(Order(d, Mode.PATROL, sector=sector, may_start=may_start))
        for d, drone in self.drones.items():
            if drone.mode is not Mode.PATROL:
                self._sent_patrol.pop(d, None)
        return orders

    def _finish(self, now: float, orders: list[Order]) -> list[Order]:
        return orders + self._patrol_orders(now)

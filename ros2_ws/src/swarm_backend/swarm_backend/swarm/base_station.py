"""The base station's decisions: who attacks which target, who holds back, and how the
arc is shared among the drones that are left (surveillance plan, section 4).

Pure logic, no ROS. Events go in (a sighting, a status, a hit or a miss) and orders come
out, each only when it changes. The ROS node that sends the orders is a later step.

  PATROL  holds its slot and sweeps its sector
  ENGAGE  flies at its target
  RETURN  flies back to its slot, then reports `on_returned`
  LOST    gone for good

Distances are metres from the base, times are seconds on one clock.
"""
import math
from dataclasses import dataclass, field
from enum import Enum

from scipy.optimize import linear_sum_assignment

from swarm_backend.intercept.mpc import time_to_go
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
    close_radius_m: float = 500.0  # inside this, a confirmed target may take the reserve
    reserve: int = 1  # drones that stay on patrol unless the target is confirmed and close
    resweep_delay_s: float = 10.0  # wait before a returned drone gets its sector back
    reengage_cooldown_s: float = 3.0  # seconds before a recalled drone may take the same target
    base_position: tuple[float, float] = (0.0, 0.0)
    defender_speed_mps: float = 6.0  # used to check if engager can catch target before base
    helpers: bool = False  # B4: start with rule 1 (one engager per target); True enables helpers
    switch_penalty_m: float = 25.0  # extra cost (m) before rotating an active engager
    switch_lock_m: float = 50.0  # engagers within this distance of their target stay locked on


@dataclass(frozen=True)
class Sighting:
    drone_id: int
    target_id: str
    time: float
    target_range_m: float  # target to base
    confirmed: bool = False
    target_position: Vector3 | None = None
    target_velocity: Vector3 | None = None
    track_id: int | None = None
    stamp: float | None = None


@dataclass(frozen=True)
class Order:
    drone_id: int
    mode: Mode  # PATROL, ENGAGE or RETURN
    target_id: str | None = None  # ENGAGE
    sector: tuple[float, float] | None = None  # PATROL: degrees from the threat heading;
    # None = hold the slot without sweeping (just back, waiting out the delay)
    may_start: bool = False  # PATROL: deprecated (A1), kept for compatibility
    target_position: Vector3 | None = None  # ENGAGE: predicted target position, world NED
    target_velocity: Vector3 | None = None  # ENGAGE: predicted target velocity, world NED m/s
    track_id: int | None = None  # ENGAGE: this defender's ByteTrack id if it saw the target
    stamp: float | None = None  # ENGAGE: simulation time of target_position prediction


@dataclass
class _Drone:
    slot: int
    mode: Mode = Mode.PATROL
    target: str | None = None
    back_since: float | None = None
    position: Vector3 | None = None
    distance_m: float | None = None
    cooldowns: dict[str, float] = field(default_factory=dict)  # target_id -> until_time


@dataclass
class _Target:
    range_m: float
    confirmed: bool = False
    owners: list[int] = field(default_factory=list)  # [primary, optional helper]
    seen_by: dict[int, float] = field(default_factory=dict)  # drone id -> first sighting
    position: Vector3 | None = None
    velocity: Vector3 | None = None
    stamp: float | None = None
    track_ids: dict[int, int] = field(default_factory=dict)  # drone id -> local track id

    @property
    def owner(self) -> int | None:
        return self.owners[0] if self.owners else None


class BaseStation:

    def __init__(self, drone_ids, config: BaseConfig | None = None):
        self.config = config or BaseConfig()
        self.drones = {d: _Drone(slot) for slot, d in enumerate(sorted(drone_ids))}
        self.targets: dict[str, _Target] = {}
        self._sent_patrol: dict[int, tuple] = {}

    # Events. Each returns the orders that changed.

    def tick(self, now: float) -> list[Order]:
        """Call at start and regularly: serves waiting targets and ends the resweep delay."""
        return self._finish(now, [])

    def on_sightings(self, sightings: list[Sighting], now: float) -> list[Order]:
        """Reports that arrived together. The earliest wins a target; ties go to the lowest
        drone id."""
        for s in sorted(sightings, key=lambda s: (s.time, s.drone_id)):
            target = self.targets.setdefault(s.target_id, _Target(s.target_range_m))
            target.range_m = s.target_range_m
            target.confirmed = target.confirmed or s.confirmed
            if s.target_position is not None:
                target.position = s.target_position
            if s.target_velocity is not None:
                target.velocity = s.target_velocity
            if s.stamp is not None:
                target.stamp = s.stamp
            if s.track_id is not None:
                target.track_ids[s.drone_id] = s.track_id
            target.seen_by.setdefault(s.drone_id, s.time)
        return self._finish(now, [])

    def on_status(self, drone_id: int, distance_m: float, now: float,
                  position: Vector3 | None = None) -> list[Order]:
        """Update drone position/distance; an attacker past the leash turns back."""
        drone = self.drones[drone_id]
        drone.distance_m = distance_m
        if position is not None:
            drone.position = tuple(position)
        orders = []
        if drone.mode is Mode.ENGAGE and distance_m > self.config.leash_m:
            orders = self._call_off(drone_id, now)
        return self._finish(now, orders)

    def on_target_lost(self, drone_id: int, now: float) -> list[Order]:
        """The attacker no longer sees its target. The target is forgotten until it is
        sighted again."""
        drone = self.drones[drone_id]
        orders = self._call_off(drone_id, now) if drone.mode is Mode.ENGAGE else []
        return self._finish(now, orders)

    def on_hit(self, drone_id: int, now: float) -> list[Order]:
        """The attack hit: the target is gone (any helper is recalled) and the attacker is lost."""
        drone = self.drones[drone_id]
        orders = []
        if drone.target is not None:
            orders = self._destroy_target(drone.target, exclude_drone=drone_id)
        drone.mode, drone.target = Mode.LOST, None
        return self._finish(now, orders)

    def on_kill(self, drone_id: int, now: float) -> list[Order]:
        """The attacker destroyed its target and survived: the target is gone and the
        attacker (plus any helper) flies back to its slot."""
        drone = self.drones[drone_id]
        orders = []
        if drone.mode is Mode.ENGAGE and drone.target is not None:
            orders = self._destroy_target(drone.target)
        return self._finish(now, orders)

    def on_miss(self, drone_id: int, drone_alive: bool, target_inbound: bool,
                now: float) -> list[Order]:
        """A missed attack. A surviving attacker goes back; a target that is no longer on
        its way in is forgotten, otherwise it is served again (by another drone if the
        attacker is gone)."""
        drone = self.drones[drone_id]
        target_id = drone.target
        if not target_inbound and target_id is not None:
            orders = self._destroy_target(
                target_id, exclude_drone=None if drone_alive else drone_id)
            if not drone_alive:
                drone.mode, drone.target = Mode.LOST, None
            return self._finish(now, orders)
        if drone_alive:
            orders = self._recall(drone_id)
        else:
            self._release(drone_id)
            drone.mode = Mode.LOST
            orders = []
        return self._finish(now, orders)

    def on_returned(self, drone_id: int, now: float) -> list[Order]:
        drone = self.drones[drone_id]
        self._sent_patrol.pop(drone_id, None)  # tell it its sector again
        drone.mode, drone.back_since = Mode.PATROL, now
        return self._finish(now, [])

    def on_respawned(self, drone_id: int, now: float) -> list[Order]:
        """A crashed defender was started again (the scenarios do it between runs), also
        one counted as LOST: it patrols its sector again at once, and the arc is shared
        out among all the patrolling drones again."""
        drone = self.drones[drone_id]
        target_id = drone.target
        self._release(drone_id)
        if target_id is not None and target_id in self.targets and not self.targets[target_id].owners:
            self.targets.pop(target_id, None)
        self._sent_patrol.pop(drone_id, None)
        drone.mode, drone.back_since = Mode.PATROL, None
        drone.distance_m = None
        drone.cooldowns.clear()
        return self._finish(now, [])

    def drop_target(self, target_id: str, now: float) -> list[Order]:
        """The target left (out of range, landed). Its attackers go back."""
        orders = self._destroy_target(target_id)
        return self._finish(now, orders)

    # Internals

    def _patrol_ids(self) -> list[int]:
        return sorted(d for d, drone in self.drones.items() if drone.mode is Mode.PATROL)

    def _available_ids(self) -> list[int]:
        """Defenders in PATROL or RETURN that are not past the leash."""
        return sorted(
            d for d, drone in self.drones.items()
            if drone.mode in (Mode.PATROL, Mode.RETURN)
            and (drone.distance_m is None or drone.distance_m <= self.config.leash_m))

    def _recall(self, drone_id: int) -> list[Order]:
        self._release(drone_id)
        self.drones[drone_id].mode = Mode.RETURN
        return [Order(drone_id, Mode.RETURN)]

    def _destroy_target(self, target_id: str, exclude_drone: int | None = None) -> list[Order]:
        target = self.targets.pop(target_id, None)
        if target is None:
            return []
        orders = []
        for oid in list(target.owners):
            if oid == exclude_drone:
                continue
            self.drones[oid].target = None
            self.drones[oid].mode = Mode.RETURN
            orders.append(Order(oid, Mode.RETURN))
        return orders

    def _call_off(self, drone_id: int, cooldown_now: float | None = None) -> list[Order]:
        target_id = self.drones[drone_id].target
        if cooldown_now is not None and target_id is not None and self.config.reengage_cooldown_s > 0:
            self.drones[drone_id].cooldowns[target_id] = cooldown_now + self.config.reengage_cooldown_s
        orders = self._recall(drone_id)
        if target_id is not None and target_id in self.targets and not self.targets[target_id].owners:
            self.targets.pop(target_id, None)
        return orders

    def _release(self, drone_id: int) -> None:
        drone = self.drones[drone_id]
        target = self.targets.get(drone.target) if drone.target is not None else None
        if target is not None and drone_id in target.owners:
            target.owners.remove(drone_id)
        drone.target = None

    def _may_take(self, target: _Target, available_count: int) -> bool:
        c = self.config
        if available_count > c.reserve:
            return True
        return available_count > 0 and target.confirmed and target.range_m <= c.close_radius_m

    def _eligible_for(self, target_id: str, candidates: list[int], now: float) -> list[int]:
        return [d for d in candidates if now >= self.drones[d].cooldowns.get(target_id, -math.inf)]

    def _pick_defender(self, target_id: str, target: _Target, eligible: list[int]) -> int:
        seen = sorted((t, d) for d, t in target.seen_by.items() if d in eligible)
        if seen:
            return seen[0][1]
        if target.position is not None:
            return min(
                eligible,
                key=lambda d: (
                    math.dist(self.drones[d].position, target.position)
                    if self.drones[d].position is not None else math.inf,
                    d,
                ))
        return eligible[0]

    def _target_is_urgent(self, target: _Target, now: float) -> bool:
        """True if `target` has one engager and would reach the base before that engager catches it."""
        if len(target.owners) != 1 or target.position is None or target.velocity is None:
            return False
        engager = self.drones[target.owners[0]]
        if engager.position is None:
            return False
        dt = 0.0 if target.stamp is None else max(0.0, now - target.stamp)
        pos = tuple(target.position[i] + target.velocity[i] * dt for i in range(3))
        vel = target.velocity
        bx, by = self.config.base_position
        dx, dy = pos[0] - bx, pos[1] - by
        dist = math.hypot(dx, dy)
        if dist < 1e-3:
            t_base = 0.0
        else:
            closing = -(dx * vel[0] + dy * vel[1]) / dist
            if closing <= 0.1:
                return False
            t_base = dist / closing
        t_catch = time_to_go(engager.position, pos, vel, self.config.defender_speed_mps)
        return t_catch is None or t_catch > t_base

    def _assign(self, drone_id: int, target_id: str, now: float) -> Order:
        target = self.targets[target_id]
        target.owners.append(drone_id)
        drone = self.drones[drone_id]
        drone.mode, drone.target, drone.back_since = Mode.ENGAGE, target_id, None
        return self._engage_order(drone_id, target_id, now)

    def _steal_helper(self, target_id: str, target: _Target, now: float) -> Order | None:
        """Reassign a helper from a target with 2 owners to an unserved target."""
        donor_targets = [
            (1 if self._target_is_urgent(t, now) else 0, -t.range_m, tid, t)
            for tid, t in self.targets.items()
            if tid != target_id and len(t.owners) >= 2
        ]
        if not donor_targets:
            return None
        # Prefer taking a helper from a non-urgent target, furthest from base first.
        donor_targets.sort()
        for urgent_flag, _, donor_tid, donor_target in donor_targets:
            helpers = self._eligible_for(target_id, [donor_target.owners[-1]], now)
            if not helpers:
                continue
            helper_id = helpers[0]
            donor_target.owners.remove(helper_id)
            return self._assign(helper_id, target_id, now)
        return None

    def _target_position(self, target: _Target, now: float) -> Vector3 | None:
        if target.position is None:
            return None
        if target.velocity is None or target.stamp is None:
            return target.position
        dt = max(0.0, now - target.stamp)
        return tuple(target.position[i] + target.velocity[i] * dt for i in range(3))

    def _can_rotate_assign(self, now: float) -> bool:
        """True when all active targets and non-LOST within-leash drones have positions."""
        active_targets = [t for t in self.targets.values() if t.range_m <= self.config.leash_m]
        if not active_targets:
            return False
        if any(self._target_position(t, now) is None for t in active_targets):
            return False
        drones = [
            d for d in self.drones.values()
            if d.mode is not Mode.LOST
            and (d.distance_m is None or d.distance_m <= self.config.leash_m)
        ]
        return all(d.position is not None for d in drones)

    def _dispatch(self, now: float) -> list[Order]:
        """Assign one engager per target first (rotating engagers when closer), then helpers."""
        if self._can_rotate_assign(now):
            return self._dispatch_optimal(now)
        return self._dispatch_greedy(now)

    def _dispatch_greedy(self, now: float) -> list[Order]:
        """Fallback assignment when positions are unknown (legacy / unit tests without positions)."""
        orders: list[Order] = []
        waiting = sorted((t.range_m, tid) for tid, t in self.targets.items()
                         if not t.owners and t.range_m <= self.config.leash_m)
        for _, target_id in waiting:
            target = self.targets[target_id]
            available = self._available_ids()
            eligible = self._eligible_for(target_id, available, now)
            if self._may_take(target, len(available)) and eligible:
                drone_id = self._pick_defender(target_id, target, eligible)
                orders.append(self._assign(drone_id, target_id, now))
            elif self.config.helpers:
                stolen = self._steal_helper(target_id, target, now)
                if stolen is not None:
                    orders.append(stolen)

        if self.config.helpers:
            orders += self._dispatch_helpers(now)
        return orders

    def _dispatch_optimal(self, now: float) -> list[Order]:
        """Min-distance 1-to-1 assignment across free and rotatable defenders (allows neighbor
        rotation so a distant defender does not fly across the map)."""
        c = self.config
        active_drones = sorted(
            did for did, d in self.drones.items()
            if d.mode in (Mode.PATROL, Mode.RETURN, Mode.ENGAGE)
            and (d.distance_m is None or d.distance_m <= c.leash_m)
        )
        max_non_reserve = max(0, len(active_drones) - c.reserve)

        # Snapshot current primary assignments so we only emit orders that change.
        prev_target = {did: self.drones[did].target for did in active_drones}
        prev_mode = {did: self.drones[did].mode for did in active_drones}

        # Identify engagers already within switch_lock_m of their target: they stay locked.
        locked_drones: dict[int, str] = {}
        locked_targets: set[str] = set()
        for did in active_drones:
            drone = self.drones[did]
            if drone.mode is not Mode.ENGAGE or drone.target is None:
                continue
            t = self.targets.get(drone.target)
            if t is None or t.range_m > c.leash_m:
                continue
            # Only lock the primary owner; helpers can be reassigned if needed.
            if t.owners and t.owners[0] != did:
                continue
            tpos = self._target_position(t, now)
            if tpos is not None and math.dist(drone.position, tpos) <= c.switch_lock_m:
                locked_drones[did] = drone.target
                locked_targets.add(drone.target)

        # Choose which targets get a primary engager under the reserve rule (closest to base first).
        chosen_targets: list[str] = list(locked_targets)
        all_targets = sorted(
            (t.range_m, tid) for tid, t in self.targets.items()
            if t.range_m <= c.leash_m and tid not in locked_targets
        )
        for _, tid in all_targets:
            t = self.targets[tid]
            if len(chosen_targets) >= len(active_drones):
                break
            if len(chosen_targets) < max_non_reserve or (
                    t.confirmed and t.range_m <= c.close_radius_m):
                chosen_targets.append(tid)

        pool_targets = [tid for tid in chosen_targets if tid not in locked_targets]
        pool_drones = [did for did in active_drones if did not in locked_drones]

        # Clear rotatable / helper target links cleanly before applying the optimal matching.
        for tid in list(self.targets):
            t = self.targets[tid]
            t.owners = [d for d in t.owners if d in locked_drones and locked_drones[d] == tid]
        for did in pool_drones:
            self.drones[did].target = None

        assignments: dict[int, str] = dict(locked_drones)
        if pool_drones and pool_targets:
            big = 1e9
            cost = [[big] * len(pool_targets) for _ in pool_drones]
            for i, did in enumerate(pool_drones):
                drone = self.drones[did]
                for j, tid in enumerate(pool_targets):
                    if now < drone.cooldowns.get(tid, -math.inf):
                        continue
                    t = self.targets[tid]
                    tpos = self._target_position(t, now)
                    dist = math.dist(drone.position, tpos)
                    val = dist
                    if prev_target[did] != tid:
                        val += c.switch_penalty_m
                    if did in t.seen_by:
                        val -= 10.0
                    cost[i][j] = val
            rows, cols = linear_sum_assignment(cost)
            for r, col in zip(rows, cols):
                if cost[r][col] >= big * 0.5:
                    continue
                did = pool_drones[r]
                tid = pool_targets[col]
                assignments[did] = tid

        orders: list[Order] = []
        # Apply primary assignments.
        for did, tid in sorted(assignments.items()):
            drone = self.drones[did]
            target = self.targets[tid]
            if did not in target.owners:
                target.owners.append(did)
            drone.mode, drone.target, drone.back_since = Mode.ENGAGE, tid, None
            if prev_mode[did] is not Mode.ENGAGE or prev_target[did] != tid:
                orders.append(self._engage_order(did, tid, now))

        # Any previously engaged drone not assigned a primary target becomes available (RETURN)
        # unless picked up as a helper below.
        unassigned_engaged = [
            did for did in pool_drones
            if did not in assignments and prev_mode[did] is Mode.ENGAGE
        ]
        for did in unassigned_engaged:
            self.drones[did].mode = Mode.RETURN

        if c.helpers:
            orders += self._dispatch_helpers(now)

        # Emit RETURN for any previously engaged drone that still has no target after helpers.
        for did in unassigned_engaged:
            if self.drones[did].target is None:
                orders.append(Order(did, Mode.RETURN))
        return orders

    def _dispatch_helpers(self, now: float) -> list[Order]:
        """Phase 2 (B4): assign one helper per confirmed target when all are served or urgent."""
        orders: list[Order] = []
        all_served = not any(
            not t.owners and t.range_m <= self.config.leash_m
            for t in self.targets.values()
        )
        candidates = []
        for tid, t in self.targets.items():
            if len(t.owners) != 1 or not t.confirmed or t.range_m > self.config.leash_m:
                continue
            urgent = self._target_is_urgent(t, now)
            if urgent or all_served:
                candidates.append((0 if urgent else 1, t.range_m, tid))
        candidates.sort()
        for _, _, target_id in candidates:
            target = self.targets[target_id]
            available = self._available_ids()
            if not self._may_take(target, len(available)):
                continue
            eligible = self._eligible_for(target_id, available, now)
            if not eligible:
                continue
            drone_id = self._pick_defender(target_id, target, eligible)
            orders.append(self._assign(drone_id, target_id, now))
        return orders

    def _engage_order(self, drone_id: int, target_id: str, now: float) -> Order:
        target = self.targets[target_id]
        pos = target.position
        stamp = target.stamp
        if pos is not None and target.velocity is not None and stamp is not None:
            dt = max(0.0, now - stamp)
            pos = tuple(pos[i] + target.velocity[i] * dt for i in range(3))
            stamp = now
        return Order(
            drone_id=drone_id,
            mode=Mode.ENGAGE,
            target_id=target_id,
            target_position=pos,
            target_velocity=target.velocity,
            track_id=target.track_ids.get(drone_id),
            stamp=stamp,
        )

    def _patrol_orders(self, now: float) -> list[Order]:
        c = self.config
        patrol = self._patrol_ids()
        sweeping = [d for d in patrol if self.drones[d].back_since is None
                    or now - self.drones[d].back_since >= c.resweep_delay_s]
        split = sectors([self.drones[d].slot for d in sweeping], c.arc_deg, len(self.drones))
        may_start = False  # base station gives every engagement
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
        orders = orders + self._dispatch(now)
        return orders + self._patrol_orders(now)

"""The base station's message handling, without ROS: what the defenders report goes in,
orders come out (surveillance plan, sections 3 and 4). nodes/base_station_node.py runs it
on ROS topics; the scenarios' fast simulation calls it directly.

Times are when a message arrives, on whatever clock the caller uses. A defender that has
not reported for `status_timeout_s` is counted as lost. A `kill` event (sent by the
scenario's referee, which scores hits from the truth) means the attacker destroyed its
target and survives: the target is forgotten and the attacker flies back to its slot. A
`contact` from an attacker (its detector saw the target within contact_m) is only logged:
the base station does not see the hostile drone itself, and a miss is not detected on
real drones yet. A `respawned` event (a crashed defender started again by the scenario) puts
the drone back on patrol, even one counted as lost.
"""
from collections.abc import Callable

from swarm_backend.config import SurveillanceConfig
from swarm_backend.swarm.base_station import BaseConfig, BaseStation, Mode, Order, Sighting
from swarm_backend.swarm.messages import EventMsg, SightingMsg, StatusMsg, TracksMsg
from swarm_backend.swarm.association import TargetAssociator
from swarm_backend.swarm.target_tracker import TargetTracker


class Dispatcher:

    def __init__(self, config: SurveillanceConfig,
                 log: Callable[[str, str], None] = lambda level, text: None,
                 defender_speed_mps: float = 6.0):
        """`log(level, text)`, level 'info' or 'warning'."""
        self.config = c = config
        self.log = log
        self.station = BaseStation(c.drone_ids, BaseConfig(
            arc_deg=c.arc_deg, leash_m=c.leash_m, close_radius_m=c.close_radius_m,
            reserve=c.reserve, resweep_delay_s=c.resweep_delay_s,
            base_position=c.base_position, defender_speed_mps=defender_speed_mps,
            helpers=c.helpers, switch_penalty_m=c.switch_penalty_m,
            switch_lock_m=c.switch_lock_m))
        self.associator = TargetAssociator(c.gate_m, c.track_expiry_s)
        self.tracker = TargetTracker(expiry_s=c.track_expiry_s, base_position=c.base_position)
        self.orders: dict[int, Order] = {}  # the latest order to each drone
        self.last_heard = {d: None for d in c.drone_ids}

    def start(self, now: float) -> list[Order]:
        return self._record(self.station.tick(now))

    def on_sighting(self, s: SightingMsg, now: float) -> list[Order]:
        self.last_heard[s.drone_id] = now
        bx, by = self.config.base_position
        target_id = self.associator.identify(s.position, now)
        distance = ((s.position[0] - bx) ** 2 + (s.position[1] - by) ** 2) ** 0.5
        return self._record(self.station.on_sightings(
            [Sighting(s.drone_id, target_id, now, distance, s.confirmed, s.position)], now))

    def _engaged_targets(self) -> set[str]:
        return {tid for tid, t in self.station.targets.items() if t.owners}

    def on_tracks(self, msg: TracksMsg, now: float) -> list[Order]:
        self.last_heard[msg.drone_id] = now
        orders = []
        keep = self._engaged_targets()
        for tid in self.tracker.prune(now, keep=keep):
            orders += self.station.drop_target(tid, now)
        if msg.origin is None or not msg.tracks:
            return self._record(orders)
        bx, by = self.config.base_position
        tracks = self.tracker.update(msg, received=now, keep=keep)
        sightings = []
        for track in tracks:
            pos, vel = track.estimate(msg.stamp)
            distance = ((pos[0] - bx) ** 2 + (pos[1] - by) ** 2) ** 0.5
            sightings.append(Sighting(
                msg.drone_id, track.target_id, msg.stamp, distance, track.confirmed,
                target_position=pos, target_velocity=vel,
                track_id=track.drone_track_ids.get(msg.drone_id), stamp=msg.stamp))
        orders += self.station.on_sightings(sightings, now)
        return self._record(orders)

    def on_status(self, s: StatusMsg, now: float) -> list[Order]:
        self.last_heard[s.drone_id] = now
        orders = self.station.on_status(s.drone_id, s.distance_m, now, position=s.position)
        # A drone that turned on a target by itself (decision 6) but was not given it.
        recall = Order(s.drone_id, Mode.RETURN)
        if (s.mode is Mode.ENGAGE and self.station.drones[s.drone_id].mode is not Mode.ENGAGE
                and self.orders.get(s.drone_id) != recall):
            orders.append(recall)
        return self._record(orders)

    def on_event(self, e: EventMsg, now: float) -> list[Order]:
        self.last_heard[e.drone_id] = now
        if e.kind == 'respawned':  # also for a drone counted as lost: it is back
            target = self.station.drones[e.drone_id].target
            if target is not None:
                self.associator.forget(target)
                self.tracker.forget(target)
            self.log('info', f'drone {e.drone_id} respawned: back on patrol')
            return self._record(self.station.on_respawned(e.drone_id, now))
        if self.station.drones[e.drone_id].mode is Mode.LOST:
            return []
        if e.kind == 'kill':
            target = self.station.drones[e.drone_id].target
            if target is not None:
                self.associator.forget(target)
                self.tracker.forget(target)
            self.log('info', f'drone {e.drone_id} killed its target: returning to its slot')
            orders = self.station.on_kill(e.drone_id, now)
        elif e.kind == 'contact':
            self.log('info', f'drone {e.drone_id} made contact')
            orders = []
        elif e.kind == 'target_lost':
            orders = self.station.on_target_lost(e.drone_id, now)
        else:
            orders = self.station.on_returned(e.drone_id, now)
        return self._record(orders)

    def tick(self, now: float) -> list[Order]:
        """The base station's own clock: lost defenders and timed rules."""
        orders = []
        for drone_id, heard in self.last_heard.items():
            silent = heard is not None and now - heard > self.config.status_timeout_s
            if silent and self.station.drones[drone_id].mode is not Mode.LOST:
                self.log('warning', f'No word from drone {drone_id} for '
                                    f'{self.config.status_timeout_s:.0f} s: counted as lost')
                orders += self.station.on_hit(drone_id, now)
        for tid in self.tracker.prune(now, keep=self._engaged_targets()):
            orders += self.station.drop_target(tid, now)
        orders += self.station.tick(now)
        recorded = self._record(orders)
        self._refresh_engage_orders(now)
        return recorded

    def _refresh_engage_orders(self, now: float) -> None:
        """Keep stored ENGAGE orders fresh with the latest Kalman prediction for 1 Hz resends."""
        for drone_id, drone in self.station.drones.items():
            if drone.mode is not Mode.ENGAGE or drone.target is None:
                continue
            track = self.tracker.get(drone.target)
            if track is None:
                continue
            sim_t = track.time + max(0.0, now - track.last_received)
            pos, vel = track.estimate(sim_t)
            self.orders[drone_id] = Order(
                drone_id=drone_id,
                mode=Mode.ENGAGE,
                target_id=drone.target,
                target_position=pos,
                target_velocity=vel,
                track_id=track.drone_track_ids.get(drone_id),
                stamp=sim_t,
            )

    def _record(self, orders: list[Order]) -> list[Order]:
        for order in orders:
            self.orders[order.drone_id] = order
            if order.mode is not Mode.PATROL:
                self.log('info', f'drone {order.drone_id}: {order.mode.value.upper()}'
                                 + (f' {order.target_id}' if order.target_id else ''))
        return orders

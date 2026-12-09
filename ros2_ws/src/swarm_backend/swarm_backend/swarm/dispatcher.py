"""Bare-minimum base-station message handler (ROS-free).

Tracks silent defenders and routes lifecycle events (`status`, `kill`, `target_lost`,
`returned`, `respawned`) to `BaseStation` without central target tracking or assignment.
"""
from collections.abc import Callable

from swarm_backend.config import SurveillanceConfig
from swarm_backend.swarm.base_station import BaseConfig, BaseStation, Mode, Order
from swarm_backend.swarm.messages import EventMsg, SightingMsg, StatusMsg, TracksMsg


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
            base_position=c.base_position, defender_speed_mps=defender_speed_mps))
        self.orders: dict[int, Order] = {}
        self.last_heard = {d: None for d in c.drone_ids}

    def start(self, now: float) -> list[Order]:
        return self._record(self.station.tick(now))

    def on_sighting(self, s: SightingMsg, now: float) -> list[Order]:
        self.last_heard[s.drone_id] = now
        return []

    def on_tracks(self, msg: TracksMsg, now: float) -> list[Order]:
        self.last_heard[msg.drone_id] = now
        return []

    def on_status(self, s: StatusMsg, now: float) -> list[Order]:
        self.last_heard[s.drone_id] = now
        return self._record(self.station.on_status(
            s.drone_id, s.distance_m, now, position=s.position, mode=s.mode))

    def on_event(self, e: EventMsg, now: float) -> list[Order]:
        self.last_heard[e.drone_id] = now
        if e.kind == 'respawned':
            self.log('info', f'drone {e.drone_id} respawned: back on patrol')
            return self._record(self.station.on_respawned(e.drone_id, now))
        if self.station.drones[e.drone_id].mode is Mode.LOST:
            return []
        if e.kind == 'kill':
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
        """The base station's own clock: lost defenders and sector resweep delay."""
        orders = []
        for drone_id, heard in self.last_heard.items():
            silent = heard is not None and now - heard > self.config.status_timeout_s
            if silent and self.station.drones[drone_id].mode is not Mode.LOST:
                self.log('warning', f'No word from drone {drone_id} for '
                                    f'{self.config.status_timeout_s:.0f} s: counted as lost')
                orders += self.station.on_hit(drone_id, now)
        orders += self.station.tick(now)
        return self._record(orders)

    def _record(self, orders: list[Order]) -> list[Order]:
        for order in orders:
            self.orders[order.drone_id] = order
            if order.mode is not Mode.PATROL:
                self.log('info', f'drone {order.drone_id}: {order.mode.value.upper()}'
                                 + (f' {order.target_id}' if order.target_id else ''))
        return orders

"""Offline preview of the operator UI: the real page and HTTP handler, but no ROS and no
simulation. A few made-up drones circle the base, and the search sector and the map area
can be set as in the real UI (they are only kept in memory). For working on the page
without the container.

Run on the host, from ros2_ws/src/swarm_backend:

    python3 -m swarm_backend.ui.preview [--port 8091] [--drones 3]

Then open http://localhost:8091. --show-photo draws ui/static/map.png under it.
"""
import argparse
import math
import sys
import tempfile
import threading
import time
import types
from http.server import ThreadingHTTPServer
from pathlib import Path

try:
    import yaml  # noqa: F401  (operator_ui -> config imports it; the preview never reads a config)
except ImportError:
    sys.modules['yaml'] = types.ModuleType('yaml')

from swarm_backend.explore.area import DEFAULT_STOP_PCT  # noqa: E402
from swarm_backend.explore.cube_colors import encode, height_color  # noqa: E402
from swarm_backend.ui.cubes import CubeStore  # noqa: E402
from swarm_backend.ui.map_library import CachedView, MapLibrary  # noqa: E402
from swarm_backend.nodes.operator_ui import STATIC_DIR, make_handler  # noqa: E402
from swarm_backend.ui.model import (EventLog, MapArea, SearchArea, background,  # noqa: E402
                                   split_stop_coverage, update_map_area, update_search_area)


def made_up_cubes(n: int) -> bytes:
    """About n cubes: ground around (north 30, east 30) with a road, and trees; the half of it
    towards the east has not been seen by the camera."""
    import numpy as np
    side = max(4, int(math.sqrt(n * 0.6)))
    g = np.stack(np.meshgrid(np.arange(side), np.arange(side)), -1).reshape(-1, 2)
    ground = np.column_stack([g, np.zeros(len(g), int)])
    rgb = np.tile([88, 118, 62], (len(g), 1))
    rgb[abs(g[:, 1] - side // 3) < 8] = (120, 116, 108)
    rng = np.random.default_rng(3)
    trees = [ground]
    colors = [rgb]
    while sum(map(len, trees)) < n:
        h, r = int(rng.integers(12, 40)), 6
        p = rng.integers(-r, r + 1, (500, 3))
        p = np.unique(p[(p ** 2).sum(axis=1) <= r * r], axis=0) + [*rng.integers(0, side, 2), h]
        trunk = np.array([[p[0, 0] + r, p[0, 1], z] for z in range(1, h)])
        trees += [p, trunk]
        colors += [np.tile([46, 92, 40], (len(p), 1)), np.tile([96, 70, 44], (len(trunk), 1))]
    keys, first = np.unique(np.concatenate(trees) + [120 - side // 2, 120 - side // 2, 0],
                            axis=0, return_index=True)
    rgb, seen = np.concatenate(colors)[first], keys[:, 0] < 120
    rgb[~seen] = height_color(keys[~seen, 2] * 0.25)
    return encode(1, True, keys, rgb, seen, np.zeros((0, 3), int))


class PreviewUi:
    """Stands in for OperatorUi: same state() and setters, made-up drones."""

    def __init__(self, drones: int, cubes: int = 5000, show_photo: bool = False,
                 data_dir: Path | None = None):
        self.show_photo = show_photo
        # The map choice works on a folder of its own (an empty temporary one by default).
        self.maps = MapLibrary(data_dir or Path(tempfile.mkdtemp(prefix='hive_preview_maps_')))
        self._maps_view = CachedView(self.maps, ttl_s=0.0)
        self.map_chosen = False
        self.cubes = CubeStore()
        self.cubes.apply(made_up_cubes(cubes))
        self.area = SearchArea(45.0, 90.0, 150.0)
        self.map_area = MapArea()
        self.stop_pct = DEFAULT_STOP_PCT
        self.n = drones
        self.events = EventLog()
        self.started = time.monotonic()
        self._lock = threading.Lock()
        for i in range(drones):
            self.events.add(0.0, 'fleet', f'Drone {i} taking off', drone=i)

    def _drone(self, i: int, t: float) -> dict:
        radius, speed = 30.0 + 25.0 * i, 3.0
        a = t * speed / radius + i * 2 * math.pi / max(self.n, 1)
        heading = (math.degrees(a) + 90.0) % 360.0  # flying round, anticlockwise seen from above
        return {'id': i, 'north': radius * math.cos(a), 'east': -radius * math.sin(a),
                'altitude': 15.0 + 3 * i, 'speed': speed, 'heading_deg': (360.0 - heading) % 360.0,
                'gimbal_heading_deg': (self.area.heading_deg + 40 * math.sin(t / 3 + i)) % 360.0,
                'gimbal_pitch_deg': -20.0, 'age_s': 0.1, 'armed': True, 'nav_state': 'OFFBOARD',
                'status': 'searching', 'hostile': False, 'attack': None, 'detection': None,
                'attack_state': None}

    def state(self, events_after: int = 0) -> dict:
        t = time.monotonic() - self.started
        with self._lock:
            return {'search_area': self.area.to_dict(), 'map_area': self.map_area.to_dict(),
                    'stop_coverage_pct': self.stop_pct,
                    'maps': {'chosen': self.map_chosen, **self._maps_view.get()},
                    'drones': [self._drone(i, t) for i in range(self.n)],
                    'explore': {'connected': False, 'status': None},
                    'map': background(STATIC_DIR, self.show_photo), 'events': self.events.after(events_after),
                    'uptime_s': round(t, 1)}

    def set_search_area(self, data: dict) -> SearchArea:
        with self._lock:
            self.area = update_search_area(self.area, data)
            self.events.add(time.monotonic() - self.started, 'operator',
                            f'Search sector revision {self.area.revision}')
            return self.area

    def set_map_area(self, data: dict) -> MapArea:
        data, stop_pct = split_stop_coverage(data)
        if not self.map_chosen and (data.get('circle') or data.get('points')):
            raise ValueError('Choose a map first: continue the last one, a blank one or a saved one')
        with self._lock:
            self.map_area = m = update_map_area(self.map_area, data)
            if stop_pct is not None:
                self.stop_pct = stop_pct
            self.events.add(time.monotonic() - self.started, 'operator',
                            f'Map area revision {m.revision}' if m.shape else 'Map area cleared',
                            detail=m.describe())
            return m

    def choose_map(self, data: dict) -> dict:
        with self._lock:
            text, colors = self.maps.choose(data)
            self.map_chosen = True
            self.events.add(time.monotonic() - self.started, 'operator', text)
        if data.get('choice') == 'blank':
            self.cubes.clear()
        elif colors is not None:
            self.cubes.load(colors)
        # 'continue' with no saved map keeps the made-up cubes, to have something to look at.
        return {'detail': text}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--port', type=int, default=8091)
    parser.add_argument('--drones', type=int, default=3, help='made-up drones circling the base')
    parser.add_argument('--cubes', type=int, default=5000, help='made-up cubes of a 3D map')
    parser.add_argument('--show-photo', action='store_true', help='draw the aerial photo')
    parser.add_argument('--data', type=Path, default=None,
                        help='folder with a working map and data/maps/ to choose between '
                             '(default: an empty temporary one)')
    args = parser.parse_args(argv)
    server = ThreadingHTTPServer(('127.0.0.1', args.port), make_handler(PreviewUi(args.drones, args.cubes, args.show_photo, args.data)))
    server.daemon_threads = True
    print(f'Operator UI preview (no ROS) on http://localhost:{args.port}. Ctrl-C stops it.',
          flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())

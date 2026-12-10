"""Operator UI (`mount-backend.sh ui`): a web page that shows where the drones are and
where their gimbal cameras look, and lets the operator set the search area.

It never commands a drone. It only listens to the PX4 topics of every drone in
swarm.yaml (and their detection and attack state and status topics), and publishes the
search area on /base/search_area for whoever plans the search (std_msgs/String, JSON with
the fields of ui.model.SearchArea, latched: a node that starts later still gets the last
one).

The Map area tab lets the operator draw the area a drone should scan into the 3D map
(POST /api/map_area). Send publishes it as a start command on /explore/command, and Clear as
a stop, for the exploration node (`mount-backend.sh explorenode`, explore/area.py), which
flies it with DAEP. The page shows what that node says on /explore/status. Without the node
running the area is only stored.

At startup it loads the last saved 3D map (data/map_colors.npz, --map-colors), so the page
shows it before any mapping run; a run that starts replaces it with its own, which begins
from the same file. Before the first area is sent the operator chooses which map to work on
(POST /api/map_choice): continue the last one, start a blank one, or load one of the saved
maps in data/maps/ (ui/map_library.py, which keeps the replaced map there).

    python3 -m swarm_backend.nodes.operator_ui --config <swarm.yaml> [--port 8090]
        [--record auto|DIR|FILE.jsonl]

Open http://localhost:8090 on the host (the container publishes the port).

--record also saves what the page shows, stamped with Gazebo's simulation time, for the demo
videos: the screen film of the UI is put on sim time with it, and the camera labels read it
(ui/replay.py, recording/README.md). `auto` = ui.jsonl in the newest data/recordings/<run>/
(made by start-stellar.sh --record or `mount-backend.sh restart --record`).
"""
import argparse
import json
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from swarm_backend.config import DroneConfig, default_config_path, load_config
from swarm_backend.explore.area import COMMAND_TOPIC as EXPLORE_COMMAND_TOPIC
from swarm_backend.scenarios import guard_command
from swarm_backend.explore.area import STATUS_TOPIC as EXPLORE_STATUS_TOPIC
from swarm_backend.explore.area import DEFAULT_STOP_PCT, FINISHED, area_command
from swarm_backend.ui.cubes import CubeStore
from swarm_backend.ui.map_library import CachedView, MapLibrary
from swarm_backend.ui.model import (CAMERA_HFOV_DEG, EventLog, MapArea, SearchArea, attack_view,
                                   background, drone_home, drone_models, drone_status, drone_view,
                                   sdf_origin,
                                   split_stop_coverage, update_map_area, update_search_area,
                                   world_origin)
from swarm_backend.ui.replay import Recorder

SEARCH_AREA_TOPIC = '/base/search_area'
RECORD_HZ = 10.0  # --record: UI states per second (wall clock), each stamped with sim time
RECORDINGS = Path('/workspace/data/recordings')  # /workspace = the repo; one folder per run
STATIC_DIR = Path(__file__).resolve().parent.parent / 'ui' / 'static'
DETECTION_FRESH_S = 2.0  # a detection older than this is not shown
ATTACK_STATE_FRESH_S = 3.0  # the attack node repeats its state every second
STALE_S = 2.0  # no PX4 message for this long: status 'no link' (as STALE_S in index.html)
EVENT_RATE_HZ = 5.0  # how often the event log compares the drones with how they were
WORLDS_DIR = Path('/opt/px4-gazebo/share/gz/worlds')  # where the start scripts put the worlds
WORLD_POLL_S = 5.0  # how often to check which world runs (it changes on mount-backend.sh restart)


class DroneMonitor:
    """Read-only view of one PX4 drone: odometry, status, gimbal and its detections."""

    def __init__(self, node, config: DroneConfig, hostile: bool = False):
        """`hostile`: a hostile drone of the simulation. It has no gimbal, detector or attack
        node, so only its PX4 position and status are subscribed to."""
        from geometry_msgs.msg import PointStamped
        from std_msgs.msg import String
        from px4_msgs.msg import (GimbalDeviceAttitudeStatus, VehicleLocalPosition,
                                  VehicleOdometry, VehicleStatus)

        from swarm_backend.intercept.attack import STATE_TOPIC, STATUS_TOPIC
        from swarm_backend.intercept.detection import POSITION_TOPIC, topic
        from swarm_backend.px4.px4_drone import PX4_OUT_QOS
        from swarm_backend.px4.topics import PX4Topics

        self.id = config.id
        self.spawn = config.spawn_ned
        self.ref = None  # (lat, lon) where PX4's local frame starts, once PX4 knows it
        self.origin = None  # (lat, lon) of world NED (0, 0), set by OperatorUi
        self.local = None  # PX4's local position (NED from where it started)
        self._earth_flag = GimbalDeviceAttitudeStatus.DEVICE_FLAGS_YAW_IN_EARTH_FRAME
        self._nav_names = {getattr(VehicleStatus, n): n[len('NAVIGATION_STATE_'):]
                           for n in dir(VehicleStatus) if n.startswith('NAVIGATION_STATE_')
                           and n != 'NAVIGATION_STATE_MAX'}
        self._armed_value = VehicleStatus.ARMING_STATE_ARMED
        self.velocity = self.attitude = None
        self.gimbal_q = None
        self.gimbal_earth_frame = False
        self.armed = self.nav_state = None
        self.last_heard = None  # time.monotonic() of the last PX4 message
        self.detection = None  # (target relative to the drone, world NED; time.monotonic())
        self.attack_state = None  # (label from the attack node, time.monotonic())
        self.attack_status = None  # (attack_view of its status, time.monotonic())

        topics = PX4Topics(config.namespace)
        node.create_subscription(VehicleOdometry, topics.vehicle_odometry, self._on_odometry,
                                 PX4_OUT_QOS)
        node.create_subscription(VehicleStatus, topics.vehicle_status, self._on_status,
                                 PX4_OUT_QOS)
        node.create_subscription(VehicleLocalPosition, topics.vehicle_local_position,
                                 self._on_local_position, PX4_OUT_QOS)
        if hostile:
            return
        node.create_subscription(GimbalDeviceAttitudeStatus, topics.gimbal_attitude,
                                 self._on_gimbal, PX4_OUT_QOS)
        node.create_subscription(PointStamped, topic(config.id, POSITION_TOPIC),
                                 self._on_detection, 10)
        node.create_subscription(String, topic(config.id, STATE_TOPIC), self._on_attack_state, 10)
        node.create_subscription(String, topic(config.id, STATUS_TOPIC), self._on_attack_status,
                                 10)

    def _on_odometry(self, msg) -> None:
        local = [float(v) for v in msg.position]
        if any(v != v for v in local):  # NaN until PX4 has a position
            return
        self.local = tuple(local)
        self.velocity = tuple(float(v) for v in msg.velocity)
        self.attitude = tuple(float(v) for v in msg.q)
        self.last_heard = time.monotonic()

    def _on_local_position(self, msg) -> None:
        if msg.xy_global and msg.ref_lat == msg.ref_lat and msg.ref_lon == msg.ref_lon:
            self.ref = (float(msg.ref_lat), float(msg.ref_lon))

    @property
    def home(self) -> tuple[float, float, float]:
        """Where PX4's local frame starts, world NED. Not the spawn point from swarm.yaml
        alone: the scenarios move the hostile drone and restart its PX4 every run."""
        return drone_home(self.spawn, self.ref, self.origin)

    @property
    def position(self):
        if self.local is None:
            return None
        hx, hy, hz = self.home
        return (self.local[0] + hx, self.local[1] + hy, self.local[2] + hz)

    def _on_status(self, msg) -> None:
        self.armed = msg.arming_state == self._armed_value
        self.nav_state = self._nav_names.get(msg.nav_state, str(msg.nav_state))
        self.last_heard = time.monotonic()

    def _on_gimbal(self, msg) -> None:
        q = tuple(float(v) for v in msg.q)
        if any(v != v for v in q):
            return
        self.gimbal_q = q
        self.gimbal_earth_frame = bool(msg.device_flags & self._earth_flag)

    def _on_detection(self, msg) -> None:
        self.detection = ((msg.point.x, msg.point.y, msg.point.z), time.monotonic())

    def _on_attack_state(self, msg) -> None:
        self.attack_state = (msg.data, time.monotonic())

    def _on_attack_status(self, msg) -> None:
        status = attack_view(msg.data)
        if status is not None:
            self.attack_status = (status, time.monotonic())

    def view(self, now: float) -> dict:
        age = None if self.last_heard is None else now - self.last_heard
        view = drone_view(self.id, self.position, self.velocity, self.attitude, self.gimbal_q,
                          self.gimbal_earth_frame, self.armed, self.nav_state, age)
        view['detection'] = None
        view['attack_state'] = None  # None: no attack node running on this drone
        view['attack'] = None
        if self.attack_status is not None and now - self.attack_status[1] < ATTACK_STATE_FRESH_S:
            view['attack'] = self.attack_status[0]
        if self.attack_state is not None and now - self.attack_state[1] < ATTACK_STATE_FRESH_S:
            view['attack_state'] = self.attack_state[0]
        if self.detection is not None and self.position is not None:
            (dn, de, dd), seen = self.detection
            if now - seen < DETECTION_FRESH_S:
                view['detection'] = {'north': round(self.position[0] + dn, 2),
                                     'east': round(self.position[1] + de, 2),
                                     'altitude': round(-(self.position[2] + dd), 2)}
        view['status'] = drone_status(view['attack_state'], self.armed, self.nav_state, age,
                                      STALE_S)
        return view


class OperatorUi:
    """The drone monitors and the search area publisher, on one ROS node.

    ROS callbacks run on the spin thread and the web server on its own threads; reads of
    the monitors' fields are single attribute loads, so they need no lock. The search area
    does, since a change is read-modify-write, and so does the event log.
    """

    def __init__(self, node, drones: tuple[DroneConfig, ...], area: SearchArea,
                 hostile_ids: tuple[int, ...] = (), show_photo: bool = False,
                 defender_ids: tuple[int, ...] = (),
                 saved_map: Path | None = None, data_dir: Path | None = None):
        """`hostile_ids`: the drones that play targets in the simulation (attack.target_ids,
        or attack.target_id); the page draws each as unknown until a defender spots it.
        `defender_ids`: the surveillance defenders (surveillance.drone_ids); the page draws
        them without their gimbal camera and flight trail.
        `show_photo`: draw the aerial photo under the map.
        `saved_map`: the colours file of the last mapping run, shown until a run sends cubes.
        `data_dir`: where the working map and the saved maps are (ros2_ws/data); without it
        there is no map choice."""
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        self._string = String
        self.hostile_ids = tuple(hostile_ids)
        self.defender_ids = tuple(defender_ids)
        self.monitors = [DroneMonitor(node, d, hostile=d.id in self.hostile_ids) for d in drones]
        self.show_photo = show_photo
        self.cubes = CubeStore()  # the 3D map's cubes, from explore/map_colors.py
        self._lock = threading.Lock()
        self.area = area
        self.map_area = MapArea()
        self.stop_pct = DEFAULT_STOP_PCT  # coverage at which the next mission ends
        self.maps = MapLibrary(data_dir) if data_dir is not None else None
        self._maps_view = CachedView(self.maps) if self.maps else None
        self.map_chosen = self.maps is None  # the operator has chosen which map to work on
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._area_pub = node.create_publisher(String, SEARCH_AREA_TOPIC, latched)
        # Not latched: an exploration node started later must not fly an old area by itself.
        self._node = node
        self._explore_pub = node.create_publisher(String, EXPLORE_COMMAND_TOPIC, 10)
        # The Defend button: to the mapping guard scenario (scenarios/mapping_guard.py), if one runs.
        self._defend_pub = node.create_publisher(String, guard_command.TOPIC, 10)
        self.defend_sent = 0  # how many times Defend was pressed
        self.explore_status = None  # the exploration node's last /explore/status, parsed
        # A map area sent while no exploration node listened: sent again once one does
        # (only what the operator sent in this session; an older area never flies by itself).
        self._map_pending = False
        node.create_subscription(String, EXPLORE_STATUS_TOPIC, self._on_explore_status, latched)
        from std_msgs.msg import UInt8MultiArray
        from swarm_backend.explore.map_colors import CUBES_TOPIC, FULL_TOPIC
        for topic, qos in ((CUBES_TOPIC, 10), (FULL_TOPIC, latched)):
            node.create_subscription(UInt8MultiArray, topic,
                                     lambda m: self.cubes.apply(bytes(m.data)), qos)
        self._log = node.get_logger()
        self.events = EventLog()
        self.started = time.monotonic()
        if saved_map is not None:
            self._load_saved_map(saved_map)
        self.world = None  # the running Gazebo world's name, once known
        self.world_latlon = None  # (lat, lon) of its (0, 0), from its SDF
        self.models = {}  # drone id -> its Gazebo model, for its camera's field of view
        self._publish_area()
        node.create_timer(1.0 / EVENT_RATE_HZ, self._update_events)
        threading.Thread(target=self._watch_world, daemon=True).start()

    def _load_saved_map(self, path: Path) -> None:
        if not path.is_file():
            self._log.info(f'No saved 3D map at {path}: the map shows what a mapping run sends')
            return
        try:
            n = self.cubes.load(path)
        except (OSError, KeyError, ValueError) as e:
            self._log.warning(f'Could not load the saved 3D map {path}: {e}')
            return
        self._log.info(f'Showing the saved 3D map: {n} cubes from {path}')
        self.events.add(0.0, 'operator', 'Saved 3D map loaded', detail=f'{n} cubes from {path.name}')

    def _watch_world(self) -> None:
        """Keep world_latlon to the running world's own origin. Without it the origin is
        estimated from the spawn points in the config, which puts every drone off by the
        difference when they were started with another config."""
        from swarm_backend.sim.birds import world_name
        from swarm_backend.sim.sensor_view import MODEL_TOPIC, gz_topics
        while True:
            try:
                world = world_name()
            except (RuntimeError, OSError, subprocess.SubprocessError):
                world = None
            try:
                self.models = drone_models(gz_topics(), MODEL_TOPIC)
            except (OSError, subprocess.SubprocessError):
                pass  # Gazebo restarting: keep the last ones
            if world is not None and world != self.world:
                try:
                    latlon = sdf_origin((WORLDS_DIR / f'{world}.sdf').read_text())
                except OSError:
                    latlon = None
                self.world, self.world_latlon = world, latlon
                if latlon is None:
                    self._log.warning(f'World {world}: no origin in its SDF, estimating it from '
                                      "the drones' spawn points in the config")
                else:
                    self._log.info(f'World {world}: origin {latlon[0]:.6f}, {latlon[1]:.6f}')
            time.sleep(WORLD_POLL_S)

    def _views(self, now: float) -> list[dict]:
        refs = {m.id: m.ref for m in self.monitors if m.ref is not None}
        origin = self.world_latlon or world_origin(refs, {m.id: m.spawn for m in self.monitors},
                                                   skip=self.hostile_ids)
        for m in self.monitors:
            m.origin = origin
        views = [m.view(now) for m in self.monitors]
        models = self.models
        for view in views:
            view['hostile'] = view['id'] in self.hostile_ids
            view['defender'] = view['id'] in self.defender_ids
            view['model'] = models.get(view['id'])
            view['camera_hfov_deg'] = CAMERA_HFOV_DEG.get(view['model'])
            # The lidar drone maps (explorenode flies it): the page calls it Mapper.
            view['mapper'] = (not view['hostile'] and not view['defender']
                              and 'lidar' in (view['model'] or ''))
        return views

    def _update_events(self) -> None:
        now = time.monotonic()
        views = self._views(now)
        with self._lock:
            self.events.update(now - self.started, views)

    def state(self, events_after: int = 0) -> dict:
        """What the page shows; `events_after`: the last event id it already has."""
        now = time.monotonic()
        views = self._views(now)
        with self._lock:
            self._send_pending_map_area()
            area = self.area.to_dict()
            map_area = self.map_area.to_dict()
            stop_pct = self.stop_pct
            events = self.events.after(events_after)
        maps = {'chosen': self.map_chosen, **self._maps_view.get()} if self.maps else None
        return {'search_area': area, 'map_area': map_area, 'stop_coverage_pct': stop_pct,
                'maps': maps, 'drones': views,
                'explore': self.explore(),
                'defend': {'connected': self._defend_pub.get_subscription_count() > 0,
                           'sent': self.defend_sent},
                'map': background(STATIC_DIR, self.show_photo),
                'events': events, 'uptime_s': round(now - self.started, 1)}

    def set_search_area(self, data: dict) -> SearchArea:
        with self._lock:
            self.area = update_search_area(self.area, data)
            self._publish_area()
            area = self.area
            self.events.add(time.monotonic() - self.started, 'operator',
                            f'Search sector revision {area.revision}',
                            detail=f'{area.heading_deg:03.0f}° ± {area.width_deg / 2:.0f}°, '
                                   f'{area.radius_m:.0f} m')
        self._log.info(f'Search area {area.revision}: {area.heading_deg:.0f} deg '
                       f'± {area.width_deg / 2:.0f}, {area.radius_m:.0f} m')
        return area

    def _publish_area(self) -> None:
        self._area_pub.publish(self._string(data=json.dumps(self.area.to_dict())))

    def set_map_area(self, data: dict) -> MapArea:
        """Store the area (and the stop coverage, if given) and send it to the exploration
        node."""
        data, stop_pct = split_stop_coverage(data)
        if not self.map_chosen and (data.get('circle') or data.get('points')):
            raise ValueError('Choose a map first: continue the last one, a blank one or a saved one')
        with self._lock:
            self.map_area = update_map_area(self.map_area, data)
            if stop_pct is not None:
                self.stop_pct = stop_pct
            m = self.map_area
            self._publish_map_area()
            self.events.add(time.monotonic() - self.started, 'operator',
                            f'Map area revision {m.revision}' if m.shape else 'Map area cleared',
                            detail=m.describe() + (f', stop at {self.stop_pct:g} %'
                                                   if m.shape else ''))
        self._log.info(f'Map area {m.revision}: {m.describe() or "none"}'
                       + (f', stop at {self.stop_pct:g} % coverage' if m.shape else ''))
        return m

    def defend(self, data: dict) -> dict:
        """The Defend button: send the stored map area to the mapping guard scenario, whose
        defenders then take off and hold its outline."""
        if self._defend_pub.get_subscription_count() == 0:
            raise ValueError('No mapping guard scenario is waiting (scenarios/mapping_guard.sh)')
        with self._lock:
            m = self.map_area
            text = guard_command.defend_command(m.points, m.circle)  # ValueError: no area
            centre, radius = guard_command.parse(text)
            self._defend_pub.publish(self._string(data=text))
            self.defend_sent += 1
            self.events.add(time.monotonic() - self.started, 'operator', 'Defend the map area',
                            detail=f'defenders to a circle of {radius:.0f} m')
        self._log.info(f'Defend: circle of {radius:.0f} m round north {centre[0]:.0f}, '
                       f'east {centre[1]:.0f}')
        return {'radius_m': round(radius, 1), 'centre': [round(v, 1) for v in centre],
                'sent': self.defend_sent}

    def choose_map(self, data: dict) -> dict:
        """The operator's choice of map (ui/map_library.py MapLibrary.choose). Refused while a
        mission flies, since it extends the working map."""
        if self.maps is None:
            raise ValueError('No map library (the UI was started without a data folder)')
        status = self.explore()['status']
        if status and status.get('state') not in FINISHED:
            raise ValueError('A mapping mission is flying: change the map when it has landed')
        with self._lock:
            text, colors = self.maps.choose(data)
            self.map_chosen = True
            self._maps_view.invalidate()
            self.events.add(time.monotonic() - self.started, 'operator', text)
        if colors is None:
            self.cubes.clear()
        else:
            try:
                self.cubes.load(colors)
            except (OSError, KeyError, ValueError) as e:
                self._log.warning(f'Could not show {colors}: {e}')
                self.cubes.clear()
        self._log.info(text)
        return {'detail': text}

    def _publish_map_area(self) -> None:
        """Send the map area to the exploration node: start mapping it, or stop if cleared."""
        m = self.map_area
        self._explore_pub.publish(self._string(
            data=area_command(m.points, m.circle, stop_pct=self.stop_pct)))
        self._map_pending = bool(m.shape) and self._explore_pub.get_subscription_count() == 0

    def _send_pending_map_area(self) -> None:
        """Send a map area stored while no exploration node listened, once one does. Call
        with the lock held."""
        if not self._map_pending or self._explore_pub.get_subscription_count() == 0:
            return
        self._publish_map_area()
        self.events.add(time.monotonic() - self.started, 'operator',
                        f'Map area revision {self.map_area.revision} sent to the mapping planner',
                        detail='it was stored while no mapping planner ran')
        self._log.info(f'Map area {self.map_area.revision} sent: a mapping planner is up now')

    def _on_explore_status(self, msg) -> None:
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(status, dict):
            self.explore_status = status

    def explore(self) -> dict:
        """For the page: whether an exploration node listens, and what it last said."""
        connected = self._node.count_subscribers(EXPLORE_COMMAND_TOPIC) > 0
        return {'connected': connected, 'status': self.explore_status if connected else None}


def events_after(path: str) -> int:
    """The `events_after` query parameter of a request path, 0 if missing or bad."""
    from urllib.parse import parse_qs, urlsplit
    try:
        return max(0, int(parse_qs(urlsplit(path).query).get('events_after', ['0'])[0]))
    except ValueError:
        return 0


def cubes_after(path: str) -> int:
    """The `after` query parameter of /api/cubes, 0 if missing or bad."""
    from urllib.parse import parse_qs, urlsplit
    try:
        return max(0, int(parse_qs(urlsplit(path).query).get('after', ['0'])[0]))
    except ValueError:
        return 0


def scripts() -> dict[str, Path]:
    """The page's scripts by request path; nothing else in the folder is handed out."""
    return {'/cubes3d.js': STATIC_DIR / 'cubes3d.js',
            **{f'/vendor/{p.name}': p for p in (STATIC_DIR / 'vendor').glob('*.js')}}


def make_handler(ui):
    """`ui`: anything with state(events_after), set_search_area(data), set_map_area(data),
    cubes and show_photo, like OperatorUi."""
    setters = {'/api/search_area': lambda ui, data: ui.set_search_area(data),
               '/api/map_area': lambda ui, data: ui.set_map_area(data),
               '/api/map_choice': lambda ui, data: ui.choose_map(data),
               '/api/defend': lambda ui, data: ui.defend(data)}

    class Handler(BaseHTTPRequestHandler):

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                self._send(200, (STATIC_DIR / 'index.html').read_bytes(), 'text/html')
            elif self.path.split('?')[0] == '/api/cubes':
                self._send(200, ui.cubes.since(cubes_after(self.path)), 'application/octet-stream')
            elif self.path in scripts():
                self._send(200, scripts()[self.path].read_bytes(), 'text/javascript')
            elif (self.path.split('?')[0] == '/map.png' and ui.show_photo
                  and (STATIC_DIR / 'map.png').is_file()):
                self._send(200, (STATIC_DIR / 'map.png').read_bytes(), 'image/png')
            elif self.path.split('?')[0] == '/api/state':
                self._json(200, ui.state(events_after(self.path)))
            else:
                self._json(404, {'error': 'not found'})

        def do_POST(self):
            setter = setters.get(self.path)
            if setter is None:
                self._json(404, {'error': 'not found'})
                return
            try:
                length = int(self.headers.get('Content-Length', 0))
                data = json.loads(self.rfile.read(length) or b'{}')
                if not isinstance(data, dict):
                    raise ValueError('Expected a JSON object')
                result = setter(ui, data)
            except ValueError as e:  # json.JSONDecodeError is a ValueError
                self._json(400, {'error': str(e)})
                return
            self._json(200, result.to_dict() if hasattr(result, 'to_dict') else result)

        def _json(self, code: int, body) -> None:
            self._send(code, json.dumps(body).encode(), 'application/json')

        def _send(self, code: int, body: bytes, content_type: str) -> None:
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):  # 5 polls a second would flood the terminal
            pass

    return Handler


def recording_path(arg: str) -> Path:
    """--record's file: `auto` = ui.jsonl in the newest data/recordings/<run>/, a folder =
    ui.jsonl in it, else the file itself."""
    if arg == 'auto':
        runs = sorted(p for p in RECORDINGS.glob('*') if p.is_dir()) if RECORDINGS.is_dir() else []
        if not runs:
            raise SystemExit(f'--record auto: no run folder in {RECORDINGS}. Start the sim with '
                             'start-stellar.sh --record (or mount-backend.sh restart --record), '
                             'or give a folder.')
        return runs[-1] / 'ui.jsonl'
    path = Path(arg)
    return path if path.suffix == '.jsonl' else path / 'ui.jsonl'


def start_recording(node, ui, path: Path) -> Recorder:
    """Saves ui.state() RECORD_HZ times a second, stamped with Gazebo's simulation time
    (its pose stream, as the scenarios use), until the node stops."""
    import subprocess

    from swarm_backend.nodes.fake_detection import GazeboTruth
    from swarm_backend.datagen.save_images import drone_names

    topics = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True).stdout.split()
    world, _ = drone_names(topics)
    world = world or next((t.split('/')[2] for t in topics
                           if t.startswith('/world/') and t.endswith('/clock')), None)
    if world is None:
        raise SystemExit('--record: Gazebo is not running (no /world/<name>/clock topic), so '
                         'there is no simulation time to stamp the UI with.')
    truth = GazeboTruth(world)
    recorder = Recorder(path, ui.state)
    recorder.truth = truth  # keeps Gazebo's subscription alive
    node.create_timer(1.0 / RECORD_HZ, lambda: recorder.record(truth.clock(), time.time()))
    print(f'Recording the UI on {world}\'s simulation time to {path}', flush=True)
    return recorder


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--config', default=None, help='swarm.yaml (default: the installed one)')
    parser.add_argument('--port', type=int, default=8090)
    parser.add_argument('--heading', type=float, default=None,
                        help='first search heading, degrees from north (default: the attack '
                             'section\'s search_heading_deg)')
    parser.add_argument('--width', type=float, default=90.0, help='first arc width, degrees')
    parser.add_argument('--radius', type=float, default=150.0, help='first arc radius, metres')
    parser.add_argument('--map-colors', type=Path, default=Path('data/map_colors.npz'),
                        help='the last mapping run\'s saved 3D map, shown at startup (default: '
                             'data/map_colors.npz, where explorenode saves it)')
    parser.add_argument('--data', type=Path, default=Path('data'),
                        help='the working map and the saved maps (data/maps/) the operator '
                             'chooses between (default: data, where explorenode saves the map)')
    parser.add_argument('--show-photo', action='store_true',
                        help='draw the aerial photo of the world under the map (default: plain grey)')
    parser.add_argument('--record', default=None, metavar='auto|DIR|FILE',
                        help='also save the page\'s states on Gazebo\'s clock for the demo '
                             'videos: auto = data/recordings/<newest run>/ui.jsonl')
    args = parser.parse_args(argv)
    record_path = recording_path(args.record) if args.record else None

    config = load_config(args.config or default_config_path())
    heading = config.attack.search_heading_deg if args.heading is None else args.heading
    area = update_search_area(SearchArea(0.0, 90.0, 100.0, revision=-1),
                              {'heading_deg': heading, 'width_deg': args.width,
                               'radius_m': args.radius})

    import rclpy

    rclpy.init()
    node = rclpy.create_node('operator_ui')
    ui = OperatorUi(node, config.drones, area, hostile_ids=config.hostile_ids,
                    defender_ids=tuple(config.surveillance.drone_ids),
                    show_photo=args.show_photo, saved_map=args.map_colors.resolve(),
                    data_dir=args.data.resolve())
    server = ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(ui))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f'Operator UI on http://localhost:{args.port} (drones '
          f'{", ".join(str(d.id) for d in config.drones)}). Ctrl-C stops it.', flush=True)
    recorder = start_recording(node, ui, record_path) if record_path else None
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if recorder is not None:
            recorder.close()
            print(f'Saved {recorder.lines} UI states to {recorder.path}', flush=True)
        server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

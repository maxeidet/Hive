"""Build a 3D map (OctoMap) from one drone's depth camera or lidar (`mount-backend.sh map ID`).

Bridges the drone's point cloud from Gazebo to ROS 2, publishes TF from Gazebo's true poses
(world -> drone -> base_link and the sensor link) and runs octomap_server on that cloud. The
map comes out in the Gazebo world frame (ENU: x east, y north, z up) on <ns>/octomap_full,
with the occupied voxels as markers on <ns>/occupied_cells_vis_array for RViz.

A depth camera gives no point where it sees nothing within its range (the sky), so
octomap_server would leave that space unknown. Its cloud therefore goes through FreeRays
first, which turns those pixels into far points that clear the space along their rays.

Like `view`, TF and the sim clock go on topics of their own (/mapping_<id>/tf, .../clock),
because every drone has frames with the same names. Only octomap_server and the optional RViz
are remapped to them. Plan: hive-vault/mapping/3D mapping plan.md.
"""
import argparse
import math
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from swarm_backend.sim.sensor_view import (
    BODY_FRAME, DEPTH_CAMERAS, DEPTH_DOWN_MODEL, DEPTH_TOPIC, LIDAR_360_MODEL, LIDAR_SCANS, QOS, WORLD_FRAME, Sensor, TFPublisher, bridge_config, find_drone,
    find_sensors, gz_topics, rviz_config)

DEFAULT_NS = 'mapping'
DEFAULT_RESOLUTION = 0.25  # metres per voxel; the exploration launch gives DAEP the same
# octomap's probability that a voxel is occupied after a ray passed through it; its own default
# is 0.4. Trees are part gaps, so rays keep passing through their voxels, which then came and
# went. Closer to 0.5 a miss counts less: at 0.49 a voxel that is surely occupied takes about
# 87 misses in a row to go away (9 at 0.4). At 0.5 or more nothing would become free space.
MISS_PROBABILITY = 0.49
DEFAULT_MAX_RANGE = 8.0  # metres; points further away are only used to clear free space
EXPLORE_RANGE = 18.0  # metres, for an exploration; just under what x500_depth sees (19.1 m)
EXPLORE_RANGE_FAR = 30.0  # x500_depth_down sees 31 m: the ground from 23 m up
# x500_lidar_360 sees 31 m too, but the furthest points are the least exact. Not below 23 m, the
# height an exploration starts at, or the ground is out of reach.
EXPLORE_RANGE_LIDAR = 24.0
LIDAR_PERIOD_S = 0.7  # at most one scan in this time goes into the map: DAEP reads every new map
# With --box, how far outside it the map goes: metres to the sides, and up and down.
BOX_MARGIN, BOX_MARGIN_Z = 3.0, 1.0
DEFAULT_WAIT = 60.0  # seconds to wait for the drone's sensor in Gazebo
DEFAULT_CLOUD_STEP = 4  # every 4th pixel of the depth image each way: 7 cm apart at 8 m


Point = tuple[float, float, float]


@dataclass(frozen=True)
class MapStats:
    """Size of a map: number of occupied voxels and the box around them (ENU, metres)."""
    occupied: int
    min: Point | None
    max: Point | None


def map_stats(points: list[Point]) -> MapStats:
    """Count and bounding box of the occupied voxel centres (octomap_server's markers)."""
    if not points:
        return MapStats(0, None, None)
    xs, ys, zs = zip(*points)
    return MapStats(len(points), (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs)))


def ned_to_enu(p: Point) -> Point:
    """Swarm world NED (x north, y east, z down) -> Gazebo world ENU (x east, y north, z up).
    Both frames have their origin at the Gazebo world origin (see swarm.yaml)."""
    north, east, down = p
    return (east, north, -down)


def reach(points: list[Point], origin: Point, bearing_deg: float) -> float | None:
    """How far the map reaches from `origin` along a horizontal bearing (degrees from north),
    in metres: the largest projection of an occupied voxel on that direction. ENU points."""
    if not points:
        return None
    east, north = math.sin(math.radians(bearing_deg)), math.cos(math.radians(bearing_deg))
    return max((x - origin[0]) * east + (y - origin[1]) * north for x, y, _ in points)


def point_clouds(sensors: list[Sensor]) -> list[Sensor]:
    """The sensors that give point clouds (lidars and the depth camera), not images."""
    return [s for s in sensors if s.kind == 'points']


def is_depth_camera(sensor: Sensor) -> bool:
    return sensor.gz_topic.startswith(DEPTH_TOPIC)


def pixel_scale(points: np.ndarray, min_returns: int = 100) -> float | None:
    """How far the rays of two neighbouring pixels spread per metre (the tangent of the angle
    between them), fitted to the returns of a depth camera's cloud: (h, w, 3) with x forward,
    y left, z up and the optical axis through the image centre, as Gazebo gives it. None when
    the points do not fit that within 2 pixels (a lidar), or there are too few returns."""
    h, w, _ = points.shape
    ok = np.isfinite(points).all(axis=-1) & (points[..., 0] > 0)
    if ok.sum() < min_returns:
        return None
    du = np.broadcast_to((w - 1) / 2.0 - np.arange(w)[None, :], (h, w))[ok]
    dv = np.broadcast_to((h - 1) / 2.0 - np.arange(h)[:, None], (h, w))[ok]
    y, z = points[..., 1][ok] / points[..., 0][ok], points[..., 2][ok] / points[..., 0][ok]
    spread = (du * du + dv * dv).sum()
    if spread == 0:
        return None
    scale = float((du * y + dv * z).sum() / spread)
    error = max(np.abs(y - scale * du).max(), np.abs(z - scale * dv).max())
    return scale if scale > 0 and error < 2 * scale else None


def with_free_rays(points: np.ndarray, scale: float, free_range: float,
                   step: int = 1) -> np.ndarray:
    """Every `step`-th point of a depth camera's cloud (see pixel_scale), as (n, 3) float32.
    A pixel that saw nothing within the camera's range (+inf) becomes a point `free_range`
    metres out along its ray. octomap_server marks a ray free up to its max_range when the
    point is further away than that, so `free_range` must be. Pixels that are too close
    (-inf) are dropped."""
    h, w, _ = points.shape
    p = points[::step, ::step].astype(np.float32)
    rays = np.empty_like(p)
    rays[..., 0] = 1.0
    rays[..., 1] = scale * ((w - 1) / 2.0 - np.arange(0, w, step))[None, :]
    rays[..., 2] = scale * ((h - 1) / 2.0 - np.arange(0, h, step))[:, None]
    rays *= free_range / np.linalg.norm(rays, axis=-1, keepdims=True)
    out = np.where(np.isposinf(p[..., :1]), rays, p)
    return out[np.isfinite(out).all(axis=-1)]


def lidar_directions(h: int, w: int, scan: dict) -> np.ndarray:
    """Unit vectors (h, w, 3) of a lidar's rays: rows go from the lowest to the highest beam,
    columns from the first to the last azimuth, evenly, ends included (gpu_lidar)."""
    el = np.linspace(*scan['vertical'], h)[:, None]
    az = np.linspace(*scan['horizontal'], w)[None, :]
    return np.stack(np.broadcast_arrays(np.cos(el) * np.cos(az), np.cos(el) * np.sin(az),
                                        np.sin(el)), axis=-1)


def lidar_with_free_rays(points: np.ndarray, directions: np.ndarray,
                         free_range: float, free_step: int = 1) -> np.ndarray:
    """A lidar's cloud (h, w, 3) as (n, 3) float32, with each ray that hit nothing as a point
    `free_range` metres out (see with_free_rays). Gazebo gives such a ray as infinity times its
    direction, and one that was too close as minus that; those are dropped.
    Of the points at or beyond `free_range` - 1 (the map's range), which only clear space, every
    `free_step`-th each way is kept."""
    main = np.abs(directions).argmax(axis=-1)[..., None]  # the component that is surely not 0
    sign = np.sign(np.take_along_axis(directions, main, axis=-1))
    missed = np.take_along_axis(points, main, axis=-1) * sign == np.inf
    out = np.where(missed, directions * free_range, points).astype(np.float32)
    if free_step > 1:
        with np.errstate(invalid='ignore', over='ignore'):
            far = np.linalg.norm(out, axis=-1) >= free_range - 1.0
        keep = np.zeros(far.shape, dtype=bool)
        keep[::free_step, ::free_step] = True
        out = np.where((far & ~keep)[..., None], np.nan, out)
    return out[np.isfinite(out).all(axis=-1)]


def rotation(q: tuple) -> np.ndarray:
    """Rotation matrix of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rays_in_box(points: np.ndarray, position: Point, q: tuple, box: tuple[float, ...],
                free_from: float) -> np.ndarray:
    """The points (n, 3), in the drone's frame, whose rays belong in a map of `box` (x, y, z
    min, then max, in the world frame). Kept: hits inside the box, and rays with at least half
    their length in it, which clear space there. octomap_server cannot end a ray early, so
    half outside is the price of the free space inside. Hits below the box are always
    dropped (ground that is not there). A point at `free_from` metres or more is no hit."""
    lo, hi = np.array(box[:3]), np.array(box[3:])
    start = np.array(position)
    way = points.astype(np.float64) @ rotation(q).T
    end = start + way
    with np.errstate(divide='ignore', invalid='ignore'):
        a, b = (lo - start) / way, (hi - start) / way
    inside = (start >= lo) & (start <= hi)
    flat = way == 0  # along this axis the ray stays where it starts
    near = np.where(flat, np.where(inside, -np.inf, np.inf), np.minimum(a, b))
    far = np.where(flat, np.where(inside, np.inf, -np.inf), np.maximum(a, b))
    share = (np.minimum(far.min(axis=1), 1.0) - np.maximum(near.max(axis=1), 0.0))
    hit = np.linalg.norm(way, axis=1) < free_from
    in_box = ((end >= lo) & (end <= hi)).all(axis=1)
    below = hit & (end[:, 2] < lo[2])
    return points[((hit & in_box) | (share >= 0.5)) & ~below]


class Steadiness:
    """Whether the drone was steady around a time, from its poses. While it tilts, turns or
    flies fast a small error in time or attitude puts far points metres off."""

    MAX_TILT = math.radians(6.0)
    MAX_TURN = math.radians(15.0)  # per second
    MAX_SPEED = 1.5  # m/s
    WINDOW_S = 0.3  # before the scan
    KEEP_S = 3.0

    def __init__(self):
        self._poses: list[tuple] = []
        self._lock = threading.Lock()

    def add(self, stamp: float, position: Point, q: tuple) -> None:
        with self._lock:
            if self._poses and stamp < self._poses[-1][0]:  # the world was reset
                self._poses.clear()
            self._poses.append((stamp, position, q))
            while self._poses[0][0] < stamp - self.KEEP_S:
                self._poses.pop(0)

    def pose(self, stamp: float):
        """(position, quaternion) nearest in time, None if there is none."""
        with self._lock:
            poses = list(self._poses)
        if not poses:
            return None
        return min(poses, key=lambda p: abs(p[0] - stamp))[1:]

    def steady(self, stamp: float) -> bool:
        with self._lock:
            poses = [p for p in self._poses if stamp - self.WINDOW_S <= p[0] <= stamp + 0.05]
        if len(poses) < 3:
            return False  # not known
        for _, _, (x, y, _, _) in poses:
            if math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))) > self.MAX_TILT:
                return False
        dt = poses[-1][0] - poses[0][0]
        if dt <= 0.0:
            return False
        dot = min(1.0, abs(sum(a * b for a, b in zip(poses[0][2], poses[-1][2]))))
        return (math.dist(poses[0][1], poses[-1][1]) / dt <= self.MAX_SPEED
                and 2.0 * math.acos(dot) / dt <= self.MAX_TURN)


class FreeRays:
    """Republishes a depth camera's cloud on `out_topic` for octomap_server, through
    with_free_rays. Until a cloud has enough returns to fit the camera, clouds pass through
    unchanged. Needs rclpy initialised (TFPublisher does that)."""

    def __init__(self, name: str, in_topic: str, out_topic: str, free_range: float, step: int,
                 scan: dict | None = None, steady=None, crop=None,
                 period: float = 0.0):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import PointCloud2

        self._free_range, self._step, self._scan = free_range, step, scan
        self._steady = steady  # steady(stamp) -> bool: only scans it accepts are used
        self._crop = crop  # crop(points, stamp) -> points
        self._period, self._sent = period, -math.inf
        self._directions: np.ndarray | None = None
        self._scale: float | None = None
        self._node = rclpy.create_node(name)
        self._pub = self._node.create_publisher(PointCloud2, out_topic, 1)
        # Depth 1 and best effort: clouds that arrive while one is being handled are dropped.
        self._node.create_subscription(
            PointCloud2, in_topic, self._on_cloud,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self) -> None:
        from rclpy.executors import ExternalShutdownException
        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass  # Ctrl-C shut ROS down

    def _on_cloud(self, msg) -> None:
        from sensor_msgs.msg import PointCloud2, PointField

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if self._steady is not None and not self._steady(stamp):
            return
        if time.monotonic() - self._sent < self._period:
            return
        offsets = {f.name: f.offset for f in msg.fields}
        if msg.is_bigendian or msg.row_step != msg.width * msg.point_step:
            self._pub.publish(msg)
            return
        raw = np.frombuffer(msg.data, dtype=np.dtype({
            'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
            'offsets': [offsets[n] for n in 'xyz'], 'itemsize': msg.point_step}))
        points = np.stack([raw['x'], raw['y'], raw['z']], axis=-1).reshape(
            msg.height, msg.width, 3)
        if self._scan is not None:
            if self._directions is None:
                self._directions = lidar_directions(msg.height, msg.width, self._scan)
            out = lidar_with_free_rays(points, self._directions, self._free_range, 2)
        else:
            if self._scale is None:
                self._scale = pixel_scale(points)
                if self._scale is None:
                    self._pub.publish(msg)
                    return
            out = with_free_rays(points, self._scale, self._free_range, self._step)
        if self._crop is not None:
            out = self._crop(out, stamp)
        if not len(out):
            return
        self._sent = time.monotonic()
        cloud = PointCloud2(header=msg.header, height=1, width=len(out), is_dense=True,
                            point_step=12, row_step=12 * len(out), data=out.tobytes())
        cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate('xyz')]
        self._pub.publish(cloud)

    def close(self) -> None:
        self._executor.shutdown()
        self._node.destroy_node()


def explore_range(model: str | None) -> float:
    """How far an exploration with this drone model maps. Never more than its depth cameras
    see: a pixel without a return clears the space out to the map's range."""
    return {DEPTH_DOWN_MODEL: EXPLORE_RANGE_FAR,
            LIDAR_360_MODEL: EXPLORE_RANGE_LIDAR}.get(model, EXPLORE_RANGE)


def sees_all_around(model: str | None) -> bool:
    """Whether the drone need not turn to look around."""
    return model == LIDAR_360_MODEL


def clouds_to_map(clouds: list[Sensor], model: str) -> list[Sensor]:
    """The point clouds the map is built from: every depth camera of a model that has several,
    else the first cloud."""
    return clouds if len(DEPTH_CAMERAS.get(model, [])) > 1 else clouds[:1]


def wait_for_clouds(drone_id: int, timeout: float, topics=None, sleep=time.sleep,
                    clock=time.monotonic):
    """The drone and its point cloud sensors (find_drone, point_clouds), polling Gazebo's
    topic list for up to `timeout` seconds. Right after a drone spawns, Gazebo advertises its
    sensors a few seconds after the drone itself."""
    topics = topics or gz_topics
    deadline = clock() + timeout
    while True:
        names = topics()
        drone = find_drone(names, drone_id)
        clouds = point_clouds(find_sensors(names, drone_id)) if drone else []
        wanted = max(1, len(DEPTH_CAMERAS.get(drone.model, []))) if drone else 1
        if len(clouds) >= wanted or clock() >= deadline:
            return drone, clouds
        sleep(1.0)


def ros_executable(package: str, executable: str) -> str:
    """Path of a ROS executable. Started directly rather than with `ros2 run`, because
    `ros2 run` runs it as a child process, and stopping `ros2 run` leaves the child running."""
    from ament_index_python.packages import get_package_prefix
    return str(Path(get_package_prefix(package)) / 'lib' / package / executable)


def octomap_args(cloud_topic: str, ns: str, tf_topic: str, clock_topic: str,
                 resolution: float = DEFAULT_RESOLUTION,
                 max_range: float = DEFAULT_MAX_RANGE,
                 miss: float = MISS_PROBABILITY, initial_map: str | None = None) -> list[str]:
    """ROS arguments for octomap_server on `cloud_topic`, in namespace `ns`, with TF and the
    sim clock read from the private topics. With `initial_map` (a .bt or .ot file) the server
    starts from that map and adds to it."""
    return [
        '--ros-args',
        '-r', f'__ns:=/{ns.strip("/")}',
        '-r', f'cloud_in:={cloud_topic}',
        '-r', f'/tf:={tf_topic}',
        '-r', f'/tf_static:={tf_topic}_static',
        '-r', f'/clock:={clock_topic}',
        '-p', 'use_sim_time:=true',
        '-p', f'frame_id:={WORLD_FRAME}',
        '-p', f'base_frame_id:={BODY_FRAME}',
        '-p', f'resolution:={resolution}',
        '-p', f'sensor_model.max_range:={max_range}',
        '-p', f'sensor_model.miss:={miss}',
        '-p', 'publish_free_space:=true',
        *(['-p', f'octomap_path:={initial_map}'] if initial_map else []),
    ]


def saver_args(ns: str, path: str) -> list[str]:
    """ROS arguments for octomap_saver_node to write the map of octomap_server in `ns` to
    `path` (.bt or .ot). In the same namespace, its service request finds that server."""
    return ['--ros-args', '-r', f'__ns:=/{ns.strip("/")}', '-p', f'octomap_path:={path}']


def start_bridge(config: list[dict], name: str) -> subprocess.Popen:
    """ros_gz_bridge running `config` (sensor_view.bridge_config), logging to /tmp/<name>.log.
    Like sensor_view.start_bridge, but started directly so terminate() stops it."""
    config_file = Path(f'/tmp/{name}.yaml')
    config_file.write_text(yaml.safe_dump(config, sort_keys=False))
    with open(f'/tmp/{name}.log', 'w') as log:
        return subprocess.Popen(
            [ros_executable('ros_gz_bridge', 'parameter_bridge'),
             '--ros-args', '-p', f'config_file:={config_file}'],
            stdout=log, stderr=subprocess.STDOUT)


def mapping_rviz_config(template: dict, sensors: list[Sensor], ns: str) -> dict:
    """The sensor view layout plus the map's occupied voxels."""
    config = rviz_config(template, sensors)
    config['Visualization Manager']['Displays'].append({
        'Class': 'rviz_default_plugins/MarkerArray',
        'Name': '3D map (occupied voxels)',
        'Enabled': True,
        'Topic': {'Value': f'/{ns.strip("/")}/occupied_cells_vis_array', **QOS,
                  'Reliability Policy': 'Reliable'},
    })
    return config


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--id', type=int, default=0, help='PX4 instance number of the drone')
    parser.add_argument('--ns', default=DEFAULT_NS,
                        help=f'ROS namespace of octomap_server (default {DEFAULT_NS})')
    parser.add_argument('--resolution', type=float, default=DEFAULT_RESOLUTION,
                        help=f'voxel size in metres (default {DEFAULT_RESOLUTION})')
    parser.add_argument('--max-range', type=float, default=DEFAULT_MAX_RANGE,
                        help=f'sensor range used for the map in metres (default {DEFAULT_MAX_RANGE})')
    parser.add_argument('--wait', type=float, default=DEFAULT_WAIT,
                        help='seconds to wait for the drone and its depth camera or lidar in '
                             f'Gazebo (default {DEFAULT_WAIT:g})')
    parser.add_argument('--cloud-step', type=int, default=DEFAULT_CLOUD_STEP,
                        help='use every Nth pixel of a depth camera each way '
                             f'(default {DEFAULT_CLOUD_STEP})')
    parser.add_argument('--box', type=float, nargs=6,
                        metavar=('X0', 'Y0', 'Z0', 'X1', 'Y1', 'Z1'),
                        help='map only this box (world frame, ENU) and a small edge; lidar 360 only')
    parser.add_argument('--load', type=Path,
                        help='start from this saved map (.bt) and add to it; ignored if the file '
                             'does not exist')
    parser.add_argument('--rviz', type=Path,
                        help='RViz layout template; opens RViz with the map when given')
    args = parser.parse_args(argv)

    drone, clouds = wait_for_clouds(args.id, 0.0)
    if not clouds:
        print(f'Waiting up to {args.wait:g} s for drone {args.id} and its depth camera or lidar '
              'in Gazebo...', flush=True)
        drone, clouds = wait_for_clouds(args.id, args.wait)
    if drone is None:
        print(f'Drone {args.id} is not in Gazebo. Start one with a depth camera or lidar, '
              'e.g. ./mount-backend.sh spawn depth (or lidar).')
        return 1
    if not clouds:
        print(f'Drone {args.id} ({drone.name}) has no depth camera or lidar, so it cannot map. '
              'Use a model such as gz_x500_depth or gz_x500_lidar_3d.')
        return 1
    clouds = clouds_to_map(clouds, drone.model)
    cloud = clouds[0]
    frames = list(dict.fromkeys([BODY_FRAME] + [s.frame for s in clouds]))
    private = f'/mapping_{args.id}'
    tf_topic, clock_topic = f'{private}/tf', f'{private}/clock'
    ns = args.ns.strip('/')
    # A depth camera's cloud, and that of a lidar whose scan we know, goes to octomap_server
    # through FreeRays, other lidars' directly.
    scan = LIDAR_SCANS.get(drone.model)
    map_cloud = f'{private}/cloud' if scan or is_depth_camera(cloud) else cloud.ros_topic

    print(f'Drone {args.id} ({drone.name}) maps with {", ".join(c.name for c in clouds)}:')
    for c in clouds:
        print(f'  cloud: {c.gz_topic} -> {c.ros_topic}')
    if map_cloud != cloud.ros_topic:
        print(f'         -> {map_cloud} (' + ('' if scan else f'every {args.cloud_step}. pixel; ')
              + 'rays without a return clear free space)')
    print(f'  TF:    {WORLD_FRAME} -> {drone.name} -> {", ".join(frames)} on {tf_topic}')
    print(f'  map:   /{ns}/octomap_full, voxels /{ns}/occupied_cells_vis_array '
          f'({args.resolution} m, range {args.max_range} m)')
    initial_map = str(args.load.resolve()) if args.load and args.load.is_file() else None
    if initial_map:
        print(f'  starts from the saved map {initial_map}')
    elif args.load:
        print(f'  no saved map at {args.load}: starts empty')
    print('  Save it: ros2 run octomap_server octomap_saver_node '
          + ' '.join(saver_args(ns, '$PWD/map.bt')))
    print('Ctrl-C to stop.')

    def stop(*_):  # SIGTERM (e.g. from mapping_test) stops like Ctrl-C, so the children go too
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)

    steadiness = Steadiness() if scan else None
    tf = TFPublisher(drone, frames, tf_topic, steadiness.add if steadiness else None)
    crop = None
    if args.box and steadiness:
        edge = np.array([BOX_MARGIN, BOX_MARGIN, BOX_MARGIN_Z])
        box = (*(np.array(args.box[:3]) - edge), *(np.array(args.box[3:]) + edge))

        def crop(points, stamp):
            pose = steadiness.pose(stamp)
            return points[:0] if pose is None else rays_in_box(points, *pose, box, args.max_range)
    free_rays = []
    if map_cloud != cloud.ros_topic:  # every depth camera goes into the one map cloud topic
        free_rays = [FreeRays(f'mapping_free_rays_{args.id}_{c.name}', c.ros_topic, map_cloud,
                              args.max_range + 1.0, args.cloud_step, scan,
                              steadiness.steady if steadiness else None, crop,
                              LIDAR_PERIOD_S if scan else 0.0) for c in clouds]
    bridge = start_bridge(bridge_config(clouds, clock_topic=clock_topic),
                          f'mapping_bridge_{args.id}')
    log_dir = Path('/tmp')
    procs = [bridge]
    with open(log_dir / f'mapping_octomap_{args.id}.log', 'w') as octo_log:
        procs.append(subprocess.Popen(
            [ros_executable('octomap_server', 'octomap_server_node')]
            + octomap_args(map_cloud, ns, tf_topic, clock_topic,
                           args.resolution, args.max_range, initial_map=initial_map),
            stdout=octo_log, stderr=subprocess.STDOUT))
        try:
            if args.rviz:
                rviz_file = log_dir / f'mapping_{args.id}.rviz'
                template = yaml.safe_load(args.rviz.read_text())
                rviz_file.write_text(yaml.safe_dump(
                    mapping_rviz_config(template, clouds, ns), sort_keys=False))
                with open(log_dir / f'mapping_rviz_{args.id}.log', 'w') as rviz_log:
                    subprocess.run(
                        ['rviz2', '-d', str(rviz_file), '--ros-args', '-p', 'use_sim_time:=true',
                         '-r', f'/tf:={tf_topic}', '-r', f'/tf_static:={tf_topic}_static',
                         '-r', f'/clock:={clock_topic}'],
                        stdout=rviz_log, stderr=subprocess.STDOUT)
            else:
                procs[-1].wait()
        except KeyboardInterrupt:
            pass
        finally:
            for proc in procs:
                proc.terminate()
            for proc in procs:
                proc.wait()
            for rays in free_rays:
                rays.close()
            tf.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())

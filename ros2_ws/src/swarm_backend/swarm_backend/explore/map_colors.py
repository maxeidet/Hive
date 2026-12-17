"""Colours the 3D map from the gimbal camera, for the operator UI. The launch file starts it
with a drone whose lidar sees all around.

For each lidar scan it takes the photo of the same moment, looks up each point's colour in it
and averages them per cube. Which cubes exist comes only from octomap_server. It never changes
the map.

  <map ns>/octomap_point_cloud_centers   the map's occupied cubes
  -> /mapping/cubes        new, changed and removed cubes, at most once a second
  -> /mapping/cubes_full   all cubes, every 10 s, latched
Both are std_msgs/UInt8MultiArray in the format of cube_colors.encode. At the end of the run the
cubes are saved as map_colors.npz. With --load it starts from the colours an earlier run saved
(the launch passes the same file when it extends the map), so the page shows the old map at
once and the new run adds to it.

    python3 -m swarm_backend.explore.map_colors --id 0 --ns mapping
"""
from __future__ import annotations

import argparse
import math
import sys
import threading
import time
from array import array
from pathlib import Path

import numpy as np

from swarm_backend.explore.cube_colors import (
    RESOLUTION, ColorTable, CubeSet, nearest_in_block, pair, project, split_cubes)
from swarm_backend.mapping import Steadiness, rotation

CUBES_TOPIC, FULL_TOPIC = '/mapping/cubes', '/mapping/cubes_full'
KEEP_S = 3.0  # poses; photos are kept 2 s
PHOTOS_S = 2.0
SETTLED_S = 0.15  # a scan waits this long, for the poses and the photo of its moment
CAMERA_POS = np.array([-0.0412, 0.0, -0.162])  # the camera on camera_link (gimbal_search)
CAMERA_ROT = np.diag([-1.0, -1.0, 1.0])  # it looks along camera_link's -x
MAX_GIMBAL_TURN = math.radians(15.0)  # per second
MIN_RANGE = 1.0  # m; closer points are the drone itself
MAX_RANGE = 40.0
UPDATE_S, FULL_S = 1.0, 10.0


def leaf_sizes(centres: np.ndarray, resolution: float) -> np.ndarray:
    """The edge of each octree leaf. Leaves lie on a grid of their own size, so the centre of
    a leaf 2^d cubes wide is an odd number of half leaves from 0."""
    half = np.abs(np.rint(np.asarray(centres, float)[:, 0] / (resolution / 2))).astype(np.int64)
    half[half == 0] = 1
    return (half & -half) * resolution


class Matcher:
    """Finds the colours of a scan's points from photos and poses around the same time."""

    def __init__(self, k):
        self.k = k  # fx, fy, cx, cy; None until known
        self.steadiness = Steadiness()
        self._poses: list[tuple] = []
        self._photos: list[tuple] = []
        self._lock = threading.Lock()

    def add_pose(self, stamp: float, position, q, links: dict) -> None:
        """The drone's pose in the world, and those of its links on the drone."""
        self.steadiness.add(stamp, position, q)
        with self._lock:
            self._forget(stamp)
            self._poses.append((stamp, position, q, links))

    def add_photo(self, stamp: float, image: np.ndarray) -> None:
        with self._lock:
            self._forget(stamp)
            self._photos.append((stamp, image))

    def _forget(self, stamp: float) -> None:
        # Poses and photos come on threads of their own, so a little disorder is normal.
        if any(x and x[-1][0] > stamp + 1.0 for x in (self._poses, self._photos)):
            self._poses.clear()  # the world was reset
            self._photos.clear()
        self._poses = [p for p in self._poses if p[0] > stamp - KEEP_S]
        self._photos = [p for p in self._photos if p[0] > stamp - PHOTOS_S]

    def ready(self, stamp: float) -> bool:
        """Whether everything around `stamp` has arrived."""
        with self._lock:
            return bool(self._poses) and self._poses[-1][0] >= stamp + SETTLED_S

    def colors(self, stamp: float, points: np.ndarray):
        """(points in the world, their colours) of a scan in the lidar's frame, None if the
        scan cannot be used."""
        with self._lock:
            poses, photos = list(self._poses), list(self._photos)
        i = pair(stamp, [p[0] for p in photos])
        if i is None or self.k is None or not self.steadiness.steady(stamp):
            return None
        stamp_photo, image = photos[i]
        camera, scan = self._frame(poses, stamp_photo, 'camera_link'), self._frame(
            poses, stamp, 'lidar_link')
        if camera is None or scan is None or self._turning(poses, stamp_photo):
            return None
        points = np.asarray(points, float).reshape(-1, 3)
        with np.errstate(over='ignore', invalid='ignore'):
            reach = np.linalg.norm(points, axis=1)
        points = points[(reach > MIN_RANGE) & (reach < MAX_RANGE)]  # also drops inf and nan
        world = points @ scan[1].T + scan[0]
        cam_rot = camera[1] @ CAMERA_ROT
        cam_pos = camera[0] + camera[1] @ CAMERA_POS
        h, w = image.shape[:2]
        u, v, depth = project(world, cam_pos, cam_rot, self.k, (w, h))
        keep = nearest_in_block(u, v, depth)
        return world[keep], image[v[keep].astype(int), u[keep].astype(int)]

    @staticmethod
    def _frame(poses, stamp: float, link: str):
        """(position, rotation) of a link in the world at `stamp`."""
        i = pair(stamp, [p[0] for p in poses])
        if i is None or link not in poses[i][3]:
            return None
        _, position, q, links = poses[i]
        r = rotation(q)
        at, lq = links[link]
        return np.asarray(position, float) + r @ np.asarray(at, float), r @ rotation(lq)

    @staticmethod
    def _turning(poses, stamp: float) -> bool:
        near = [p for p in poses if abs(p[0] - stamp) <= 0.1 and 'camera_link' in p[3]]
        if len(near) < 2 or near[-1][0] <= near[0][0]:
            return True  # not known
        a, b = near[0][3]['camera_link'][1], near[-1][3]['camera_link'][1]
        dot = min(1.0, abs(sum(x * y for x, y in zip(a, b))))
        return 2.0 * math.acos(dot) / (near[-1][0] - near[0][0]) > MAX_GIMBAL_TURN


def cloud_xyz(msg) -> np.ndarray:
    """(n, 3) points of a ROS PointCloud2."""
    offsets = {f.name: f.offset for f in msg.fields}
    raw = np.frombuffer(msg.data, dtype=np.dtype({
        'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
        'offsets': [offsets[n] for n in 'xyz'], 'itemsize': msg.point_step}))
    return np.stack([raw['x'], raw['y'], raw['z']], axis=-1)


class GzFeed:
    """The drone's photos, scans and poses from Gazebo, into a Matcher."""

    def __init__(self, drone, topics: list[str], matcher: Matcher):
        from gz.msgs10.camera_info_pb2 import CameraInfo
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode

        self.drone, self.matcher = drone, matcher
        self.scans: list[tuple] = []  # waiting, (stamp, points)
        self._lock = threading.Lock()
        self._gz = GzNode()
        own = [t for t in topics if f'/model/{drone.name}/' in t]
        image = next((t for t in own if '/link/camera_link/' in t and t.endswith('/image')), None)
        cloud = next((t for t in own if '/link/lidar_link/' in t and t.endswith('/points')), None)
        if image is None or cloud is None:
            raise RuntimeError(f'{drone.name} has no gimbal camera or no lidar')
        for kind, topic, callback in (
                (Image, image, self._on_image),
                (CameraInfo, image[:-len('image')] + 'camera_info', self._on_info),
                (PointCloudPacked, cloud, self._on_cloud),
                (Pose_V, f'/world/{drone.world}/dynamic_pose/info', self._on_poses)):
            if not self._gz.subscribe(kind, topic, callback):
                raise RuntimeError(f'Could not subscribe to {topic}')

    @staticmethod
    def _stamp(msg) -> float:
        return msg.header.stamp.sec + msg.header.stamp.nsec / 1e9

    def _on_info(self, msg) -> None:
        k = msg.intrinsics.k
        if self.matcher.k is None and len(k) == 9:
            self.matcher.k = (k[0], k[4], k[2], k[5])

    def _on_image(self, msg) -> None:
        if len(msg.data) == msg.height * msg.width * 3:
            self.matcher.add_photo(self._stamp(msg), np.frombuffer(msg.data, np.uint8).reshape(
                msg.height, msg.width, 3))

    def _on_cloud(self, msg) -> None:
        offsets = {f.name: f.offset for f in msg.field}
        raw = np.frombuffer(msg.data, dtype=np.dtype({
            'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
            'offsets': [offsets[n] for n in 'xyz'], 'itemsize': msg.point_step}))
        points = np.stack([raw['x'], raw['y'], raw['z']], axis=-1)
        with self._lock:
            self.scans = self.scans[-9:] + [(self._stamp(msg), points)]

    def _on_poses(self, msg) -> None:
        from swarm_backend.sim.sensor_view import drone_transforms
        poses = [(p.name, p.id, (p.position.x, p.position.y, p.position.z),
                  (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))
                 for p in msg.pose]
        own = drone_transforms(poses, self.drone.name, ['camera_link', 'lidar_link'])
        if own:
            self.matcher.add_pose(self._stamp(msg), own[0][2], own[0][3],
                                  {child: (at, q) for _, child, at, q in own[1:]})

    def take_ready(self) -> list[tuple]:
        """The scans whose poses and photo have arrived."""
        with self._lock:
            ready = [s for s in self.scans if self.matcher.ready(s[0])]
            self.scans = [s for s in self.scans if not self.matcher.ready(s[0])]
        return ready


def wait_for_drone(drone_id: int):
    from swarm_backend.sim.sensor_view import find_drone, gz_topics
    while True:
        topics = gz_topics()
        drone = find_drone(topics, drone_id)
        if drone is not None:
            return drone, topics
        time.sleep(2.0)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--id', type=int, default=0, help='PX4 instance number of the drone')
    parser.add_argument('--ns', default='mapping', help='namespace of octomap_server')
    parser.add_argument('--resolution', type=float, default=RESOLUTION, help='cube size, metres')
    parser.add_argument('--out', type=Path, default=Path('data/map_colors.npz'))
    parser.add_argument('--load', type=Path,
                        help='start from the colours saved in this file (e.g. the same as --out); '
                             'ignored if it does not exist')
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool, UInt8MultiArray

    rclpy.init()
    node = rclpy.create_node('map_colors')
    pub = node.create_publisher(UInt8MultiArray, CUBES_TOPIC, 10)
    full_pub = node.create_publisher(UInt8MultiArray, FULL_TOPIC, QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    latest: dict = {'cloud': None, 'done': False}

    node.create_subscription(PointCloud2, f'/{args.ns.strip("/")}/octomap_point_cloud_centers',
                             lambda m: latest.update(cloud=m),
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
    node.create_subscription(Bool, '/exploration_completed',
                             lambda m: latest.update(done=latest['done'] or m.data), 1)

    def message(data: bytes):
        return UInt8MultiArray(data=array('B', data))

    matcher, table, cubes = Matcher(None), ColorTable(args.resolution), CubeSet(args.resolution)
    first = load(args.load, table, cubes, args.resolution) if args.load else None
    if first is not None:
        pub.publish(message(first))
        node.get_logger().info(f'Started from {len(cubes.arrays()["keys"])} cubes in {args.load}')
    # With nothing loaded this is empty: the page drops the last run's cubes.
    full_pub.publish(message(cubes.full()))
    used = skipped = 0
    feed = None
    keys = None
    updated = full_sent = time.monotonic()
    saved = False
    try:
        feed = GzFeed(*wait_for_drone(args.id), matcher)
        node.get_logger().info('Colouring the map from the gimbal camera')
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            for stamp, points in feed.take_ready():
                found = matcher.colors(stamp, points)
                if found is None:
                    skipped += 1
                else:
                    used += 1
                    table.add(*found)
            now = time.monotonic()
            if now - updated >= UPDATE_S:
                updated = now
                cloud, latest['cloud'] = latest['cloud'], None
                if cloud is not None:
                    centres = cloud_xyz(cloud)
                    keys = split_cubes(centres, leaf_sizes(centres, args.resolution),
                                       args.resolution)
                if keys is not None:
                    data = cubes.update(keys, table)
                    if data is not None:
                        pub.publish(message(data))
            if now - full_sent >= FULL_S:
                full_sent = now
                full_pub.publish(message(cubes.full()))
                node.get_logger().info(f'{len(cubes.arrays()["keys"])} cubes, '
                                       f'{int(cubes.arrays()["seen"].sum())} with a camera colour '
                                       f'({used} scans used, {skipped} not)')
            if latest['done'] and not saved:
                saved = True
                save(args.out, cubes, args.resolution, node)
    except KeyboardInterrupt:
        pass
    except Exception as e:  # ROS shut down while spinning
        if rclpy.ok():
            node.get_logger().error(f'Stopped colouring the map: {e}')
            raise
    finally:
        if not saved and len(cubes.arrays()['keys']):
            save(args.out, cubes, args.resolution, node)
        rclpy.try_shutdown()
    return 0


def load(path: Path, table: ColorTable, cubes: CubeSet, resolution: float) -> bytes | None:
    """Fill table and cubes from a file save() wrote. The message that shows those cubes, or
    None if there is no such file or it does not fit."""
    if not path.is_file():
        print(f'No saved map colours at {path}: starting empty', flush=True)
        return None
    try:
        with np.load(path) as saved:
            if not math.isclose(float(saved['resolution']), resolution):
                print(f'{path} has cubes of {float(saved["resolution"]):g} m, not {resolution:g} m: '
                      'starting empty', flush=True)
                return None
            keys, rgb, seen = saved['keys'], saved['rgb'], saved['seen'].astype(bool)
    except (OSError, KeyError, ValueError) as e:
        print(f'Could not read {path} ({e}): starting empty', flush=True)
        return None
    table.seed(keys[seen], rgb[seen])
    return cubes.update(keys, table) if len(keys) else None


def save(path: Path, cubes: CubeSet, resolution: float, node) -> None:
    try:
        tmp = path.with_name(path.name + '.tmp.npz')  # a crash while writing keeps the old file
        np.savez_compressed(tmp, resolution=resolution, **cubes.arrays())
        tmp.replace(path)
        print(f'Map colours saved as {path}', flush=True)
    except OSError as e:
        print(f'Could not save the map colours: {e}', flush=True)


if __name__ == '__main__':
    sys.exit(main())

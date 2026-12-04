"""Labelled training images for YOLO from Gazebo (`mount-backend.sh gendata`).

    ./mount-backend.sh gendata --run r01 --count 500        one run of 500 images
    ./mount-backend.sh gendata --run r02 --count 500 --seed 2
    ./mount-backend.sh gendata --yaml --val r05 --test r06   data.yaml over all runs

The placed-stills generator of "Training data and YOLO training" in the vault. It needs a
running world (hive_base: trees and a forest behind the targets) and nothing else; no PX4
drone flies. Per run it spawns a bare camera with the x500_gimbal camera's settings
(1280x720, 2.0 rad wide; the same sensors as box_test.py) and a few static, labelled x500s
(and birds with --birds). Then, for every image:
  - the camera goes to a random spot, 20-120 m up, facing a random way, tilted between
    looking a little down (trees and ground behind) and up (sky);
  - the sun gets a random direction from high (day) to just above the horizon (dusk),
    dimmer and warmer the lower it is;
  - 0-3 drones are put at random places in the image (picked from --variants drones of
    random kinds and colours spawned for the run, see target_models.py), each at the
    distance that makes it
    the drawn number of pixels across (2-100 px, mostly around 4 and 20 px). About
    --empty of the images have nothing in view (empty sky, trees: negatives);
  - an unlabelled x500 is put around the camera where the camera drone's own body would
    be (gimbal turned a little from the nose, body tilted as in flight), so its legs and
    propellers show where they do in flight and the model learns they are not targets
    (--no-own-body leaves it out);
  - after the move, the image and Gazebo's visible boxes are saved.

Shadows (default on; --no-shadows gives the old behaviour): the world must have shadows
(worlds/generate_hive_base.py, HIVE_SHADOWS=1, the default) and the sun is switched to cast
them. Every image then has a mode (--shadow-share, --shadow-only, --empty, the rest "other"):
  drone_shadow  1-3 labelled drones, each placed so its own shadow is on the ground in view
                (camera mostly looking down); only the drone is labelled, never the shadow;
  shadow_only   a drone is placed so its shadow is in view but the drone itself is out of
                frame: empty label file (hard negatives, the model must not fire on shadows);
  empty         nothing placed (as before);
  other         drones and birds as before (--no-shadows' mix), shadows only incidentally.
A ground patch of a random colour is laid under the camera in some images (--ground).
Per-image random choices come from Random(f"{seed}-{index}"), so a run can be continued
(--resume) after a crash; a finished run has a DONE file and is skipped.

Output in --out/<run>/ (Ultralytics finds labels/ next to images/):
  images/<run>_00000.png
  labels/<run>_00000.txt   YOLO: class x_centre y_centre width height (fractions);
                           0 drone, 1 bird; empty file = nothing to find
  meta/<run>_00000.json    camera pose, sun, and per object its distance, visible and
                           full box and visibility (visible area / full area)
  objects.csv              one row per object, also the ignored ones (under --min-px)
Train / val / test are split by run, never by image: `--yaml` writes data.yaml with the
runs given to --val and --test and every other run for training.
"""
import argparse
import csv
import json
import math
import random
import os
import sys
import threading
import time
from pathlib import Path

from swarm_backend.datagen.box_test import (BIRD, DRONE, F, HEIGHT_PX, HFOV, WIDTH, Streams,
                                    camera_sdf, drone_sdf, rgb_array, unique_name)

DEFAULT_OUT = Path('/workspace/data/gen')  # /workspace is the repo on the host
CLASSES = {DRONE: 0, BIRD: 1}  # Gazebo label -> YOLO class
NAMES = {0: 'drone', 1: 'bird'}
TOPIC = 'gen_data'
SUN = 'sun'  # the directional light's name in hive_base.sdf
TARGET_WIDTH = {DRONE: 0.6, BIRD: 0.45}  # metres across, to turn pixel size into distance
AREA = 100.0  # camera within this many metres of the world origin, north and east
FOREST_R = 125.0  # hive_base's trees stop 120 m from the origin; beyond it the ground is open
SHADOW_RANGE = 45.0  # Gazebo's shadow map shows a drone's shadow (a soft dark blob) only this close to the camera (measured)
OPEN_RING = (110.0, 380.0)  # cameras of the shadow modes: this far from the origin (ground plane is +-500 m)
MIN_CLEARANCE = 2.0  # metres: targets stay at least this far above the ground
PARK = (0.0, 0.0, -100.0)  # where unused models wait: Gazebo ENU, under the ground
# Where the gimbal camera sits on the x500, in the drone's own frame (x forward, y left,
# z up; metres from the model's origin at its feet): PX4's x500_gimbal mounts the gimbal
# 0.26 m up, turned half a turn, and the camera is 0.0412 m behind and 0.162 m below the
# gimbal's origin, so 0.04 m ahead of and 0.10 m above the feet. The gimbal's yaw and pitch
# joints turn the camera about (nearly) that point, so it stays there.
CAMERA_ON_BODY = (0.0412, 0.0, 0.098)


# ----- random choices (pure, seeded) -----

def pixel_size(rng: random.Random) -> float:
    """Width in the image (px) of a target: 2-100 px, weighted towards 4 px (where the
    report's detector must find it) and 20 px (where it must tell drone from bird)."""
    pick = rng.random()
    if pick < 0.35:
        return min(max(rng.gauss(4.0, 1.2), 2.0), 8.0)
    if pick < 0.65:
        return min(max(rng.gauss(20.0, 5.0), 10.0), 35.0)
    return math.exp(rng.uniform(math.log(2.0), math.log(100.0)))


def camera_pose(rng: random.Random, pitch_deg: tuple[float, float] = (-15.0, 35.0),
                ring: tuple[float, float] | None = None,
                up_m: tuple[float, float] = (20.0, 120.0)) -> dict:
    """Where the camera is (north, east, up; metres) and where it looks: heading (radians
    from north, clockwise) and pitch (radians, up positive). `ring` (min, max): at this
    distance from the origin (over the open ground around the forest) instead of within
    AREA metres of it."""
    if ring:
        r, a = rng.uniform(*ring), rng.uniform(0.0, 2 * math.pi)
        north, east = r * math.cos(a), r * math.sin(a)
    else:
        north, east = rng.uniform(-AREA, AREA), rng.uniform(-AREA, AREA)
    return {'north': north, 'east': east,
            'up': rng.uniform(*up_m), 'heading': rng.uniform(0.0, 2 * math.pi),
            'pitch': math.radians(rng.uniform(*pitch_deg))}


def sun(rng: random.Random, elevation_deg: tuple[float, float] = (2.0, 70.0),
        azimuth_deg: tuple[float, float] = (0.0, 360.0),
        azimuth_skip: tuple[float, float] | None = None, min_strength: float = 0.25) -> dict:
    """A sun from high (day) to just above the horizon (dusk): elevation and azimuth
    (degrees), the direction its light travels (Gazebo ENU) and its colour. `azimuth_skip`
    leaves a sector of azimuths out (kept for the test runs); `min_strength` is the
    dimmest the light gets (with shadows on it stays high, so the shadows show)."""
    elevation = rng.uniform(*elevation_deg)
    azimuth = rng.uniform(*azimuth_deg)
    while azimuth_skip and azimuth_skip[0] <= azimuth % 360.0 < azimuth_skip[1]:
        azimuth = rng.uniform(*azimuth_deg)
    e, a = math.radians(elevation), math.radians(azimuth)
    towards_sun = (math.cos(e) * math.sin(a), math.cos(e) * math.cos(a), math.sin(e))  # ENU
    strength = min(max(math.sin(e) / math.sin(math.radians(30)), min_strength), 1.0)
    warm = min(max((elevation - 2.0) / 25.0, 0.0), 1.0)  # 0 at dusk, 1 by 27 degrees
    colour = (strength, strength * (0.75 + 0.25 * warm), strength * (0.55 + 0.45 * warm))
    return {'elevation_deg': round(elevation, 1), 'azimuth_deg': round(azimuth, 1),
            'direction': tuple(round(-c, 4) for c in towards_sun),
            'diffuse': tuple(round(c, 3) for c in colour)}


def own_body(rng: random.Random, camera: dict) -> dict:
    """The camera drone's own body for a camera pose: the gimbal turned up to about 60
    degrees from the nose (mostly near it), the body pitched as in flight (nose down when
    flying forward) and rolled a little. Its parts (legs, propellers) then show in the
    image where they would in flight, as background the model must learn to ignore."""
    yaw_offset = math.radians(min(max(rng.gauss(0.0, 20.0), -60.0), 60.0))
    return {'heading': (camera['heading'] - yaw_offset) % (2 * math.pi),
            'pitch': math.radians(rng.uniform(-15.0, 8.0)),
            'roll': math.radians(rng.uniform(-8.0, 8.0))}


def body_pose(camera: dict, body: dict) -> tuple[tuple, tuple]:
    """Gazebo position (ENU) and orientation of the own body so that its camera mount
    (CAMERA_ON_BODY) is where the camera is."""
    from swarm_backend.sim.ground_truth import rotate
    q = quaternion(body['heading'], body['pitch'], body['roll'])
    offset = rotate(q, CAMERA_ON_BODY)
    cam = enu((camera['north'], camera['east'], -camera['up']))
    return tuple(c - o for c, o in zip(cam, offset)), q


# ----- geometry (pure) -----

def axes(heading: float, pitch: float):
    """The camera's forward, right and down directions in world NED."""
    ch, sh, cp, sp = math.cos(heading), math.sin(heading), math.cos(pitch), math.sin(pitch)
    forward = (cp * ch, cp * sh, -sp)
    right = (-sh, ch, 0.0)
    down = (sp * ch, sp * sh, cp)  # forward x right
    return forward, right, down


def camera_axes(camera: dict):
    """forward, right, down of a camera dict: given directly ('axes', e.g. from Gazebo's
    poses of a real gimbal camera) or from its heading and pitch."""
    return camera['axes'] if 'axes' in camera else axes(camera['heading'], camera['pitch'])


def quaternion(heading: float, pitch: float = 0.0, roll: float = 0.0):
    """Gazebo (x, y, z, w) of a model whose +x points along heading (from north, clockwise)
    and pitch (up positive), rolled about that axis (right side down positive)."""
    yaw, gz_pitch, gz_roll = math.pi / 2 - heading, -pitch, roll  # ENU, y to the left
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(gz_pitch / 2), math.sin(gz_pitch / 2)
    cr, sr = math.cos(gz_roll / 2), math.sin(gz_roll / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def enu(ned: tuple) -> tuple:
    return (ned[1], ned[0], -ned[2])


def place(camera: dict, u: float, v: float, distance: float) -> tuple:
    """The world point (north, east, up) `distance` metres from the camera along the ray
    through pixel (u, v)."""
    forward, right, down = camera_axes(camera)
    x, y = (u - WIDTH / 2) / F, (v - HEIGHT_PX / 2) / F
    ray = tuple(f + x * r + y * d for f, r, d in zip(forward, right, down))
    norm = math.sqrt(sum(c * c for c in ray))
    north, east, down_ = (distance * c / norm for c in ray)
    return (camera['north'] + north, camera['east'] + east, camera['up'] - down_)


def project_back(camera: dict, at: tuple) -> tuple[float, float]:
    """Pixel (u, v) of a world point (north, east, up) for the camera; used to match a
    Gazebo box to the model placed there. Points behind the camera give the centre."""
    forward, right, down = camera_axes(camera)
    rel = (at[0] - camera['north'], at[1] - camera['east'], camera['up'] - at[2])
    depth = sum(a * b for a, b in zip(rel, forward))
    if depth <= 0:
        return (WIDTH / 2, HEIGHT_PX / 2)
    return (WIDTH / 2 + F * sum(a * b for a, b in zip(rel, right)) / depth,
            HEIGHT_PX / 2 + F * sum(a * b for a, b in zip(rel, down)) / depth)


def in_frame(camera: dict, at: tuple, margin: float = 0.0) -> bool:
    """Whether the world point (north, east, up) is in front of the camera and inside the
    image, `margin` px in from the edges (negative: also that much outside)."""
    forward, _, _ = camera_axes(camera)
    rel = (at[0] - camera['north'], at[1] - camera['east'], camera['up'] - at[2])
    if sum(a * b for a, b in zip(rel, forward)) <= 0.1:
        return False
    u, v = project_back(camera, at)
    return margin <= u <= WIDTH - margin and margin <= v <= HEIGHT_PX - margin


def shadow_on_ground(at: tuple, light: dict) -> tuple:
    """Where the shadow of the point `at` (north, east, up) falls on the ground (up = 0),
    for the sun of sun(): the point's height over sin(elevation) along the light."""
    e, a = math.radians(light['elevation_deg']), math.radians(light['azimuth_deg'])
    t = at[2] / math.sin(e)
    return (at[0] - t * math.cos(e) * math.cos(a), at[1] - t * math.cos(e) * math.sin(a), 0.0)


def ground_point(camera: dict, u: float, v: float, max_range: float = 350.0):
    """Where the ray through pixel (u, v) meets the ground (north, east, 0) and the
    distance to it; None if it looks above the horizon or further than max_range."""
    forward, right, down = camera_axes(camera)
    x, y = (u - WIDTH / 2) / F, (v - HEIGHT_PX / 2) / F
    ray = tuple(f + x * r + y * d for f, r, d in zip(forward, right, down))
    norm = math.sqrt(sum(c * c for c in ray))
    if ray[2] <= 1e-3 * norm:  # NED down component: must point down
        return None
    dist = camera['up'] / (ray[2] / norm)
    if dist > max_range:
        return None
    return (camera['north'] + ray[0] / norm * dist, camera['east'] + ray[1] / norm * dist,
            0.0), dist


def shadow_only_spot(rng: random.Random, camera: dict, light: dict, width: float,
                     tries: int = 60, min_radius: float = 0.0,
                     max_range: float = SHADOW_RANGE):
    """A drone position (north, east, up) whose shadow falls in the image (on the ground, at
    least 12 px from the edges) while the drone itself is out of frame, 15 px beyond the
    edge or behind the camera; None if no such place was found."""
    e, a = math.radians(light['elevation_deg']), math.radians(light['azimuth_deg'])
    for _ in range(tries):
        hit = ground_point(camera, rng.uniform(12, WIDTH - 12), rng.uniform(12, HEIGHT_PX - 12))
        if hit is None:
            continue
        ground, dist = hit
        if dist < 8.0 or dist > max_range or math.hypot(ground[0], ground[1]) < min_radius:
            continue
        height = rng.uniform(MIN_CLEARANCE + 3.0, 90.0)
        t = height / math.sin(e)
        at = (ground[0] + t * math.cos(e) * math.cos(a), ground[1] + t * math.cos(e) * math.sin(a),
              height)
        reach = F * width / max(math.dist((camera['north'], camera['east'], camera['up']), at), 1.0)
        if not in_frame(camera, at, -15.0 - reach):  # the whole drone, not just its centre, is out
            return at
    return None


def targets(rng: random.Random, camera: dict, kinds: list[int], tries: int = 20,
            widths: list[float] | None = None, accept=None):
    """For each label in `kinds`: (label, pixel size drawn, position, heading, pitch, roll),
    placed somewhere in the image at the distance that gives that size (for an object
    `widths[i]` metres across, default TARGET_WIDTH of its label), above the ground.
    Targets that find no place in `tries` draws come back as None, so the list stays in
    step with `kinds`. `accept(kind, at)` can turn a place down (e.g. shadow out of view)."""
    out = []
    for i, kind in enumerate(kinds):
        width = widths[i] if widths else TARGET_WIDTH[kind]
        found = None
        for _ in range(tries):
            size = pixel_size(rng)
            distance = F * width / size
            margin = size / 2 + 2
            u, v = rng.uniform(margin, WIDTH - margin), rng.uniform(margin, HEIGHT_PX - margin)
            at = place(camera, u, v, distance)
            if (at[2] >= MIN_CLEARANCE and distance > 1.5
                    and (accept is None or accept(kind, at))):
                tilt = 15.0 if kind == DRONE else 25.0  # degrees: drones fly, birds bank
                found = (kind, size, at, rng.uniform(0, 2 * math.pi),
                         math.radians(rng.uniform(-tilt, tilt)),
                         math.radians(rng.uniform(-tilt, tilt)))
                break
        out.append(found)
    return out


class TargetPool:
    """The models a run places in front of the camera: `variants` labelled drones of
    random kinds and colours (target_models.py) and `birds` labelled birds of random kinds
    from `bird_kinds` (birds.py), spawned once out of sight; per image a few of them are
    moved into view and the rest parked."""

    def __init__(self, gazebo, rng: random.Random, variants: int, kinds: list[str],
                 recolour: float, birds: int, bird_kinds: list[str]):
        from swarm_backend.datagen import target_models
        self.gazebo = gazebo
        self.names = target_names('gen_drone', variants)
        self.variants = [target_models.pick(rng, kinds, recolour) for _ in range(variants)]
        self.birds = [f'gen_bird_{i}' for i in range(birds)]
        from swarm_backend.sim.birds import KINDS as BIRD_KINDS
        self.bird_kinds = [rng.choice(bird_kinds) for _ in range(birds)]
        self._bird_spans = [BIRD_KINDS[k].span for k in self.bird_kinds]
        self._library = target_models.Library()

    def spawn(self) -> bool:
        from swarm_backend.sim.birds import KINDS, bird_sdf
        for name in self.names + self.birds:
            self.gazebo.remove(name)  # left over from an earlier run
        ok = all(self.gazebo.spawn_sdf(n, self._library.sdf(n, v, DRONE), 0.0, 0.0, PARK[2])
                 for n, v in zip(self.names, self.variants))
        return ok and all(self.gazebo.spawn_sdf(n, bird_sdf(n, KINDS[k], BIRD), 0.0, 0.0, PARK[2])
                          for n, k in zip(self.birds, self.bird_kinds))

    def plan(self, rng: random.Random, camera: dict, drones: int, birds: int,
             light: dict | None = None, mode: str = 'other',
             min_shadow_radius: float = 0.0, shadow_range: float = SHADOW_RANGE) -> list[dict]:
        """Pick `drones` drone variants and `birds` birds and decide where in the camera's
        image they go: dicts with model, label, variant, size (drawn px), at (north,
        east, up), heading, pitch, roll. Nothing moves yet (see apply). `mode` (needs
        `light`, the sun() dict): 'drone_shadow' only accepts places whose shadow falls in
        the image; 'shadow_only' puts each drone where its shadow is in view and it is not.
        `min_shadow_radius`: the shadow must fall this far from the origin (outside the forest,
        whose crowns would hide it)."""
        chosen = [(n, DRONE, v.name, v.width) for n, v in rng.sample(
            list(zip(self.names, self.variants)), min(drones, len(self.names)))]
        chosen += [(n, BIRD, k, span) for n, k, span in rng.sample(
            list(zip(self.birds, self.bird_kinds, self._bird_spans)), min(birds, len(self.birds)))]
        if mode == 'shadow_only':
            spots = []
            for _, label, _, width in chosen:
                at = shadow_only_spot(rng, camera, light, width, min_radius=min_shadow_radius,
                                       max_range=shadow_range)
                spots.append(None if at is None else (
                    label, F * width / max(math.dist(
                        (camera['north'], camera['east'], camera['up']), at), 1.0),
                    at, rng.uniform(0, 2 * math.pi), math.radians(rng.uniform(-15, 15)),
                    math.radians(rng.uniform(-15, 15))))
        else:
            accept = None
            if mode == 'drone_shadow':
                def accept(kind, at):
                    if kind != DRONE:
                        return True
                    shadow = shadow_on_ground(at, light)
                    return (in_frame(camera, shadow, 6.0)
                            and math.dist((camera['north'], camera['east'], camera['up']),
                                          shadow) <= shadow_range
                            and math.hypot(shadow[0], shadow[1]) >= min_shadow_radius)
            spots = targets(rng, camera, [c[1] for c in chosen], tries=60 if accept else 20,
                            widths=[c[3] for c in chosen], accept=accept)
        return [{'model': n, 'label': label, 'variant': variant,
                 'size': spot[1], 'at': spot[2], 'heading': spot[3], 'pitch': spot[4],
                 'roll': spot[5]}
                for (n, label, variant, _), spot in zip(chosen, spots) if spot is not None]

    def apply(self, placed: list[dict]) -> None:
        """Move the planned models in Gazebo and park the others (self.ok: all moves worked)."""
        self.ok = True
        for p in placed:
            self.ok &= self.gazebo.set_pose(p['model'], enu((p['at'][0], p['at'][1], -p['at'][2])),
                                            quaternion(p['heading'], p['pitch'], p['roll']))
        used = {p['model'] for p in placed}
        for name in self.names + self.birds:
            if name not in used:
                self.ok &= self.gazebo.set_pose(name, PARK, (0.0, 0.0, 0.0, 1.0))

    def place(self, rng: random.Random, camera: dict, drones: int, birds: int) -> list[dict]:
        """plan() and apply() at once (gen_live.py)."""
        placed = self.plan(rng, camera, drones, birds)
        self.apply(placed)
        return placed

    def remove(self) -> None:
        for name in self.names + self.birds:
            self.gazebo.remove(name)


GROUND_COLOURS = {  # name: (r, g, b) of the ground patches (diffuse), for terrain variety
    'dry_grass': (0.46, 0.42, 0.24), 'sand': (0.62, 0.55, 0.40), 'gravel': (0.45, 0.44, 0.42),
    'meadow': (0.30, 0.46, 0.20), 'snow': (0.82, 0.85, 0.88), 'dark_soil': (0.20, 0.15, 0.11)}
GROUND_Z = 0.07  # patch centre height: above the world's roads (<= 0.046) and below the camera


class GroundPatches:
    """Big flat boxes of a few ground colours, parked under the world; per image one can be
    laid under the camera (over the world's moss, road and dirt) so the model sees shadows
    on other grounds than hive_base's dark green."""
    SIZE = 2600.0  # wider than the camera's 1000 m clip plane, whatever its place in the ring

    def __init__(self, gazebo):
        self.gazebo = gazebo
        self.names = {n: f'gen_ground_{n}'.replace('_', '') for n in GROUND_COLOURS}

    def sdf(self, name: str, rgb: tuple) -> str:
        r, g, b = rgb
        return (f'<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>'
                f'<link name="link"><visual name="v"><geometry><box><size>{self.SIZE} {self.SIZE} '
                f'0.02</size></box></geometry><material><ambient>{r} {g} {b} 1</ambient>'
                f'<diffuse>{r} {g} {b} 1</diffuse><specular>0.05 0.05 0.05 1</specular></material>'
                '</visual></link></model></sdf>')

    def spawn(self) -> bool:
        for n, rgb in GROUND_COLOURS.items():
            self.gazebo.remove(self.names[n])
        return all(self.gazebo.spawn_sdf(self.names[n], self.sdf(self.names[n], rgb),
                                         0.0, 0.0, PARK[2]) for n, rgb in GROUND_COLOURS.items())

    def show(self, chosen: str | None, camera: dict) -> bool:
        """Lay patch `chosen` (or none) under the camera and park the others."""
        ok = True
        for n in GROUND_COLOURS:
            if n == chosen:
                ok &= self.gazebo.set_pose(self.names[n], (camera['east'], camera['north'], GROUND_Z),
                                           (0.0, 0.0, 0.0, 1.0))
            else:
                ok &= self.gazebo.set_pose(self.names[n], PARK, (0.0, 0.0, 0.0, 1.0))
        return ok

    def remove(self) -> None:
        for n in GROUND_COLOURS:
            self.gazebo.remove(self.names[n])


# ----- labels (pure) -----

def yolo_line(box: dict) -> str:
    """One YOLO label line from a visible box (box_test.box_dict) with a Gazebo label."""
    return (f"{CLASSES[box['label']]} {box['u'] / WIDTH:.6f} {box['v'] / HEIGHT_PX:.6f} "
            f"{box['width'] / WIDTH:.6f} {box['height'] / HEIGHT_PX:.6f}")


def objects(visible: list[dict], full: list[dict], min_px: float):
    """(label lines, rows for objects.csv) from the boxes of one image. Visible and full
    boxes are paired by label and nearest centre. Objects whose visible box is under
    `min_px` (or that are fully hidden) get no label line and are marked ignored."""
    lines, rows, unused = [], [], list(visible)
    for f in full:
        same = [b for b in unused if b['label'] == f['label']]
        vis = min(same, key=lambda b: math.dist((b['u'], b['v']), (f['u'], f['v'])),
                  default=None)
        if vis is not None:
            unused.remove(vis)
        area = f['width'] * f['height']
        visibility = (vis['width'] * vis['height'] / area) if vis and area > 0 else 0.0
        size = max(vis['width'], vis['height']) if vis else 0.0
        keep = vis is not None and size >= min_px
        if keep:
            lines.append(yolo_line(vis))
        rows.append({'class': NAMES[CLASSES[f['label']]], 'visible_px': round(size, 1),
                     'full_px': round(max(f['width'], f['height']), 1),
                     'visibility': round(min(visibility, 1.0), 3), 'labelled': keep,
                     'visible': vis, 'full': f})
    return lines, rows


def match(rows: list[dict], camera: dict, placed: list[tuple]) -> None:
    """Adds to each row the distance and drawn size of the placed model (label, drawn px,
    position) of its class nearest its full box, for P(detect) vs range later."""
    cam = (camera['north'], camera['east'], camera['up'])
    for row in rows:
        same = [p for p in placed if NAMES[CLASSES[p[0]]] == row['class']]
        box = (row['full']['u'], row['full']['v'])
        near = min(same, key=lambda p: math.dist(project_back(camera, p[2]), box), default=None)
        row['distance'] = round(math.dist(cam, near[2]), 2) if near else None
        row['drawn_px'] = round(near[1], 2) if near else None


def size_histogram(sizes: list[float]) -> list[tuple[str, int]]:
    """Counts per pixel-size bin, as the report asks for (recall vs pixel size)."""
    edges = [2, 4, 8, 16, 32, 64, 128]
    bins = [(f'{a}-{b} px', sum(a <= s < b for s in sizes)) for a, b in zip(edges, edges[1:])]
    return [('<2 px', sum(s < 2 for s in sizes))] + bins + [('128+ px', sum(s >= 128 for s in sizes))]


def data_yaml(root: Path, runs: list[str], val: list[str], test: list[str]) -> str:
    """Ultralytics data.yaml: every run not in val or test is for training."""
    def listing(names):
        return '\n'.join(f'  - {name}/images' for name in names) or '  []'
    train = [r for r in runs if r not in val and r not in test]
    return (f'# Written by gen_data.py. Split by run.\npath: {root}\n'
            f'train:\n{listing(train)}\nval:\n{listing(val)}\ntest:\n{listing(test)}\n'
            'names:\n  0: drone\n  1: bird\n')


def target_names(base: str, count: int) -> list[str]:
    """Model names for the placed drones, ending in a letter, not a number: a model with
    sensors gets Gazebo topics, and then a name like gen_drone_0 would be taken for PX4
    drone 0 by sensor_view / save_images (they match <model>_<id>). The look-only copies of
    target_models.py have no sensors, but the names stay safe either way."""
    return [f'{base}_{chr(ord("a") + i)}' for i in range(count)]


def add_variety_options(parser: argparse.ArgumentParser) -> None:
    """The options for which drones are placed (gen_data.py and gen_live.py)."""
    from swarm_backend.datagen import target_models
    parser.add_argument('--kinds', nargs='+', choices=list(target_models.KINDS),
                        default=list(target_models.KINDS),
                        help='drone models to place (default: all of them)')
    parser.add_argument('--variants', type=int, default=8,
                        help='different drones (kind + colour) spawned for the run '
                             '(default %(default)s)')
    parser.add_argument('--recolour', type=float, default=0.5,
                        help='share of them repainted in a plain colour (default %(default)s)')


def add_bird_options(parser: argparse.ArgumentParser) -> None:
    from swarm_backend.sim import birds
    parser.add_argument('--bird-kinds', nargs='+', choices=list(birds.KINDS),
                        default=birds.FLYING,
                        help='bird models to place (default: the ones in a flying pose)')


# ----- writing a run -----

def prepare_run(out: Path, resume: bool = False) -> int | None:
    """Make out/images, labels and meta. Returns the index to start at (0 for a new run), or
    None if the run already has images and `resume` is off. With `resume`, an unfinished
    run goes on after its last complete image (an image without its meta file is dropped);
    a finished one (DONE file) is left alone and gives -1."""
    images = out / 'images'
    if images.exists() and any(images.iterdir()):
        if not resume:
            print(f'{out} already has images: pick another --run name or move it away.')
            return None
        if (out / 'DONE').exists():
            print(f'{out} is finished (DONE), skipped.')
            return -1
        done = {int(p.stem.rsplit('_', 1)[1]) for p in (out / 'meta').glob('*.json')}
        for sub in ('images', 'labels'):  # leftovers of an image whose meta was not written
            for p in (out / sub).iterdir():
                if int(p.stem.rsplit('_', 1)[1]) not in done:
                    p.unlink()
        return max(done) + 1 if done else 0
    for sub in ('images', 'labels', 'meta'):
        (out / sub).mkdir(parents=True, exist_ok=True)
    return 0


class RunWriter:
    """Writes one run: images/, labels/ (YOLO), meta/ (JSON) and objects.csv, and prints
    progress and the pixel-size histogram (used by gen_data.py and gen_live.py)."""

    FIELDS = ['image', 'class', 'visible_px', 'full_px', 'visibility', 'labelled',
              'distance', 'drawn_px']

    def __init__(self, out: Path, count: int, min_px: float):
        self.out, self.count, self.min_px = out, count, min_px
        self._csv = open(out / 'objects.csv', 'a', newline='')
        self._writer = csv.DictWriter(self._csv, self.FIELDS)
        if self._csv.tell() == 0:
            self._writer.writeheader()
        self.sizes: list[float] = []
        self.saved = 0
        self.modes: dict[str, int] = {}
        self._started = time.monotonic()

    def save(self, name: str, image, visible: list[dict], full: list[dict], camera: dict,
             placed: list[tuple], meta: dict) -> None:
        """One image (a gz Image message) with its boxes (box_test.box_dict) and what was
        placed where ((label, drawn px, position) per model), plus `meta` for its JSON."""
        import cv2
        lines, rows = objects(visible, full, self.min_px)
        cv2.imwrite(str(self.out / 'images' / f'{name}.png'),
                    cv2.cvtColor(rgb_array(image), cv2.COLOR_RGB2BGR))
        (self.out / 'labels' / f'{name}.txt').write_text(''.join(line + '\n' for line in lines))
        match(rows, camera, placed)
        (self.out / 'meta' / f'{name}.json').write_text(json.dumps(
            {'image': f'{name}.png', **meta, 'objects': rows}, indent=1))
        for row in rows:
            self._writer.writerow({'image': name, **{k: row[k] for k in self.FIELDS
                                                     if k != 'image'}})
            if row['labelled']:
                self.sizes.append(row['visible_px'])
        self.saved += 1
        self.modes[meta.get('mode', '')] = self.modes.get(meta.get('mode', ''), 0) + 1
        if self.saved % 10 == 0 or self.saved == self.count:
            rate = self.saved / (time.monotonic() - self._started)
            print(f'{self.saved}/{self.count} images ({rate:.2f}/s), '
                  f'{len(self.sizes)} objects labelled', flush=True)

    def close(self) -> None:
        self._csv.close()
        print(f'\n{self.saved} images in {self.out}; modes {self.modes}. '
              'Labelled objects by visible size:')
        for label, count in size_histogram(self.sizes):
            print(f'  {label:>9}: {count}')


# ----- the run (needs Gazebo) -----

def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--run', help='name of this run (folder and file names), e.g. r01')
    parser.add_argument('--count', type=int, default=100, help='images (default %(default)s)')
    parser.add_argument('--seed', type=int, help='random seed (default: from the run name)')
    parser.add_argument('--out', type=Path, default=DEFAULT_OUT)
    parser.add_argument('--drones', type=int, default=3, help='most drones in one image')
    add_variety_options(parser)
    parser.add_argument('--birds', type=int, default=2,
                        help='most birds in one image (0-this many; default %(default)s)')
    add_bird_options(parser)
    parser.add_argument('--no-own-body', action='store_true',
                        help='leave out the camera drone\'s own body (legs, propellers)')
    parser.add_argument('--empty', type=float, default=0.15,
                        help='share of images with nothing in view (default %(default)s)')
    parser.add_argument('--no-shadows', action='store_true',
                        help='the old behaviour: sun without shadows, no shadow images')
    parser.add_argument('--shadow-share', type=float, default=0.45,
                        help='share of images with labelled drones whose shadows are in view '
                             '(default %(default)s)')
    parser.add_argument('--shadow-only', type=float, default=0.25,
                        help='share of images with a shadow in view and its drone out of '
                             'frame: empty labels (default %(default)s); what is left over '
                             'after these and --empty is "other": drones and birds as before')
    parser.add_argument('--ground', type=float, default=0.4,
                        help='share of images with a coloured ground patch under the '
                             'camera (default %(default)s)')
    parser.add_argument('--sun-elev', nargs=2, type=float, metavar=('MIN', 'MAX'),
                        help='sun elevation range in degrees (default 8 75 with shadows)')
    parser.add_argument('--sun-az', nargs=2, type=float, metavar=('MIN', 'MAX'),
                        default=[0.0, 360.0], help='sun azimuth range in degrees')
    parser.add_argument('--sun-az-skip', nargs=2, type=float, metavar=('MIN', 'MAX'),
                        help='sector of azimuths the sun never takes (kept for test runs)')
    parser.add_argument('--shadow-range', type=float, default=SHADOW_RANGE,
                        help='furthest a shadow is placed from the camera, metres '
                             '(default %(default)s)')
    parser.add_argument('--far', type=float, default=400.0,
                        help='far clip plane of the camera in metres; Gazebo spreads its shadow '
                             'map over the view range, so a shorter range gives sharper '
                             'shadows (default %(default)s)')
    parser.add_argument('--stall', type=float, default=240.0,
                        help='give up (exit code 3) when no image was finished for this many '
                             'seconds; 0 = never (default %(default)s)')
    parser.add_argument('--resume', action='store_true',
                        help='go on with an unfinished run, skip a finished one (DONE file)')
    parser.add_argument('--min-px', type=float, default=2.0,
                        help='objects smaller than this get no label (default %(default)s)')
    parser.add_argument('--timeout', type=float, default=30.0,
                        help='wall-clock seconds to wait for an image (default %(default)s)')
    parser.add_argument('--yaml', action='store_true',
                        help='only write --out/data.yaml from the runs there')
    parser.add_argument('--val', nargs='*', default=[], help='runs for validation (--yaml)')
    parser.add_argument('--test', nargs='*', default=[], help='runs for testing (--yaml)')
    args = parser.parse_args(argv)

    if args.yaml:
        runs = sorted(p.name for p in args.out.iterdir() if (p / 'images').is_dir())
        missing = [r for r in args.val + args.test if r not in runs]
        if missing:
            print(f'No such runs in {args.out}: {", ".join(missing)}')
            return 1
        (args.out / 'data.yaml').write_text(data_yaml(args.out, runs, args.val, args.test))
        print(f'Wrote {args.out / "data.yaml"}: {len(runs) - len(args.val) - len(args.test)} '
              f'training runs, val {args.val}, test {args.test}')
        return 0
    if not args.run:
        parser.error('--run is needed (or --yaml)')
    return generate(args)


def choose_mode(rng: random.Random, args) -> str:
    """empty / shadow_only / drone_shadow / other, by the shares of the options."""
    if args.no_shadows:
        return 'empty' if rng.random() < args.empty else 'other'
    pick = rng.random()
    if pick < args.empty:
        return 'empty'
    if pick < args.empty + args.shadow_only:
        return 'shadow_only'
    if pick < args.empty + args.shadow_only + args.shadow_share:
        return 'drone_shadow'
    return 'other'


def plan_image(rng: random.Random, args) -> dict:
    """Everything random about one image, from its own rng: mode, sun, ground patch, and
    camera pose (shadow modes look mostly down, so the ground and the shadows are in view)."""
    mode = choose_mode(rng, args)
    shadows = not args.no_shadows
    light = sun(rng, tuple(args.sun_elev or ((8.0, 75.0) if shadows else (2.0, 70.0))),
                tuple(args.sun_az), tuple(args.sun_az_skip) if args.sun_az_skip else None,
                min_strength=0.6 if shadows else 0.25)
    shadow_mode = mode in ('drone_shadow', 'shadow_only')
    pitch = (-80.0, 12.0) if shadow_mode else (-15.0, 35.0)
    # shadows only show within SHADOW_RANGE, so the shadow cameras are mostly low (20-42 m);
    # the rest go up to 120 m and place their shadows 3x as far (mostly too faint to see: the
    # labelled drone is still right, and the shadow-only image is then a plain background)
    low = shadow_mode and rng.random() < 0.85
    up_m = (20.0, 42.0) if low else (20.0, 120.0)
    ground = rng.choice(list(GROUND_COLOURS)) if rng.random() < args.ground else None
    # 80% of the shadow images are taken over the open ground around the forest, where the
    # shadow lies on the ground; the rest in the forest, where it falls on the crowns
    open_ground = mode in ('drone_shadow', 'shadow_only') and rng.random() < 0.8
    return {'mode': mode, 'light': light, 'pitch': pitch, 'up': up_m, 'range_scale': 1.0 if low else 3.0, 'ground': ground, 'open': open_ground}


def generate(args) -> int:
    from swarm_backend.sim.birds import Gazebo

    rng = random.Random(args.seed if args.seed is not None else args.run)
    out = args.out / args.run
    start = prepare_run(out, args.resume)
    if start is None:
        return 1
    if start < 0 or start >= args.count:
        (out / 'DONE').touch()
        return 0

    gazebo = Gazebo()
    camera_name = 'gen_camera_main'  # fixed, so a run that was killed does not leave a camera behind
    gazebo.remove(camera_name)
    self_name = 'gen_own_body'  # unlabelled: never boxed, only seen
    pool = TargetPool(gazebo, rng, max(args.variants, args.drones), args.kinds, args.recolour,
                      args.birds, args.bird_kinds)
    patches = GroundPatches(gazebo)
    gazebo.remove(self_name)
    streams = Streams(TOPIC)
    spawned = [gazebo.spawn_sdf(camera_name, camera_sdf(camera_name, TOPIC, far=args.far), 0.0, 0.0, 50.0)]
    spawned.append(pool.spawn())
    spawned.append(patches.spawn() if args.ground > 0 else True)
    if not args.no_own_body:
        spawned.append(gazebo.spawn_sdf(self_name, drone_sdf(self_name, label=None),
                                        0.0, 0.0, PARK[2]))
    if not all(spawned):
        print('Could not spawn the camera or the models (see box_test for the same setup).')
        return 1
    print('Drones this run: ' + ', '.join(v.name for v in pool.variants))

    deadline = time.monotonic() + args.timeout
    while not streams.images and time.monotonic() < deadline:
        time.sleep(0.1)
    if not streams.images:
        print(f'No image on {TOPIC}/image after {args.timeout:.0f} s. Is Gazebo paused?')
        return 1

    writer = RunWriter(out, args.count, args.min_px)
    finished = False
    progress = [time.monotonic()]

    def watchdog():
        # Gazebo (software rendering) sometimes stalls and the gz-transport calls then hang for
        # good: leave with an error, the caller (training/gen_shadow_set.sh) starts the run
        # again with --resume
        while True:
            time.sleep(10.0)
            if time.monotonic() - progress[0] > args.stall:
                print(f'No progress for {args.stall:.0f} s, giving up (resume with --resume).',
                      flush=True)
                os._exit(3)
    if args.stall > 0:
        threading.Thread(target=watchdog, daemon=True).start()
    try:
        for i in range(start, args.count):
            name = f'{args.run}_{i:05d}'
            irng = random.Random(f'{args.seed if args.seed is not None else args.run}-{i}')
            plan = plan_image(irng, args)
            mode, light = plan['mode'], plan['light']
            placed = []
            for _ in range(8):  # a camera pose in which the shadow modes find their places
                camera = camera_pose(irng, plan['pitch'], OPEN_RING if plan['open'] else None, plan['up'])
                if mode == 'empty':
                    break
                drones = 1 if mode == 'shadow_only' else irng.randint(1, max(1, args.drones))
                birds = (irng.randint(1, args.birds) if mode == 'other' and args.birds else 0)
                placed = pool.plan(irng, camera, drones, birds, light, mode,
                                   FOREST_R if plan['open'] else 0.0,
                                   args.shadow_range * plan['range_scale'])
                if placed:
                    break
            if mode != 'empty' and not placed:
                mode = 'empty'  # nothing found a place: a plain background image
            body = None if args.no_own_body else own_body(irng, camera)

            ok = gazebo.set_pose(camera_name, enu((camera['north'], camera['east'], -camera['up'])),
                                 quaternion(camera['heading'], camera['pitch']))
            if body is not None:
                ok &= gazebo.set_pose(self_name, *body_pose(camera, body))
            gazebo.set_sun(SUN, light['direction'], light['diffuse'],
                           cast_shadows=not args.no_shadows)
            if args.ground > 0:
                ok &= patches.show(plan['ground'], camera)
            pool.apply(placed)
            if not ok:
                print(f'{name}: moving the camera failed, skipped')
                continue
            if not pool.ok:
                # The labels still come from what Gazebo shows, so the image stays usable;
                # only its 'placed' list may be off.
                print(f'{name}: moving a target failed (Gazebo slow?), kept anyway')
            got = streams.after(streams.newest + 0.5, args.timeout)
            if got is None:
                print(f'{name}: no image after the move, skipped')
                continue
            stamp, image, visible, full = got
            shadows = []
            for p in placed:
                if p['label'] == DRONE:
                    ground = shadow_on_ground(p['at'], light)
                    u, v = project_back(camera, ground)
                    shadows.append({'model': p['model'], 'u': round(u, 1), 'v': round(v, 1),
                                    'in_view': in_frame(camera, ground),
                                    'drone_in_view': in_frame(camera, p['at'])})
            writer.save(name, image, visible or [], full or [], camera,
                        [(p['label'], p['size'], p['at']) for p in placed], {
                'time': stamp, 'run': args.run, 'index': i, 'mode': mode,
                'camera': {**{k: round(v, 4) for k, v in camera.items()},
                           'hfov_rad': HFOV, 'width': WIDTH, 'height': HEIGHT_PX},
                'sun': light, 'empty': mode == 'empty', 'shadows_on': not args.no_shadows,
                'ground': plan['ground'], 'open_ground': plan['open'], 'shadows': shadows,
                'own_body': body and {k: round(math.degrees(v), 1) for k, v in body.items()},
                'placed': [{'model': p['model'], 'variant': p['variant'],
                            'drawn_px': round(p['size'], 1)} for p in placed]})
            progress[0] = time.monotonic()
        finished = True
    except KeyboardInterrupt:
        print('Stopped.')
    finally:
        writer.close()
        for model in [camera_name, self_name]:
            gazebo.remove(model)
        pool.remove()
        patches.remove()
    if finished:
        (out / 'DONE').touch()
    return 0


if __name__ == '__main__':
    sys.exit(main())

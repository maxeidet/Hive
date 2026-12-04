#!/usr/bin/env python3
"""Friendly drones and the hostile drone pass through each other in Gazebo; both still hit
the ground, the trees and the camp. Run inside the container by docker/drone-models.sh.

    python3 drone_collisions.py MODELS_DIR

Why: a hit is decided from the true positions at 1.5 m (scenarios/surveillance.py), not
from contact, but a defender on a collision course reaches the hostile's body within a
tenth of a second after that, faster than the hostile can be taken out of the world. The
bodies then collided and the defender fell (crash cause 'intercept').

How: Gazebo only lets two collision shapes touch when their collide_bitmasks share a bit.
Everything not changed here keeps the default, 0xffff (every bit):
  - every collision shape of x500_base and gimbal, which every PX4 x500 model and so
    every defender is built from: FRIENDLY_BITMASK
  - x500_hostile, generated here as a copy of x500 (+ x500_base as x500_hostile_base, so
    it looks the same to the cameras and YOLO): HOSTILE_BITMASK
Friendly & hostile = 0: they pass through each other. Either & 0xffff (the ground, trees,
tents, birds) != 0: they collide. Friendlies still collide with each other.

Also x500_gimbal_cam20 (scenarios/scaled.yaml's defenders): x500_gimbal with its camera
rendering 20 images a second instead of 30, which is all the detectors take (detect/live.py
--rate 20). A dozen cameras made Gazebo crawl; this drops the third of the images nobody
used. Its gimbal (gimbal_cam20) is the friendly gimbal above; its PX4 airframe is
x500_gimbal's (worlds/models/x500_gimbal_cam20/airframe).

And gimbal_search, x500_lidar_360's gimbal: a narrower camera, 10 images a second, to find
small things on the ground.

Generated from the models installed in the image, so it follows PX4's x500 if that
changes. Running it again gives the same result.
"""
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

FRIENDLY_BITMASK = 1
HOSTILE_BITMASK = 2
FRIENDLY_MODELS = ('x500_base', 'gimbal')  # every defender model includes these
HOSTILE = 'x500_hostile'
HOSTILE_BASE = 'x500_hostile_base'
CAMERA_RATE_HZ = 20  # the cam20 models' camera
GIMBAL_CAM20 = 'gimbal_cam20'
X500_GIMBAL_CAM20 = 'x500_gimbal_cam20'
GIMBAL_SEARCH = 'gimbal_search'  # x500_lidar_360's (worlds/models)
SEARCH_HFOV = 1.0472  # 60 deg: a 0.5 m drone on the ground is about 24 px wide from 23 m
SEARCH_RATE_HZ = 10


def set_bitmask(sdf_text: str, bitmask: int) -> tuple[str, int]:
    """`sdf_text` with every <collision>'s surface/contact/collide_bitmask set to
    `bitmask`, and how many collisions there were."""
    root = ET.fromstring(sdf_text)
    collisions = root.findall('.//collision')
    for collision in collisions:
        surface = collision.find('surface')
        if surface is None:
            surface = ET.SubElement(collision, 'surface')
        contact = surface.find('contact')
        if contact is None:
            contact = ET.SubElement(surface, 'contact')
        element = contact.find('collide_bitmask')
        if element is None:
            element = ET.SubElement(contact, 'collide_bitmask')
        element.text = str(bitmask)
    return ET.tostring(root, encoding='unicode'), len(collisions)


def rename_model(sdf_text: str, old: str, new: str) -> str:
    """The model's name and its includes of model://old_base become new ones."""
    root = ET.fromstring(sdf_text)
    model = root.find('model')
    if model is not None and model.get('name') == old:
        model.set('name', new)
    for uri in root.iter('uri'):
        if uri.text and uri.text.strip() == 'model://x500_base':
            uri.text = f'model://{HOSTILE_BASE}'
    return ET.tostring(root, encoding='unicode')


def copy_model(models: Path, source: str, target: str) -> Path:
    """models/source copied to models/target, with its model.config named target."""
    dest = models / target
    if dest.exists():
        shutil.rmtree(dest)
    shutil.copytree(models / source, dest)
    config = dest / 'model.config'
    if config.exists():
        text = config.read_text()
        config.write_text(re.sub(r'<name>[^<]*</name>', f'<name>{target}</name>', text, count=1))
    return dest


def cameras_in(models: Path, model: str, seen: set | None = None) -> list[str]:
    """The camera sensors of a model, its includes (model://...) followed."""
    seen = set() if seen is None else seen
    if model in seen or not (models / model / 'model.sdf').is_file():
        return []
    seen.add(model)
    root = ET.fromstring((models / model / 'model.sdf').read_text())
    found = [f'{model}/{s.get("name")}' for s in root.iter('sensor') if s.get('type') == 'camera']
    for uri in root.iter('uri'):
        text = (uri.text or '').strip()
        if text.startswith('model://') and '/' not in text[len('model://'):]:
            found += cameras_in(models, text[len('model://'):], seen)
    return found


def with_camera_rate(sdf_text: str, model: str, rate_hz: float) -> str:
    """The gimbal model renamed `model`, its camera sensor's update_rate set to rate_hz."""
    root = ET.fromstring(sdf_text)
    root.find('model').set('name', model)
    cameras = [s for s in root.iter('sensor') if s.get('type') == 'camera']
    if not cameras:
        raise ValueError('the gimbal model has no camera sensor')
    for sensor in cameras:
        rate = sensor.find('update_rate')
        if rate is None:
            rate = ET.SubElement(sensor, 'update_rate')
        rate.text = f'{rate_hz:g}'
    return ET.tostring(root, encoding='unicode')


def with_camera_hfov(sdf_text: str, hfov: float) -> str:
    """The gimbal model with its camera `hfov` radians wide."""
    root = ET.fromstring(sdf_text)
    for sensor in root.iter('sensor'):
        if sensor.get('type') == 'camera':
            camera = sensor.find('camera')
            if camera is None:
                camera = ET.SubElement(sensor, 'camera')
            fov = camera.find('horizontal_fov')
            if fov is None:
                fov = ET.SubElement(camera, 'horizontal_fov')
            fov.text = f'{hfov:g}'
    return ET.tostring(root, encoding='unicode')


def with_gimbal(sdf_text: str, model: str, gimbal: str) -> str:
    """x500_gimbal renamed `model`, including model://gimbal as `gimbal` instead."""
    root = ET.fromstring(sdf_text)
    root.find('model').set('name', model)
    for uri in root.iter('uri'):
        if uri.text and uri.text.strip() == 'model://gimbal':
            uri.text = f'model://{gimbal}'
    return ET.tostring(root, encoding='unicode')


def main(argv: list[str]) -> int:
    if len(argv) != 1:
        print(__doc__.split('\n\n')[1])
        return 2
    models = Path(argv[0])
    for name in FRIENDLY_MODELS:
        path = models / name / 'model.sdf'
        text, n = set_bitmask(path.read_text(), FRIENDLY_BITMASK)
        path.write_text(text)
        print(f'{name}: {n} collisions in the friendly group ({FRIENDLY_BITMASK})')

    base = copy_model(models, 'x500_base', HOSTILE_BASE) / 'model.sdf'
    text, n = set_bitmask(rename_model(base.read_text(), 'x500_base', HOSTILE_BASE), HOSTILE_BITMASK)
    base.write_text(text)
    hostile = copy_model(models, 'x500', HOSTILE) / 'model.sdf'
    hostile.write_text(rename_model(hostile.read_text(), 'x500', HOSTILE))
    print(f'{HOSTILE}: x500 with {n} collisions in the hostile group ({HOSTILE_BITMASK})')
    # No camera on a hostile drone: nobody reads it, and every camera costs Gazebo a render.
    cameras = cameras_in(models, HOSTILE)
    if cameras:
        raise SystemExit(f'{HOSTILE} has cameras ({", ".join(cameras)}): it must have none')

    # After the friendly bitmask, so the copy is friendly too. Its meshes stay
    # model://gimbal/meshes/..., the original's.
    gimbal = copy_model(models, 'gimbal', GIMBAL_CAM20) / 'model.sdf'
    gimbal.write_text(with_camera_rate(gimbal.read_text(), GIMBAL_CAM20, CAMERA_RATE_HZ))
    drone = copy_model(models, 'x500_gimbal', X500_GIMBAL_CAM20) / 'model.sdf'
    drone.write_text(with_gimbal(drone.read_text(), X500_GIMBAL_CAM20, GIMBAL_CAM20))
    print(f'{X500_GIMBAL_CAM20}: x500_gimbal with its camera at {CAMERA_RATE_HZ} Hz')
    search = copy_model(models, 'gimbal', GIMBAL_SEARCH) / 'model.sdf'
    search.write_text(with_camera_hfov(
        with_camera_rate(search.read_text(), GIMBAL_SEARCH, SEARCH_RATE_HZ), SEARCH_HFOV))
    print(f'{GIMBAL_SEARCH}: gimbal with a {SEARCH_HFOV:g} rad camera at {SEARCH_RATE_HZ} Hz')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))

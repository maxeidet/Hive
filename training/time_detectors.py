#!/usr/bin/env python3
"""Time the baseline and the three YOLO models per image, on the GPU if there is one.

Same code path as the Mac numbers in the report (training/compare_detectors.py): the
baseline is swarm_backend.detect.candidates, YOLO is swarm_backend.detect.yolo_onnx
(onnxruntime, CUDA when onnxruntime-gpu is installed), timed per 1280x720 image
including pre- and post-processing. Only timing: no accuracy is measured here.

Models: downloaded once from the repo's GitHub releases into REPO/models/<name>/.
Images: --images DIR (any 1280x720 png/jpg, e.g. a copy of data/gen/b14/images);
without it, synthetic frames (sky gradient, ground, a few small dark blobs) are made.
YOLO's time does not depend on what is in the image; the baseline's does a little.

Usage (school computer, conda env yolo):
    pip install onnxruntime-gpu opencv-python-headless numpy
    python training/time_detectors.py
    python training/time_detectors.py --images /path/to/b14/images
"""
import argparse
import platform
import statistics
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import cv2
import numpy as np

RELEASES = 'https://github.com/maxeidet/Hive/releases/download'
MODELS = {  # name: (release tag, file)
    'dvb': ('model-dvb-v1', 'yolo26n-dvb-1280.onnx'),
    'dvb-gazebo': ('model-dvb-gazebo-v1', 'yolo26n-dvb-gazebo-1280.onnx'),
    'gazebo-only': ('model-gazebo-only', 'yolo26n-gazebo-only-1280.onnx'),
}
W, H = 1280, 720


def get_model(repo: Path, name: str) -> Path:
    tag, file = MODELS[name]
    for p in (repo / 'models' / file, repo / 'models' / name / file,
              repo / 'models' / f'yolo26n-{name}' / file):
        if p.exists():
            return p
    dest = repo / 'models' / f'yolo26n-{name}' / file
    dest.parent.mkdir(parents=True, exist_ok=True)
    url = f'{RELEASES}/{tag}/{file}'
    print(f'downloading {url}', flush=True)
    try:
        urllib.request.urlretrieve(url, dest)
    except Exception as e:  # urllib blocked or repo private: try curl, then gh
        print(f'  urllib failed ({e}), trying curl', flush=True)
        if subprocess.run(['curl', '-fL', '-o', str(dest), url]).returncode != 0:
            print('  curl failed, trying gh', flush=True)
            subprocess.run(['gh', 'release', 'download', tag, '-R', 'maxeidet/Hive',
                            '-p', file, '-D', str(dest.parent), '--clobber'], check=True)
    if dest.stat().st_size < 1_000_000:
        sys.exit(f'{dest} is only {dest.stat().st_size} bytes: download failed '
                 f'(open {url} in a browser and save it there)')
    return dest


def synthetic_frames(n: int, seed: int = 0) -> list[np.ndarray]:
    rng = np.random.default_rng(seed)
    frames = []
    for _ in range(n):
        img = np.zeros((H, W, 3), np.uint8)
        top = rng.integers(140, 200, 3)
        sky = np.linspace(top, top + 40, H).clip(0, 255).astype(np.uint8)
        img[:] = sky[:, None, :]
        horizon = int(rng.integers(H // 2, H))
        img[horizon:] = rng.integers(40, 110, 3).astype(np.uint8)
        for _ in range(int(rng.integers(1, 5))):  # small dark blobs (drone/bird stand-ins)
            r = int(rng.integers(2, 15))
            cv2.circle(img, (int(rng.integers(0, W)), int(rng.integers(0, horizon))), r,
                       tuple(int(v) for v in rng.integers(10, 50, 3)), -1)
        noise = rng.normal(0, 3, img.shape)
        frames.append((img + noise).clip(0, 255).astype(np.uint8))
    return frames


def load_frames(folder: Path, n: int) -> list[np.ndarray]:
    paths = sorted(p for p in folder.iterdir() if p.suffix.lower() in ('.png', '.jpg', '.jpeg'))
    if not paths:
        sys.exit(f'no png/jpg images in {folder}')
    return [cv2.cvtColor(cv2.imread(str(p)), cv2.COLOR_BGR2RGB) for p in paths[:n]]


def time_fn(fn, frames: list[np.ndarray], warmup: int) -> list[float]:
    for f in frames[:warmup]:
        fn(f)
    out = []
    for f in frames:
        t = time.perf_counter()
        fn(f)
        out.append((time.perf_counter() - t) * 1000)
    return out


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--repo', type=Path, default=Path(__file__).resolve().parents[1],
                   help='Hive repo (default: the one this script is in)')
    p.add_argument('--images', type=Path, help='folder of 1280x720 images (default: synthetic)')
    p.add_argument('-n', type=int, default=200, help='images to time (default 200)')
    p.add_argument('--warmup', type=int, default=10)
    p.add_argument('--models', nargs='+', default=list(MODELS), choices=list(MODELS))
    p.add_argument('--no-baseline', action='store_true')
    a = p.parse_args()

    repo = a.repo.expanduser().resolve()
    pkg = repo / 'ros2_ws' / 'src' / 'swarm_backend'
    if not (pkg / 'swarm_backend' / 'detect' / 'yolo_onnx.py').exists():
        sys.exit(f'{pkg}/swarm_backend/detect/yolo_onnx.py not found: check --repo and git pull')
    sys.path.insert(0, str(pkg))
    from swarm_backend.detect import candidates
    from swarm_backend.detect.yolo_onnx import YoloOnnx

    frames = load_frames(a.images, a.n) if a.images else synthetic_frames(a.n)
    shapes = {f.shape[:2] for f in frames}
    print(f'{len(frames)} images ({"from " + str(a.images) if a.images else "synthetic"}), '
          f'sizes {shapes}', flush=True)
    try:
        import onnxruntime
        print(f'onnxruntime {onnxruntime.__version__}, providers {onnxruntime.get_available_providers()}')
    except ImportError:
        print('onnxruntime not installed: YOLO would run on OpenCV (CPU). '
              'pip install onnxruntime-gpu')
    try:
        gpu = subprocess.run(['nvidia-smi', '--query-gpu=name', '--format=csv,noheader'],
                             capture_output=True, text=True).stdout.strip()
    except FileNotFoundError:
        gpu = 'none found'
    print(f'CPU: {platform.processor() or platform.machine()}, GPU: {gpu}\n', flush=True)

    rows = []
    if not a.no_baseline:
        s = candidates.Settings()
        t = time_fn(lambda rgb: candidates.find_candidates(rgb, None, s), frames, a.warmup)
        rows.append(('baseline', 'CPU (OpenCV)', t))
    for name in a.models:
        model = YoloOnnx(get_model(repo, name))
        print(f'{name}: {model.backend}, input {model.imgsz}', flush=True)
        t = time_fn(lambda rgb: model(rgb, 0.25), frames, a.warmup)
        rows.append((name, model.backend, t))

    print(f'\n{"detector":<13} {"runs on":<18} {"median ms":>9} {"90% under":>9} {"mean":>7}  img/s')
    for name, where, t in rows:
        med, p90 = statistics.median(t), float(np.percentile(t, 90))
        print(f'{name:<13} {where:<18} {med:9.1f} {p90:9.1f} {statistics.mean(t):7.1f}  {1000 / med:5.1f}')
    print('\nPer image, pre- and post-processing included, after', a.warmup, 'warm-up images.')


if __name__ == '__main__':
    main()

"""The mapping film: the operator UI, the drone's gimbal camera and the RViz voxel map in one
video, on simulation time (`recording/video.sh mapping`, after `record.sh --mapping`).

Cuts the three recordings of a mapping run from the same sim time, as `video.sh screen-cut`
and `video.sh debug` do, and puts them side by side:

    +---------------------------+
    |                           |
    |        operator UI        |      (--layout side: the UI left, the gimbal
    |                           |       camera above the RViz map on the right)
    +-------------+-------------+
    |   gimbal    |  RViz map   |
    +-------------+-------------+

The film starts when all three recordings run (so it shows the area being drawn) and ends
when the first one stops. --speed plays it faster (the sim-time clips are already sped up
or slowed down to sim time).

    python3 recording/mapping_video.py /workspace/data/recordings/RUN [--speed 2] [--preview] [--layout side]

Runs in the container (ffmpeg and the swarm_backend package are in the hive-px4-vnc image).
"""
import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from screen import clock_pairs, first_frame_wall  # noqa: E402

PKG = Path('/workspace/ros2_ws/src/swarm_backend')
UI, RVIZ, GIMBAL = 'screen', 'screen_rviz', 'gimbal'
FPS = 25


def sim_at(pairs: list[tuple[float, float]], wall: float) -> float:
    """Sim time at the computer's clock `wall` (the inverse of screen.wall_at)."""
    by_wall = sorted((w, s) for s, w in pairs)
    if wall <= by_wall[0][0]:
        return by_wall[0][1] - (by_wall[0][0] - wall)
    if wall >= by_wall[-1][0]:
        return by_wall[-1][1] + (wall - by_wall[-1][0])
    for (w0, s0), (w1, s1) in zip(by_wall, by_wall[1:]):
        if w0 <= wall <= w1:
            return s0 + (wall - w0) / (w1 - w0) * (s1 - s0) if w1 > w0 else s0
    return by_wall[-1][1]


def span(run: Path, films=(UI, RVIZ)) -> tuple[float, float]:
    """(start, end) in sim time where the screen films (UI, RViz) and the gimbal camera all run."""
    pairs = clock_pairs(run / 'ui.jsonl')
    if len(pairs) < 2:
        raise SystemExit(f'{run}/ui.jsonl has no clock pairs: was the UI started with --record?')
    starts, ends = [], [pairs[-1][0]]
    for name in films:
        wall = first_frame_wall(run / f'{name}.mkv')
        if wall is None:
            raise SystemExit(f'No {name}.mkv in {run}: record with recording/record.sh --mapping.')
        starts.append(sim_at(pairs, wall))
    meta_path = run / f'{GIMBAL}.json'
    if not meta_path.exists():
        raise SystemExit(f'No {GIMBAL}.json in {run}: the gimbal camera was not recorded.')
    meta = json.loads(meta_path.read_text())
    if meta.get('start') is None:
        raise SystemExit(f'{GIMBAL}.mkv has no images (was `view 0` bridging /camera/image?).')
    starts.append(meta['start'])
    if meta.get('end') is not None:
        ends.append(meta['end'])
    start, end = math.ceil((max(starts) + 0.5) * 10) / 10, min(ends) - 0.5
    if end <= start:
        raise SystemExit(f'The three recordings do not overlap (start {start:.1f}, end {end:.1f} s).')
    return start, end


def layout_graph(height: int, speed: float, rviz: bool = True, layout: str = 'stack') -> str:
    """`height`: the UI's height in the film; everything letterboxed to its box.
    stack: the UI on top, full width; below it the gimbal camera and RViz side by side, each
           half as wide (without RViz: the gimbal camera alone, in the middle).
    side:  the UI left; on the right the gimbal camera above RViz, half height each (without
           RViz: the gimbal camera alone, in the middle)."""
    w_ui, half = 16 * height // 9 // 2 * 2, height // 2 // 2 * 2
    w_side = 16 * half // 9 // 2 * 2
    fit = lambda w, h: f'scale={w}:{h}:force_original_aspect_ratio=decrease,pad={w}:{h}:(ow-iw)/2:(oh-ih)/2:color=0x16191c'
    pts = f'setpts=(PTS-STARTPTS)/{speed:g}'
    if layout == 'stack':
        top = f'[0:v]{pts},{fit(w_ui, height)}[ui];'
        if not rviz:
            return top + (f'[1:v]{pts},{fit(w_side, half)},pad={w_ui}:{half}:(ow-iw)/2:0:color=0x16191c[row];'
                          f'[ui][row]vstack=inputs=2,fps={FPS}[out]')
        return top + (f'[1:v]{pts},{fit(w_ui // 2, half)}[cam];[2:v]{pts},{fit(w_ui - w_ui // 2, half)}[map];'
                      f'[cam][map]hstack=inputs=2[row];[ui][row]vstack=inputs=2,fps={FPS}[out]')
    if not rviz:
        return (f'[0:v]{pts},{fit(w_ui, height)}[ui];[1:v]{pts},{fit(w_side, height)}[side];'
                f'[ui][side]hstack=inputs=2,fps={FPS}[out]')
    return (f'[0:v]{pts},{fit(w_ui, height)}[ui];'
            f'[1:v]{pts},{fit(w_side, half)}[cam];'
            f'[2:v]{pts},{fit(w_side, height - half)}[map];'
            '[cam][map]vstack=inputs=2[side];'
            f'[ui][side]hstack=inputs=2,fps={FPS}[out]')


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('run', type=Path, help='the run folder')
    p.add_argument('--speed', type=float, default=1.0, help='play the film this many times faster')
    p.add_argument('--start', type=float, help='sim time to start (default: when all three run)')
    p.add_argument('--end', type=float, help='sim time to end (default: when the first stops)')
    p.add_argument('--layout', choices=('stack', 'side'), default='stack',
                   help='stack (default): the UI on top, the gimbal camera and RViz below it; '
                        'side: the UI left, the gimbal camera and RViz on the right')
    p.add_argument('--preview', action='store_true', help='the UI 540 px high, fast')
    p.add_argument('--height', type=int, default=1080, help='the UI\'s height in the film (default 1080)')
    p.add_argument('--out', type=Path, help='default: <run>/mapping.mp4 (preview_mapping.mp4)')
    a = p.parse_args(argv)

    rviz = (a.run / f'{RVIZ}.mkv').exists()
    if not rviz:
        print(f'No {RVIZ}.mkv: the film shows the UI and the gimbal camera only.', flush=True)
    films = (UI, RVIZ) if rviz else (UI,)
    start, end = span(a.run, films)
    start, end = a.start if a.start is not None else start, a.end if a.end is not None else end
    duration = end - start
    print(f'Sim time {start:.1f} to {end:.1f} s ({duration:.0f} sim s), played at {a.speed:g}x', flush=True)
    clips = {name: a.run / f'{name}_{start:g}.mp4' for name in (*films, GIMBAL)}
    for name in films:
        subprocess.run([sys.executable, str(Path(__file__).with_name('screen.py')), 'cut', str(a.run),
                        '--name', name, '--start', f'{start}', '--duration', f'{duration}',
                        '--out', str(clips[name])], check=True)
    subprocess.run([sys.executable, '-m', 'swarm_backend.ui.debug_video', 'cut', str(a.run),
                    '--name', GIMBAL, '--start', f'{start}', '--duration', f'{duration}',
                    '--out', str(clips[GIMBAL])], check=True, cwd=PKG)

    height = 540 if a.preview else a.height
    out = a.out or a.run / ('preview_mapping.mp4' if a.preview else 'mapping.mp4')
    inputs = ['-i', str(clips[UI]), '-i', str(clips[GIMBAL])] + (['-i', str(clips[RVIZ])] if rviz else [])
    subprocess.run(['ffmpeg', '-v', 'error', '-stats', '-y', *inputs,
                    '-filter_complex', layout_graph(height, a.speed, rviz, a.layout),
                    '-map', '[out]', '-an', '-c:v', 'libx264', '-preset', 'veryfast' if a.preview else 'slow',
                    '-crf', '23' if a.preview else '18', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
                    str(out)], check=True)
    print(f'Wrote {out}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())

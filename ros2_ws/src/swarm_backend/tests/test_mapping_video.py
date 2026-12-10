"""The mapping film (recording/mapping_video.py) and the recordings it cuts by name:
debugrec --topic (the gimbal camera) and a second screen film (the RViz voxel map)."""
import json
import shutil
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'recording'))
import mapping_video  # noqa: E402  (recording/mapping_video.py)
import screen  # noqa: E402

from swarm_backend.ui import debug_video  # noqa: E402
from swarm_backend.ui.debug_video import DroneVideo  # noqa: E402


def write_ui(run: Path, pairs):
    run.joinpath('ui.jsonl').write_text(''.join(json.dumps({'sim': s, 'wall': w}) + '\n' for s, w in pairs))


def test_sim_at_inverts_wall_at():
    pairs = [(100.0, 5000.0), (101.0, 5002.0), (103.0, 5004.0)]   # half speed, then real time
    for sim in (99.0, 100.0, 100.5, 101.7, 103.0, 105.0):
        assert mapping_video.sim_at(pairs, screen.wall_at(pairs, sim)) == pytest.approx(sim)


def test_span_starts_when_all_three_recordings_run(tmp_path, monkeypatch):
    write_ui(tmp_path, [(100.0, 5000.0), (200.0, 5100.0)])
    (tmp_path / 'screen.mkv').touch()
    (tmp_path / 'screen_rviz.mkv').touch()
    starts = {'screen.mkv': 5010.0, 'screen_rviz.mkv': 5030.0}   # sim 110 and 130
    monkeypatch.setattr(mapping_video, 'first_frame_wall', lambda p: starts.get(p.name))
    (tmp_path / 'gimbal.json').write_text(json.dumps({'start': 120.0, 'end': 180.0}))
    assert mapping_video.span(tmp_path) == (130.5, 179.5)          # the RViz film starts last


def test_span_names_the_missing_recording(tmp_path, monkeypatch):
    write_ui(tmp_path, [(100.0, 5000.0), (200.0, 5100.0)])
    monkeypatch.setattr(mapping_video, 'first_frame_wall', lambda p: None)
    with pytest.raises(SystemExit, match='screen.mkv'):
        mapping_video.span(tmp_path)


def test_layout_side_puts_the_ui_left_and_two_halves_right():
    graph = mapping_video.layout_graph(1080, 2.0, layout='side')
    assert 'scale=1920:1080' in graph and 'scale=960:540' in graph
    assert graph.count('setpts=(PTS-STARTPTS)/2') == 3
    assert '[cam][map]vstack' in graph and '[ui][side]hstack' in graph


def test_screen_film_by_name(tmp_path, monkeypatch):
    write_ui(tmp_path, [(100.0, 5000.0), (110.0, 5010.0)])
    (tmp_path / 'screen_rviz.mkv').touch()
    monkeypatch.setattr(screen, 'first_frame_wall', lambda p: 5000.0 if p.name == 'screen_rviz.mkv' else None)
    ran = []
    monkeypatch.setattr(screen.subprocess, 'run', lambda cmd, check: ran.append(cmd))
    screen.cut(SimpleNamespace(run=tmp_path, name='screen_rviz', start=102.0, duration=2.0, out=None))
    assert str(tmp_path / 'screen_rviz.mkv') in ran[0] and str(tmp_path / 'screen_rviz_102.mp4') in ran[0]
    with pytest.raises(SystemExit, match='screen.mkv'):   # the UI film is not there
        screen.cut(SimpleNamespace(run=tmp_path, name='screen', start=102.0, duration=2.0, out=None))


def test_cut_needs_an_id_or_a_name(tmp_path):
    with pytest.raises(SystemExit, match='--id ID'):
        debug_video.cut(SimpleNamespace(run=tmp_path, id=None, name=None, start=0.0, duration=1.0, out=None))


@pytest.mark.skipif(shutil.which('ffmpeg') is None, reason='needs ffmpeg (in the container)')
def test_topic_recording_is_cut_by_name(tmp_path):
    w, h = 32, 24
    video = DroneVideo(0, tmp_path, stem='gimbal', label='/camera/image')
    for t in (50.0, 51.0, 52.0):
        video.offer(t, w, h, bytes([0, 200, 0]) * (w * h))
    time.sleep(0.5)
    video.close()
    assert json.loads((tmp_path / 'gimbal.json').read_text())['start'] == 50.0
    debug_video.cut(SimpleNamespace(run=tmp_path, id=None, name='gimbal', start=50.5, duration=1.0, out=None))
    assert (tmp_path / 'gimbal_50.5.mp4').stat().st_size > 0


def test_layout_side_without_rviz_puts_the_gimbal_camera_alone_on_the_right():
    graph = mapping_video.layout_graph(1080, 1.0, rviz=False, layout='side')
    assert 'vstack' not in graph and '[ui][side]hstack' in graph and '[2:v]' not in graph


def test_layout_stack_puts_the_gimbal_camera_and_rviz_below_the_ui():
    graph = mapping_video.layout_graph(1080, 1.0)
    assert 'scale=1920:1080' in graph and graph.count('scale=960:540') == 2
    assert '[cam][map]hstack' in graph and '[ui][row]vstack' in graph


def test_layout_stack_without_rviz_centres_the_gimbal_camera_below_the_ui():
    graph = mapping_video.layout_graph(1080, 1.0, rviz=False)
    assert 'pad=1920:540' in graph and '[ui][row]vstack' in graph and '[2:v]' not in graph

"""Unit tests for swarm_backend/explore/area.py (no ROS needed)."""
import json

import pytest

from swarm_backend.explore.area import (
    DONE, EXPLORING, FAILED, FLYING_TO_AREA, IDLE, LANDING, STOPPING, TAKING_OFF, Box, Progress,
    Status, area_command, box_around, last_coverage, parse_command)


def test_circle_becomes_the_square_around_it_in_enu():
    box = box_around({'circle': {'centre': [-14.0, 13.5], 'radius_m': 7.0}})
    assert box.center == (13.5, -14.0)  # x east, y north
    assert box.half == (7.0, 7.0)
    assert box.launch_args() == ['center:=13.5,-14', 'radius:=7,7', 'z_min:=0.5', 'z_max:=5',
                                 'alt:=4']


def test_polygon_becomes_its_bounding_box():
    # North 0..10, east -4..8: a triangle.
    box = box_around({'points': [[0, -4], [10, 2], [0, 8]]}, alt=23, z_min=2, z_max=24)
    assert box.center == (2.0, 5.0)
    assert box.half == (6.0, 5.0)
    assert box.to_dict() == {'min': [-4.0, 0.0, 2.0], 'max': [8.0, 10.0, 24.0], 'alt': 23.0}


@pytest.mark.parametrize('area, heights', [
    ({}, {}),
    ({'points': [[0, 0], [5, 5]]}, {}),  # two corners
    ({'circle': {'centre': [0, 0]}}, {}),  # no radius
    ({'circle': {'centre': [0, 0], 'radius_m': 1}}, {}),  # too small for DAEP
    ({'circle': {'centre': [0, 0], 'radius_m': 6}}, {'alt': 8}),  # alt above z_max
    ({'circle': {'centre': [0, 0], 'radius_m': 6}}, {'z_min': -1}),
])
def test_bad_areas_and_heights_are_refused(area, heights):
    with pytest.raises(ValueError):
        box_around(area, **heights)


def test_commands():
    start = parse_command(json.dumps({'command': 'start', 'area': {
        'circle': {'centre': [0, 0], 'radius_m': 6}}, 'alt': 3, 'z_max': None}))
    assert start.kind == 'start' and start.box.alt == 3 and start.box.z_max == 5.0
    assert parse_command('{"command": "stop"}').kind == 'stop'
    for bad in ('not json', '[]', '{"command": "fly"}', '{"command": "start"}'):
        with pytest.raises(ValueError):
            parse_command(bad)


def test_the_operator_uis_map_area_becomes_a_command():
    circle = parse_command(area_command(circle=(-14.0, 13.5, 7.0)))
    assert circle.kind == 'start' and circle.box.center == (13.5, -14.0)
    assert circle.box.half == (7.0, 7.0)
    # Above the trees on the way there, whatever is below the area.
    assert (circle.box.alt, circle.box.z_min, circle.box.z_max) == (23.0, 0.5, 24.0)
    polygon = parse_command(area_command(points=((0.0, -4.0), (10.0, 2.0), (0.0, 8.0))))
    assert polygon.box.center == (2.0, 5.0) and polygon.box.half == (6.0, 5.0)
    assert parse_command(area_command()).kind == 'stop'  # cleared


# Lines as the launch prints them (colours removed), in the order a run prints them.
RUN = [
    '[daep_bridge-8] [INFO] [1.0] [daep.px4_bridge]: Taking off to 4 m',
    '[daep_bridge-8] [INFO] [2.0] [daep.px4_bridge]: Flying to the area at (13.5, -14)',
    '[daep_bridge-8] [INFO] [3.0] [daep.px4_bridge]: In the air: publishing the pose and taking goals from DAEP',
    '[rpl_exploration-7] [WARN] [4.0] [daep.rpl_exploration]: Coverage 95.1 % reached the threshold (95.0 %), exploration complete!',
    '[daep_bridge-8] [INFO] [4.1] [daep.px4_bridge]: Landing',
    '[save_map-9] [INFO] [4.5] [daep.save_map]: Map saved: /workspace/ros2_ws/data/map.bt (48 kB)',
    '[INFO] [save_map-9]: process has finished cleanly [pid 1]',
    '[daep_bridge-8] [INFO] [9.0] [daep.px4_bridge.drone0]: disarmed',
]


def test_progress_follows_a_run():
    p = Progress(Status(state='starting'))
    states = []
    for line in RUN:
        p.line(line)
        states.append(p.status.state)
    assert states[:4] == [TAKING_OFF, FLYING_TO_AREA, EXPLORING, LANDING]
    assert p.status.map_path == '/workspace/ros2_ws/data/map.bt'
    assert p.finished_flying
    assert not Progress(Status(state=LANDING)).finished_flying


def test_progress_says_when_the_drone_flies_back():
    p = Progress(Status(state=LANDING))
    p.line('[daep_bridge-8] [INFO] [5.0] [daep.px4_bridge]: Returning to the take-off point '
           'at 23 m before landing')
    assert p.status.state == LANDING
    assert p.status.detail == 'Flying back to the take-off point'


def test_a_node_dying_fails_the_run_unless_we_stop_it():
    died = '[ERROR] [pig.py-2]: process has died [pid 1149, exit code 1, cmd ...]'
    p = Progress(Status(state=EXPLORING))
    p.line(died)
    assert p.status.state == FAILED and 'pig.py' in p.status.detail
    p.line(RUN[2])  # nothing moves a failed run on
    assert p.status.state == FAILED
    stopping = Progress(Status(state=STOPPING))
    stopping.line(died)
    stopping.line(RUN[-1])
    assert stopping.status.state == STOPPING and stopping.landed
    for finished in (IDLE, DONE):
        q = Progress(Status(state=finished))
        q.line(RUN[0])
        assert q.status.state == finished


def test_status_json_and_coverage():
    box = Box((1.0, 2.0), (6.0, 6.0), 0.5, 5.0, 4.0)
    data = json.loads(Status(EXPLORING, box=box, coverage_pct=80.3, run=2).to_json())
    assert data == {'state': EXPLORING, 'detail': '', 'run': 2, 'coverage_pct': 80.3,
                    'map': None, 'box': {'min': [-5.0, -4.0, 0.5], 'max': [7.0, 8.0, 5.0],
                                         'alt': 4.0}, 'stop_coverage_pct': None}
    csv = 'Time, Coverage (m3), Coverage (%), Free\n0, 0, 0, 0\n15.2, 280.4, 77.887, 280\n'
    assert last_coverage(csv) == 77.9
    assert last_coverage('Time, Coverage (m3), Coverage (%)\n') is None


def test_a_node_dying_in_flight_brings_the_drone_home():
    died = '[ERROR] [rrt-5]: process has died [pid 1, exit code -9, cmd ...]'
    flying, landing = Progress(Status(state=EXPLORING)), Progress(Status(state=LANDING))
    flying.line(died)
    landing.line(died)
    assert flying.return_now and not landing.return_now  # a 2nd signal would land it in the trees
    landing.line(RUN[-1])
    assert landing.landed and landing.status.state == FAILED


def test_a_run_that_ends_early_lands_but_is_no_success():
    p = Progress(Status(state=EXPLORING))
    p.line('[rpl_exploration-7] [ERROR] [4.0] [daep.rpl_exploration]: Exploration ended early: '
           'nowhere to fly to at 4.5 % coverage, 0 rounds flown')
    assert p.status.state == LANDING and not p.return_now
    for line in RUN[4:]:
        p.line(line)
    assert p.finished_flying and '4.5 %' in p.failure


def test_a_crash_ends_the_run_even_if_the_drone_stays_armed():
    p = Progress(Status(state=EXPLORING))
    p.line('[daep_bridge-8] [ERROR] [4.0] [daep.px4_bridge]: Exploration ended early: the drone crashed at (54.4, 18.8, 3.0) m')
    p.line(RUN[5])
    assert not p.finished_flying
    p.line('[INFO] [daep_bridge-8]: process has finished cleanly [pid 7]')
    assert p.finished_flying and 'crashed' in p.failure


def test_a_dead_colour_node_does_not_stop_the_flight():
    p = Progress(Status(state=EXPLORING))
    p.line('[ERROR] [map_colors-2]: process has died [pid 7, exit code -9, cmd ...]')
    assert not p.return_now and p.status.state == EXPLORING
    p.line('[ERROR] [rrt-5]: process has died [pid 8, exit code -6, cmd ...]')
    assert p.return_now


def test_keep_previous_copies_the_saved_map_before_a_run(tmp_path):
    from swarm_backend.explore.area import keep_previous
    assert keep_previous(tmp_path) == []  # nothing saved yet
    (tmp_path / 'map.bt').write_bytes(b'map 1')
    (tmp_path / 'map_colors.npz').write_bytes(b'colours 1')
    kept = keep_previous(tmp_path)
    assert sorted(p.name for p in kept) == ['map_colors_prev.npz', 'map_prev.bt']
    assert (tmp_path / 'map_prev.bt').read_bytes() == b'map 1'
    assert (tmp_path / 'map.bt').read_bytes() == b'map 1'  # the run extends it, so it stays


def test_the_stop_coverage_goes_from_the_ui_to_the_launch():
    from swarm_backend.explore.area import Command
    text = area_command(circle=(10.0, 20.0, 6.0), stop_pct=70)
    assert json.loads(text)['stop_coverage_pct'] == 70
    command = parse_command(text)
    assert command.stop_pct == 70.0
    assert 'coverage_threshold:=70' in command.launch_args()
    assert command.launch_args()[:5] == command.box.launch_args()
    # Without it DAEP keeps its own setting.
    plain = parse_command(area_command(circle=(10.0, 20.0, 6.0)))
    assert plain.stop_pct is None and not any('coverage_threshold' in a for a in plain.launch_args())
    assert isinstance(plain, Command)


@pytest.mark.parametrize('bad', [5, 101, 'lots', float('nan')])
def test_a_bad_stop_coverage_is_refused(bad):
    data = json.loads(area_command(circle=(10.0, 20.0, 6.0)))
    data['stop_coverage_pct'] = bad
    with pytest.raises(ValueError):
        parse_command(json.dumps(data))


def test_the_status_says_where_the_run_stops():
    assert json.loads(Status(EXPLORING, stop_pct=70.0).to_json())['stop_coverage_pct'] == 70.0
    assert json.loads(Status().to_json())['stop_coverage_pct'] is None

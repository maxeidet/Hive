"""Px4Process.start_linked: a PX4 whose link to ROS fails to set up (the MicroXRCE agent busy,
"create entities failed ... pubs init failed", after which PX4 exits) is started again, and
one that never links fails loudly. Runs without ROS or PX4: the ROS packages are stubbed and
PX4 is a log file written by a fake start()."""
import importlib
import sys
from unittest import mock

import pytest

ROS = ('rclpy', 'rclpy.signals', 'rclpy.node', 'rclpy.utilities', 'rclpy.qos',
       'rclpy.executors', 'px4_msgs', 'px4_msgs.msg', 'std_msgs', 'std_msgs.msg')
UP = 'INFO  [uxrce_dds_client] successfully created rt/px4_7/fmu/out/vtx data writer, topic id: 336\n'
FAILED = ('ERROR [uxrce_dds_client] create entities failed: rt/px4_7/fmu/in/setpoint_config 0 255 255\n'
          'ERROR [uxrce_dds_client] pubs init failed\n')


@pytest.fixture
def gs(monkeypatch):
    for name in ROS:  # only what is missing: a real ROS install is used as it is
        try:
            importlib.import_module(name)
        except ImportError:
            monkeypatch.setitem(sys.modules, name, mock.MagicMock())
    module = 'swarm_backend.scenarios.gazebo_surveillance'
    monkeypatch.delitem(sys.modules, module, raising=False)
    yield importlib.import_module(module)
    sys.modules.pop(module, None)


@pytest.mark.parametrize('text, state', [('', None), (UP, 'up'), (FAILED, 'failed'),
                                         (FAILED + UP, 'failed')])
def test_the_log_says_whether_the_link_is_up(gs, text, state):
    assert gs.dds_state(text) == state


def px4(gs, monkeypatch, tmp_path, outcomes):
    """A Px4Process for instance 7 whose n-th start writes outcomes[n] to its log."""
    log = tmp_path / 'px4_7.log'
    real_open = open
    monkeypatch.setattr('builtins.open', lambda path, *a, **k: real_open(
        log if path == '/tmp/px4_7.log' else path, *a, **k))
    monkeypatch.setattr(gs.time, 'sleep', lambda s: None)
    monkeypatch.setattr(gs, 'px4_pid', lambda instance: 1234)
    p = object.__new__(gs.Px4Process)
    p.instance, starts, stops = 7, [], []
    p.start = lambda name: (starts.append(name), log.write_text(outcomes[len(starts) - 1]))
    p.stop = lambda: stops.append(1)
    return p, starts, stops


def test_a_failed_link_is_started_again(gs, monkeypatch, tmp_path):
    p, starts, stops = px4(gs, monkeypatch, tmp_path, [FAILED, UP])
    warn = mock.MagicMock()
    p.start_linked('x500_hostile_7', warn)
    assert starts == ['x500_hostile_7'] * 2 and len(stops) == 1
    assert 'attempt 1/3' in warn.warning.call_args.args[0]


def test_a_linked_px4_is_started_once(gs, monkeypatch, tmp_path):
    p, starts, stops = px4(gs, monkeypatch, tmp_path, [UP])
    p.start_linked('x500_hostile_7')
    assert len(starts) == 1 and stops == []


def test_one_that_never_links_fails_the_start(gs, monkeypatch, tmp_path):
    p, starts, _ = px4(gs, monkeypatch, tmp_path, [FAILED] * gs.DDS_SETUP_ATTEMPTS)
    with pytest.raises(RuntimeError, match='PX4 7 could not set up its link'):
        p.start_linked('x500_hostile_7')
    assert len(starts) == gs.DDS_SETUP_ATTEMPTS

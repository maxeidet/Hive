"""GazeboSurveillance.set_down_many: a wave's hostile drones put on the ground together, one
settle for all, and only the ones that do not stand moved again. Runs without ROS or
Gazebo: the ROS packages are stubbed for the import, and Gazebo is a dict of poses."""
import importlib
import sys
from types import SimpleNamespace
from unittest import mock

import pytest

ROS = ('rclpy', 'rclpy.signals', 'rclpy.node', 'rclpy.utilities', 'rclpy.qos',
       'rclpy.executors', 'px4_msgs', 'px4_msgs.msg', 'std_msgs', 'std_msgs.msg')
UPRIGHT = (0.0, 0.0, 0.0, 1.0)  # x, y, z, w
TIPPED = (0.7071, 0.0, 0.0, 0.7071)  # 90 degrees of roll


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
    sys.modules.pop(module, None)  # imported against the stubs: not for other tests


def world(gs, monkeypatch, falls=()):
    """A fake GazeboSurveillance: a teleported model stands, unless its name is in `falls`
    (it tips over the first time it is moved)."""
    moves, settles, stopped = [], [], []
    poses = {}
    tipped = set(falls)

    def set_model_pose(_world, name, east, north):
        moves.append(name)
        if name in tipped:
            tipped.discard(name)
            poses[name] = ((east, north, 0.0), TIPPED)
        else:
            poses[name] = ((east, north, 0.0), UPRIGHT)
        return True

    monkeypatch.setattr(gs, 'set_model_pose', set_model_pose)
    monkeypatch.setattr(gs, 'stop_motors', lambda name, motors=4: stopped.append(name) or True)
    w = SimpleNamespace(world='w', _model_poses=poses, log=mock.MagicMock(),
                        wait_sim=settles.append)
    w.set_down_many = gs.GazeboSurveillance.set_down_many.__get__(w)
    return w, moves, settles, stopped


def test_all_go_down_with_one_settle(gs, monkeypatch):
    w, moves, settles, stopped = world(gs, monkeypatch)
    w.set_down_many({f'x500_hostile_{h}': (h * 10.0, 5.0, f'hostile drone {h}') for h in (7, 8, 9)})
    assert moves == ['x500_hostile_7', 'x500_hostile_8', 'x500_hostile_9']
    assert sum(settles) == pytest.approx(gs.SETTLE_ON_GROUND_S)  # once, not once per drone
    assert stopped == []
    assert w._model_poses['x500_hostile_8'][0] == (80.0, 5.0, 0.0)


def test_only_the_one_that_falls_is_moved_again(gs, monkeypatch):
    w, moves, settles, stopped = world(gs, monkeypatch, falls=('x500_hostile_8',))
    w.set_down_many({f'x500_hostile_{h}': (h * 10.0, 5.0, f'hostile drone {h}') for h in (7, 8)})
    assert moves == ['x500_hostile_7', 'x500_hostile_8', 'x500_hostile_8']
    assert stopped == ['x500_hostile_8']
    assert sum(settles) == pytest.approx(2 * gs.SETTLE_ON_GROUND_S)


def test_one_that_never_stands_fails_the_placement(gs, monkeypatch):
    w, moves, settles, stopped = world(gs, monkeypatch)
    monkeypatch.setattr(gs, 'tilt_deg', lambda q: 90.0)
    with pytest.raises(RuntimeError, match='Hostile drone 7 does not stand still'):
        w.set_down_many({'x500_hostile_7': (1.0, 2.0, 'hostile drone 7')})
    assert len(moves) == gs.PLACE_ATTEMPTS


def test_set_down_is_the_same_for_one_model(gs, monkeypatch):
    w, moves, settles, _ = world(gs, monkeypatch)
    w.set_down = gs.GazeboSurveillance.set_down.__get__(w)
    w.set_down('x500_gimbal_cam20_3', 1.0, 2.0, 'drone 3')
    assert moves == ['x500_gimbal_cam20_3'] and sum(settles) == pytest.approx(gs.SETTLE_ON_GROUND_S)

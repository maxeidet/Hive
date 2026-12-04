"""PX4Drone keeps control of its gimbal: a denied pitch/yaw (someone else took the gimbal,
as PX4's navigator does in a failsafe RTL) makes it take control again, and PX4's acks to
its own commands do not count as ours. Runs without ROS: the ROS packages are stubbed."""
import importlib
import sys
from types import SimpleNamespace
from unittest import mock

import pytest

ROS = ('rclpy', 'rclpy.node', 'rclpy.qos', 'px4_msgs', 'px4_msgs.msg')
ACCEPTED, DENIED = 0, 2


@pytest.fixture
def px4(monkeypatch):
    for name in ROS:  # only what is missing: a real ROS install is used as it is
        try:
            importlib.import_module(name)
        except ImportError:
            monkeypatch.setitem(sys.modules, name, mock.MagicMock())
    for module in ('swarm_backend.px4.px4_drone', 'swarm_backend.px4.messages'):
        monkeypatch.delitem(sys.modules, module, raising=False)
    module = importlib.import_module('swarm_backend.px4.px4_drone')
    msg = sys.modules['px4_msgs.msg']
    if isinstance(msg, mock.MagicMock):  # stubbed: give the constants their PX4 values
        msg.VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED = ACCEPTED
        msg.VehicleCommand.VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW = 1000
        msg.VehicleCommand.VEHICLE_CMD_DO_GIMBAL_MANAGER_CONFIGURE = 1001
        monkeypatch.setattr(module, 'COMMAND_NAMES', {1000: 'gimbal pitch/yaw', 1001: 'gimbal control'})
    yield module
    for name in ('swarm_backend.px4.px4_drone', 'swarm_backend.px4.messages'):
        sys.modules.pop(name, None)


def drone(px4):
    d = object.__new__(px4.PX4Drone)
    d._log = mock.MagicMock()
    d._want_gimbal = None
    d._gimbal_aim = (-10.0, 30.0)  # aiming: the pitch/yaw stream of a patrol or attack
    d._gimbal_controlled = True
    return d


def ack(px4, command, result, target_system=1):
    VC = sys.modules['px4_msgs.msg'].VehicleCommand
    return SimpleNamespace(command=getattr(VC, command), result=result,
                           target_system=target_system)


def test_a_denied_pitch_yaw_takes_the_gimbal_again(px4):
    d = drone(px4)
    d._on_ack(ack(px4, 'VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW', DENIED))
    assert d._gimbal_controlled is False  # the next tick sends take-control


def test_the_navigators_take_and_release_are_not_ours(px4):
    d = drone(px4)
    d._gimbal_controlled = False
    d._on_ack(ack(px4, 'VEHICLE_CMD_DO_GIMBAL_MANAGER_CONFIGURE', ACCEPTED, target_system=2))
    assert d._gimbal_controlled is False  # PX4's own (system id 2), acked to itself


def test_our_take_control_counts(px4):
    d = drone(px4)
    d._gimbal_controlled = False
    d._on_ack(ack(px4, 'VEHICLE_CMD_DO_GIMBAL_MANAGER_CONFIGURE', ACCEPTED, target_system=1))
    assert d._gimbal_controlled is True
    d._on_ack(ack(px4, 'VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW', ACCEPTED))
    assert d._gimbal_controlled is True  # an accepted pitch/yaw changes nothing

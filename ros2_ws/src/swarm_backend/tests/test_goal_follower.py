"""Unit tests for swarm_backend/explore/goal_follower.py (no ROS needed)."""
import math

import pytest

from swarm_backend.explore.goal_follower import (
    ACTIVE, DONE, IGNORED, NEW, FlightMonitor, GimbalSweep, GoalFollower, carrot, enu_quaternion, enu_to_ned, ned_to_enu,
    roll_pitch_yaw, route_home, swap_yaw, wrap)


def heading(yaw: float):
    """PX4 attitude (w, x, y, z) of a level drone with NED yaw `yaw`."""
    return (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))


class FakeDrone:
    """Flies to its setpoint at once when fly() is called."""

    def __init__(self, position=(0.0, 0.0, -2.0), yaw=0.0):
        self.position, self.attitude = position, heading(yaw)
        self.setpoints = []

    def set_position(self, x, y, z, yaw=None, velocity=None):
        self.setpoints.append(((x, y, z), yaw))

    def fly(self):
        position, yaw = self.setpoints[-1]
        self.position, self.attitude = position, heading(yaw)


def run(follower, drone, max_steps=100):
    """Step until the goal is reached; the number of steps it took."""
    for n in range(1, max_steps + 1):
        if follower.step():
            return n
        drone.fly()
    raise AssertionError('goal not reached')


def test_frames():
    assert enu_to_ned((1.0, 2.0, 3.0)) == (2.0, 1.0, -3.0)
    assert ned_to_enu(enu_to_ned((1.0, 2.0, 3.0))) == (1.0, 2.0, 3.0)
    assert swap_yaw(0.0) == pytest.approx(math.pi / 2)  # east is 90 deg from north
    assert swap_yaw(math.pi / 2) == pytest.approx(0.0)  # north
    assert swap_yaw(swap_yaw(1.0)) == pytest.approx(1.0)
    assert wrap(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert wrap(math.pi) == pytest.approx(math.pi)


def test_enu_quaternion():
    # Level, nose north: yaw 90 deg in ENU.
    assert enu_quaternion(heading(0.0)) == pytest.approx(
        (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)))
    # Level, nose east: the identity in ENU.
    assert enu_quaternion(heading(math.pi / 2)) == pytest.approx((0.0, 0.0, 0.0, 1.0))
    # Nose east and up 0.2 rad: positive pitch in NED, negative about ENU's y (left) axis.
    yaw, pitch = math.pi / 2, 0.2
    q_ned = (math.cos(yaw / 2) * math.cos(pitch / 2), -math.sin(yaw / 2) * math.sin(pitch / 2),
             math.cos(yaw / 2) * math.sin(pitch / 2), math.sin(yaw / 2) * math.cos(pitch / 2))
    assert roll_pitch_yaw(q_ned) == pytest.approx((0.0, pitch, yaw))
    assert enu_quaternion(q_ned) == pytest.approx(
        (0.0, -math.sin(pitch / 2), 0.0, math.cos(pitch / 2)))


def test_carrot():
    start, goal = (0.0, 0.0, -2.0), (10.0, 0.0, -2.0)
    assert carrot(start, goal, start, 1.0) == pytest.approx((1.0, 0.0, -2.0))
    # Off the line: the carrot is still on it.
    assert carrot(start, goal, (4.0, 3.0, -1.0), 1.0) == pytest.approx((5.0, 0.0, -2.0))
    assert carrot(start, goal, (9.5, 0.0, -2.0), 1.0) == pytest.approx(goal)
    assert carrot(start, goal, (-3.0, 0.0, -2.0), 1.0) == pytest.approx((1.0, 0.0, -2.0))
    assert carrot(start, (0.5, 0.0, -2.0), start, 1.0) == (0.5, 0.0, -2.0)  # shorter than lead


def test_flies_to_goal_in_ned_and_reports_once():
    drone = FakeDrone()
    follower = GoalFollower(drone, lead=1.0)
    assert not follower.step()  # no goal: commands nothing
    assert drone.setpoints == []

    # 3 m east, 4 m north, 3 m up, facing north (ENU yaw 90 deg).
    assert follower.on_goal('a', (3.0, 4.0, 3.0), math.pi / 2) == NEW
    assert follower.on_goal('a', (3.0, 4.0, 3.0), math.pi / 2) == ACTIVE
    assert not follower.step()
    target, yaw = drone.setpoints[0]
    assert math.dist(target, drone.position) == pytest.approx(1.0)  # one lead ahead
    assert yaw == pytest.approx(0.0)

    run(follower, drone)
    assert math.dist(drone.position, (4.0, 3.0, -3.0)) < follower.position_tolerance
    assert follower.on_goal('a', (3.0, 4.0, 3.0), math.pi / 2) == DONE
    assert not follower.step()  # reported once
    assert follower.on_goal('b', (0.0, 0.0, 2.0), 0.0) == NEW


def test_waits_for_the_yaw():
    drone = FakeDrone(yaw=0.0)
    follower = GoalFollower(drone)
    follower.on_goal('a', (0.0, 0.0, 2.0), 0.0)  # where it is, but facing east
    assert not follower.step()
    drone.fly()
    assert follower.step()
    assert roll_pitch_yaw(drone.attitude)[2] == pytest.approx(math.pi / 2)


def test_initial_motion_is_one_turn_on_the_spot():
    drone = FakeDrone(position=(0.0, 0.0, -2.0), yaw=1.0)
    follower = GoalFollower(drone, turn_step=math.radians(30.0))
    # DAEP sends x = -1 here when the robot is at the origin; it must not move.
    assert follower.on_goal('init', (-1.0, 0.0, 2.0), 2.0, initial_motion=True) == NEW
    assert run(follower, drone) == 13  # 12 steps of 30 deg, each flown before the next
    yaws = [yaw for _, yaw in drone.setpoints]
    assert all(target == (0.0, 0.0, -2.0) for target, _ in drone.setpoints)
    turned = sum(wrap(b - a) for a, b in zip([1.0] + yaws, yaws))
    assert turned == pytest.approx(2 * math.pi)
    assert yaws[-1] == pytest.approx(1.0)  # back where it started


def test_ignores_goals_without_a_position():
    drone = FakeDrone()
    drone.position = None
    follower = GoalFollower(drone)
    assert follower.on_goal('a', (1.0, 0.0, 2.0), 0.0) == IGNORED
    assert not follower.step()


def test_route_home_climbs_first_then_goes_across():
    # Low in the area (z -2 NED = 2 m up), cruise at 23 m: up on the spot, then across.
    assert route_home((10.0, -30.0, -2.0), (0.0, 5.0, -0.1), -23.0) == [
        (10.0, -30.0, -23.0), (0.0, 5.0, -23.0)]


def test_route_home_never_descends_on_the_way():
    # Already above the cruise height: straight across at its own height.
    assert route_home((10.0, -30.0, -25.0), (0.0, 5.0, -0.1), -23.0) == [(0.0, 5.0, -25.0)]


def test_hold_yaw_never_turns():
    drone = FakeDrone(yaw=0.4)
    follower = GoalFollower(drone, hold_yaw=True)
    assert follower.on_goal('turn', (0.0, 0.0, 2.0), 0.0, initial_motion=True) == NEW
    assert run(follower, drone) == 1  # no turn on the spot
    assert follower.on_goal('a', (3.0, 0.0, 2.0), 2.5) == NEW
    run(follower, drone)
    assert drone.position == pytest.approx((0.0, 3.0, -2.0))
    assert all(yaw == pytest.approx(0.4) for _, yaw in drone.setpoints)


def test_settles_at_each_goal():
    drone = FakeDrone()
    plain, settling = GoalFollower(drone), GoalFollower(FakeDrone(), settle_steps=8)
    for f in (plain, settling):
        f.on_goal('a', (0.5, 0.0, 2.0), math.pi / 2)
    assert run(settling, settling.drone) == run(plain, drone) + 8


def test_flight_monitor():
    from swarm_backend.explore.goal_follower import FlightMonitor
    up, a, b = (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, -20.0), (0.0, 5.0, -19.0)
    check = lambda armed=True, p=a, q=up, n=1: [m.check(armed, p, q, a, b) for m in [FlightMonitor(5)] for _ in range(n)][-1]  # noqa: E731
    assert check() is None
    assert check(armed=False) == 'crashed'
    assert check(p=(0.0, 2.0, -10.0)) == 'crashed'  # fell
    assert check(q=(0.0, 1.0, 0.0, 0.0)) == 'crashed'  # upside down
    assert check(n=6) is None and check(n=8) == 'stuck'
    m = FlightMonitor(5)  # slow progress is progress
    assert all(m.check(True, (0.0, y / 5, -20.0), up, a, b) is None for y in range(25))
    assert m.check(True, a, up, None, None) is None  # planning: waits as long as it likes


# --- the gimbal sweep ------------------------------------------------------------------------

def test_sweep_looks_and_stops():
    s = GimbalSweep(10.0)
    assert s.looks == [(-40, 0), (-40, 60), (-40, 120), (-40, 180), (-40, -120), (-40, -60), (-90, 0)]
    assert [s.start(n) for n in range(5)] == [True, False, False, True, False]


def test_sweep_off():
    assert not GimbalSweep(10.0, every=0).start(0)


def sweep_steps(gimbal_of):
    s = GimbalSweep(10.0)
    s.start(0)
    n, aim = 0, s.step(None)
    while aim is not None:
        n += 1
        aim = s.step(gimbal_of(aim))
    return n


def test_sweep_waits_for_the_gimbal_but_not_for_ever():
    arrived, never = sweep_steps(lambda a: a), sweep_steps(lambda a: None)
    assert 7 * 4 <= arrived <= 7 * 5 + 1   # 0.4 s a look
    assert 7 * 20 <= never <= 7 * 25 + 1   # 2 s, then 0.4 s
    # within 3 deg counts; 180 is -180
    assert sweep_steps(lambda a: (a[0] + 2, a[1] - 2)) == arrived
    assert sweep_steps(lambda a: (a[0], a[1] - 360)) == arrived
    assert sweep_steps(lambda a: (a[0] + 5, a[1])) == never


def test_sweep_straight_down_ignores_yaw():
    down = sweep_steps(lambda a: a if a[0] > -80 else (-90, 77))  # yaw means nothing there
    assert down == sweep_steps(lambda a: a)


def test_sweep_is_active_until_done_and_can_start_again():
    s = GimbalSweep(10.0, every=1)
    assert not s.active and s.step(None) is None
    for n in range(2):
        s.start(n)
        assert s.active
        while s.step((0, 0)) is not None:
            pass
        assert not s.active

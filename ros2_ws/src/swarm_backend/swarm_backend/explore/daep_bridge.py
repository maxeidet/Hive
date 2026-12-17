"""Bridge between DAEP and one PX4 drone of the Hive swarm backend.

DAEP only plans. This node is the robot side it expects:

  goal (daep_msgs/Goal)             -> flies there (goal_follower.py), ENU -> NED
  /goal_reached (std_msgs/Bool)     <- True once per goal, when the drone is there
  simple_pose (PoseStamped)         <- the drone's pose in the world frame (ENU)
  /exploration_completed (Bool)     -> flies back and lands when DAEP says it is done

It takes off to --alt first and only then publishes the pose, so DAEP (which waits for a
pose) starts planning from the air. When DAEP is done, and on Ctrl-C (the operator UI's
Clear, through explore_node.py), it flies back: up to --alt, across to where it took off,
and lands there, since below it in the area there may be a tree. A second Ctrl-C lands it
where it is. `goal` and `simple_pose` are
relative names: run the node in DAEP's namespace.

    ros2 run swarm_backend daep_bridge --ros-args -r __ns:=/daep
    ros2 run swarm_backend daep_bridge --id 0 --alt 2 --ros-args -r __ns:=/daep

Needs daep_msgs (LiU's private DAEP messages, ros2_ws/src/daep_msgs) built in the same
workspace, and PX4 SITL, Gazebo and the DDS agent running. Started by
launch/daep_exploration.launch.py. Not `pose`: aeplanner adds 0.5 m to z on that topic (the M100's lidar).
"""
import argparse
import math
import signal
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool

from swarm_backend.config import default_config_path, load_config
from swarm_backend.explore.goal_follower import (
    DONE, NEW, FlightMonitor, GimbalSweep, GoalFollower, enu_quaternion, enu_to_ned, ned_to_enu, route_home)
from swarm_backend.px4.px4_drone import PX4Drone
from swarm_backend.runner import LAND_TIMEOUT_S, spinning, wait_until

# DAEP stops repeating a goal within 0.1 s of our /goal_reached. If it still repeats the
# goal this long after, the message was lost and is sent again. Not sooner: a late True
# would count for DAEP's next goal.
REACK_S = 1.0
STUCK_S = 45.0  # no closer to the goal for this long; the simulation can be slow


class Bridge:
    def __init__(self, node: Node, drone: PX4Drone, follower: GoalFollower, rate_hz: float,
                 world_frame: str, gimbal_down: bool = False, sweep_every: int = 0):
        self.node, self.drone, self.follower = node, drone, follower
        self.log = node.get_logger()
        self.world_frame = world_frame
        self.gimbal_down = gimbal_down
        self.sweep = GimbalSweep(rate_hz, sweep_every)
        self._stops = 0
        self.flying = False  # set after take-off: publish the pose and take goals
        self.start = None  # NED position where the drone took off, set at take-off
        self.cruise_z = None  # NED z of the flight to the area
        self.completed = threading.Event()
        self.monitor = FlightMonitor(round(STUCK_S * rate_hz))
        self.crashed = False
        self._completed_pub = node.create_publisher(Bool, '/exploration_completed', 1)
        self._acked = 0.0  # time.monotonic() of the last /goal_reached
        self._pose_pub = node.create_publisher(PoseStamped, 'simple_pose', 1)
        self._reached_pub = node.create_publisher(Bool, '/goal_reached', 1)
        from daep_msgs.msg import Goal  # only with DAEP built; Hive itself does not need it
        node.create_subscription(Goal, 'goal', self._on_goal, 1)
        node.create_subscription(Bool, '/exploration_completed', self._on_completed, 1)
        node.create_timer(1.0 / rate_hz, self._step)

    def _on_goal(self, msg) -> None:
        if not self.flying:
            return
        result = self.follower.on_goal(msg.uuid, (msg.x, msg.y, msg.z), msg.yaw,
                                       msg.initial_motion)
        if result == NEW:
            what = 'one turn on the spot' if msg.initial_motion else (
                f'({msg.x:.1f}, {msg.y:.1f}, {msg.z:.1f}) m, yaw {math.degrees(msg.yaw):.0f} deg')
            self.log.info(f'Goal: {what}')
        elif (result == DONE and not self.sweep.active
              and time.monotonic() - self._acked > REACK_S):
            self._ack()

    def _on_completed(self, msg: Bool) -> None:
        if msg.data and self.flying and not self.completed.is_set():
            self.log.info('DAEP: exploration completed')
            self.completed.set()

    def _step(self) -> None:
        d = self.drone
        if not self.flying or d.position is None or d.attitude is None:
            return
        problem = self.monitor.check(d.armed, d.position, d.attitude, *self.follower.leg)
        if problem:
            self.flying = False
            self.crashed = problem == 'crashed'
            # explore/area.py reads this line.
            self.log.error(f'Exploration ended early: the drone {"crashed" if self.crashed else "is stuck"}'
                           f' at ({d.position[1]:.1f}, {d.position[0]:.1f}, {-d.position[2]:.1f}) m')
            self._completed_pub.publish(Bool(data=True))  # save_map.py then saves the map
            self.completed.set()
            return
        pose = PoseStamped()
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.header.frame_id = self.world_frame
        p, q = pose.pose.position, pose.pose.orientation
        p.x, p.y, p.z = ned_to_enu(d.position)
        q.x, q.y, q.z, q.w = enu_quaternion(d.attitude)
        self._pose_pub.publish(pose)
        if self.sweep.active:  # DAEP gets its answer when the gimbal has looked around
            aim = self.sweep.step(d.gimbal)
            if aim is None:
                d.aim_gimbal(-90.0, 0.0)
                self.log.info('Gimbal sweep done')
                self._ack()
            else:
                d.aim_gimbal(*aim)
        elif self.follower.step():
            self.log.info('Goal reached')
            stop, self._stops = self._stops, self._stops + 1
            if not self.sweep.start(stop):
                self._ack()

    def _ack(self) -> None:
        self._acked = time.monotonic()
        self._reached_pub.publish(Bool(data=True))

    def take_off(self, altitude: float, tolerance: float, timeout: float,
                 start: tuple[float, float] | None = None) -> None:
        """Take off to `altitude` and, with `start` (x, y in ENU), fly there at that altitude."""
        d = self.drone
        wait_until(lambda: d.ready, timeout, 'PX4 status, position and pre-flight checks')
        self.start = d.position
        self.cruise_z = d.home[2] - altitude
        d.arm()
        wait_until(lambda: d.armed, timeout, 'arming')
        d.start_offboard()
        wait_until(lambda: d.offboard, timeout, 'offboard mode')
        self.log.info(f'Taking off to {altitude:g} m')
        d.takeoff(altitude)
        wait_until(lambda: d.reached(tolerance), timeout, 'take-off altitude')
        if start is not None:
            north, east, _ = enu_to_ned((start[0], start[1], 0.0))
            self.log.info(f'Flying to the area at ({start[0]:g}, {start[1]:g})')
            d.set_position(north, east, d.target[2])
            wait_until(lambda: d.reached(tolerance), timeout, 'the start of the area')
        if self.gimbal_down:
            d.aim_gimbal(-90.0, 0.0)  # repeated by the drone until it is released
        self.flying = True
        self.log.info('In the air: publishing the pose and taking goals from DAEP')

    def return_home(self, tolerance: float, timeout: float) -> None:
        """Fly back to where the drone took off (see route_home), to land there. Does
        nothing when it is not flying under our control: on the ground, or PX4 took over
        (a failsafe or QGroundControl), which then decides itself."""
        d = self.drone
        self.flying = False  # no more goals from DAEP
        if self.start is None or d.position is None or not (d.armed and d.offboard):
            return
        if math.dist(d.position[:2], self.start[:2]) < tolerance:
            return
        self.log.info(f'Returning to the take-off point at {d.home[2] - self.cruise_z:g} m '
                      'before landing')
        for x, y, z in route_home(d.position, self.start, self.cruise_z):
            d.set_position(x, y, z)
            wait_until(lambda: d.reached(tolerance) or not (d.armed and d.offboard), timeout,
                       'the way back')
            if not (d.armed and d.offboard):
                self.log.warning('PX4 took over on the way back; not taking control back')
                return

    def land(self) -> None:
        d = self.drone
        self.flying = False
        if self.gimbal_down:
            d.release_gimbal()
        if not d.armed:
            return
        self.log.info('Landing')
        d.land()
        try:
            wait_until(lambda: not d.armed, 30.0 if self.crashed else LAND_TIMEOUT_S,
                       'landing and auto-disarm')
        except TimeoutError as e:
            self.log.error(str(e))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--config', help='swarm.yaml (default: the installed one)')
    parser.add_argument('--id', type=int, default=0, help='PX4 instance number of the drone')
    parser.add_argument('--alt', type=float, default=2.0,
                        help='take-off altitude in metres, where DAEP starts (default 2)')
    parser.add_argument('--start', type=float, nargs=2, metavar=('X', 'Y'),
                        help='fly to this point (world frame, ENU) at --alt before DAEP starts')
    parser.add_argument('--lead', type=float, default=1.0,
                        help='metres the setpoint runs ahead of the drone; about its speed '
                             'in m/s (default 1)')
    parser.add_argument('--yaw-tolerance', type=float, default=10.0,
                        help='degrees from the goal yaw that count as reached (default 10)')
    parser.add_argument('--turn-step', type=float, default=30.0,
                        help='degrees per step of the first turn on the spot (default 30)')
    parser.add_argument('--hold-yaw', action='store_true',
                        help='never turn: for a sensor that sees all around')
    parser.add_argument('--settle', type=float, default=0.0,
                        help='seconds to wait at each goal, so a scan is taken while steady')
    parser.add_argument('--gimbal-down', action='store_true',
                        help='point the gimbal camera straight down while exploring')
    parser.add_argument('--sweep-every', type=int, default=0, metavar='N',
                        help='look around with the gimbal at every Nth goal (0: never)')
    parser.add_argument('--world-frame', default='world', help='frame_id of the pose')
    parser.add_argument('--timeout', type=float, default=900.0,
                        help='seconds to wait for each take-off step; long, because Gazebo '
                             'with a depth camera can run at 0.1x real time (default 900)')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    config = load_config(args.config or default_config_path())
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    node = Node('px4_bridge')
    drone = PX4Drone(node, config.drone(args.id), rate_hz=config.rate_hz)
    follower = GoalFollower(drone, config.position_tolerance, math.radians(args.yaw_tolerance),
                            args.lead, math.radians(args.turn_step), args.hold_yaw,
                            round(args.settle * config.rate_hz))
    bridge = Bridge(node, drone, follower, config.rate_hz, args.world_frame,
                    args.gimbal_down, args.sweep_every)

    # 'flying' until the first signal, 'returning' while flying back, 'landing' after.
    phase = ['flying']

    def stop(*_):
        # The first signal flies the drone back, a second one lands it where it is (also
        # launch's SIGTERM after the bridge's sigterm_timeout). Nothing interrupts landing.
        if phase[0] != 'landing':
            raise KeyboardInterrupt
    # SIGTERM lands like Ctrl-C. SIGINT is set too: Python leaves it ignored when the node
    # is started in the background of a script (`px4_bridge.py &`).
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    with spinning(node):
        try:
            try:
                bridge.take_off(args.alt, config.position_tolerance, args.timeout, args.start)
                while not bridge.completed.wait(0.5):
                    pass
            except (KeyboardInterrupt, TimeoutError) as e:
                node.get_logger().warning(f'Stopping ({str(e) or "interrupted"})')
            phase[0] = 'returning'
            if not bridge.crashed:
                bridge.return_home(config.position_tolerance, args.timeout)
        except (KeyboardInterrupt, TimeoutError) as e:
            node.get_logger().warning(f'Not flying back ({str(e) or "interrupted again"}); '
                                      'landing where it is')
        finally:
            phase[0] = 'landing'
            bridge.land()

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

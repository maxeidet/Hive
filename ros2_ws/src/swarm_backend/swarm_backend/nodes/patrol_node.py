"""One defender on the arc (`mount-backend.sh patrol ID`): takes off, flies to its point,
sweeps its camera over the sector the base station gives it and attacks when told to
(swarm/patrol.py). Start the base station (`basestation`) and a fake or real detector
for this drone (`fakedetect --id ID`, `detect ID`) first.

Lands where it ends up on Ctrl-C or --duration; after a hit the drone is gone anyway.
Settings come from the `surveillance:` and `attack:` sections of swarm.yaml.

    python3 -m swarm_backend.nodes.patrol_node --config <swarm.yaml> --id 1
"""
import argparse
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from swarm_backend.config import default_config_path, load_config
from swarm_backend.swarm import messages as msgs
from swarm_backend.intercept.attack import DetectionInbox
from swarm_backend.intercept.detection import OFFSET_TOPIC, POSITION_TOPIC, TRACKS_TOPIC, topic
from swarm_backend.intercept.mpc_attack import GUIDANCE, make_attack
from swarm_backend.swarm.patrol import STALE_DETECTION_S, PatrolAction
from swarm_backend.nodes.attack_node import (
    ALTITUDE_TOLERANCE_M, CLIMB_TIMEOUT_S, POLL_S, RETURN_TIMEOUT_S, AttackReporter,
    stamp_seconds)
from swarm_backend.px4.px4_drone import PX4Drone
from swarm_backend.runner import LAND_TIMEOUT_S, spinning, wait_until
from swarm_backend.swarm.manager import SwarmManager
from swarm_backend.swarm.swarm import Swarm

TO_SLOT_TIMEOUT_S = 240.0  # slow when Gazebo runs below real time
CONNECT_TIMEOUT_S = 180.0  # three freshly spawned drones take a while to reach ROS


class PatrolNode:
    """A PX4Drone, the detection and surveillance topics and the patrol, on one ROS node."""

    def __init__(self, node, swarm_config, drone_id, clock=None, guidance='pursuit'):
        """`clock` gives seconds for the patrol and the attack (default: PX4's time stamps;
        the attack test gives Gazebo's clock, which does not jump). `guidance` is the
        attack: 'pursuit' (the baseline) or 'mpc' (intercept/mpc_attack.py)."""
        from geometry_msgs.msg import PointStamped, Vector3Stamped

        self.config = swarm_config.surveillance
        if drone_id not in self.config.drone_ids:
            raise ValueError(f'Drone {drone_id} is not in surveillance.drone_ids '
                             f'{list(self.config.drone_ids)}')
        self.log = node.get_logger()
        self.drone = PX4Drone(node, swarm_config.drone(drone_id), rate_hz=swarm_config.rate_hz)
        self.manager = SwarmManager(Swarm([self.drone]), ALTITUDE_TOLERANCE_M)
        self.inbox = DetectionInbox()
        self.clock = clock or (lambda: self.drone.stamp)
        slot = self.config.drone_ids.index(drone_id)
        self.patrol = PatrolAction(
            self.drone, self.inbox, swarm_config.attack, self.config, slot, self.clock,
            make_attack=lambda guard, attack: make_attack(
                guidance, self.drone, self.inbox, attack, swarm_config.intercept,
                self.clock, guard=guard, keep_recent_s=STALE_DETECTION_S),
            report_tracks=False)
        node.create_subscription(PointStamped, topic(drone_id, POSITION_TOPIC),
                                 self._on_position, 10)
        node.create_subscription(Vector3Stamped, topic(drone_id, OFFSET_TOPIC),
                                 self._on_offset, 10)
        node.create_subscription(String, topic(drone_id, TRACKS_TOPIC),
                                 self._on_tracks, 10)
        node.create_subscription(String, msgs.ASSIGNMENT_TOPIC, self._on_order, 10)
        node.create_subscription(String, msgs.STATUS_TOPIC, self._on_friend_status, 10)
        self._dropped_stamp: float | None = None  # a detection that was another defender
        self._pending_offset = None  # (offset, stamp, received) waiting for its position
        self.friendly_drops = 0
        self._sightings = node.create_publisher(String, msgs.SIGHTING_TOPIC, 10)
        self._tracks = node.create_publisher(String, msgs.TRACKS_TOPIC, 10)
        self._status = node.create_publisher(String, msgs.STATUS_TOPIC, 10)
        self._events = node.create_publisher(String, msgs.EVENT_TOPIC, 10)
        self._reporter = AttackReporter(node, drone_id, self.clock)  # for the operator UI
        node.create_timer(1.0 / swarm_config.rate_hz, self._step)
        node.create_timer(1.0 / self.config.status_hz, self._send_status)

    def _step(self) -> None:
        self.patrol.step()
        if self.patrol.running:
            self._reporter.publish(self.patrol.attack)
        for s in self.patrol.take_sightings():
            self._sightings.publish(String(data=msgs.encode_sighting(s)))
        for t in self.patrol.take_tracks():
            self._tracks.publish(String(data=msgs.encode_tracks(t)))
        for e in self.patrol.take_events():
            self.log.info(f'drone {self.drone.id}: {e.kind}')
            self._events.publish(String(data=msgs.encode_event(e)))

    def _send_status(self) -> None:
        status = self.patrol.status()
        if status is not None and self.patrol.running:
            self._status.publish(String(data=msgs.encode_status(status)))

    def _on_tracks(self, msg) -> None:
        now = self.clock()
        if now is None:
            return
        self.patrol.observe_tracks(msgs.decode_tracks(msg.data), now)

    def _on_order(self, msg) -> None:
        order = msgs.decode_order(msg.data)
        if order.drone_id == self.drone.id:
            before = self.patrol.mode
            self.patrol.apply(order)
            if self.patrol.mode is not before:
                self.log.info(f'drone {self.drone.id}: {self.patrol.mode.value.upper()}')

    def _on_friend_status(self, msg) -> None:
        now = self.clock()
        s = msgs.decode_status(msg.data)
        if now is not None and s.position is not None:
            self.patrol.note_friend(s.drone_id, s.position, now)

    def _on_position(self, msg) -> None:
        now = self.clock()
        if now is None:
            return
        p = msg.point
        stamp = stamp_seconds(msg.header)
        pending, self._pending_offset = self._pending_offset, None
        if self.patrol.is_friendly((p.x, p.y, p.z), now):
            # Another defender: neither the patrol nor the attack may see it, nor the
            # target_offset of the same image.
            self._dropped_stamp = stamp
            self.friendly_drops += 1
            if self.friendly_drops % 20 == 1:
                self.log.info(f'drone {self.drone.id}: ignoring detections of another defender '
                              f'({self.friendly_drops} so far)')
            if pending is not None and pending[1] != stamp:
                self.inbox.put_offset(*pending)
            return
        if pending is not None:
            self.inbox.put_offset(*pending)
        self.inbox.put_position((p.x, p.y, p.z), stamp, now)

    def _on_offset(self, msg) -> None:
        """The real detector sends target_offset before target_position (the fake one after
        it), so an offset waits for the position of the same image, which decides whether it
        is another defender. One without a position (camera roll unknown) goes in when the
        next message comes."""
        now = self.clock()
        if now is None:
            return
        v = msg.vector
        stamp = stamp_seconds(msg.header)
        if stamp == self._dropped_stamp:
            return
        if self._pending_offset is not None:
            self.inbox.put_offset(*self._pending_offset)
        if self.inbox.position is not None and self.inbox.position.stamp == stamp:
            self._pending_offset = None
            self.inbox.put_offset((v.x, v.y), stamp, now)  # its position came first
        else:
            self._pending_offset = ((v.x, v.y), stamp, now)

    def fly(self, duration: float) -> None:
        c = self.config
        wait_until(self.manager.connected, CONNECT_TIMEOUT_S,
                   f'status and position from drone {self.drone.id}')
        wait_until(self.manager.ready, CONNECT_TIMEOUT_S, 'pre-flight checks to pass')
        self.log.info(f'Taking off to {c.altitude} m')
        self.manager.takeoff(c.altitude)
        wait_until(self.manager.all_reached, CLIMB_TIMEOUT_S, f'{c.altitude} m')
        self.log.info(f'Flying to the slot at {self.patrol.slot_angle:+.0f} deg on the arc')
        self.patrol.start()
        wait_until(lambda: self.drone.reached(2.0), TO_SLOT_TIMEOUT_S, 'the slot')
        self.log.info('On patrol. Ctrl-C to stop.')
        start = time.monotonic()
        while duration <= 0 or time.monotonic() - start < duration:
            time.sleep(POLL_S)

    def stop_and_land(self) -> None:
        self.patrol.stop()
        if not self.drone.armed:
            return
        try:
            if self.drone.offboard:
                self.log.info('Returning to the slot')
                self.drone.set_position(*self.patrol.slot_point)
                wait_until(lambda: self.drone.reached(2.0), RETURN_TIMEOUT_S, 'the slot')
        except (TimeoutError, KeyboardInterrupt) as e:
            self.log.warning(f'Landing where it is ({e or "Ctrl-C"})')
        self.log.info('Landing')
        self.manager.land()
        wait_until(self.manager.all_landed, max(LAND_TIMEOUT_S, 900.0),
                   'the drone to land and disarm')
        self.log.info('Landed')


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--config', default=None, help='swarm.yaml (default: the installed one)')
    parser.add_argument('--id', type=int, required=True, help='PX4 instance of this defender')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='seconds (wall clock) before landing; 0 = until Ctrl-C')
    parser.add_argument('--guidance', choices=GUIDANCE, default='pursuit',
                        help='the attack: pursuit (the baseline) or mpc')
    args = parser.parse_args(argv)
    swarm_config = load_config(args.config or default_config_path())

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(f'patrol_{args.id}')
    try:
        run = PatrolNode(node, swarm_config, args.id, guidance=args.guidance)
    except ValueError as e:
        node.get_logger().error(str(e))
        rclpy.try_shutdown()
        return 1
    code = 0
    with spinning(node):
        try:
            run.fly(args.duration)
        except KeyboardInterrupt:
            run.log.info('Ctrl-C')
        except TimeoutError as e:
            run.log.error(str(e))
            code = 1
        finally:
            try:
                run.stop_and_land()
            except (TimeoutError, KeyboardInterrupt) as e:
                run.log.error(f'Did not land cleanly: {e or "Ctrl-C"}')
                code = 1
    node.destroy_node()
    rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())

"""Exploration node (`mount-backend.sh explorenode`): maps the area it is told to with DAEP.

Waits for commands on /explore/command (std_msgs/String, JSON, see explore/area.py). A start
command with an area runs launch/daep_exploration.launch.py for the box around it: the drone
takes off, flies to the area, DAEP explores it, the map is saved as data/map.bt and the
drone lands. Then the launch is stopped and the node waits for the next area: send another
one (from the operator UI's Map area tab) and the drone flies again. A stop command ends the
exploration early; the bridge flies the drone back to where it took off and lands it there.
One area at a time.

Every run extends the same map: it starts from data/map.bt and data/map_colors.npz and saves
them back with the new area added, so DAEP only explores what earlier runs left unknown.
Before each run the two files are copied to map_prev.bt and map_colors_prev.npz. To start a
new map, move them away (or run with --fresh, which starts every run empty).

What it is doing goes out on /explore/status (latched, so a UI that starts later still gets
it): the state, the box, DAEP's coverage of it and the saved map. Each run's launch output is
in /tmp/explore_run_<N>.log.

DAEP is LiU's private code: the daep and daep_msgs forks must be built in the workspace.

    python3 -m swarm_backend.explore.explore_node [--id 0] [--map-range 18] [--fresh]
    ros2 topic pub --once /explore/command std_msgs/msg/String \\
        "{data: '{\\"command\\": \\"start\\", \\"area\\": {\\"circle\\": {\\"centre\\": [-14, 13.5], \\"radius_m\\": 7}}}'}"
"""
import argparse
import os
import re
import signal
import subprocess
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from swarm_backend.explore.area import (
    COMMAND_TOPIC, DONE, EXPLORING, FAILED, FINISHED, LANDING, STARTING, STATUS_TOPIC, STOPPED,
    STOPPING, Command, Progress, Status, keep_previous, last_coverage, parse_command)
from swarm_backend.explore.memlog import log_memory
from swarm_backend.mapping import explore_range, sees_all_around
from swarm_backend.runner import spinning
from swarm_backend.sim.sensor_view import find_drone, gz_topics

ANSI = re.compile(r'\x1b\[[0-9;]*m')
# For the bridge to fly the drone back and land it when the launch is stopped; a little more
# than the bridge's sigterm_timeout + sigkill_timeout in launch/daep_exploration.launch.py.
LAND_WAIT_S = 960.0
DISCOVERY_S = 3.0  # how long to look for another exploration node before starting
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class ExploreNode:
    def __init__(self, node: Node, drone_id: int, map_range: float | None, workdir: Path,
                 extend: bool = True):
        self.node, self.log = node, node.get_logger()
        self.drone_id, self.map_range, self.workdir = drone_id, map_range, workdir
        self.extend = extend
        self.progress = Progress()
        self.proc: subprocess.Popen | None = None
        self._lock = threading.Lock()
        self._sent: str | None = None
        self._pub = node.create_publisher(String, STATUS_TOPIC, LATCHED)
        node.create_subscription(String, COMMAND_TOPIC, self._on_command, 10)
        node.create_timer(1.0, self._tick)
        self._publish()
        self.log.info(f'Waiting for areas on {COMMAND_TOPIC}; status on {STATUS_TOPIC}')

    # --- commands ----------------------------------------------------------

    def _on_command(self, msg: String) -> None:
        try:
            command = parse_command(msg.data)
        except ValueError as e:
            self.log.warning(f'Bad command: {e}')
            self._set(detail=f'Bad command: {e}')
            return
        if command.kind == 'start':
            self.start(command)
        else:
            self.stop()

    def _sensor_args(self) -> list[str]:
        """Launch arguments that suit the drone in Gazebo: --map-range (or the model's) and
        whether it sees all around."""
        try:
            drone = find_drone(gz_topics(), self.drone_id)
        except (OSError, subprocess.SubprocessError):
            drone = None
        model = drone.model if drone else None
        map_range = explore_range(model) if self.map_range is None else self.map_range
        return [f'map_range:={map_range:g}', f'all_around:={str(sees_all_around(model)).lower()}']

    def start(self, command: Command) -> None:
        sensor_args = self._sensor_args()
        with self._lock:
            status = self.progress.status
            if status.state not in FINISHED:
                self._set_locked(detail='Busy: stop the current exploration first')
                return
            if self.proc is not None and self.proc.poll() is None:
                self._set_locked(detail='Busy: the last drone is still flying home')
                return
            run = status.run + 1
            self.progress = Progress(Status(STARTING, box=command.box, run=run,
                                            stop_pct=command.stop_pct))
        data = self.workdir / 'data'
        (data / 'coverage.csv').unlink(missing_ok=True)  # so the status never shows the last run's
        if self.extend:
            kept = keep_previous(data)
            self.log.info('Extending the saved map' + (
                f'; the last one is kept as {", ".join(k.name for k in kept)}' if kept
                else ': none yet, starting empty'))
        else:
            (data / 'map.bt').unlink(missing_ok=True)
        cmd = ['ros2', 'launch', 'swarm_backend', 'daep_exploration.launch.py',
               *command.launch_args(), f'drone_id:={self.drone_id}',
               *sensor_args, f'extend:={str(self.extend).lower()}']
        self.log.info(f'Run {run}: {" ".join(cmd[4:])}')
        self.proc = subprocess.Popen(
            cmd, cwd=self.workdir, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            bufsize=1, env={**os.environ, 'PYTHONUNBUFFERED': '1'},
            start_new_session=True)  # Ctrl-C here must not reach it: we stop it ourselves
        threading.Thread(target=self._read, args=(self.proc, run), daemon=True).start()
        self._publish()

    def stop(self) -> None:
        with self._lock:
            if self.progress.status.state in FINISHED:
                return
            self.progress.status = replace(self.progress.status, state=STOPPING,
                                           detail='Stopped by the operator; flying back to land')
        self.log.info('Stopping the exploration; the bridge flies the drone back and lands it')
        self._interrupt()
        self._publish()

    # --- following the launch ----------------------------------------------

    def _read(self, proc: subprocess.Popen, run: int) -> None:
        data = self.workdir / 'data'
        data.mkdir(exist_ok=True)
        threading.Thread(target=log_memory, daemon=True,
                         args=(data / 'memory.csv', lambda: proc.poll() is None)).start()
        # Also in data/, which stays when the container is removed.
        with open(f'/tmp/explore_run_{run}.log', 'w', buffering=1) as log, \
                open(data / 'explore_run.log', 'w', buffering=1) as kept:
            interrupted = False
            for raw in proc.stdout:
                line = ANSI.sub('', raw)
                log.write(line)
                kept.write(line)
                with self._lock:
                    self.progress.line(line)
                    done = self.progress.finished_flying
                    failed = self.progress.status.state == FAILED
                    home = failed and (self.progress.return_now or self.progress.landed)
                    if done:
                        failure = self.progress.failure
                        self.progress.status = replace(
                            self.progress.status, state=FAILED if failure else DONE,
                            detail=failure or 'Map saved, drone landed')
                if home and not interrupted and not done:
                    interrupted = True
                    self.log.error('A node stopped: bringing the drone home')
                    self._interrupt()
                if done:
                    self.log.info(f'Run {run} done: {self.progress.status.map_path}')
                    self._interrupt()  # DAEP's nodes keep running otherwise
        proc.wait()
        with self._lock:
            s = self.progress.status
            if s.state == STOPPING:
                self.progress.status = replace(s, state=STOPPED, detail='Stopped; drone landed')
            elif s.state not in FINISHED:
                self.progress.status = replace(
                    s, state=FAILED, detail=f'The launch ended (code {proc.returncode}), '
                                            f'see /tmp/explore_run_{run}.log')
        self._publish()

    def _interrupt(self) -> None:
        """Ctrl-C for the launch and every node in it. To the whole process group (the
        launch leads its own, see start()): ros2 launch does not pass a SIGINT on to its
        nodes, it expects the terminal to have sent it to all of them. Sent only to the
        launch, the nodes got SIGTERM 5 s later and the bridge only after its
        sigterm_timeout, hovering until then."""
        if self.proc is not None and self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def _tick(self) -> None:
        if self.progress.status.state in (EXPLORING, LANDING):
            try:
                coverage = last_coverage((self.workdir / 'data' / 'coverage.csv').read_text())
            except OSError:
                coverage = None
            if coverage is not None:
                self._set(coverage_pct=coverage)
        self._publish()

    # --- status ------------------------------------------------------------

    def _set(self, **changes) -> None:
        with self._lock:
            self._set_locked(**changes)

    def _set_locked(self, **changes) -> None:
        self.progress.status = replace(self.progress.status, **changes)

    def _publish(self) -> None:
        text = self.progress.status.to_json()
        if text != self._sent:
            self._sent = text
            self._pub.publish(String(data=text))
            s = self.progress.status
            self.log.info(f'Status: {s.state}' + (f' ({s.detail})' if s.detail else '')
                          + (f', {s.coverage_pct} %' if s.coverage_pct is not None else ''))

    def shutdown(self) -> None:
        """Stop a running exploration and wait for the drone to land."""
        if self.proc is not None and self.proc.poll() is None:
            self.stop()
            try:
                self.proc.wait(timeout=LAND_WAIT_S)
            except subprocess.TimeoutExpired:
                self.log.error('The launch did not stop; killing it')
                self.proc.kill()


def other_explore_node(node: Node, wait_s: float = DISCOVERY_S) -> bool:
    """True if another node already takes /explore/command. Nothing but an exploration node
    subscribes to it, and discovery takes a moment, so look for a few seconds."""
    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline:
        if node.count_subscribers(COMMAND_TOPIC) > 0:
            return True
        time.sleep(0.2)
    return False


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--id', type=int, default=0, help='PX4 instance of the mapping drone')
    parser.add_argument('--map-range', type=float, default=None,
                        help='metres the map takes points from the sensor (and DAEP counts gain '
                             'to), default by drone model: 18, 30 with x500_depth_down, 24 with x500_lidar_360. The operator UI '
                             'sends areas flown at 23 m (explore/area.py UI_ALT), and with 8 m the '
                             'drone hardly sees below the tree tops, so DAEP stops at ~10 %%. The '
                             'depth camera sees 19.1 m, the 3D lidar 100 m')
    parser.add_argument('--fresh', action='store_true',
                        help='start every run with an empty map, overwriting data/map.bt, instead '
                             'of extending the saved one')
    parser.add_argument('--workdir', type=Path, default=Path.cwd(),
                        help='where data/ (map.bt, coverage.csv) is written (default: here)')
    args = parser.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('explore_node')
    if other_explore_node(node):
        # Two would both start DAEP for every area: two planners sending the one drone
        # their own goals in turn, so it never gets past the first.
        print(f'Another exploration node already listens on {COMMAND_TOPIC}: stop it first '
              '(one per ROS network).', file=sys.stderr)
        node.destroy_node()
        rclpy.try_shutdown()
        return 1
    explore = ExploreNode(node, args.id, args.map_range, args.workdir.resolve(),
                          extend=not args.fresh)

    stopping = threading.Event()

    def stop(*_):
        if not stopping.is_set():  # a second Ctrl-C must not cut the landing short
            stopping.set()
            raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    with spinning(node):
        try:
            while not stopping.wait(0.5):
                pass
        except KeyboardInterrupt:
            pass
        explore.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

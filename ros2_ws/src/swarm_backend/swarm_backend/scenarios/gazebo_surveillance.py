"""The surveillance world in Gazebo (see surveillance.py), in one ROS process:

  - a patrol for each defender (nodes/patrol_node.py): take off, hold the slot on the arc,
    sweep the camera, attack when the base station allows it
  - the base station (nodes/base_station_node.py)
  - a detector for each defender: the real camera detector (`detect ID`, started here, log
    in /tmp/detect_<id>.log), or the fake one from Gazebo's poses
  - the referee: the hostile drone's flight, and the hits

The defenders are surveillance.drone_ids (gimbal drones 1-3), the hostile drone is
attack.target_id (drone 4 in scenarios/surveillance.yaml; `spawn` starts it with the
defenders), or with Options.hostiles the first N of attack.target_ids (scenarios/
scaled.yaml: 7-12). None can be drone 0: the start scripts run drone 0's PX4 as the
container's own process, so stopping it stops the container.

Every run each hostile drone is restarted on the ground below its start point and climbs.
A hit removes it: its PX4 is stopped and the model moved to a graveyard far outside the
battle (GRAVEYARD_ENU; several lie GRAVEYARD_SPACING_M apart). The base station gets a
`kill` event and the defender, which survives, flies back to its slot. A defender can
still tumble in Gazebo after a hit, or crash otherwise (scenarios/crash.py says when): it
sits out the rest of the run, and between runs it is respawned the way the hostile drone
is (PX4 stopped, the model set upright on the ground right below its slot, a new PX4),
climbs to its slot and patrols again (`respawned` event to the base station). At the end
the defenders land at their slots and the hostile drones are started again at their
spawn points.

Runs in the container (it starts PX4 processes and calls `gz`).
"""
import dataclasses
import json
import math
import os
import random
import signal
import subprocess
import sys
import time
from pathlib import Path

from std_msgs.msg import String

from swarm_backend.sim import ground_truth
from swarm_backend.swarm import messages as msgs
from swarm_backend.nodes.base_station_node import BaseStationNode
from swarm_backend.nodes.fake_detection import FakeDetectionNode, GazeboTruth
from swarm_backend.nodes.hivemind_node import Hivemind
from swarm_backend.nodes.patrol_node import PatrolNode
from swarm_backend.evaluation.inbound import plan_birds
from swarm_backend.px4.observer import DroneObserver
from swarm_backend.px4.px4_drone import PX4Drone
from swarm_backend.runner import LAND_TIMEOUT_S, wait_until
from swarm_backend.datagen.save_images import drone_names
from swarm_backend.scenarios.crash import Crash, CrashWatch, misplaced, tilt_deg
from swarm_backend.scenarios.surveillance import (
    SETUP_TIMEOUT_S, SLOT_TOLERANCE_M, SurveillanceWorld)
from swarm_backend.scenarios.bird_flight import BirdFlight
from swarm_backend.sim.sensor_view import find_sensors
from swarm_backend.swarm.manager import SwarmManager
from swarm_backend.swarm.swarm import Swarm

TOLERANCE_M = 1.5
CONNECT_TIMEOUT_S = 180.0  # freshly spawned drones take a while to reach ROS
RESPAWN_TIMEOUT_S = 180.0
SETTLE_ON_GROUND_S = 2.0  # simulation seconds after moving the hostile model, before its PX4
UPRIGHT_MAX_TILT_DEG = 10.0  # the hostile must stand this level before its PX4 starts
STILL_M = 0.05  # ... and move less than this over SETTLE_ON_GROUND_S
PLACE_ATTEMPTS = 3
# Where a shot-down hostile drone goes (Gazebo ENU x, y): on the ground at the far corner of
# the 1000 x 1000 m ground plane, far outside the forest and every camera's range.
GRAVEYARD_ENU = (450.0, -450.0)
GRAVEYARD_SPACING_M = 15.0  # between shot-down hostiles, going west
POLL_S = 0.05
HOSTILE_SPEED_MARGIN = 3.0  # m/s above the track speed for the hostile's PX4 limit
PX4_MIN_SPEED_LIMIT = 12.0  # PX4's default MPC_XY_VEL_MAX


# --- Gazebo and PX4 processes (this runs in the container) -------------------------

def find_scene(defender_ids, hostile_ids) -> tuple[str, dict[int, str], dict[int, str]]:
    """(world, model names by drone id, camera link by defender) from Gazebo, or a
    RuntimeError saying what to start."""
    gz_topics = subprocess.run(
        ['gz', 'topic', '-l'], capture_output=True, text=True, check=True).stdout.split()
    world, names = drone_names(gz_topics)
    missing = [i for i in (*defender_ids, *hostile_ids) if i not in names]
    if missing:
        raise RuntimeError(
            f'Drone(s) {missing} are not in Gazebo. Start the surveillance scenario with\n'
            '  export SWARM_CONFIG=/workspace/ros2_ws/src/swarm_backend/scenarios/surveillance.yaml\n'
            '  ./mount-backend.sh spawn')
    cameras = {}
    for i in defender_ids:
        found = [s for s in find_sensors(gz_topics, i) if s.kind == 'image' and s.name == 'camera']
        if not found:
            raise RuntimeError(f'Drone {i} has no camera. The defenders must be gimbal drones '
                               '(model gz_x500_gimbal); restart the simulation with the '
                               'surveillance config.')
        cameras[i] = found[0].frame
    return world, names, cameras


def px4_pid(instance: int) -> int | None:
    out = subprocess.run(['pgrep', '-f', f'bin/px4 -i {instance}( |$)'],
                         capture_output=True, text=True).stdout.split()
    return int(out[0]) if out else None


# A PX4 starting next to others can fail to set up its link to ROS: the one MicroXRCE agent
# (it outlives every PX4 in the container) answers late while it is still clearing the
# sessions of the PX4s that were stopped, PX4 logs "create entities failed ... pubs init
# failed", and that PX4 then exits instead of retrying. So PX4s are started one at a time,
# each until its link is up (the first data writer it creates), and started again if it fails.
DDS_SETUP_TIMEOUT_S = 60.0
DDS_SETUP_ATTEMPTS = 3
DDS_UP = 'data writer'  # "successfully created rt/px4_N/fmu/out/... data writer": linked
DDS_FAILED = ('init failed', 'create entities failed')


def dds_state(log_text: str) -> str | None:
    """'up', 'failed', or None (still setting up) from a PX4 log."""
    if any(f in log_text for f in DDS_FAILED):
        return 'failed'
    if DDS_UP in log_text:
        return 'up'
    return None


class Px4Process:
    """Stops and starts one PX4 instance the way mount-backend.sh does, with the
    environment and folder of the one that ran first (model, world, HEADLESS)."""

    def __init__(self, instance: int):
        self.instance = instance
        pid = px4_pid(instance)
        if pid is None:
            raise RuntimeError(f'PX4 instance {instance} (drone {instance}) is not running. '
                               'Start it with `./mount-backend.sh spawn` (SWARM_CONFIG = '
                               'scenarios/surveillance.yaml)')
        with open(f'/proc/{pid}/environ', 'rb') as f:
            self.env = dict(item.split('=', 1) for item in
                            f.read().decode(errors='replace').split('\0') if '=' in item)
        self.cwd = os.readlink(f'/proc/{pid}/cwd')

    def stop(self) -> None:
        pid = px4_pid(self.instance)
        if pid is None:
            return
        os.kill(pid, signal.SIGTERM)
        deadline = time.monotonic() + 10.0
        while px4_pid(self.instance) is not None and time.monotonic() < deadline:
            time.sleep(0.2)
        pid = px4_pid(self.instance)
        if pid is not None:
            os.kill(pid, signal.SIGKILL)

    def start(self, model_name: str) -> None:
        """A fresh PX4 attached to the model that is already in Gazebo (PX4_GZ_MODEL_NAME).
        Removing the model and spawning it again does not work: Gazebo keeps the removed
        model's sensors publishing, PX4 then gets every IMU and barometer sample twice, its
        estimator never starts and it cannot arm."""
        env = dict(self.env)
        env.pop('PX4_GZ_MODEL_POSE', None)
        env['PX4_GZ_MODEL_NAME'] = model_name
        env['PX4_PARAM_UXRCE_DDS_SYNCT'] = '0'  # its own clock in its stamps (see px4_drone.py)
        log = open(f'/tmp/px4_{self.instance}.log', 'w')
        # -d: no PX4 shell, so it needs no terminal.
        subprocess.Popen(['/usr/local/bin/ros2-entrypoint.sh', 'px4-gazebo', '-i',
                          str(self.instance), '-d'],
                         env=env, cwd=self.cwd, stdin=subprocess.DEVNULL, stdout=log,
                         stderr=subprocess.STDOUT, start_new_session=True)

    def start_linked(self, model_name: str, log=None) -> None:
        """start(), and wait until PX4's link to ROS is set up; a PX4 whose setup fails (or
        that exits) is started again, up to DDS_SETUP_ATTEMPTS times (see DDS_SETUP_*)."""
        path = f'/tmp/px4_{self.instance}.log'
        for attempt in range(1, DDS_SETUP_ATTEMPTS + 1):
            self.start(model_name)
            deadline = time.monotonic() + DDS_SETUP_TIMEOUT_S
            state = None
            while state is None and time.monotonic() < deadline:
                time.sleep(0.25)
                try:
                    with open(path, errors='replace') as f:
                        state = dds_state(f.read())
                except OSError:
                    pass
                if state is None and px4_pid(self.instance) is None:
                    state = 'exited'
            if state == 'up':
                return
            if log is not None:
                log.warning(f'PX4 {self.instance}: link to ROS not set up '
                            f'({state or "timed out"}), attempt {attempt}/{DDS_SETUP_ATTEMPTS}')
            self.stop()
            time.sleep(1.0)
        raise RuntimeError(f'PX4 {self.instance} could not set up its link to ROS in '
                           f'{DDS_SETUP_ATTEMPTS} attempts (see {path})')


def set_model_pose(world: str, name: str, east: float, north: float, up: float = 0.3) -> bool:
    """Move a model (upright, facing east) in Gazebo, ENU metres."""
    result = subprocess.run(
        ['gz', 'service', '-s', f'/world/{world}/set_pose', '--reqtype', 'gz.msgs.Pose',
         '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
         '--req', f'name: "{name}" position {{x: {east} y: {north} z: {up}}} '
                  'orientation {x: 0 y: 0 z: 0 w: 1}'],
        capture_output=True, text=True)
    return 'data: true' in result.stdout


def stop_motors(model_name: str, motors: int = 4) -> bool:
    """Zero motor speed for a model whose PX4 was stopped. Gazebo's motor plugin keeps the
    last speed it was sent, so a drone whose PX4 stops in flight flies on with nobody
    controlling it: it tumbles, and lands upside down where it is moved next (PX4 then
    fails its pre-flight checks with 'Attitude failure (roll)')."""
    result = subprocess.run(
        ['gz', 'topic', '-t', f'/{model_name}/command/motor_speed', '-m', 'gz.msgs.Actuators',
         '-p', f'velocity: [{", ".join(["0"] * motors)}]'],
        capture_output=True, text=True)
    return result.returncode == 0


def detector_running(drone_id: int) -> bool:
    return subprocess.run(['pgrep', '-f', f'swarm_backend.detect.live --id {drone_id}( |$)'],
                          capture_output=True).returncode == 0


# --- the world -----------------------------------------------------------------------

class GazeboSurveillance(SurveillanceWorld):
    """Everything the scenarios need, wired to one ROS node."""

    backend = 'gazebo'

    def __init__(self, node, swarm_config, options):
        super().__init__(swarm_config, options)
        self.node = node
        self.log = node.get_logger()
        if 0 in self.hostile_ids:
            raise RuntimeError('A hostile drone is drone 0, but the scenario restarts the '
                               "hostile drones' PX4 every run, and drone 0's PX4 runs the "
                               'container. Use a separate hostile drone (drone 4 in '
                               'scenarios/surveillance.yaml)')

        self.world, self.names, self.cameras = find_scene(self.ids, self.hostile_ids)
        self.hostile_px4 = {h: Px4Process(h) for h in self.hostile_ids}
        self.defender_px4 = {i: Px4Process(i) for i in self.ids}  # to respawn crashed ones
        self.crash_watch = CrashWatch()  # watching from setup() until stop_and_land()
        # Everything is timed on Gazebo's simulation clock: steady however slowly Gazebo
        # runs, unlike PX4's time stamps, which jump when its time sync adjusts.
        self.truth = GazeboTruth(self.world)
        self.truth.listeners.append(self._on_truth)
        self._model_poses = {}  # model name -> (xyz ENU, quaternion) of the drones, from Gazebo
        self._bodies = {}  # defender id -> body position (world NED), from Gazebo
        self._away_from_spawn: set[int] = set()  # defenders whose PX4 started elsewhere

        self.patrols = {i: PatrolNode(node, self.swarm_config, i, clock=self.clock,
                                      guidance=options.guidance)
                        for i in self.ids}
        self.defenders = SwarmManager(Swarm([p.drone for p in self.patrols.values()]),
                                      TOLERANCE_M)
        self.hostiles = {h: PX4Drone(node, swarm_config.drone(h), rate_hz=swarm_config.rate_hz)
                         for h in self.hostile_ids}
        self.hostile = self.hostiles[self.hostile_id]
        self.station: BaseStationNode | None = None  # once Gazebo's clock runs
        fake = options.detector != 'real'
        # The fake detectors look for the hostile drones this world flies (the nearest).
        self.fakes = [
            FakeDetectionNode(node, dataclasses.replace(self.attack_config, attacker_id=i,
                                                        target_ids=self.hostile_ids),
                              self.truth, self.names, self.cameras[i])
            for i in self.ids] if fake else []
        # The defenders are friendly: the hivemind broadcasts where they are on
        # /hive/friendlies, and every real detector (detect/live.py) marks a track that
        # points at one of them as a friend, so it is never locked or reported. Only
        # surveillance.drone_ids: the hostile drones are never on it.
        # Every other drone in the config (drone 0, which runs the container and stands in
        # the base) is ours too: without it, a defender that sees it reports a target.
        bystanders = [DroneObserver(node, d) for d in swarm_config.drones
                      if d.id not in self.ids and d.id not in self.hostile_ids]
        self.friendly_ids = sorted(list(self.ids) + [b.id for b in bystanders])
        self.hivemind = (None if fake else
                         Hivemind(node, [p.drone for p in self.patrols.values()] + bystanders))
        self.detect_procs: list[subprocess.Popen] = []
        self._offsets = {d: 0 for d in self.ids}

        self._events = node.create_publisher(String, msgs.EVENT_TOPIC, 10)
        node.create_subscription(String, msgs.SIGHTING_TOPIC, self._on_sighting, 10)
        node.create_subscription(String, msgs.TRACKS_TOPIC, self._on_tracks, 10)
        node.create_timer(1.0 / swarm_config.rate_hz, self._on_timer)

    # --- callbacks ------------------------------------------------------------

    def _on_timer(self) -> None:
        for f in list(self.flights.values()):
            f.step()

    def _on_truth(self, stamp: float, poses) -> None:
        drones = {self.names[i] for i in (*self.ids, *self.hostile_ids)}
        for p in poses:
            if p[0] in drones:
                self._model_poses[p[0]] = (p[2], p[3])
        bodies = {i: ground_truth.body_position(poses, self.names[i]) for i in self.ids}
        self._bodies = bodies
        for i in self.ids:
            pose = self._model_poses.get(self.names[i])
            self.crash_watch.update(stamp, i, bodies[i], None if pose is None else pose[1])
        hostiles = {h: ground_truth.body_position(poses, self.names[h]) for h in self.hostile_ids}
        self.observe_truth(stamp, bodies, hostiles, lambda: {
            i: ground_truth.camera_pose(poses, self.names[i], self.cameras[i]) for i in self.ids})

    def _on_sighting(self, msg) -> None:
        now = self.clock()
        if now is not None:
            self.note_sighting(now, msgs.decode_sighting(msg.data).drone_id)

    def _on_tracks(self, msg) -> None:
        now = self.clock()
        if now is not None:
            self.note_sighting(now, msgs.decode_tracks(msg.data).drone_id)

    # --- the backend ----------------------------------------------------------

    def clock(self) -> float | None:
        return self.truth.clock()

    def wait_until(self, condition, timeout: float, what: str) -> None:
        wait_until(condition, timeout, what)  # wall clock

    def pause(self) -> None:
        time.sleep(POLL_S)

    def move_hostile(self, hostile_id: int, east: float, north: float) -> None:
        name = self.names[hostile_id]
        if not set_model_pose(self.world, name, east, north):
            self.log.warning(f'Gazebo did not confirm moving {name}')

    def remove_hostile(self, hostile_id: int | None = None) -> None:
        """Shot down (or out of the way for the next run): the model moved to the
        graveyard, far outside the battle, then its PX4 stopped. In that order: stopping PX4
        takes seconds, and a hostile drone falling with its motors off is a target the
        other defenders chase down into the trees. None: every hostile drone."""
        for h in (self.hostile_ids if hostile_id is None else (hostile_id,)):
            east, north = GRAVEYARD_ENU
            self.move_hostile(h, east - GRAVEYARD_SPACING_M * self.hostile_ids.index(h), north)
            self.stop_hostile_px4(h)

    def stop_hostile_px4(self, hostile_id: int) -> None:
        """Its PX4 stopped and its motors with it (stop_motors)."""
        self.hostile_px4[hostile_id].stop()
        name = self.names[hostile_id]
        if not stop_motors(name):
            self.log.warning(f'Could not stop the motors of {name}')

    def set_hostile_down(self, hostile_id: int, east: float, north: float) -> None:
        """The hostile model upright and still on the ground at (east, north), Gazebo ENU,
        its PX4 stopped."""
        self.set_down(self.names[hostile_id], east, north, f'hostile drone {hostile_id}')

    def set_down(self, name: str, east: float, north: float, what: str) -> None:
        """A drone model (its PX4 stopped) upright and still on the ground at (east, north),
        Gazebo ENU: teleported there, and again if it does not stand (up to
        PLACE_ATTEMPTS times)."""
        self.set_down_many({name: (east, north, what)})

    def set_down_many(self, places: dict) -> None:
        """set_down for several models at once (name -> (east, north, what)): all teleported,
        one settle for all of them, and only the ones that do not stand moved again. Each
        ends as set_down leaves it; a wave's hostiles take one settle instead of one each."""
        todo = dict(places)
        for attempt in range(1, PLACE_ATTEMPTS + 1):
            for name, (east, north, _) in todo.items():
                if not set_model_pose(self.world, name, east, north):
                    self.log.warning(f'Gazebo did not confirm moving {name}')
            self.wait_sim(SETTLE_ON_GROUND_S / 2)
            before = {name: self._model_poses.get(name) for name in todo}
            self.wait_sim(SETTLE_ON_GROUND_S / 2)
            failed = {}
            for name, place in todo.items():
                after = self._model_poses.get(name)
                if before[name] is None or after is None:
                    continue  # no poses: nothing to check
                tilt, moved = tilt_deg(after[1]), math.dist(before[name][0], after[0])
                if tilt <= UPRIGHT_MAX_TILT_DEG and moved <= STILL_M:
                    continue
                what = place[2]
                self.log.warning(f'{what[0].upper() + what[1:]} not standing after the move '
                                 f'(tilt {tilt:.0f} deg, moved {moved:.2f} m), '
                                 f'attempt {attempt}/{PLACE_ATTEMPTS}')
                stop_motors(name)
                failed[name] = place
            if not failed:
                return
            todo = failed
        east, north, what = next(iter(todo.values()))
        raise RuntimeError(f'{what[0].upper() + what[1:]} does not stand still at '
                           f'E {east:+.0f} N {north:+.0f} m (see Gazebo)')

    def respawn_hostiles(self, starts: dict) -> SwarmManager:
        """Fresh hostile drones on the ground, each at its (north, east) in `starts`,
        connected and ready: the same Gazebo models, moved there, with new PX4s attached.
        Returns a SwarmManager for them."""
        for h in starts:
            self.stop_hostile_px4(h)
        time.sleep(1.0)  # their last messages
        for h, (north, east) in starts.items():
            self.log.info(f'Starting hostile drone {h} at N {north:+.0f} E {east:+.0f} m')
        # All on the ground at once (one settle for the wave), then their PX4s.
        self.set_down_many({self.names[h]: (east, north, f'hostile drone {h}')
                            for h, (north, east) in starts.items()})
        for h, (north, east) in starts.items():
            self.hostiles[h].reset((north, east, 0.0))
            self.hostile_px4[h].start_linked(self.names[h], self.log)
        manager = SwarmManager(Swarm([self.hostiles[h] for h in starts]), TOLERANCE_M)
        logs = ', '.join(f'/tmp/px4_{h}.log' for h in starts)
        wait_until(manager.connected, RESPAWN_TIMEOUT_S,
                   f'the hostile drones {list(starts)} to connect (see {logs})')
        wait_until(manager.ready, RESPAWN_TIMEOUT_S,
                   f"the hostile drones' pre-flight checks (see {logs})")
        return manager

    def place_hostiles(self, placements) -> None:
        manager = self.respawn_hostiles({h: (start[0], start[1])
                                         for h, start, _, _ in placements})
        for h, start, _, speed in placements:
            self.set_hostile_param(h, 'MPC_XY_VEL_MAX',
                                   max(PX4_MIN_SPEED_LIMIT, speed + HOSTILE_SPEED_MARGIN))
            altitude = self.hostiles[h].home[2] - start[2]
            self.log.info(f'Hostile {h} taking off to {altitude:.0f} m')
            manager.takeoff(altitude, [h])
        wait_until(manager.all_reached, SETUP_TIMEOUT_S, 'the hostile drones to climb')
        for h, start, toward, _ in placements:
            yaw = math.atan2(toward[1] - start[1], toward[0] - start[0])
            self.hostiles[h].set_position(*start, yaw=yaw)
        wait_until(lambda: all(self.hostiles[h].reached(TOLERANCE_M) for h, *_ in placements),
                   SETUP_TIMEOUT_S, 'the hostile drones at their start points')


    BIRDS_LOG = '/tmp/surveillance_birds.log'

    def start_extras(self, start, goal, speed) -> None:
        """`birds` birds around the hostile's start, flying over the base (evaluation/inbound.py
        plan_birds), named bird_<n> so the pose log and the films find them."""
        if self.birds <= 0:
            return
        from swarm_backend.sim.birds import KINDS
        base = self.swarm_config.surveillance.base_position
        plans = plan_birds(self.birds, [tuple(start)], (base[0], base[1]), list(KINDS), speed,
                           random.Random(self.bird_seed), prefix='bird_')
        self._bird_flight = BirdFlight(self.world, self.BIRDS_LOG)
        self._bird_flight.start(plans, self.clock())
        self.log.info(f'{len(plans)} birds flying in with the hostile (log {self.BIRDS_LOG})')

    def stop_extras(self) -> None:
        flight, self._bird_flight = getattr(self, '_bird_flight', None), None
        if flight is not None and not flight.stop():
            self.log.warning('The bird process did not stop; birds may be left in Gazebo')
    def report_kill(self, drone_id: int) -> None:
        self._events.publish(String(data=msgs.encode_event(msgs.EventMsg(drone_id, 'kill'))))

    # --- crashed defenders ------------------------------------------------------

    def crashed(self) -> dict[int, Crash]:
        return self.crash_watch.crashes()

    def respawn_defenders(self, drone_ids: list[int]) -> None:
        for i in drone_ids:
            self.respawn_defender(i)

    def respawn_defender(self, drone_id: int) -> None:
        """A crashed defender started again: its PX4 stopped, the model teleported upright
        onto the ground right below its slot, a new PX4, then it climbs straight up to the
        slot and patrols its sector again. Like respawn_hostile; teleporting it into the
        air instead does not work, as a new PX4 must arm standing still on the ground."""
        p = self.patrols[drone_id]
        p.patrol.stop()
        north, east, _ = p.patrol.slot_point
        self.log.info(f'Respawning drone {drone_id} below its slot at N {north:+.0f} '
                      f'E {east:+.0f} m')
        # Its PX4 now counts positions from there, not from its spawn point: put it back
        # there after landing (stop_and_land), so the next process finds it as configured.
        self._away_from_spawn.add(drone_id)
        one = self.restart_defender_at(drone_id, north, east)
        self.log.info(f'Drone {drone_id} taking off to {self.surv.altitude} m')
        one.takeoff(self.surv.altitude)
        wait_until(one.all_reached, SETUP_TIMEOUT_S, f'drone {drone_id} to climb')
        self.crash_watch.clear([drone_id])  # flying again: a new crash counts
        p.patrol.start()  # to its slot, right above
        self._events.publish(String(data=msgs.encode_event(
            msgs.EventMsg(drone_id, 'respawned'))))

    def restart_defender_at(self, drone_id: int, north: float, east: float) -> SwarmManager:
        """A defender's PX4 stopped, the model set upright on the ground at (north, east),
        world NED, and a new PX4 started there, connected and through its pre-flight
        checks. Returns a SwarmManager for just that drone.

        PX4 reports positions from where it started, and PX4Drone adds `home` to make them
        world positions; reset() sets `home` to the new start. Every other process (the
        next scenario, mount-backend.sh) takes `home` from the config's spawn point, so a
        PX4 started anywhere else must be started at the spawn point again before this
        process ends (stop_and_land)."""
        p, name = self.patrols[drone_id], self.names[drone_id]
        self.defender_px4[drone_id].stop()
        if not stop_motors(name):
            self.log.warning(f'Could not stop the motors of {name}')
        time.sleep(1.0)  # its last messages
        self.set_down(name, east, north, f'drone {drone_id}')
        p.drone.reset((north, east, 0.0))
        self.defender_px4[drone_id].start_linked(name, self.log)
        log = f'/tmp/px4_{drone_id}.log'
        one = SwarmManager(Swarm([p.drone]), TOLERANCE_M)
        wait_until(one.connected, RESPAWN_TIMEOUT_S, f'drone {drone_id} to connect (see {log})')
        wait_until(one.ready, RESPAWN_TIMEOUT_S, f"drone {drone_id}'s pre-flight checks (see {log})")
        return one

    def restart_at_spawn(self, drone_id: int) -> None:
        """A defender on the ground, its PX4 restarted at its configured spawn point."""
        north, east, _ = self.swarm_config.drone(drone_id).spawn_ned
        self.log.info(f'Starting drone {drone_id} again at its spawn point')
        self.restart_defender_at(drone_id, north, east)
        self._away_from_spawn.discard(drone_id)

    def check_homes(self) -> None:
        """Before take-off: every defender's PX4 position must match where Gazebo has it.
        A PX4 started somewhere other than the config's spawn point (a respawn in a process
        that did not end normally) puts the drone, and what the hivemind tells the
        detectors about it, that far off. Such a drone is restarted at its spawn point."""
        wait_until(lambda: all(self._bodies.get(i) is not None for i in self.ids), 30,
                   "the defenders' poses from Gazebo")
        bad = misplaced({i: self.patrols[i].drone.position for i in self.ids},
                        self._bodies)
        for i, off in sorted(bad.items()):
            if self.patrols[i].drone.armed:
                raise RuntimeError(
                    f'Drone {i} is {off:.0f} m from where its PX4 thinks it is, and armed. '
                    'Land it, then start the scenario again.')
            self.log.warning(f"Drone {i}'s PX4 is {off:.0f} m off from Gazebo (started away "
                             'from its spawn point): restarting it there')
            self.restart_at_spawn(i)

    def set_hostile_param(self, hostile_id: int, name: str, value: float) -> None:
        """Set a PX4 parameter on a hostile drone (e.g. its speed limit)."""
        result = subprocess.run(['/opt/px4-gazebo/bin/px4-param', '--instance',
                                 str(hostile_id), 'set', name, str(value)],
                                capture_output=True, text=True)
        if result.returncode != 0:
            self.log.warning(f'Could not set {name} on drone {hostile_id}: '
                             f'{(result.stdout + result.stderr).strip()}')

    # --- detectors --------------------------------------------------------------

    @staticmethod
    def record_path(drone_id: int) -> str:
        return f'/tmp/detect_{drone_id}.jsonl'

    def start_detectors(self) -> None:
        if self.fakes:
            for fake in self.fakes:
                print(fake.describe(), flush=True)
            return
        running = [i for i in self.ids if detector_running(i)]
        if running:
            raise RuntimeError(f'A detector already runs for drone(s) {running}; stop it, this '
                               'scenario starts its own')
        for i in self.ids:
            log = open(f'/tmp/detect_{i}.log', 'w')
            extra = []
            if self.options.record:  # every image, for the baseline evaluation
                path = Path(self.record_path(i))
                path.unlink(missing_ok=True)
                extra = ['--record', str(path)]
            if self.options.truth_log:  # estimates against Gazebo's truth (truth_log.py)
                extra += ['--truth-log', str(Path(self.options.truth_log) / f'drone_{i}.jsonl')]
            if self.swarm_config.detect.body_mask:  # ignore its own arms, legs, propellers
                extra.append('--body-mask')
            self.detect_procs.append(subprocess.Popen(
                [sys.executable, '-m', 'swarm_backend.detect.live', '--id', str(i),
                 '--rate', str(self.options.detect_rate), '--tracker', self.options.tracker]
                + list(self.options.detect_args) + extra,
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True))
        self.log.info(f'Real detectors ({self.options.tracker}'
                      + (f' {" ".join(self.options.detect_args)}' if self.options.detect_args else '')
                      + f') started for drones {list(self.ids)}, logs '
                      f'/tmp/detect_<id>.log; friendly drones {self.friendly_ids} ignored'
                      + (', own airframe ignored' if self.swarm_config.detect.body_mask
                         else ''))

    def stop_detectors(self) -> None:
        for p in self.detect_procs:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in self.detect_procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                p.kill()
        self.detect_procs = []

    def read_records(self) -> dict:
        if not self.options.record:
            return {}
        out = {}
        for d in self.ids:
            path = Path(self.record_path(d))
            recs = []
            if path.exists():
                with open(path) as f:
                    f.seek(self._offsets[d])
                    for line in f:
                        if line.endswith('\n'):
                            recs.append(json.loads(line))
                    self._offsets[d] = f.tell()
            out[self.index[d]] = recs
        return out

    def after_run(self) -> None:
        if self.options.record:
            time.sleep(1.0)  # the detectors' last lines

    # --- setup and the end ------------------------------------------------------

    def setup(self) -> None:
        s = self.surv
        wait_until(lambda: self.clock() is not None, 30, "Gazebo's poses")
        self.station = BaseStationNode(self.node, self.swarm_config, clock=self.clock)
        try:
            wait_until(self.defenders.connected, CONNECT_TIMEOUT_S,
                       f'status and position from defenders {list(self.ids)}')
        except TimeoutError:
            raise TimeoutError(
                f'No data from PX4 for drones {self.defenders.not_connected()}. Start them with '
                '`./mount-backend.sh spawn` (SWARM_CONFIG = scenarios/surveillance.yaml)') from None
        wait_until(self.defenders.ready, CONNECT_TIMEOUT_S, "the defenders' pre-flight checks")
        self.check_homes()
        self.log.info(f'Taking off: defenders {list(self.ids)} to {s.altitude} m')
        self.defenders.takeoff(s.altitude)
        wait_until(self.defenders.all_reached, SETUP_TIMEOUT_S, f'{s.altitude} m')
        # Not on the ground: from there the cameras see the base's trees and tents and the
        # other defenders a few metres away, and reported them as targets inside the base.
        # The flight out to the slots gives the detectors time to start before the release.
        self.start_detectors()
        for i, p in self.patrols.items():
            self.log.info(f'Drone {i} to its slot at {p.patrol.slot_angle:+.0f} deg on the arc')
            p.patrol.start()
        self.wait_patrol()
        self.log.info('All defenders on patrol')
        self.crash_watch.watch(self.ids)  # from now on they should be flying

    def stop_for_restart(self) -> None:
        """Stop the flight, the patrols and the detectors, and leave the drones as they
        are: the launcher restarts Gazebo and every PX4 (common.RestartGazebo)."""
        self.crash_watch.stop()
        self.stop_flights()
        for p in self.patrols.values():
            p.patrol.stop()
        self.stop_detectors()

    def stop_and_land(self) -> None:
        self.crash_watch.stop()  # landing is not a crash
        self.stop_flights()
        for p in self.patrols.values():
            p.patrol.stop()
        try:
            self.remove_hostile()
        finally:
            self.stop_detectors()
        crashed = self.crashed()  # never get back to a slot: not waited for
        armed = [p for p in self.patrols.values() if p.drone.armed and p.drone.id not in crashed]
        if armed:
            try:
                self.log.info('Defenders back to their slots')
                for p in armed:
                    if p.drone.offboard:
                        p.drone.set_position(*p.patrol.slot_point)
                wait_until(lambda: all(p.drone.reached(SLOT_TOLERANCE_M)
                                       for p in armed if p.drone.offboard),
                           SETUP_TIMEOUT_S, 'the slots')
            except (TimeoutError, KeyboardInterrupt) as e:
                self.log.warning(f'Landing where they are ({e or "Ctrl-C"})')
            self.log.info('Landing')
            self.defenders.land([p.drone.id for p in armed])
            # Wall clock: from 20 m at PX4's landing speed, minutes when Gazebo runs slowly.
            # Only the ones told to land: a crashed defender (upside down) never disarms.
            wait_until(lambda: not any(p.drone.armed for p in armed),
                       max(LAND_TIMEOUT_S, SETUP_TIMEOUT_S), 'the defenders to land and disarm')
            self.log.info('Landed')
        # Respawned defenders back where the config expects them (restart_defender_at).
        for i in sorted(self._away_from_spawn):
            try:
                self.restart_at_spawn(i)
            except (RuntimeError, TimeoutError) as e:
                self.log.warning(f'{e} (the next scenario restarts it at its spawn point)')
        # The hostile drones back where the config (and mount-backend.sh) expects them.
        for h in self.hostile_ids:
            hx, hy, _ = self.swarm_config.drone(h).spawn_ned
            self.log.info(f'Starting drone {h} again at its spawn point')
            self.stop_hostile_px4(h)
            try:
                self.set_hostile_down(h, hy, hx)
            except (RuntimeError, TimeoutError) as e:
                self.log.warning(str(e))
            self.hostiles[h].reset((hx, hy, 0.0))
            self.hostile_px4[h].start_linked(self.names[h], self.log)


def ros_world(name: str, swarm_config, options):
    """(rclpy, node, world) for a scenario; the caller spins the node."""
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(name)
    try:
        return rclpy, node, GazeboSurveillance(node, swarm_config, options)
    except Exception:
        node.destroy_node()
        rclpy.try_shutdown()
        raise

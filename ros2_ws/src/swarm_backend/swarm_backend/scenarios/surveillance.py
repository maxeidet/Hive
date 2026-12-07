"""The world the surveillance scenarios fly in (`attack`, `baseline_eval`): the defenders
patrol the arc, the base station decides, each defender has a detector, a hostile drone
flies a straight track, and a referee scores hits from the true positions.

SurveillanceWorld is what the scenarios use; it has two backends with the same interface:

  GazeboSurveillance  (gazebo_surveillance.py) PX4 drones in Gazebo, the patrol and base
                      station ROS nodes, the real camera detectors (or the fake one), the
                      hostile drone restarted every run
  SimSurveillance     (sim_surveillance.py) the same patrol, attack and base-station logic
                      on SimDrones with the fake detector, on a simulated clock. No ROS,
                      no Gazebo: a run takes a fraction of a second

fly() is one run, the same on both: the hostile drone is placed at its start, the
defenders get back on patrol, the hostile flies its track and the run ends with a hit,
at the end of the track, at `timeout` or when `end` says so.

fly_wave() is a run with several hostile drones (Options.hostiles of attack.target_ids;
scenarios/scaled.yaml), each on its own track and setting off after its own delay. A hit
hostile is removed at once (the base station gets the `kill`) and the others fly on; one
that reaches the end of its track is removed too. The run ends when every hostile is hit
or done, at `timeout`, or when `end` says so. fly() is fly_wave() with one hostile.

A defender that crashes (upside down, or down on the ground: scenarios/crash.py) sits out
the rest of the run, which is scored as it happened. Between runs, before the next one, it
is respawned below its slot and flies back up to it (Gazebo only; the fast simulation has
no crashes). With restart_on_crash (baseline_eval --restart-on-crash) it is not: the world
sets restart_needed instead, and the scenario ends so that its launcher restarts Gazebo
with every drone fresh (common.RestartGazebo). Each run's crashes are in Flight.crashes, with their cause: 'intercept' when
the drone that hit crashed with the hit (the run is still a hit), else 'other'.
"""
import math
import threading
from dataclasses import dataclass, field, replace

from swarm_backend.config import SwarmConfig, Vector3
from swarm_backend.evaluation.arc_eval import TruthPoint
from swarm_backend.intercept.attack import State
from swarm_backend.evaluation.attack_scenario import ClosestApproach
from swarm_backend.swarm.base_station import Mode
from swarm_backend.intercept.detection import fake_config
from swarm_backend.intercept.interceptor import Status
from swarm_backend.evaluation.mock import HostileFlight
from swarm_backend.evaluation.paths import Path as Track
from swarm_backend.evaluation.paths import polyline_length
from swarm_backend.scenarios.crash import Crash, crash_cause

SLOT_TOLERANCE_M = 2.0
SETUP_TIMEOUT_S = 900.0  # climbs and repositioning, slow when Gazebo is
SETTLE_S = 3.0  # simulation seconds of hovering before each run
TRUTH_PERIOD_S = 0.02  # simulation seconds between recorded truth points
DETECTORS = ('real', 'fake', 'fake-realistic')
TRACKERS = ('confirmer', 'bytetrack')  # detect/live.py --tracker
GUIDANCE = ('pursuit', 'mpc')  # the defenders' attack (intercept/mpc_attack.py)


@dataclass(frozen=True)
class Options:
    detector: str = 'real'  # real (camera; the sim uses the realistic fake), fake, fake-realistic
    hit_radius: float = 1.5  # metres, from the true positions
    gimbal_gain: float | None = None  # attack config overrides; None keeps the config's
    max_speed: float | None = None
    seed: int | None = None  # fake detector noise
    detect_rate: float = 20.0  # images per second for each real detector
    record: bool = False  # keep every detector image (the baseline evaluation scores them)
    tracker: str = 'confirmer'  # real detector's tracker (detect/live.py --tracker)
    detect_args: tuple[str, ...] = ()  # more detect/live.py options, e.g. ('--detector', 'yolo')
    guidance: str = 'pursuit'  # the defenders' attack: pursuit (the baseline) or mpc
    hostiles: int = 1  # how many of attack.target_ids the world flies (the first N)
    truth_log: str | None = None  # folder: each real detector logs against the truth there

    def __post_init__(self):
        if self.hostiles < 1:
            raise ValueError('hostiles must be at least 1')
        if self.detector not in DETECTORS:
            raise ValueError(f'detector must be one of {DETECTORS}')
        if self.tracker not in TRACKERS:
            raise ValueError(f'tracker must be one of {TRACKERS}')
        if self.guidance not in GUIDANCE:
            raise ValueError(f'guidance must be one of {GUIDANCE}')

    @property
    def setup(self) -> str:
        """Detector, tracker and attack in a few words, for the logs and results, e.g.
        'real, bytetrack --detector yolo --lock, mpc'. The fake detectors have no tracker."""
        parts = [self.detector]
        if self.detector == 'real':
            parts.append(' '.join((self.tracker,) + self.detect_args))
        parts.append(self.guidance)
        return ', '.join(parts)


@dataclass(frozen=True)
class Leg:
    """One hostile drone's part in a run (fly_wave)."""
    hostile_id: int
    points: tuple  # world NED, an open polyline from its start to its goal
    speed: float  # m/s
    delay: float = 0.0  # seconds after the run starts that it sets off


@dataclass
class HostileRun:
    """What happened to one hostile drone in a run. Times are seconds since the run
    started (Flight.t0), except t_done (the world's clock)."""
    hostile_id: int
    judges: dict  # defender id -> ClosestApproach against this hostile
    track_time: float  # seconds its track takes
    delay: float = 0.0  # when it set off
    killer: int | None = None
    hit_t: float | None = None
    t_done: float | None = None  # clock when it was hit or reached its goal; None: neither
    hostile_at: Vector3 | None = None  # where it was when it was done (or the run ended)

    @property
    def reached_goal(self) -> bool:
        return self.killer is None and self.t_done is not None


@dataclass
class Flight:
    """What happened in one run. Times are seconds since the hostile drone set off,
    except t0 and t_end (the world's clock)."""
    t0: float
    t_end: float
    track_time: float  # seconds the whole track takes
    judges: dict  # defender id -> ClosestApproach
    killer: int | None = None
    engaged: tuple[float, int] | None = None  # (t, defender) when the first one was sent
    sightings: list = field(default_factory=list)  # (t, defender)
    hostile_at: Vector3 | None = None  # where the hostile drone was at the end
    return_s: float | None = None  # how long the killer took to get back on patrol
    truth: list = field(default_factory=list)  # [TruthPoint]
    records: dict = field(default_factory=dict)  # defender index -> [detector record]
    statuses: list = field(default_factory=list)  # (stamp, {defender index: Status})
    # Defenders that crashed in the run (or on the way back after it), respawned before the
    # next: [{'drone', 't' (s since set off), 'reason', 'cause' ('intercept' or 'other')}]
    crashes: list = field(default_factory=list)
    # Every hostile drone in the run (fly_wave), in the order of its legs; with one,
    # judges/killer/hostile_at above are its own.
    hostiles: dict = field(default_factory=dict)  # hostile id -> HostileRun
    engagements: list = field(default_factory=list)  # (t, defender) each time one was sent

    def hit_time(self, drone_id: int) -> float | None:
        h = self.judges[drone_id].hit_time
        return None if h is None else h - self.t0


class SurveillanceWorld:
    """The backend-independent part. A backend sets `patrols` (id -> anything with
    `.patrol`, a PatrolAction, and `.drone`), `station` (with `.station`, the BaseStation,
    and `.orders`), `hostiles` (hostile id -> Drone, for hostile_ids; `hostile` is the
    first) and `log`, and implements the methods below that raise NotImplementedError."""

    backend = ''

    def __init__(self, swarm_config: SwarmConfig, options: Options):
        self.options = options
        self.surv = s = swarm_config.surveillance
        self.attack_config = self.make_attack_config(swarm_config.attack, options)
        self.swarm_config = replace(swarm_config, attack=self.attack_config)
        available = swarm_config.hostile_ids
        if options.hostiles > len(available):
            raise RuntimeError(f'{options.hostiles} hostile drones asked for, but the config '
                               f'has {len(available)} (attack.target_ids {list(available)})')
        self.hostile_ids = tuple(available[:options.hostiles])  # the ones this world flies
        self.hostile_id = self.hostile_ids[0]
        self.ids = tuple(s.drone_ids)
        both = [h for h in self.hostile_ids if h in self.ids]
        if both:
            raise RuntimeError(f'Hostile drone(s) {both} are also defenders '
                               f'(surveillance.drone_ids {list(self.ids)})')
        self.index = {d: i for i, d in enumerate(self.ids)}  # slot order, left to right
        self.heading = math.radians(s.threat_heading_deg)
        self.patrols: dict = {}
        self.station = None
        self.hostile = None
        self.hostiles: dict = {}
        self.log = None
        self.flights: dict[int, HostileFlight] = {}  # hostile id -> its flight, while it flies
        # The referee: hostile id -> {defender id -> ClosestApproach}, for the hostiles still
        # flying in a run. `judges` is the first hostile's (what fly() scores).
        self.referees: dict[int, dict[int, ClosestApproach]] = {}
        self.judges: dict[int, ClosestApproach] | None = None
        self.truth_log: list[TruthPoint] | None = None
        self._last_truth = -math.inf
        self._previous_truth = None  # (stamp, bodies, hostiles, cameras) of the last poses
        self._hostile_truth: dict = {}  # hostile id -> its latest true position (or None)
        self._sightings: list[tuple[float, int]] = []
        self._reported_crashes: set[Crash] = set()  # in a Flight already
        self._lock = threading.Lock()
        self.birds = 0  # birds flying in with each run (baseline_eval --birds; Gazebo only)
        self.bird_seed: int | None = None

    @staticmethod
    def make_attack_config(attack, options: Options):
        return fake_config(attack, options.detector == 'fake-realistic',
                           gimbal_gain=options.gimbal_gain, max_speed=options.max_speed,
                           seed=options.seed)

    @property
    def detector(self) -> str:
        """What detects, for the results."""
        return self.options.detector

    # --- the backend ------------------------------------------------------------

    def clock(self) -> float | None:
        """Simulation time, seconds."""
        raise NotImplementedError

    def wait_until(self, condition, timeout: float, what: str) -> None:
        raise NotImplementedError

    def pause(self) -> None:
        """Let a moment pass (one step of the run's loop)."""
        raise NotImplementedError

    def setup(self) -> None:
        """The defenders in the air and on patrol."""
        raise NotImplementedError

    def place_hostiles(self, placements: list) -> None:
        """Each (hostile id, start, toward, speed): that hostile drone hovering at `start`,
        facing `toward`, ready to fly at `speed`."""
        raise NotImplementedError

    def remove_hostile(self, hostile_id: int | None = None) -> None:
        """Shot down, or out of the way: no defender can see it any more. None: every
        hostile drone of the world."""
        raise NotImplementedError

    def stop_flights(self) -> None:
        """Every hostile flight stopped (the drones hold where they are)."""
        flights, self.flights = self.flights, {}
        for f in flights.values():
            f.stop()

    def report_kill(self, drone_id: int) -> None:
        """Tell the base station that `drone_id` destroyed its target."""
        raise NotImplementedError

    def read_records(self) -> dict:
        """The detector records (Options.record) since the last call, by defender index."""
        return {}

    def after_run(self) -> None:
        """Called at the end of a run, before the records are read."""

    def stop_and_land(self) -> None:
        raise NotImplementedError

    def crashed(self) -> dict[int, Crash]:
        """Defenders that have crashed and are not respawned yet. None in a backend
        without crashes (the fast simulation)."""
        return {}

    def respawn_defenders(self, drone_ids: list[int]) -> None:
        """Start crashed defenders again, back in the air on their slots and patrolling."""

    def stop_for_restart(self) -> None:
        """The end before the launcher restarts Gazebo: stop what runs, without landing
        (the drones go with Gazebo). Backends without that restart just land."""
        self.stop_and_land()

    def start_extras(self, start: Vector3, goal: Vector3, speed: float) -> None:
        """Once the hostile drones are placed, before the patrol wait and the release: what
        else flies in with the first one, from `start` toward `goal` (the Gazebo backend's
        birds). Nothing here."""

    def stop_extras(self) -> None:
        """The run is over (or failed): stop and remove what start_extras started."""

    # --- shared -------------------------------------------------------------------

    def wait_sim(self, seconds: float) -> None:
        start = self.clock()
        self.wait_until(lambda: self.clock() - start >= seconds, SETUP_TIMEOUT_S,
                        f'{seconds} s of simulation time')

    def hold_fire(self, on: bool) -> None:
        """Every defender sweeps but does not report or attack what it sees (PatrolAction.hold)."""
        for p in self.patrols.values():
            p.patrol.hold = on

    def alive(self) -> list[int]:
        """Defenders the base station still counts."""
        return [i for i in self.ids if self.station.station.drones[i].mode is not Mode.LOST]

    def on_patrol(self, drone_id: int) -> bool:
        """Back on its slot, sweeping the sector the base station gave it."""
        patrol = self.patrols[drone_id]
        order = self.station.orders.get(drone_id)
        return (self.station.station.drones[drone_id].mode is Mode.PATROL
                and patrol.patrol.mode is Mode.PATROL
                and order is not None and order.mode is Mode.PATROL and order.sector is not None
                and patrol.drone.reached(SLOT_TOLERANCE_M))

    def wait_patrol(self) -> None:
        """Every defender back on patrol, except the crashed ones (they never get there)."""
        self.wait_until(lambda: all(self.on_patrol(i) for i in self.alive()
                                    if i not in self.crashed()),
                        SETUP_TIMEOUT_S, 'every defender to be back on patrol')

    def note_crashes(self, flight: Flight) -> None:
        """Between runs: record the run's crashes in `flight`, then respawn those drones
        and wait until every defender is on patrol again."""
        crashes = self.crashed()
        if not crashes:
            return
        restart = getattr(self, 'restart_on_crash', False)
        hits = [(r.killer, r.judges[r.killer].hit_time) for r in flight.hostiles.values()
                if r.killer is not None]
        if not hits and flight.killer is not None:
            hits = [(flight.killer, flight.judges[flight.killer].hit_time)]
        for d, crash in sorted(crashes.items()):
            if crash in self._reported_crashes:  # a respawn that failed before: tried again
                continue
            self._reported_crashes.add(crash)
            cause = ('intercept' if any(crash_cause(crash, k, t) == 'intercept' for k, t in hits)
                     else 'other')
            flight.crashes.append({'drone': d, 't': round(crash.time - flight.t0, 2),
                                   'reason': crash.reason, 'cause': cause})
            self.log.warning(f'Drone {d} crashed at t={crash.time - flight.t0:.1f} s '
                             f'({crash.reason}, cause: {cause}): '
                             + ('Gazebo is restarted before the next run' if restart
                                else 'respawning it'))
        if restart:
            self.restart_needed = True
            return
        self.respawn_defenders(sorted(crashes))
        self.wait_patrol()

    def status(self, drone_id: int) -> Status:
        """What the defender's attack is doing, as the evaluation harness counts it."""
        patrol = self.patrols[drone_id].patrol
        if patrol.mode is Mode.ENGAGE and patrol.attack is not None:
            state = patrol.attack.state
            if state in (State.ATTACK, State.COAST):
                return Status.TRACKING
            return Status.LOST if state is State.LOST else Status.IDLE
        return Status.LOST if patrol.mode is Mode.RETURN else Status.IDLE

    def note_sighting(self, now: float, drone_id: int) -> None:
        with self._lock:
            self._sightings.append((now, drone_id))

    def observe_truth(self, stamp: float, bodies: dict, hostiles: dict,
                      cameras=None) -> None:
        """The true positions at `stamp`: `bodies` by defender id, `hostiles` by hostile id
        (None for one that is gone) and `cameras()`, which gives the camera poses by
        defender id (only called when they are recorded)."""
        self._hostile_truth = hostiles
        new_hit = False
        for h, judges in list(self.referees.items()):
            hostile = hostiles.get(h)
            if hostile is None:
                continue
            for i, judge in judges.items():
                if bodies.get(i) is not None:
                    was_hit = judge.hit
                    judge.update(bodies[i], hostile, stamp)
                    new_hit = new_hit or (judge.hit and not was_hit)
        previous, self._previous_truth = self._previous_truth, (stamp, bodies, hostiles, cameras)
        log = self.truth_log
        if log is None or cameras is None:
            return
        if new_hit:
            # The referee decided on the segment from the previous poses to these: record
            # both, so the scoring (arc_eval.intercept_samples) sees the same contact.
            if previous is not None and previous[3] is not None \
                    and previous[0] > self._last_truth \
                    and any(p is not None for p in previous[2].values()):
                self._log_truth(log, *previous)
        elif stamp - self._last_truth < TRUTH_PERIOD_S:
            return
        self._log_truth(log, stamp, bodies, hostiles, cameras)

    def _log_truth(self, log: list, stamp: float, bodies: dict, hostiles: dict,
                   cameras) -> None:
        self._last_truth = stamp
        poses = cameras()
        log.append(TruthPoint(
            stamp, {self.index[i]: p for i, p in bodies.items() if p is not None},
            {self.index[i]: p for i, p in poses.items() if p is not None},
            hostiles.get(self.hostile_id),
            {h: p for h, p in hostiles.items() if p is not None}))

    def fly(self, start: Vector3, goal: Vector3, speed: float, timeout: float = math.inf,
            end=None, path: list[Vector3] | None = None) -> Flight:
        """One run: the (first) hostile drone flies from `start` to `goal` (world NED) at
        `speed`, straight, or along `path` (an open polyline from start to goal,
        paths.inbound). `end(t, hostile position)` ends it early."""
        points = [tuple(start), tuple(goal)] if path is None else [tuple(p) for p in path]
        return self.fly_wave([Leg(self.hostile_id, tuple(points), speed)], timeout, end)

    def fly_wave(self, legs: list[Leg], timeout: float = math.inf, end=None) -> Flight:
        """One run with every leg's hostile drone (hostile_ids, any order): each waits at
        its start until its delay is over, then flies its track. `end(t, first leg's
        hostile position)` ends it early."""
        if not legs:
            raise ValueError('A run needs at least one hostile drone')
        unknown = [leg.hostile_id for leg in legs if leg.hostile_id not in self.hostile_ids]
        if unknown or len({leg.hostile_id for leg in legs}) != len(legs):
            raise ValueError(f'Legs for hostile drones {[leg.hostile_id for leg in legs]}: '
                             f'each must be one of {list(self.hostile_ids)}, once')
        first = legs[0].hostile_id
        self.read_records()  # skip what came before this run
        # Until the run starts the hostile drones climb to their start points and hover
        # there, which a detector that sees far (YOLO) can see. An attack on one then would
        # keep that defender off patrol, and wait_patrol, with the hostiles, waiting.
        self.hold_fire(True)
        self.place_hostiles([(leg.hostile_id, leg.points[0], leg.points[1], leg.speed)
                             for leg in legs])  # facing along its first leg
        # The birds now, not at the release: spawning them takes ~12 sim s, so started at the
        # release they appeared just before the hit (examiner shoot, 24 Nov).
        self.start_extras(legs[0].points[0], legs[0].points[-1], legs[0].speed)
        try:
            self.wait_patrol()
            self.wait_sim(SETTLE_S)
        except BaseException:
            self.stop_extras()
            raise

        alive = self.alive()
        runs = {leg.hostile_id: HostileRun(
            leg.hostile_id, {d: ClosestApproach(self.options.hit_radius) for d in alive},
            track_time=polyline_length(leg.points) / leg.speed, delay=leg.delay)
            for leg in legs}
        with self._lock:
            self._sightings = []
        modes = {d: self.patrols[d].patrol.mode for d in alive}
        statuses = []
        self.truth_log, self._last_truth = [], -math.inf
        flight = Flight(t0=0.0, t_end=0.0,
                        track_time=max(r.delay + r.track_time for r in runs.values()),
                        judges=runs[first].judges, statuses=statuses, hostiles=runs)
        self._hostile_truth = {}
        self.judges = runs[first].judges
        self.referees = {h: r.judges for h, r in runs.items()}
        flying = [leg.hostile_id for leg in legs]  # not hit and not at the goal yet
        waiting = list(legs)  # not set off yet
        self.hold_fire(False)  # the wave starts: from here every hostile may be attacked
        t0 = flight.t0 = self.clock()
        try:
            while True:
                now = self.clock()
                t = now - t0
                for leg in [leg for leg in waiting if t >= leg.delay]:
                    waiting.remove(leg)
                    track = Track(list(leg.points), leg.speed)  # closed; it ends at the goal
                    f = HostileFlight(self.hostiles[leg.hostile_id], track, self.clock)
                    self.flights = {**self.flights, leg.hostile_id: f}
                    f.start()
                statuses.append((now, {self.index[d]: self.status(d) for d in alive}))
                for d in alive:
                    mode = self.patrols[d].patrol.mode
                    if mode is not modes[d]:
                        modes[d] = mode
                        closest = min(j.closest for j in
                                      (r.judges[d] for r in runs.values()))
                        self.log.info(f'  t={t:6.1f} s drone {d} {mode.value.upper()}, '
                                      f'closest so far {closest:.1f} m')
                        if mode is Mode.ENGAGE:
                            flight.engagements.append((t, d))
                            if flight.engaged is None:
                                flight.engaged = (t, d)
                for h in list(flying):
                    r = runs[h]
                    hits = [(j.hit_time, d) for d, j in r.judges.items() if j.hit]
                    if hits:
                        hit_time, r.killer = min(hits)
                        r.hit_t = hit_time - t0
                    elif t < r.delay + r.track_time:
                        continue
                    r.t_done = self.clock()
                    flying.remove(h)
                    self._finish_hostile(r)
                    if len(legs) > 1:  # out of the way at once: the others fly on
                        self.remove_hostile(h)
                        if r.killer is not None:
                            self.report_kill(r.killer)
                if not flying or t >= timeout or (
                        end is not None and end(t, self._hostile_truth.get(first))):
                    break
                self.pause()
        finally:
            done = [r.t_done for r in runs.values() if r.t_done is not None]
            flight.t_end = max(done) if not flying and done else self.clock()
            for h in flying:  # the run ended before this one was done
                self._finish_hostile(runs[h])
            self.referees, self.judges = {}, None
            self.stop_flights()
            for h in ([first] if len(legs) == 1 else flying):
                self.remove_hostile(h)
            # After the hostiles are out: stopping the birds takes seconds (each is removed
            # from Gazebo), and a hit hostile left that long tumbles on in the films.
            self.stop_extras()
            flight.truth, self.truth_log = self.truth_log, None
        flight.killer = runs[first].killer
        flight.hostile_at = runs[first].hostile_at
        if len(legs) == 1 and flight.killer is not None:
            self.report_kill(flight.killer)
        killers = [r.killer for r in runs.values() if r.killer is not None]
        killed_at = self.clock()
        with self._lock:
            flight.sightings = [(t - t0, i) for t, i in self._sightings]
        try:
            self.wait_patrol()
            if flight.killer is not None and flight.killer not in self.crashed():
                flight.return_s = self.clock() - killed_at
                self.log.info(f'Drone {flight.killer} back on patrol after '
                              f'{flight.return_s:.1f} s')
            for k in killers:
                if k != flight.killer and k not in self.crashed():
                    self.log.info(f'Drone {k} back on patrol')
        except TimeoutError as e:
            self.log.warning(str(e))
        self.after_run()
        flight.records = self.read_records()
        try:  # between runs: after the records, so the respawn is in none of them
            self.note_crashes(flight)
        except (RuntimeError, TimeoutError) as e:
            # Carry on with the drones that fly; the next run tries the respawn again.
            self.log.warning(f'Respawn failed: {e}')
        return flight

    def _finish_hostile(self, r: HostileRun) -> None:
        """One hostile drone is done (hit, at its goal, or the run ended): its referee and
        its flight stop, and where it was is kept."""
        h = r.hostile_id
        r.hostile_at = self._hostile_truth.get(h)
        self.referees = {k: v for k, v in self.referees.items() if k != h}
        f = self.flights.get(h)
        if f is not None:
            self.flights = {k: v for k, v in self.flights.items() if k != h}
            f.stop()
        if r.killer is not None:
            self.log.info(f'  hostile {h} hit by drone {r.killer} at t={r.hit_t:.1f} s')
        elif r.t_done is not None:
            self.log.info(f'  hostile {h} reached the end of its track')

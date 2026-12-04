"""Flies one drone to DAEP's goals: the part of daep_bridge.py that needs no ROS.

DAEP works in the Gazebo world frame, ENU (x east, y north, z up, yaw counter-clockwise
from east). The drone (swarm_backend's Drone) works in NED (x north, y east, z down, yaw
clockwise from north). Both have their origin at the Gazebo world origin.

Tests: python3 -m pytest tests/test_goal_follower.py
"""
import math

Point = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]

NEW, ACTIVE, DONE, IGNORED = 'new', 'active', 'done', 'ignored'


def enu_to_ned(p: Point) -> Point:
    east, north, up = p
    return (north, east, -up)


def ned_to_enu(p: Point) -> Point:
    north, east, down = p
    return (east, north, -down)


def route_home(position: Point, start: Point, cruise_z: float) -> list[Point]:
    """Waypoints (NED) back to `start` from `position`: straight up to `cruise_z` first,
    then across at that height to above `start`, where the drone lands. Never down: if the
    drone is already higher than `cruise_z` it stays at its own height. The flight to the
    area went across at `cruise_z`, so the way back at that height is clear too."""
    z = min(position[2], cruise_z)  # NED: smaller is higher
    route = []
    if z < position[2]:
        route.append((position[0], position[1], z))
    route.append((start[0], start[1], z))
    return route


def wrap(angle: float) -> float:
    """Angle in (-pi, pi]."""
    return -((-angle + math.pi) % (2.0 * math.pi) - math.pi)


def swap_yaw(yaw: float) -> float:
    """ENU yaw (from east, counter-clockwise) <-> NED yaw (from north, clockwise)."""
    return wrap(math.pi / 2.0 - yaw)


def roll_pitch_yaw(q: Quaternion) -> tuple[float, float, float]:
    """ZYX Euler angles (radians) of a quaternion w, x, y, z."""
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def enu_quaternion(q_ned: Quaternion) -> Quaternion:
    """PX4's attitude (w, x, y, z; body forward-right-down in NED) as a ROS quaternion
    (x, y, z, w; body forward-left-up in ENU)."""
    roll, pitch, yaw = roll_pitch_yaw(q_ned)
    roll, pitch, yaw = roll, -pitch, swap_yaw(yaw)
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def carrot(start: Point, goal: Point, position: Point, lead: float) -> Point:
    """The point on the line start -> goal that is `lead` metres ahead of where `position`
    is along it, at most the goal. Flying to this point instead of the goal keeps the drone
    on the line DAEP checked for collisions, and slow: PX4 flies faster the further away
    its setpoint is."""
    length = math.dist(start, goal)
    if length <= lead:
        return goal
    along = sum((p - s) * (g - s) for p, s, g in zip(position, start, goal)) / length
    t = min(max(along, 0.0) + lead, length) / length
    return tuple(s + (g - s) * t for s, g in zip(start, goal))


class FlightMonitor:
    """Tells from the drone's state, once per step, when it has crashed or is stuck."""

    MAX_TILT = math.radians(70.0)
    MAX_SINK = 4.0  # metres below both ends of the leg it flies
    CLOSER = 0.5  # metres nearer its goal that count as progress

    def __init__(self, stuck_steps: int):
        self.stuck_steps = stuck_steps
        self._goal: Point | None = None
        self._best = math.inf
        self._waited = 0

    def check(self, armed: bool, position: Point, attitude: Quaternion, start: Point | None,
              goal: Point | None) -> str | None:
        """'crashed', 'stuck' or None. All NED; `goal` is None between goals."""
        if not armed:
            return 'crashed'
        _, x, y, _ = attitude
        if math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))) > self.MAX_TILT:
            return 'crashed'
        if goal is None:
            self._goal = None
            return None
        if start is not None and position[2] > max(start[2], goal[2]) + self.MAX_SINK:
            return 'crashed'
        left = math.dist(position, goal)
        if goal != self._goal or left < self._best - self.CLOSER:
            self._goal, self._best, self._waited = goal, left, 0
            return None
        self._waited += 1
        return 'stuck' if self._waited > self.stuck_steps else None


class GoalFollower:
    """Flies `drone` to one DAEP goal at a time.

    on_goal() takes every Goal message (DAEP repeats the same one at 10 Hz until it is
    reached); step() is called at a fixed rate, commands the drone and returns True once,
    when the goal is reached: the position within `position_tolerance` metres and the yaw
    within `yaw_tolerance` radians.

    A goal with initial_motion is one turn on the spot, in steps of `turn_step` radians.
    Each step waits for the drone to get there, so the turn takes as long as it needs when
    the simulation runs slower than real time.
    """

    def __init__(self, drone, position_tolerance: float = 0.3,
                 yaw_tolerance: float = math.radians(10.0), lead: float = 1.0,
                 turn_step: float = math.radians(30.0), hold_yaw: bool = False,
                 settle_steps: int = 0):
        self.drone = drone
        self.position_tolerance = position_tolerance
        self.yaw_tolerance = yaw_tolerance
        self.lead = lead
        self.turn_step = turn_step
        self.settle_steps = settle_steps  # steps to wait at each goal, for a steady scan
        self._settled = 0
        self.hold_yaw = hold_yaw  # the sensor sees all around: never turn
        self.uuid: str | None = None  # the goal being flown
        self.done_uuid: str | None = None  # the last goal reached
        self._start: Point | None = None  # NED
        self._goal: Point | None = None  # NED
        self._yaw = 0.0  # NED, the yaw setpoint
        self._yaw_steps_left = 0
        self._held_yaw: float | None = None  # with hold_yaw: the yaw at the first goal

    def on_goal(self, uuid: str, enu: Point, enu_yaw: float, initial_motion: bool = False) -> str:
        """NEW when this starts a goal, ACTIVE when it is the one being flown, DONE when it
        was already reached, IGNORED when the drone has no position yet."""
        if uuid == self.done_uuid:
            return DONE
        if uuid == self.uuid:
            return ACTIVE
        d = self.drone
        if d.position is None or d.attitude is None:
            return IGNORED
        self.uuid = uuid
        self._settled = 0
        self._start = d.position
        if self.hold_yaw:
            self._goal = d.position if initial_motion else enu_to_ned(enu)
            self._yaw_steps_left = 1
            if self._held_yaw is None:
                self._held_yaw = roll_pitch_yaw(d.attitude)[2]
            self._yaw = self._held_yaw
        elif initial_motion:
            # DAEP's own position for this goal is meant for a TurtleBot leaving its dock.
            self._goal = d.position
            self._yaw_steps_left = round(2.0 * math.pi / self.turn_step)
            self._yaw = wrap(roll_pitch_yaw(d.attitude)[2] + self.turn_step)
        else:
            self._goal = enu_to_ned(enu)
            self._yaw_steps_left = 1
            self._yaw = swap_yaw(enu_yaw)
        return NEW

    @property
    def leg(self) -> tuple[Point | None, Point | None]:
        """Start and goal (NED) of the goal being flown, (None, None) between goals."""
        return (None, None) if self.uuid is None else (self._start, self._goal)

    def step(self) -> bool:
        if self.uuid is None:
            return False
        d = self.drone
        if (math.dist(d.position, self._goal) < self.position_tolerance
                and abs(wrap(roll_pitch_yaw(d.attitude)[2] - self._yaw)) < self.yaw_tolerance):
            if self._yaw_steps_left == 1 and self._settled < self.settle_steps:
                self._settled += 1
                d.set_position(*self._goal, yaw=self._yaw)
                return False
            self._yaw_steps_left -= 1
            if self._yaw_steps_left == 0:
                self.done_uuid, self.uuid = self.uuid, None
                return True
            self._yaw = wrap(self._yaw + self.turn_step)
        d.set_position(*carrot(self._start, self._goal, d.position, self.lead), yaw=self._yaw)
        return False


class GimbalSweep:
    """Looks around with the gimbal at every `every`-th stop (0: never), for the map's colours:
    6 directions tilted down, then straight down. step() is called at `rate_hz`."""

    TILT, DOWN = -40, -90  # pitch, degrees
    YAWS = (0, 60, 120, 180, -120, -60)
    TOLERANCE = 3.0  # degrees
    ARRIVE_S = 2.0  # longest wait for the gimbal at each look
    LOOK_S = 0.4  # at each look, for a scan and a photo

    def __init__(self, rate_hz: float, every: int = 3):
        self.every = every
        self.looks = [(self.TILT, yaw) for yaw in self.YAWS] + [(self.DOWN, 0)]
        self._arrive_steps = round(self.ARRIVE_S * rate_hz)
        self._look_steps = round(self.LOOK_S * rate_hz)
        self._look = len(self.looks)  # nothing to do
        self._waited = self._held = 0

    @property
    def active(self) -> bool:
        return self._look < len(self.looks)

    def start(self, stop_number: int) -> bool:
        """Begin a sweep if this stop (counted from 0) is one for it."""
        if self.every <= 0 or stop_number % self.every:
            return False
        self._look = self._waited = self._held = 0
        return True

    def step(self, gimbal: tuple[float, float] | None) -> tuple[float, float] | None:
        """The (pitch, yaw) to aim at now, None when done. `gimbal`: where it points."""
        if not self.active:
            return None
        if self._held or self._waited >= self._arrive_steps or self._there(gimbal):
            self._held += 1
            if self._held > self._look_steps:
                self._look += 1
                self._waited = self._held = 0
                if not self.active:
                    return None
        self._waited += 1
        return self.looks[self._look]

    def _there(self, gimbal) -> bool:
        if gimbal is None or not self._waited:  # not aimed there yet
            return False
        pitch, yaw = self.looks[self._look]
        if abs(gimbal[0] - pitch) > self.TOLERANCE:
            return False
        off = (gimbal[1] - yaw + 180.0) % 360.0 - 180.0
        return pitch == self.DOWN or abs(off) <= self.TOLERANCE  # yaw means nothing straight down

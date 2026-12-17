"""Mapping guard: a lidar drone maps an area, defenders guard its outline, a hostile flies straight in.

With the operator UI (the default in Gazebo):
  1. You draw the area in the UI's Map area tab and press Send: explorenode sends drone 0
     (the lidar drone) to map it.
  2. You press Defend (next to Send; it shows while this scenario waits): the defenders
     (surveillance.drone_ids) take off and hold slots spread evenly on the area's outline,
     each sweeping its slice outward (a polygon: the circle through its farthest corner,
     scenarios/guard_command.py).
  3. Once they are all on their slots the hostile drone (attack.target_id) starts `--start`
     metres from the centre (at least 100 m beyond the outline), `--bearing` degrees off the
     threat heading, and flies a straight line at the centre at `--speed`. The base station
     sends a defender after it once a detector confirms it. The run ends with a hit or when
     it reaches the centre (scored as `attack` does).
  4. The defenders keep guarding until the mapping is over (done, failed or stopped), then
     land. --no-wait lands them right after the last run.

--area config instead maps and guards the circle of the config's surveillance section
(centre base_position, radius arc_radius) with no clicks: the scenario sends the area to
explorenode itself. --sim (the fast simulation) always uses it, without the mapping.

Config: scenarios/mapping_guard.yaml (4 defenders, hostile 5, drone 0 the lidar drone).
scenarios/mapping_guard.sh spawns the drones, starts explorenode and runs this; the UI is
`./mount-backend.sh ui` with the same SWARM_CONFIG. Start the sim first:

    docker/start-stellar.sh -m gz_x500_lidar_360                 (from the repo root)

Each run adds a row to --csv (default data/mapping_guard_runs.csv, the columns of `attack`).
"""
import dataclasses
import sys
import threading
import time
from pathlib import Path

from swarm_backend.config import load_config
from swarm_backend.explore.area import (
    COMMAND_TOPIC, FINISHED, STATUS_TOPIC, UI_ALT, UI_Z_MAX, UI_Z_MIN, area_command)
from swarm_backend.scenarios import attack, common, guard_command

CONFIG = 'scenarios/mapping_guard.yaml'
DEFAULT_CSV = common.REPO / 'data' / 'mapping_guard_runs.csv'
DEFAULT_SIM_CSV = common.REPO / 'data' / 'mapping_guard_runs_sim.csv'
EXPLORENODE_WAIT_S = 15.0  # for explorenode to subscribe to /explore/command
START_WAIT_S = 60.0  # for the exploration to leave idle after the command
DEFAULT_MAP_TIMEOUT_S = 3600.0  # keep guarding at most this long for the mapping to end
HOSTILE_BEYOND_M = 100.0  # the hostile starts at least this far outside the outline


class Mapping:
    """Follows /explore/status, and with start() sends drone 0 to map a circle through explorenode."""

    def __init__(self, node, log):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        self.String, self.log = String, log
        self.lock = threading.Lock()
        self.status: dict | None = None
        self.pub = node.create_publisher(String, COMMAND_TOPIC, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(String, STATUS_TOPIC, self._on_status, latched)

    def _on_status(self, msg) -> None:
        import json
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            old, self.status = self.status, status
        if old is None or old.get('state') != status.get('state'):
            cov = status.get('coverage_pct')
            self.log.info(f'Mapping: {status.get("state")}'
                          + (f', {cov:.0f} % covered' if cov is not None else '')
                          + (f' ({status["detail"]})' if status.get('detail') else ''))

    def state(self) -> str | None:
        with self.lock:
            return None if self.status is None else self.status.get('state')

    def start(self, centre, radius: float, alt: float, z_min: float, z_max: float,
              stop_pct: float | None) -> None:
        deadline = time.monotonic() + EXPLORENODE_WAIT_S
        while self.pub.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError('No explorenode takes /explore/command. Start it with '
                                   '`./mount-backend.sh explorenode`, or pass --no-mapping')
            time.sleep(0.2)
        if self.state() not in (None, *FINISHED):
            self.log.warning(f'A mapping is already {self.state()}; sending the new area anyway')
        text = area_command(circle=(centre[0], centre[1], radius), alt=alt, z_min=z_min,
                            z_max=z_max, stop_pct=stop_pct)
        self.log.info(f'Mapping the circle of {radius:g} m round north {centre[0]:g}, east '
                      f'{centre[1]:g} with drone 0 ({z_min:g}-{z_max:g} m)')
        self.pub.publish(self.String(data=text))
        deadline = time.monotonic() + START_WAIT_S
        while self.state() in (None, *FINISHED):
            if time.monotonic() > deadline:
                raise RuntimeError('explorenode did not start the mapping; see its log')
            time.sleep(0.2)

    def finished(self) -> bool:
        return self.state() in FINISHED


def wait_for_defend(log=print) -> tuple[tuple[float, float], float]:
    """Wait for the operator UI's Defend button (guard_command.TOPIC), in a ROS context of
    its own; the guard circle ((north, east), radius) it sends."""
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    from swarm_backend.runner import spinning
    got = []
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('mapping_guard_wait')

    def on_command(msg):
        try:
            got.append(guard_command.parse(msg.data))
        except ValueError as e:
            node.get_logger().warning(f'Ignoring a bad defend command: {e}')

    node.create_subscription(String, guard_command.TOPIC, on_command, 10)
    try:
        with spinning(node):
            log('Waiting for the operator: draw the area in the UI\'s Map area tab, press Send '
                '(drone 0 maps it), then Defend (the defenders take off). Ctrl-C to stop.')
            while not got:
                time.sleep(0.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return got[0]


def parser():
    p = attack.parser()
    p.prog = 'mapping_guard'
    p.description = __doc__.splitlines()[0]
    for action in p._actions:  # the attack scenario's help names its own config and CSV
        if action.dest == 'config':
            action.help = f'swarm.yaml with a surveillance: section (default: {CONFIG})'
        elif action.dest == 'csv':
            action.help = (f'append one row per run here (default {DEFAULT_CSV}, with --sim '
                           f'{DEFAULT_SIM_CSV}; "" for none)')
        elif action.dest == 'start':
            action.help = ('metres from the centre where the hostile drone starts; with the '
                           f'UI\'s area at least {HOSTILE_BEYOND_M:g} m outside its outline')
    g = p.add_argument_group('mapping (drone 0, through explorenode)')
    g.add_argument('--area', choices=('ui', 'config'), default='ui',
                   help='ui: wait for the area from the operator UI (Send, then Defend); '
                        'config: map and guard the config\'s surveillance circle without the UI '
                        '(always so with --sim). Default %(default)s')
    g.add_argument('--no-mapping', action='store_true',
                   help='with --area config: do not send drone 0 to map')
    g.add_argument('--no-wait', action='store_true',
                   help='land the defenders after the last run instead of guarding until the '
                        'mapping is over')
    g.add_argument('--map-timeout', type=float, default=DEFAULT_MAP_TIMEOUT_S,
                   help='seconds to keep guarding at most, waiting for the mapping to end')
    g.add_argument('--map-alt', type=float, default=UI_ALT,
                   help='m, --area config: drone 0 flies to the area at this height')
    g.add_argument('--map-z-min', type=float, default=UI_Z_MIN,
                   help='m, --area config: bottom of the box')
    g.add_argument('--map-z-max', type=float, default=UI_Z_MAX,
                   help='m, --area config: top of the box; below attack.min_altitude')
    g.add_argument('--stop-coverage', type=float, default=None,
                   help='percent, --area config: the mapping ends at this coverage of the box '
                        '(default: explorenode\'s)')
    return p


def guard_config(config, centre, radius: float):
    """The config with the defenders on the circle of `radius` round `centre`."""
    surv = dataclasses.replace(config.surveillance, base_position=tuple(centre),
                               arc_radius=float(radius), close_radius_m=float(radius))
    return dataclasses.replace(config, surveillance=surv)


def main(argv: list[str] | None = None) -> int:
    p = parser()
    args = p.parse_args(argv)
    if args.realistic and not args.fake_detector:
        p.error('--realistic only applies to --fake-detector')
    common.resolve_setup(args)
    config = load_config(common.config_path(args.config, CONFIG))
    from_ui = args.area == 'ui' and not args.sim
    if args.map_z_max >= config.attack.min_altitude:
        p.error(f'--map-z-max must stay below attack.min_altitude ({config.attack.min_altitude:g} '
                'm), or a defender may attack down into drone 0')
    if args.csv is None:
        tag = common.setup_tag(args, real_detector=not (args.fake_detector or args.sim))
        args.csv = str(common.with_tag(DEFAULT_SIM_CSV if args.sim else DEFAULT_CSV, tag))
    if from_ui:
        try:
            centre, radius = wait_for_defend()
        except KeyboardInterrupt:
            print('Ctrl-C: nothing flown')
            return 130
        config = guard_config(config, centre, radius)
        start = max(args.start, radius + HOSTILE_BEYOND_M)
        print(f'Defend: {len(config.surveillance.drone_ids)} defenders to a circle of '
              f'{radius:.0f} m round north {centre[0]:.0f}, east {centre[1]:.0f}; the hostile '
              f'starts {start:.0f} m from the centre', flush=True)
        args.start = start
    elif args.start <= config.surveillance.arc_radius:
        p.error(f'--start must be outside the circle ({config.surveillance.arc_radius:g} m)')
    surv = config.surveillance
    mapping: list[Mapping] = []
    rows = []

    def before(world):
        if args.sim:
            world.log.info('Fast simulation: no mapping, only the guard and the hostile')
            return
        m = Mapping(world.node, world.log)
        mapping.append(m)  # follows /explore/status in both modes
        if not from_ui and not args.no_mapping:
            m.start(surv.base_position, surv.arc_radius, args.map_alt, args.map_z_min,
                    args.map_z_max, args.stop_coverage)

    def runs(world):
        for i in range(args.runs):
            row = attack.run(world, args, i)
            if row is None:
                break
            rows.append(row)
            if args.csv:
                attack.write_row(Path(args.csv), row, world.log)
        if mapping and not args.no_wait and not mapping[0].finished():
            world.log.info('Guarding the mapping until it is over (Ctrl-C lands the defenders)')
            world.wait_until(mapping[0].finished, args.map_timeout, 'the end of the mapping')

    code, world = common.run_surveillance('mapping_guard', config, attack.options(args), args,
                                          runs, before)
    if world is not None:
        print(attack.summary(rows, args, world), flush=True)
    return code


if __name__ == '__main__':
    sys.exit(main())

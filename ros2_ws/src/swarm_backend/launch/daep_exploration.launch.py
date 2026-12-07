"""3D mapping: one PX4 drone explores an area with the DAEP planner and maps it.

Starts the 3D map (swarm_backend/mapping.py: octomap_server on the drone's depth camera or
lidar), every DAEP node, the bridge (explore/daep_bridge.py), which takes off, flies DAEP's
goals and lands when the exploration is completed, and explore/save_map.py, which then saves
the map as data/map.bt. `mount-backend.sh explore` runs it.

DAEP is LiU's private code, in ros2_ws/src/daep and daep_msgs. Build it first
(./mount-backend.sh build-daep). PX4 SITL, Gazebo and
the DDS agent must be running with a depth or lidar drone, e.g.
`mount-backend.sh restart -m gz_x500_depth`.

    ros2 launch swarm_backend daep_exploration.launch.py
    ros2 launch swarm_backend daep_exploration.launch.py center:=13.5,-14 radius:=7 alt:=4 z_max:=5

Without `center` the box to explore is the one in px4_exploration.yaml and DAEP
starts where the drone took off. With `center` (x,y in the Gazebo world frame, ENU) the
box is centre +- radius, from z_min to z_max metres up, and the drone first flies to the
centre at `alt` metres; keep that above the obstacles on the way. The drone's size and
camera, and when the exploration stops, are in px4_exploration.yaml in the DAEP fork.

Run it from ros2_ws: rpl_exploration writes its logs (coverage.csv, ...) and save_map the
map to ./data. With extend:=false (the default) the map starts empty and overwrites the last
run's. With extend:=true (what explorenode uses) the map starts from data/map.bt and the colours
from data/map_colors.npz, and both are saved back with the new area added: DAEP then sees what
earlier runs mapped and only explores what is still unknown.
"""
import math

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from swarm_backend.mapping import DEFAULT_RESOLUTION


def box_around(center: str, radius: str, z_min: float, z_max: float) -> dict:
    """DAEP's boundary parameters for a box around `center` ("x,y"): `radius` is half the
    side ("r", a square) or half the sides along x and y ("rx,ry")."""
    x, y = (float(v) for v in center.split(','))
    rx, ry = (float(v) for v in (radius.split(',') * 2)[:2])
    if min(rx, ry) <= 0 or z_max <= z_min:
        raise ValueError(f'Bad box: radius {radius}, z {z_min}..{z_max}')
    return {'boundary/min': [x - rx, y - ry, z_min],
            'boundary/max': [x + rx, y + ry, z_max]}


# A sensor that sees all around has a huge view, and DAEP's gain limits are shares of it: the
# yaml's shares would then be thousands of m3, and DAEP would stop with most of an area unseen.
# So the limits in m3 are about those of the depth camera (5 % and 20 % of its 2400 m3).
ALL_AROUND_HFOV, ALL_AROUND_VFOV = 360.0, 90.0  # DAEP's vertical view is symmetric around level
STOP_GAIN_M3, FRONTIER_GAIN_M3 = 60.0, 150.0
# Relative to the working directory (ros2_ws), like rpl_exploration's logs.
MAP_FILE, COLORS_FILE = 'data/map.bt', 'data/map_colors.npz'


def all_around_overrides(view_range: float) -> dict:
    view_m3 = (view_range ** 3 / 3 * math.radians(ALL_AROUND_HFOV)
               * 2 * math.sin(math.radians(ALL_AROUND_VFOV / 2)))
    return {'camera/horizontal_fov': ALL_AROUND_HFOV, 'camera/vertical_fov': ALL_AROUND_VFOV,
            'zero_gain_ratio': STOP_GAIN_M3 / view_m3,
            'add_to_frontier_ratio': FRONTIER_GAIN_M3 / view_m3,
            'reeval_ratio': FRONTIER_GAIN_M3 / view_m3,
            # Ends as soon as the threshold is passed, however few rounds that took (with the
            # saved map extended, an area seen before can be done at once).
            'coverage_threshold': 85.0, 'coverage_min_iterations': 0,
            'coverage_stall_rounds': 20}


def nodes(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    ns, drone_id, map_ns = arg('ns'), arg('drone_id'), arg('map_ns')
    config = PathJoinSubstitution([FindPackageShare(arg('config_package')), 'config'])
    param_file = [config, '/', arg('param_file')]
    octomap = [('octomap', f'/{map_ns}/octomap_full')]
    center = arg('center').strip()
    box = box_around(center, arg('radius'), float(arg('z_min')),
                     float(arg('z_max'))) if center else {}
    # DAEP counts what a viewpoint would see out to aep/gain/r_max; give it the range the map
    # is built with, so it neither over- nor underrates far viewpoints. The same goes for the
    # size of the map's voxels.
    resolution = float(arg('map_resolution'))
    overrides = {**box, 'aep/gain/r_max': float(arg('map_range')),
                 'resolution': resolution, 'raycast/dr': resolution}
    bridge_args = ['--id', drone_id, '--alt', arg('alt'), '--lead', arg('lead')]
    if arg('all_around') == 'true':
        # A lidar that sees all around (x500_lidar_360): no turning, and wait at each goal for a
        # steady scan. The lidar sees 60 deg up and further down than ALL_AROUND_VFOV.
        overrides |= all_around_overrides(float(arg('map_range')))
        bridge_args += ['--hold-yaw', '--gimbal-down', '--settle', '0.8',
                        '--sweep-every', '3']
    if center:
        bridge_args += ['--start', *center.split(',')]
    if arg('coverage_threshold').strip():  # last: the operator's choice beats the defaults
        overrides['coverage_threshold'] = float(arg('coverage_threshold'))

    map_box = [f'{v:g}' for v in (*box['boundary/min'], *box['boundary/max'])] if box else []
    extend = arg('extend') == 'true'
    map_file, colors_file = Path(MAP_FILE).resolve(), Path(COLORS_FILE).resolve()

    def daep_node(executable, extra_params=(), remappings=(), max_gb=None):
        # The overrides come last, so they replace the yaml file's box and gain range.
        return Node(package='daep', executable=executable, namespace=ns, output='screen',
                    emulate_tty=True, parameters=[param_file, *extra_params, overrides],
                    remappings=list(remappings),
                    # Memory limit: past it the node stops instead of filling the machine.
                    prefix=f'prlimit --as={int(max_gb * 1e9)}' if max_gb else None,
                    # Each of a node's many threads would otherwise keep the memory of an old
                    # map: 3.4 GB instead of 0.3 GB in a test with a 1.5M node map.
                    additional_env={'MALLOC_ARENA_MAX': '2'})

    return [
        ExecuteProcess(
            cmd=['python3', '-m', 'swarm_backend.mapping', '--id', drone_id, '--ns', map_ns,
                 '--max-range', arg('map_range'), '--resolution', arg('map_resolution'),
                 *(['--box', *map_box] if map_box else []),
                 *(['--load', str(map_file)] if extend else [])],
            output='screen', condition=IfCondition(arg('mapping'))),
        # The cubes' colours, from the gimbal camera, for the operator UI.
        ExecuteProcess(
            cmd=['prlimit', '--as=4000000000', 'python3', '-m', 'swarm_backend.explore.map_colors',
                 '--id', drone_id, '--ns', map_ns, '--resolution', arg('map_resolution'),
                 '--out', str(colors_file), *(['--load', str(colors_file)] if extend else [])],
            name='map_colors', additional_env={'OPENBLAS_NUM_THREADS': '2'},
            output='screen', condition=IfCondition(arg('all_around'))),
        daep_node('pig.py', extra_params=[[config, '/pig_config.yaml']]),
        daep_node('dfm.py', extra_params=[[config, '/dfm_config.yaml']]),
        daep_node('aeplanner_node', remappings=octomap, max_gb=20),
        daep_node('rrt', remappings=octomap, max_gb=20),
        daep_node('coverage_evaluation', remappings=octomap, max_gb=20),
        daep_node('rpl_exploration'),
        # On Ctrl-C the bridge flies the drone back to where it took off and lands it, so it
        # gets time for that before launch kills it (Gazebo may run slower than real time).
        # explore_node.py's LAND_WAIT_S waits a little longer than these two together.
        Node(package='swarm_backend', executable='daep_bridge', namespace=ns, output='screen',
             emulate_tty=True, arguments=bridge_args,
             sigterm_timeout='900', sigkill_timeout='30'),
        Node(package='swarm_backend', executable='save_map', namespace=ns, output='screen',
             emulate_tty=True, parameters=[{'map_ns': map_ns, 'path': MAP_FILE}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ns', default_value='daep', description='namespace of the DAEP nodes'),
        DeclareLaunchArgument('drone_id', default_value='0', description='PX4 instance number'),
        DeclareLaunchArgument('alt', default_value='2.0',
                              description='take-off altitude in metres, where DAEP starts'),
        DeclareLaunchArgument('lead', default_value='2.0',
                              description='how far ahead of the drone its setpoint runs, metres; '
                                          'about its speed in m/s'),
        DeclareLaunchArgument('all_around', default_value='false',
                              description='true for a drone whose sensor sees all around '
                                          '(gz_x500_lidar_360): DAEP does not make it turn, '
                                          'and its gimbal camera points down'),
        DeclareLaunchArgument('center', default_value='',
                              description='x,y (ENU) of the area to explore; empty = the yaml box'),
        DeclareLaunchArgument('radius', default_value='6.0',
                              description='half the box side, metres: r, or rx,ry for a rectangle'),
        DeclareLaunchArgument('z_min', default_value='0.5', description='box bottom, metres up'),
        DeclareLaunchArgument('z_max', default_value='3.0', description='box top, metres up'),
        DeclareLaunchArgument('param_file', default_value='px4_exploration.yaml'),
        DeclareLaunchArgument('config_package', default_value='daep'),
        DeclareLaunchArgument('map_ns', default_value='mapping',
                              description='namespace of octomap_server (the map is <map_ns>/octomap_full)'),
        DeclareLaunchArgument('mapping', default_value='true',
                              description='start the map here; false when `mount-backend.sh map` runs'),
        DeclareLaunchArgument('map_range', default_value='8.0',
                              description='how far from the sensor points go into the map, metres '
                                          '(the depth camera sees 19.1 m); DAEP counts what it '
                                          'would see out to the same range'),
        DeclareLaunchArgument('coverage_threshold', default_value='',
                              description='percent of the box mapped at which the mission ends; '
                                          'empty = the default (85 with all_around, else the '
                                          'yaml\'s 95)'),
        DeclareLaunchArgument('extend', default_value='false',
                              description='true: start from the saved map (data/map.bt) and '
                                          'colours (data/map_colors.npz) and save them back with '
                                          'this area added; false: start empty'),
        DeclareLaunchArgument('map_resolution', default_value=str(DEFAULT_RESOLUTION),
                              description='voxel size of the map and of DAEP, metres; with '
                                          'mapping:=false it must be what `map` runs with'),
        OpaqueFunction(function=nodes),
    ])

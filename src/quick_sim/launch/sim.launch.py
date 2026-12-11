"""Launch a walled arena with an Ackermann car and a diff-drive (unicycle) robot.

    ros2 launch quick_sim sim.launch.py                               # 6.74 x 7.92 m track (default)
    ros2 launch quick_sim sim.launch.py world:=arena_5x5.sdf          # 5 x 5 m test arena
    ros2 launch quick_sim sim.launch.py gui:=false rviz:=false        # headless
    ros2 launch quick_sim sim.launch.py spawn_diffbot:=false car_x:=1.0
"""
import os
import re
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

PKG = 'quick_sim'

ROBOTS = {'car': 'ackermann_car.urdf.xacro', 'diffbot': 'diffbot.urdf.xacro'}
# default spawn pose (x, y, yaw) per world; worlds not listed use the 'track.sdf' entry
WORLD_SPAWNS = {
    # track: car in the bottom corridor heading +x, diffbot in the centre circle
    'track.sdf': {'car': (0.0, -3.68, 0.0), 'diffbot': (0.0, 0.0, 0.0)},
    'arena_5x5.sdf': {'car': (-1.5, -1.0, 0.0), 'diffbot': (1.0, 1.0, 3.14159)},
}
SPAWN_Z = 0.06  # base_link sits at wheel-axle height (0.05 m)


def _truthy(context, name):
    return context.launch_configurations[name].lower() in ('1', 'true', 'yes')


def _apply_floor_image(world, image):
    """Return a world path whose floor image is `image` ('' = keep default, 'none' = remove)."""
    if not image:
        return world
    with open(world) as f:
        sdf = f.read()
    if image.lower() == 'none':
        sdf, n = re.subn(r'\s*<model name="floor_image">.*?</model>', '', sdf, flags=re.S)
    else:
        image = os.path.abspath(os.path.expanduser(image))
        if not os.path.isfile(image):
            raise RuntimeError(f'floor_image not found: {image}')
        sdf, n = re.subn(r'<albedo_map>[^<]*</albedo_map>',
                         f'<albedo_map>{image}</albedo_map>', sdf, count=1)
    if n == 0:
        raise RuntimeError(f'floor_image: no floor_image model found in {world}')
    # the copy lives in /tmp, so make any remaining relative texture paths absolute
    out = os.path.join(tempfile.gettempdir(), f'quick_sim_{os.getpid()}_{os.path.basename(world)}')
    with open(out, 'w') as f:
        f.write(sdf.replace('<albedo_map>textures/',
                            f'<albedo_map>{os.path.dirname(os.path.realpath(world))}/textures/'))
    return out


def _setup(context):
    share = get_package_share_directory(PKG)
    world = os.path.join(share, 'worlds', context.launch_configurations['world'])
    if not os.path.isfile(world):
        world = context.launch_configurations['world']  # allow absolute path
    world = _apply_floor_image(world, context.launch_configurations['floor_image'])

    gz_args = f'-r -v 2 {world}'
    if not _truthy(context, 'gui'):
        gz_args = '-s --headless-rendering ' + gz_args

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
            parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                         'use_sim_time': True}],
            output='screen',
        ),
    ]

    spawns = WORLD_SPAWNS.get(os.path.basename(context.launch_configurations['world']),
                              WORLD_SPAWNS['track.sdf'])
    for name, xacro_file in ROBOTS.items():
        if not _truthy(context, f'spawn_{name}'):
            continue
        # '' = use the world's default pose
        x, y, yaw = (context.launch_configurations[f'{name}_{k}'] or str(v)
                     for k, v in zip(('x', 'y', 'yaw'), spawns[name]))
        urdf = xacro.process_file(os.path.join(share, 'urdf', xacro_file),
                                  mappings={'ns': name}).toxml()
        actions += [
            Node(
                package='robot_state_publisher', executable='robot_state_publisher',
                namespace=name, output='screen',
                parameters=[{'robot_description': urdf,
                             'frame_prefix': f'{name}/',
                             'use_sim_time': True}],
            ),
            Node(
                package='ros_gz_sim', executable='create', output='screen',
                arguments=['-name', name, '-topic', f'/{name}/robot_description',
                           '-x', x, '-y', y, '-z', str(SPAWN_Z), '-Y', yaw],
            ),
            # world -> <ns>/odom at the spawn pose, so every robot lives in one TF tree
            Node(
                package='tf2_ros', executable='static_transform_publisher',
                name=f'{name}_world_to_odom',
                arguments=['--x', x, '--y', y, '--yaw', yaw,
                           '--frame-id', 'world', '--child-frame-id', f'{name}/odom'],
                parameters=[{'use_sim_time': True}],
            ),
        ]

    if _truthy(context, 'spawn_car'):
        # F1TENTH-style /car/drive (AckermannDriveStamped) -> /car/cmd_vel
        actions.append(Node(
            package=PKG, executable='ackermann_to_twist.py', namespace='car',
            parameters=[{'wheelbase': 0.33, 'use_sim_time': True}],
        ))

    if _truthy(context, 'rviz'):
        actions.append(Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', os.path.join(share, 'config', 'sim.rviz')],
            parameters=[{'use_sim_time': True}],
        ))
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument('world', default_value='track.sdf',
                              description='World file in quick_sim/worlds or absolute path'),
        DeclareLaunchArgument('floor_image', default_value='',
                              description="Floor image ('' = the world's default, "
                                          "'none' = plain floor, or a path to a .png/.jpg)"),
        DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
    ]
    for name in ROBOTS:
        args.append(DeclareLaunchArgument(f'spawn_{name}', default_value='true'))
        for k in ('x', 'y', 'yaw'):
            args.append(DeclareLaunchArgument(f'{name}_{k}', default_value='',
                                              description="'' = the world's default spawn pose"))
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])

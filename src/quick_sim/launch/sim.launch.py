"""Launch the track (or the 5 x 5 m arena) with a Quanser QCar and a Hiwonder Ackermann car.

    ros2 launch quick_sim sim.launch.py                               # 6.74 x 7.92 m track (default)
    ros2 launch quick_sim sim.launch.py world:=arena_5x5.sdf          # 5 x 5 m test arena
    ros2 launch quick_sim sim.launch.py gui:=false rviz:=false        # headless
    ros2 launch quick_sim sim.launch.py spawn_hiwonder:=false qcar_x:=1.0
    ros2 launch quick_sim sim.launch.py all_cameras:=true             # + QCar side/back CSI, ZED right
"""
import os
import re
import tempfile
import xml.etree.ElementTree as ET

import yaml

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

PKG = 'quick_sim'

# namespace -> (xacro file, wheelbase in m for ackermann_cmd -> cmd_vel, spawn height of base_link)
ROBOTS = {
    'qcar': ('qcar.urdf.xacro', 0.25725, 0.017),          # base_link 1.2 cm above the floor
    'hiwonder': ('hiwonder_acker.urdf.xacro', 0.173, 0.005),  # base_link on the floor
}
# default spawn pose (x, y, yaw) of base_link per world; worlds not listed use the 'track.sdf' entry
WORLD_SPAWNS = {
    # track: QCar in the bottom corridor heading +x, Hiwonder in the top corridor heading -x
    'track.sdf': {'qcar': (0.0, -3.65, 0.0), 'hiwonder': (0.0, 3.60, 3.14159)},
    'arena_5x5.sdf': {'qcar': (-1.5, -1.0, 0.0), 'hiwonder': (1.0, 1.0, 3.14159)},
}

# Gazebo sensor type -> (ROS type, gz type) for the bridge
SENSOR_MSGS = {
    'gpu_lidar': ('sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan'),
    'camera': ('sensor_msgs/msg/Image', 'gz.msgs.Image'),
    'imu': ('sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
}
ODOM = ('nav_msgs/msg/Odometry', 'gz.msgs.Odometry')


def _bridge_entries(urdf):
    """ros_gz_bridge entries for every sensor and plugin topic in a robot's URDF."""
    def entry(topic, types, direction='GZ_TO_ROS', ros_topic=None):
        return {'ros_topic_name': ros_topic or topic, 'gz_topic_name': topic,
                'ros_type_name': types[0], 'gz_type_name': types[1], 'direction': direction}

    out = []
    root = ET.fromstring(urdf)
    for sensor in root.iter('sensor'):
        out.append(entry(sensor.findtext('topic'), SENSOR_MSGS[sensor.get('type')]))
        info = sensor.findtext('camera/camera_info_topic')
        if info:
            out.append(entry(info, ('sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo')))
    for plugin in root.iter('plugin'):
        name = plugin.get('name')
        if name.endswith('AckermannSteering'):
            out += [entry(plugin.findtext('topic'), ('geometry_msgs/msg/Twist', 'gz.msgs.Twist'), 'ROS_TO_GZ'),
                    entry(plugin.findtext('odom_topic'), ODOM),
                    entry(plugin.findtext('tf_topic'), ('tf2_msgs/msg/TFMessage', 'gz.msgs.Pose_V'),
                          ros_topic='/tf')]
        elif name.endswith('OdometryPublisher'):   # ground truth; its tf topic is left unbridged
            out.append(entry(plugin.findtext('odom_topic'), ODOM))
        elif name.endswith('JointStatePublisher'):
            out.append(entry(plugin.findtext('topic'), ('sensor_msgs/msg/JointState', 'gz.msgs.Model')))
    return out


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
        # lets Gazebo resolve the robots' package://quick_sim/... meshes
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(share)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        ),
    ]
    bridge = [{'ros_topic_name': '/clock', 'gz_topic_name': '/clock',
               'ros_type_name': 'rosgraph_msgs/msg/Clock', 'gz_type_name': 'gz.msgs.Clock',
               'direction': 'GZ_TO_ROS'}]

    spawns = WORLD_SPAWNS.get(os.path.basename(context.launch_configurations['world']),
                              WORLD_SPAWNS['track.sdf'])
    for name, (xacro_file, wheelbase, spawn_z) in ROBOTS.items():
        if not _truthy(context, f'spawn_{name}'):
            continue
        # '' = use the world's default pose
        x, y, yaw = (context.launch_configurations[f'{name}_{k}'] or str(v)
                     for k, v in zip(('x', 'y', 'yaw'), spawns[name]))
        urdf = xacro.process_file(os.path.join(share, 'urdf', xacro_file),
                                  mappings={'ns': name,
                                            'all_cameras': context.launch_configurations['all_cameras']}
                                  ).toxml()
        bridge += _bridge_entries(urdf)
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
                           '-x', x, '-y', y, '-z', str(spawn_z), '-Y', yaw],
            ),
            # world -> <ns>/odom at the spawn pose, so every robot lives in one TF tree
            Node(
                package='tf2_ros', executable='static_transform_publisher',
                name=f'{name}_world_to_odom',
                arguments=['--x', x, '--y', y, '--yaw', yaw,
                           '--frame-id', 'world', '--child-frame-id', f'{name}/odom'],
                parameters=[{'use_sim_time': True}],
            ),
            # <ns>/ackermann_cmd (AckermannDriveStamped, as both real cars take) -> <ns>/cmd_vel
            Node(
                package=PKG, executable='ackermann_to_twist.py', namespace=name,
                parameters=[{'wheelbase': wheelbase, 'use_sim_time': True}],
            ),
        ]

    bridge_file = os.path.join(tempfile.gettempdir(), f'quick_sim_{os.getpid()}_bridge.yaml')
    with open(bridge_file, 'w') as f:
        yaml.safe_dump(bridge, f, sort_keys=False)
    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
        parameters=[{'config_file': bridge_file, 'use_sim_time': True}],
        output='screen',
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
        DeclareLaunchArgument('all_cameras', default_value='false',
                              description="true: also the QCar's side/back CSI cameras and the ZED-M right image"),
    ]
    for name in ROBOTS:
        args.append(DeclareLaunchArgument(f'spawn_{name}', default_value='true'))
        for k in ('x', 'y', 'yaw'):
            args.append(DeclareLaunchArgument(f'{name}_{k}', default_value='',
                                              description="'' = the world's default spawn pose"))
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])

"""Harmonic navigation fixture. Keep the upper assembly rigid at nominal zero."""

from copy import deepcopy
import math
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro
import yaml

from .map_utils import load_map_yaml, read_pgm

SPAWN = (0.25, 1.0)
WHEELS = {'left_wheel_joint', 'right_wheel_joint'}


def navigation_description(mounting):
    """Use one fixed-payload description for both Gazebo and robot_state_publisher."""
    if not all(math.isfinite(float(v)) for v in mounting.values()):
        raise ValueError('Non-finite mounting parameter')
    if min(float(mounting[k]) for k in ('base_top_height', 'pedestal_height')) <= 0:
        raise ValueError('Mounting heights must be positive')
    share = Path(get_package_share_directory('atom_mobile_description'))
    source = share / 'urdf/atom_mobile.urdf.xacro'
    expanded = xacro.process_file(str(source), mappings=dict(mounting, simulate_drive='true'))
    robot = ET.fromstring(expanded.toxml())
    for joint in robot.findall('joint'):
        if joint.get('name') in WHEELS or joint.get('type') == 'fixed':
            continue
        joint.set('type', 'fixed')
        for element in list(joint):
            if element.tag not in {'parent', 'child', 'origin'}:
                joint.remove(element)
    for tag in ('ros2_control', 'transmission'):
        for element in robot.findall(tag):
            robot.remove(element)
    # Strip vendor extras for the fixed payload. Keep the base plugins and sensors.
    for element in robot.findall('gazebo'):
        if element.get('reference', '').startswith('link'):
            robot.remove(element)
    return robot


def convert_model(robot, directory):
    """Resolve installed meshes locally. Fail before starting a partial model."""
    robot = deepcopy(robot)
    for mesh in robot.iter('mesh'):
        url = mesh.get('filename')
        if url.startswith('package://'):
            name, path = url[len('package://') :].split('/', 1)
            file = Path(get_package_share_directory(name)) / path
            mesh.set('filename', file.resolve(strict=True).as_uri())
    source = directory / 'navigation.urdf'
    ET.ElementTree(robot).write(source, encoding='utf-8', xml_declaration=True)
    xml = subprocess.check_output(['gz', 'sdf', '-p', str(source)], timeout=40)
    model = ET.fromstring(xml).find('model')
    if model is None or {j.get('name') for j in model.findall('joint')} != WHEELS:
        raise ValueError('SDF must retain exactly the two actuated wheel joints')
    model.set('name', 'atom')
    ET.SubElement(model, 'pose').text = f'{SPAWN[0]} {SPAWN[1]} 0.002 0 0 0'
    return model


def occupied_rows(path):
    """Extrude horizontal runs of occupied PGM cells. Leave unknown space unmapped."""
    meta = load_map_yaml(path)
    x, y, yaw = meta['origin']
    if yaw or meta.get('mode', 'trinary') != 'trinary' or meta.get('negate', 0):
        raise ValueError('Requires an axis-aligned, non-negated trinary map')
    width, height, data = read_pgm(meta['image_path'])
    scale = meta['resolution']
    if len(data) != width * height or not 0 < scale < float('inf'):
        raise ValueError('Invalid raster or resolution')
    threshold = (1 - meta['occupied_thresh']) * 255
    for row in range(height):
        start = None
        for col in range(width + 1):
            if col < width and data[row * width + col] < threshold:
                if start is None:
                    start = col
            elif start is not None:
                yield (
                    x + (col + start) * scale / 2,
                    y + (height - row - 0.5) * scale,
                    (col - start) * scale,
                    scale,
                )
                start = None


def write_world(model, map_path, directory):
    sdf = ET.Element('sdf', version='1.10')
    world = ET.SubElement(sdf, 'world', name='lab')
    physics = ET.SubElement(world, 'physics', name='default', type='ignored')
    ET.SubElement(physics, 'max_step_size').text = '0.004'
    ET.SubElement(physics, 'real_time_factor').text = '1'
    for plugin, system in [('physics', 'Physics'), ('sensors', 'Sensors'), ('imu', 'Imu')]:
        element = ET.SubElement(
            world, 'plugin', filename=f'gz-sim-{plugin}-system', name=f'gz::sim::systems::{system}'
        )
        if system == 'Sensors':
            ET.SubElement(element, 'render_engine').text = 'ogre2'
    lab = ET.SubElement(world, 'model', name='map')
    ET.SubElement(lab, 'static').text = 'true'
    link = ET.SubElement(lab, 'link', name='walls')

    def box(name, pose, size):
        for tag in ('collision', 'visual'):
            obj = ET.SubElement(link, tag, name=name)
            ET.SubElement(obj, 'pose').text = pose
            shape = ET.SubElement(ET.SubElement(obj, 'geometry'), 'box')
            ET.SubElement(shape, 'size').text = size

    box('floor', '0 0 -0.05 0 0 0', '50 50 0.1')
    for index, (x, y, w, h) in enumerate(occupied_rows(map_path)):
        box(f'wall_{index}', f'{x} {y} 0.4 0 0 0', f'{w} {h} 0.8')
    world.append(model)
    path = directory / 'lab.sdf'
    ET.ElementTree(sdf).write(path, encoding='utf-8', xml_declaration=True)
    return path


def bridge_config():
    channels = [
        ('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'Clock'),
        ('/odometry/filtered', '/sim/odom', 'nav_msgs/msg/Odometry', 'Odometry'),
        ('/sim/truth', '/sim/truth', 'nav_msgs/msg/Odometry', 'Odometry'),
        ('/tf', '/sim/tf', 'tf2_msgs/msg/TFMessage', 'Pose_V'),
        ('/joint_states', '/sim/wheels', 'sensor_msgs/msg/JointState', 'Model'),
        ('/imu/data', '/sim/imu', 'sensor_msgs/msg/Imu', 'IMU'),
        ('/scan', '/sim/scan', 'sensor_msgs/msg/LaserScan', 'LaserScan'),
        ('/scan_low', '/sim/scan_low', 'sensor_msgs/msg/LaserScan', 'LaserScan'),
    ]
    config = [
        dict(
            ros_topic_name=ros,
            gz_topic_name=gz,
            ros_type_name=rt,
            gz_type_name='gz.msgs.' + gt,
            direction='GZ_TO_ROS',
        )
        for ros, gz, rt, gt in channels
    ]
    config.append(
        dict(
            ros_topic_name='/atom/base/cmd_vel',
            gz_topic_name='/sim/drive',
            ros_type_name='geometry_msgs/msg/Twist',
            gz_type_name='gz.msgs.Twist',
            direction='ROS_TO_GZ',
            subscriber_queue=1,
        )
    )
    return config


def gazebo_actions(map_path, mounting):
    from launch.actions import ExecuteProcess, RegisterEventHandler, Shutdown, OpaqueFunction
    from launch.event_handlers import OnShutdown
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue

    runtime = tempfile.TemporaryDirectory(prefix='atom_harmonic_')
    directory = Path(runtime.name)
    robot = navigation_description(mounting)
    description = ET.tostring(robot, encoding='unicode')
    world = write_world(convert_model(robot, directory), map_path, directory)
    config = directory / 'bridge.yaml'
    config.write_text(yaml.safe_dump(bridge_config()))
    return [
        RegisterEventHandler(
            OnShutdown(on_shutdown=[OpaqueFunction(function=lambda context: runtime.cleanup())])
        ),
        ExecuteProcess(
            cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', str(world)],
            output='screen',
            on_exit=Shutdown(reason='Gazebo exited'),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': str(config)}],
            output='screen',
            on_exit=Shutdown(reason='Transport bridge exited'),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[
                {
                    'use_sim_time': True,
                    'robot_description': ParameterValue(description, value_type=str),
                }
            ],
        ),
    ]

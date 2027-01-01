"""Unified Sim-to-Real ROS 2 whole-robot launch file for ATOM.

Supports two backends sharing the EXACT SAME upper-layer ROS 2 nodes and atom_base stack:
  - backend:=gazebo   (use_sim_time:=true) : launches Gazebo Harmonic DART chemistry lab,
                                             ros_gz_bridge, robot_state_publisher, EKF,
                                             atom_base (AMCL + Nav2 + mission_manager +
                                             fine_adjust_server + velocity_gate), Gazebo HAL
                                             adapters (arm_sim_bridge + gripper_sim_bridge),
                                             wrist_perception, manip_skill_server, coordinator.
  - backend:=external (use_sim_time:=false): launches the EXACT SAME EKF + atom_base +
                                             atom_gripper_hardware/hardware_bridge +
                                             wrist_perception + manip_skill_server + coordinator
                                             expecting real TRACER 2.0, Livox, xArm 850, D435i.
"""
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def _bridge_config():
    """ROS 2 <-> Gazebo Harmonic bridge config. Deliberately does NOT bridge /sim/tf so
    ekf_filter_node is the sole publisher of odom -> base_link TF (matching real hardware)."""
    gz_to_ros = [
        ('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'Clock'),
        ('/odom', '/sim/odom', 'nav_msgs/msg/Odometry', 'Odometry'),
        ('/imu/data', '/sim/imu', 'sensor_msgs/msg/Imu', 'IMU'),
        ('/sim/truth', '/sim/truth', 'nav_msgs/msg/Odometry', 'Odometry'),
        ('/joint_states', '/sim/wheels', 'sensor_msgs/msg/JointState', 'Model'),
        ('/scan', '/sim/scan', 'sensor_msgs/msg/LaserScan', 'LaserScan'),
        ('/scan_low', '/sim/scan_low', 'sensor_msgs/msg/LaserScan', 'LaserScan'),
        ('/camera/color/image_raw', '/atom/wrist/rgb', 'sensor_msgs/msg/Image', 'Image'),
    ]
    cfg = [
        dict(ros_topic_name=ros, gz_topic_name=gz, ros_type_name=rt,
             gz_type_name='gz.msgs.' + gt, direction='GZ_TO_ROS')
        for ros, gz, rt, gt in gz_to_ros
    ]
    cfg.extend([
        dict(ros_topic_name='/atom/base/cmd_vel', gz_topic_name='/sim/drive',
             ros_type_name='geometry_msgs/msg/Twist', gz_type_name='gz.msgs.Twist',
             direction='ROS_TO_GZ', subscriber_queue=1),
        dict(ros_topic_name='/atom/base/brake', gz_topic_name='/atom/base/brake',
             ros_type_name='std_msgs/msg/Bool', gz_type_name='gz.msgs.Boolean',
             direction='ROS_TO_GZ', subscriber_queue=1),
        # Offline grading telemetry only: records exact release-authorization window in mobile_trace.cc.
        dict(ros_topic_name='/atom/manip/release_authorized',
             gz_topic_name='/atom/manip/release_authorized',
             ros_type_name='std_msgs/msg/Bool', gz_type_name='gz.msgs.Boolean',
             direction='ROS_TO_GZ', subscriber_queue=10),
    ])
    return cfg


def _set_sim_time_recursive(obj, simulated: bool):
    if isinstance(obj, dict):
        for k, v in obj.items():
            if k == 'use_sim_time':
                obj[k] = simulated
            else:
                _set_sim_time_recursive(v, simulated)


def setup(context):
    g = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    backend = g('backend')
    if backend not in {'gazebo', 'external'}:
        raise ValueError('backend must be gazebo or external')
    simulated = g('use_sim_time') == 'true'
    if backend == 'gazebo' and not simulated:
        raise ValueError('backend:=gazebo requires use_sim_time:=true')
    if backend == 'external' and simulated:
        raise ValueError('backend:=external requires use_sim_time:=false')

    base_share = Path(get_package_share_directory('atom_base'))
    manip_share = Path(get_package_share_directory('atom_mobile_manip'))
    desc_share = Path(get_package_share_directory('atom_mobile_description'))

    # In external (real hardware) mode, refuse to silently fall back to simulation map/stations/provisional intrinsics.
    map_path = g('map')
    stations_path = g('stations_file')
    intrinsics_path = g('intrinsics_file')
    if backend == 'external':
        missing_ext = [
            name for name, val in (
                ('map', map_path), ('stations_file', stations_path), ('intrinsics_file', intrinsics_path)
            ) if not val
        ]
        if missing_ext:
            raise ValueError(
                f'backend:=external requires explicit calibrated paths for {missing_ext} '
                '(simulation/provisional defaults are refused in hardware mode)'
            )
    else:
        map_path = map_path or str(manip_share / 'maps/chem_lab_20261225.yaml')
        stations_path = stations_path or str(manip_share / 'config/chem_lab_stations.yaml')
        intrinsics_path = intrinsics_path or str(manip_share / 'config/wrist_intrinsics_provisional.json')

    runtime = tempfile.TemporaryDirectory(prefix='atom_m4_')
    rdir = Path(runtime.name)
    actions = [
        RegisterEventHandler(
            OnShutdown(on_shutdown=[OpaqueFunction(function=lambda ctx: runtime.cleanup())])
        )
    ]

    # 1. HAL Layer: Gazebo DART vs Real Hardware
    if backend == 'gazebo':
        world_sdf = g('world_sdf')
        if not world_sdf:
            raise ValueError('backend:=gazebo requires world_sdf:=<path to generated lab SDF>')
        finger_model = g('finger_contact_model')
        if finger_model not in {'v_cradle_pad', 'flat_audited'}:
            raise ValueError("finger_contact_model must be 'v_cradle_pad' or 'flat_audited'")
        urdf_xml = xacro.process_file(
            str(desc_share / 'urdf/atom_mobile_dart.urdf.xacro'),
            mappings={
                'camera_update_rate': g('camera_rate'),
                'finger_contact_model': finger_model,
            },
        ).toxml()
        bridge_yaml = rdir / 'bridge.yaml'
        bridge_yaml.write_text(yaml.safe_dump(_bridge_config()))

        actions.extend([
            ExecuteProcess(
                cmd=['gz', 'sim', '-s', '-r', '--headless-rendering',
                     '--physics-engine', 'gz-physics-dartsim-plugin', world_sdf],
                output='screen',
                on_exit=Shutdown(reason='Gazebo exited'),
            ),
            Node(
                package='ros_gz_bridge', executable='parameter_bridge',
                parameters=[{'config_file': str(bridge_yaml)}],
                output='screen',
                on_exit=Shutdown(reason='ros_gz_bridge exited'),
            ),
            Node(
                package='robot_state_publisher', executable='robot_state_publisher',
                parameters=[{
                    'use_sim_time': True,
                    'robot_description': ParameterValue(urdf_xml, value_type=str),
                }],
            ),
            Node(
                package='atom_mobile_manip', executable='arm_sim_bridge', output='screen',
                parameters=[{'use_sim_time': True, 'action_name': g('arm_action_name')}],
            ),
            Node(
                package='atom_mobile_manip', executable='gripper_sim_bridge', output='screen',
                parameters=[{'use_sim_time': True}],
            ),
        ])
    else:
        urdf_xml = xacro.process_file(
            str(desc_share / 'urdf/atom_mobile.urdf.xacro'),
            mappings={'base_top_height': g('base_top_height'), 'pedestal_height': g('pedestal_height')},
        ).toxml()
        actions.extend([
            Node(
                package='robot_state_publisher', executable='robot_state_publisher',
                parameters=[{
                    'use_sim_time': False,
                    'robot_description': ParameterValue(urdf_xml, value_type=str),
                }],
            ),
            Node(
                package='atom_gripper_hardware', executable='hardware_bridge', output='screen',
                parameters=[{
                    'port': g('gripper_port'),
                    'enable_motion': g('gripper_motion') == 'true',
                    'require_system_stop_state': True,
                    'use_sim_time': False,
                }],
            ),
        ])

    # 2. EKF (robot_localization): sole publisher of odom -> base_link & /odometry/filtered
    ekf_cfg = yaml.safe_load((base_share / 'config/ekf.yaml').read_text())
    _set_sim_time_recursive(ekf_cfg, simulated)
    if backend == 'gazebo':
        # Trust wheel odometry for linear vx/vy and IMU gyro for vyaw (eliminates DART caster yaw scrub)
        ekf_cfg['ekf_filter_node']['ros__parameters']['odom0_config'][11] = False
        ekf_cfg['ekf_filter_node']['ros__parameters']['sensor_timeout'] = 0.5
    ekf_yaml = rdir / 'ekf.yaml'
    ekf_yaml.write_text(yaml.safe_dump(ekf_cfg, sort_keys=False))
    actions.append(Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen', parameters=[str(ekf_yaml)],
    ))

    # 3. Real atom_base Safety Gate + Nav2 Stack + MissionManager + FineAdjustServer
    scan_inputs = {'use_sim_time': simulated}
    if backend == 'gazebo':
        scan_inputs['gazebo_scan_pair'] = True
    actions.append(Node(
        package='atom_base', executable='velocity_gate', output='screen',
        parameters=[scan_inputs],
    ))

    nav_cfg = yaml.safe_load((base_share / 'config/nav2_real.yaml').read_text())
    _set_sim_time_recursive(nav_cfg, simulated)
    nav_cfg['planner_server']['ros__parameters']['GridBased']['lattice_filepath'] = str(
        base_share / 'config/lattice_straight_rotate.json')
    nav_cfg['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(
        base_share / 'config/bt_nav_to_pose_clear_wait.xml')
    nav_cfg['bt_navigator']['ros__parameters']['default_nav_through_poses_bt_xml'] = str(
        base_share / 'config/bt_nav_through_poses_clear_wait.xml')
    nav_cfg['map_server']['ros__parameters']['yaml_filename'] = map_path
    if backend == 'gazebo':
        # Stay strictly below TRACER 2.0 URDF wheel joint velocity limit (2.0 rad/s = 0.125 m/s)
        # while avoiding RegulatedPurePursuit rotate_to_heading slip stall under DART caster drag.
        nav_cfg['bt_navigator']['ros__parameters']['default_cancel_timeout'] = 500
        nav_cfg['planner_server']['ros__parameters']['expected_planner_frequency'] = 2.0
        nav_cfg['controller_server']['ros__parameters']['controller_frequency'] = 10.0
        nav_cfg['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel'] = 0.11
        nav_cfg['controller_server']['ros__parameters']['FollowPath']['min_approach_linear_velocity'] = 0.05
        nav_cfg['controller_server']['ros__parameters']['FollowPath']['rotate_to_heading_angular_vel'] = 0.35
        nav_cfg['controller_server']['ros__parameters']['FollowPath']['max_angular_accel'] = 1.5
        nav_cfg['velocity_smoother']['ros__parameters']['max_velocity'] = [0.11, 0.0, 0.35]
        nav_cfg['velocity_smoother']['ros__parameters']['min_velocity'] = [-0.11, 0.0, -0.35]
        nav_cfg['velocity_smoother']['ros__parameters']['max_accel'] = [0.15, 0.0, 0.35]
        # Give AMCL & costmaps clean transform tolerance under software rendering
        nav_cfg['controller_server']['ros__parameters']['FollowPath']['transform_tolerance'] = 0.5
        nav_cfg['collision_monitor']['ros__parameters']['transform_tolerance'] = 0.5
        nav_cfg['collision_monitor']['ros__parameters']['source_timeout'] = 1.0
    nav_yaml = rdir / 'nav2_params.yaml'
    nav_yaml.write_text(yaml.safe_dump(nav_cfg, sort_keys=False))

    servers = (
        ('nav2_map_server', 'map_server', 'map_server', []),
        ('nav2_amcl', 'amcl', 'amcl', []),
        ('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel', '/atom/base/nav_raw_cmd_vel')]),
        ('nav2_smoother', 'smoother_server', 'smoother_server', []),
        ('nav2_planner', 'planner_server', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel', '/atom/base/nav_raw_cmd_vel')]),
        ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
         [('cmd_vel', '/atom/base/nav_raw_cmd_vel'), ('cmd_vel_smoothed', '/atom/base/nav_smoothed_cmd_vel')]),
        ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor', []),
        ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator', []),
        ('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower', []),
    )
    for pkg, exe, name, remaps in servers:
        actions.append(Node(
            package=pkg, executable=exe, name=name, output='screen',
            parameters=[str(nav_yaml)], remappings=remaps,
        ))
    for label, names in (
        ('localization', ['map_server', 'amcl']),
        ('navigation', [s[2] for s in servers[2:]]),
    ):
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name=f'lifecycle_manager_{label}', output='screen',
            parameters=[{
                'use_sim_time': simulated,
                'autostart': True,
                'node_names': names,
                'bond_timeout': 30.0 if backend == 'gazebo' else 4.0,
            }],
        ))

    actions.append(Node(
        package='atom_base', executable='mission_manager', output='screen',
        parameters=[{
            'use_sim_time': simulated,
            'points_yaml': str(base_share / 'config/points.yaml'),
            'relocalize_at_home': False, 'relocalize_on_start': False, 'split_corners': False,
        }],
    ))

    fa_overrides = dict(scan_inputs)
    if backend == 'gazebo':
        # Generous sim-only timeouts for CPU software-rendering RTF dips (external keeps yaml defaults).
        fa_overrides['data_timeout_s'] = 4.0
        fa_overrides['timeout_s'] = 240.0
        fa_overrides['v_max'] = 0.08
        fa_overrides['xy_tol'] = 0.02
        fa_overrides['yaw_tol_deg'] = 0.4
    actions.append(Node(
        package='atom_base', executable='fine_adjust_server', output='screen',
        parameters=[str(base_share / 'config/fine_adjust.yaml'), fa_overrides],
    ))

    # 4. Upper-Layer Sim-to-Real Manipulation & Coordinator Stack (IDENTICAL in Sim & Real!)
    actions.extend([
        Node(
            package='atom_mobile_manip', executable='wrist_perception', output='screen',
            parameters=[{
                'use_sim_time': simulated,
                'intrinsics_file': intrinsics_path,
            }],
        ),
        Node(
            package='atom_mobile_manip', executable='manip_skill_server', output='screen',
            parameters=[{
                'use_sim_time': simulated,
                'arm_action_name': g('arm_action_name'),
            }],
        ),
        Node(
            package='atom_mobile_manip', executable='coordinator', output='screen',
            parameters=[{
                'use_sim_time': simulated,
                'stations_file': stations_path,
                'auto_reset_on_start': g('auto_reset_on_start') == 'true',
                'use_parking_brake': backend == 'gazebo',
            }],
        ),
    ])
    return actions


def generate_launch_description():
    defaults = {
        'backend': 'gazebo',
        'use_sim_time': 'true',
        'world_sdf': '',
        'camera_rate': '3',
        'finger_contact_model': 'v_cradle_pad',
        'map': '',
        'stations_file': '',
        'intrinsics_file': '',
        'arm_action_name': '/uf850_traj_controller/follow_joint_trajectory',
        'auto_reset_on_start': 'false',
        'base_top_height': '0.169',
        'pedestal_height': '0.805',
        'gripper_port': '/dev/ttyUSB0',
        'gripper_motion': 'false',
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        OpaqueFunction(function=setup),
    ])

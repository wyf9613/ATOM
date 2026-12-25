"""Offline assertions for the navigation model, independent of a running ROS graph."""

import xml.etree.ElementTree as ET

import pytest
import yaml

from atom_base.simulation import (
    WHEELS,
    bridge_config,
    convert_model,
    navigation_description,
    occupied_rows,
    write_world,
)

MOUNT = dict(base_top_height='0.169', pedestal_height='0.805', arm_mount_yaw='0')


def test_drive_bridge_has_only_gated_input_and_no_truth_tf():
    config = bridge_config()
    inputs = [row for row in config if row['direction'] == 'ROS_TO_GZ']
    assert [(r['ros_topic_name'], r['gz_topic_name']) for r in inputs] == [
        ('/atom/base/cmd_vel', '/sim/drive')
    ]
    assert [r['gz_topic_name'] for r in config if r['ros_topic_name'] == '/tf'] == ['/sim/tf']
    assert len(config) == len({r['ros_topic_name'] for r in config})
    assert not any(
        'truth' in r['gz_topic_name'] and r['ros_topic_name'] != '/sim/truth' for r in config
    )


def write_map(directory, yaw=0):
    path = directory / 'map.yaml'
    path.write_text(
        yaml.safe_dump(
            dict(image='tiny.pgm', origin=[-1, 2, yaw], occupied_thresh=0.65, resolution=0.1)
        )
    )
    # Top row starts occupied, bottom row ends occupied. Unknown is 205.
    (directory / 'tiny.pgm').write_bytes(b'P5\n3 2\n255\n' + bytes([0, 0, 205, 254, 205, 0]))
    return path


def test_walls_match_map_coordinates(tmp_path):
    first, second = occupied_rows(write_map(tmp_path))
    assert first == pytest.approx((-0.9, 2.15, 0.2, 0.1))
    assert second == pytest.approx((-0.75, 2.05, 0.1, 0.1))


def test_unsupported_map_and_mount_fail_before_launch(tmp_path):
    with pytest.raises(ValueError):
        list(occupied_rows(write_map(tmp_path, yaw=1)))
    for overrides in (dict(base_top_height='0'), dict(arm_mount_yaw='nan')):
        with pytest.raises(ValueError):
            navigation_description({**MOUNT, **overrides})


def test_navigation_model_retains_drive_contacts_and_sensors(tmp_path):
    robot = navigation_description(MOUNT)
    assert not robot.findall('ros2_control')
    assert {j.get('name') for j in robot.findall('joint') if j.get('type') != 'fixed'} == WHEELS
    assert robot.find("link[@name='gripper_tcp']") is not None
    model = convert_model(robot, tmp_path)
    assert {j.get('name') for j in model.findall('joint')} == WHEELS
    assert model.findtext("plugin[@name='gz::sim::systems::DiffDrive']/topic") == '/sim/drive'
    for name in ('left_wheel', 'right_wheel'):
        wheel = model.find(f"link[@name='{name}']")
        assert float(wheel.findtext('inertial/mass')) == pytest.approx(2)
        assert wheel.find('collision/geometry/cylinder') is not None
    base = model.find("link[@name='base_link']")
    assert float(base.findtext('inertial/mass')) > 55
    assert len(base.findall('collision/geometry/sphere')) == 4
    assert {s.findtext('topic') for s in base.findall('sensor')} == {
        '/sim/scan',
        '/sim/scan_low',
        '/sim/imu',
    }
    world = ET.parse(write_world(model, write_map(tmp_path), tmp_path)).find('world')
    assert len(world.findall("model[@name='map']/link/collision")) == 3


@pytest.mark.parametrize(
    'overrides,reason',
    [
        ({'use_sim_time': 'false'}, 'Gazebo requires'),
        ({'gripper': 'true'}, 'Physical gripper requires'),
        ({'backend': 'fake'}, 'Ideal fake fixture'),
        ({'backend': 'review', 'navigation': 'true'}, 'Nav2 requires'),
    ],
)
def test_incompatible_backends_rejected_before_launch(overrides, reason):
    from pathlib import Path
    import runpy

    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update(
        MOUNT, backend='gazebo', use_sim_time='true', gripper='false', navigation='false'
    )
    context.launch_configurations.update(overrides)
    launch = Path(__file__).resolve().parents[1] / 'launch/mobile.launch.py'
    with pytest.raises(ValueError, match=reason):
        runpy.run_path(str(launch))['setup'](context)

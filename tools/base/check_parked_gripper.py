#!/usr/bin/env python3
"""Static Gazebo inspection of the current mobile ATOM assembly. No motion clients."""
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import cv2
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node
import numpy as np
import xacro

from atom_base.simulation import convert_model, navigation_description

OUT = Path('/results')
MESHES = {
    'gripper_base': 'base.stl',
    'left_finger': 'left_finger.stl',
    'right_finger': 'right_finger.stl',
    'camera_bracket': 'mount/camera_bracket.stl',
    'esp32_bracket': 'mount/esp32_bracket.stl',
    'flange_adapter': 'mount/flange_adapter.stl',
}
VIEWS = {
    'assembly': ((1.95, 1.72, 1.48), (0, 0, .91), .87),
    'fingers': ((.27, -.39, 1.045), (.15, -.005, 1.073), .78),
    'tool': ((.39, .37, 1.125), (.15, .01, 1.075), .77),
}


def inspect():
    share = Path(get_package_share_directory('atom_mobile_description'))
    source = share / 'urdf/atom_mobile.urdf.xacro'
    xml = xacro.process_file(str(source)).toxml()
    robot = ET.fromstring(xml)
    assert 'xarm_gripper_base_link' not in xml and 'wrist_camera_link' not in xml
    joints = {j.get('name'): j for j in robot.findall('joint')}
    assert joints['tool_flange_joint'].find('parent').get('link') == 'link_eef'
    assert joints['gripper_mount_joint'].find('parent').get('link') == 'tool_flange'
    for name, axis in [('left_finger_joint', '1 0 0'), ('right_finger_joint', '-1 0 0')]:
        joint = joints[name]
        assert joint.get('type') == 'prismatic'
        assert joint.find('axis').get('xyz') == axis
        assert joint.find('parent').get('link') == 'gripper_base'
    assert joints['right_finger_joint'].find('mimic').get('joint') == 'left_finger_joint'
    assert robot.find("link[@name='d435i_body']/collision/geometry/box") is not None
    for name, mesh in MESHES.items():
        link = robot.find(f"link[@name='{name}']")
        assert link.find('collision') is not None
        uri = link.find('visual/geometry/mesh').get('filename')
        assert uri == 'package://atom_gripper_description/meshes/generated/' + mesh
    # Read the integration branch defaults instead of overriding the deck.
    def origin(name, key='xyz'):
        return np.fromstring(joints[name].find('origin').get(key, '0 0 0'), sep=' ')

    deck = origin('base_top_joint')[2]
    stand = origin('pedestal_joint')[2] + origin('arm_mount_joint')[2]
    mount = dict(base_top_height=str(deck), pedestal_height=str(stand),
                 arm_mount_yaw=str(origin('world_joint', 'rpy')[2]))
    # Diagnostic for this centred, axis-aligned review envelope only.
    pedestal = robot.find("link[@name='arm_pedestal']")
    assert pedestal.find('collision/origin') is None
    assert np.allclose(origin('pedestal_joint')[:2], 0)
    box = np.fromstring(pedestal.find('collision/geometry/box').get('size'), sep=' ')
    assert np.isclose(box[2], stand)
    pillar_edges = []
    for visual in pedestal.findall('visual'):
        size = np.fromstring(visual.find('geometry/box').get('size'), sep=' ')
        if np.isclose(size[2], stand):
            x = float(visual.find('origin').get('xyz').split()[0])
            pillar_edges.append(abs(x) - size[0]/2)
    assert len(pillar_edges) == 4
    diagnostics = {}
    for side in ('left', 'right'):
        wheel = side + '_wheel'
        shape = robot.find(f"link[@name='{wheel}']/collision/geometry/cylinder")
        assert np.allclose(origin(wheel + '_joint', 'rpy'), [math.pi/2, 0, 0])
        x, y, z = origin(wheel + '_joint')
        radius = float(shape.get('radius'))
        half = float(shape.get('length'))/2
        assert abs(y) >= box[1]/2 and half < abs(y)
        diagnostics[wheel] = dict(
            wheel_x_mm=round(1000*x, 4),
            wheel_top_minus_deck_mm=round(1000*(z+radius-deck), 4),
            box_y_overlap_mm=round(1000*max(0, box[1]/2-abs(y)+half), 4),
            visual_post_x_gap_mm=round(1000*(min(pillar_edges)-abs(x)-radius), 4),
        )
    fixed = navigation_description(mount)
    model = convert_model(fixed, OUT)
    assets = {}
    paths = [Path(uri.text.removeprefix('file://')).resolve()
             for uri in model.findall('.//visual/geometry/mesh/uri')]
    for name, mesh in MESHES.items():
        expected = Path('/workspace/ros2_ws/src/atom_gripper_description/meshes/generated') / mesh
        assert paths.count(expected) == 1, name
        data = expected.read_bytes()
        assert not data.startswith(b'version https://git-lfs') and len(data) > 84
        assets[name] = hashlib.sha256(data).hexdigest()
    assert all(model.find(f"frame[@name='{link}']") is not None
               for link in [*MESHES, 'gripper_tcp', 'd435i_body'])
    assert all(fixed.find(f"joint[@name='{side}_finger_joint']").get('type') == 'fixed'
               for side in ('left', 'right'))
    return model, dict(mesh_sha256=assets, mounting=mount, wheel_review=diagnostics,
                       scope='Static navigation payload only',
                       finger_control=False, wrist_sensor=False)


def world_for(model):
    # Keep all collision geometry. Immobilise this inspection copy only.
    model.find('pose').text = '0 0 0 0 0 0'
    for plugin in model.findall('plugin'):
        model.remove(plugin)
    ET.SubElement(model, 'static').text = 'true'
    sdf = ET.fromstring("""<sdf version="1.10"><world name="review">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.68 0.68 0.7 1</ambient><background>0.86 0.90 0.94 1</background></scene>
    <light name="key" type="directional"><direction>-0.5 -0.75 -1</direction>
      <diffuse>0.78 0.76 0.72 1</diffuse><cast_shadows>true</cast_shadows></light>
    </world></sdf>""")
    world = sdf.find('world')
    world.append(model)
    for name, (eye, aim, fov) in VIEWS.items():
        x, y, z = np.subtract(aim, eye)
        pose = (*eye, 0, -math.atan2(z, math.hypot(x, y)), math.atan2(y, x))
        world.append(ET.fromstring(f"""<model name="{name}"><static>true</static>
        <pose>{' '.join(map(str,pose))}</pose><link name="observer">
        <sensor name="{name}" type="camera"><topic>/review/{name}</topic>
        <update_rate>2</update_rate><always_on>true</always_on>
        <camera><horizontal_fov>{fov}</horizontal_fov>
        <image><width>960</width><height>840</height><format>R8G8B8</format></image>
        <clip><near>0.02</near><far>8</far></clip></camera></sensor></link></model>"""))
    path = OUT / 'review.sdf'
    ET.ElementTree(sdf).write(path, encoding='unicode')
    return path


def capture(path):
    node = Node()
    frames = {}

    def receiver(name):
        def receive(msg):
            stamp = msg.header.stamp
            t = stamp.sec * 10**9 + stamp.nsec
            if t < 500000000:
                return
            fmt = Image.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type
            assert fmt.values_by_number[msg.pixel_format_type].name == 'RGB_INT8'
            data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            rgb = data[:, :msg.width*3].reshape(msg.height, msg.width, 3)
            if rgb.std(axis=(0, 1)).mean() > 5:
                frames.setdefault(t, {})[name] = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        return receive

    callbacks = {name: receiver(name) for name in VIEWS}
    for name, cb in callbacks.items():
        if not node.subscribe(Image, '/review/' + name, cb):
            raise RuntimeError(name)
    with (OUT/'gazebo.log').open('w') as log:
        proc = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', str(path)],
                                start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 100
            while time.monotonic() < deadline and proc.poll() is None:
                for t, pair in list(frames.items()):
                    if set(pair) == set(VIEWS):
                        for name, image in pair.items():
                            if not cv2.imwrite(str(OUT / f'{name}.png'), image):
                                raise IOError(name)
                        return t
                time.sleep(.15)
            raise RuntimeError('Missing Gazebo frames. Inspect gazebo.log')
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=10)


if __name__ == '__main__':
    if not __debug__ or not Path('/.dockerenv').exists() or any(
        p.parent.name != 'lo' and int(p.read_text(), 16) & 1
        for p in Path('/sys/class/net').glob('*/flags')
    ):
        raise RuntimeError('Use isolated Docker --network none with assertions enabled')
    model, report = inspect()
    report['image_time_ns'] = capture(world_for(model))
    (OUT / 'inspection.json').write_text(json.dumps(report, indent=2) + '\n')
    print(report)

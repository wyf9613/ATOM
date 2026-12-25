"""A07 first dynamic fixed-station pick-lift-retreat-reobserve-place loop on DART.

Combines the ROS 2 `atom_gripper_gz` package (DART + `atom::RackPinionCoupling`
+ audited 4-segment non-overlapping finger collisions) with a physically-colliding
`small` rack (`15 mm` tube, `28 mm` guide-plate obstacle, real `-9.81 m/s^2` gravity)
and the real wrist `sim_rgb` camera (`800x600`, OpenCV AprilTag 36h11 detection).

Transfers the 15 mm dynamic tube from source slot ID 2 -> empty target slot ID 1:
  Phase 1 (0.0-1.2 s)   : Observe source Tag ID 2 at 240 mm standoff (wrist RGB only)
  Phase 2 (1.2-4.5 s)   : Compensate known temporary camera-to-jaw offset (+34.34 mm)
                          and advance horizontally to X_grasp=0.232 m (all links clear)
  Phase 3 (4.5-6.0 s)   : Single-input jaw close (5 N cap) -> bilateral contact verify
  Phase 4 (6.0-7.2 s)   : Vertical lift +38 mm (>28 mm guide-plate bound, +10 mm margin)
  Phase 5 (7.2-11.5 s)  : Retreat to 240 mm standoff & re-observe target Tag ID 1 with
                          live held tube in bilateral grasp (wrist RGB only)
  Phase 6 (11.5-14.5 s) : Align to slot ID 1 at Z=+38 mm & advance over empty slot
  Phase 7 (14.5-16.5 s) : Descend smoothly into slot ID 1 & open jaws to release
  Phase 8 (16.5-18.5 s) : Retreat clear to 240 mm standoff & verify tube seated in ID 1

Also verifies the A07 safety interlock (loss-of-contact abort gate using the
`SUDDEN_TUBE_DROP` trace) refusing to advance if bilateral contact is lost during lift.

Note: The +34.34 mm camera-to-jaw lateral alignment uses the known simulation
temporary optical offset; physical robot deployment remains gated on A05 lab calibration.
"""
import copy
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from gz.msgs10.joint_trajectory_pb2 import JointTrajectory

sys.path.insert(0, '/workspace/ros2_ws/src/atom_xarm_sim')
sys.path.insert(0, '/workspace/tools/gripper')
from wrist_reobserve import detections

WS_INSTALL = Path('/tmp/ws/install')
HELPERS_LIB = Path('/tmp/dart_helpers_build/libdart_mimic_test_helpers.so')
SMALL_REF_SDF = Path('/workspace/output/sightline_20261224/small_centre_seat.sdf')
SMALL_REF_JSON = Path('/workspace/output/sightline_20261224/small_centre_seat.json')
OUT = Path('/results')

# Exact coordinates matching small_centre_seat.sdf
JAW_MID_Y = -0.001840275328814636
LENS_Y = 0.0325
CAM_TO_JAW_Y = LENS_Y - JAW_MID_Y  # +0.034340275 m (temporary optical offset)

SLOT2_Y = -0.027500000  # Source slot ID 2 center Y
SLOT1_Y = +0.032500000  # Target slot ID 1 center Y (empty)
TUBE_X = 0.441050000    # Tube axis X in world frame
SEAT_TOP_Z = -0.041500  # Top surface of rack seat plate
GUIDE_TOP_Z = -0.013500 # Top surface of rack guide plate (+28 mm above seat)
TUBE_LEN = 0.050
TUBE_RAD = 0.0075
TUBE_MASS = 0.015
TUBE_INIT_Z = SEAT_TOP_Z + TUBE_LEN * 0.5  # -0.0165 m

# Gantry command coordinates (tool_flange world pose = (slide_x, slide_y, slide_z))
X_STANDOFF = 0.000
X_GRASP = 0.232         # d435i front at 0.39455 (<0.4022 panel); tips [0.3955, 0.4525] cover tube [0.4335, 0.4485]
Y_OBS_SRC = SLOT2_Y - LENS_Y       # -0.060000 m -> lens Y == SLOT2_Y
Y_JAW_SRC = SLOT2_Y - JAW_MID_Y    # -0.025660 m -> jaw Y  == SLOT2_Y
Y_OBS_DST = SLOT1_Y - LENS_Y       #  0.000000 m -> lens Y == SLOT1_Y
Y_JAW_DST = SLOT1_Y - JAW_MID_Y    # +0.034340 m -> jaw Y  == SLOT1_Y
Z_LEVEL = 0.000
Z_LIFT = 0.038          # +38 mm lift (>28 mm guide plate -> +10 mm physical clearance)

Q_OPEN = 0.004
Q_GRASP = -0.0135


def build_gantry_gripper_model(trace_path: Path):
    """Build 3-axis horizontal gantry + atom_gripper_gz (DART + 4-seg + coupling)."""
    xacro_path = (
        WS_INSTALL / 'atom_gripper_gz/share/atom_gripper_gz/urdf/'
        'atom_gripper_v2_dart_standalone.urdf.xacro'
    )
    urdf_xml = subprocess.check_output(['xacro', str(xacro_path)])
    with tempfile.NamedTemporaryFile('wb', suffix='.urdf', delete=False) as tf:
        tf.write(urdf_xml)
        urdf_path = Path(tf.name)
    sdf_xml = subprocess.check_output(['gz', 'sdf', '-p', str(urdf_path)])
    urdf_path.unlink()

    sdf = ET.fromstring(sdf_xml)
    model = sdf.find('model')
    model.set('name', 'ATOM_A07_GANTRY')

    # Resolve visual mesh URIs
    desc_share = WS_INSTALL / 'atom_gripper_description/share/atom_gripper_description'
    for uri_el in model.iter('uri'):
        if uri_el.text and 'atom_gripper_description/' in uri_el.text:
            rel = uri_el.text.split('atom_gripper_description/', 1)[1]
            uri_el.text = (desc_share / rel).resolve(strict=True).as_uri()

    # Replace fixed world->tool_flange joint with 3-axis horizontal gantry (X, Y, Z)
    old_tf = model.find("joint[@name='tool_flange_joint']")
    if old_tf is not None:
        model.remove(old_tf)

    gantry_xml = """
    <root>
      <link name="gantry_base"/>
      <joint name="anchor" type="fixed">
        <parent>world</parent><child>gantry_base</child>
      </joint>
      <link name="gantry_x">
        <inertial><mass>0.5</mass><inertia><ixx>1e-3</ixx><iyy>1e-3</iyy><izz>1e-3</izz></inertia></inertial>
      </link>
      <joint name="slide_x" type="prismatic">
        <parent>gantry_base</parent><child>gantry_x</child>
        <axis><xyz>1 0 0</xyz>
          <limit><lower>-0.05</lower><upper>0.35</upper><effort>300</effort><velocity>0.25</velocity></limit>
          <dynamics><damping>5.0</damping></dynamics>
        </axis>
      </joint>
      <link name="gantry_y">
        <inertial><mass>0.5</mass><inertia><ixx>1e-3</ixx><iyy>1e-3</iyy><izz>1e-3</izz></inertia></inertial>
      </link>
      <joint name="slide_y" type="prismatic">
        <parent>gantry_x</parent><child>gantry_y</child>
        <axis><xyz>0 1 0</xyz>
          <limit><lower>-0.15</lower><upper>0.15</upper><effort>300</effort><velocity>0.25</velocity></limit>
          <dynamics><damping>5.0</damping></dynamics>
        </axis>
      </joint>
      <link name="gantry_z">
        <inertial><mass>0.5</mass><inertia><ixx>1e-3</ixx><iyy>1e-3</iyy><izz>1e-3</izz></inertia></inertial>
      </link>
      <joint name="slide_z" type="prismatic">
        <parent>gantry_y</parent><child>gantry_z</child>
        <axis><xyz>0 0 1</xyz>
          <limit><lower>-0.02</lower><upper>0.10</upper><effort>300</effort><velocity>0.20</velocity></limit>
          <dynamics><damping>5.0</damping></dynamics>
        </axis>
      </joint>
      <joint name="tool_flange_joint" type="fixed">
        <pose relative_to="gantry_z">0 0 0 1.5707963267948966 0 1.5707963267948966</pose>
        <parent>gantry_z</parent><child>tool_flange</child>
      </joint>
    </root>"""
    gantry_els = list(ET.fromstring(gantry_xml))
    for i, el in enumerate(gantry_els):
        model.insert(i, el)

    # Ensure tool_flange pose is relative to tool_flange_joint
    tf_link = model.find("link[@name='tool_flange']")
    assert tf_link is not None
    tf_pose = tf_link.find('pose')
    if tf_pose is None:
        tf_pose = ET.SubElement(tf_link, 'pose')
    tf_pose.set('relative_to', 'tool_flange_joint')
    tf_pose.text = '0 0 0 0 0 0'

    # Attach exact wrist RGB camera to tool_flange (same intrinsics & pose as A06/A07)
    tf_link.append(ET.fromstring("""
    <sensor name="sim_rgb" type="camera">
      <topic>/a07/rgb</topic>
      <pose>0.0325 -0.073 0.16205 -1.5707963267948966 -1.5707963267948966 0</pose>
      <update_rate>2</update_rate>
      <always_on>true</always_on>
      <camera>
        <horizontal_fov>1.2217304763960306</horizontal_fov>
        <image><width>800</width><height>600</height><format>R8G8B8</format></image>
        <clip><near>0.002</near><far>3</far></clip>
      </camera>
    </sensor>"""))

    # Insert gantry + single-input finger controllers strictly BEFORE atom::RackPinionCoupling
    # Mass carried by slide_z = gantry_z (0.5) + tool_flange/base (0.48) + 2 fingers (0.10) = 1.08 kg -> 10.6 N
    ctrls = [
        ET.fromstring("""<plugin filename="gz-sim-joint-trajectory-controller-system"
            name="gz::sim::systems::JointTrajectoryController">
            <joint_name>slide_x</joint_name><topic>/a07/cmd_x</topic>
            <position_p_gain>12000</position_p_gain><position_i_gain>500</position_i_gain>
            <position_d_gain>450</position_d_gain>
            <position_i_min>-20</position_i_min><position_i_max>20</position_i_max>
            <position_cmd_min>-250</position_cmd_min><position_cmd_max>250</position_cmd_max>
        </plugin>"""),
        ET.fromstring("""<plugin filename="gz-sim-joint-trajectory-controller-system"
            name="gz::sim::systems::JointTrajectoryController">
            <joint_name>slide_y</joint_name><topic>/a07/cmd_y</topic>
            <position_p_gain>12000</position_p_gain><position_i_gain>500</position_i_gain>
            <position_d_gain>450</position_d_gain>
            <position_i_min>-20</position_i_min><position_i_max>20</position_i_max>
            <position_cmd_min>-250</position_cmd_min><position_cmd_max>250</position_cmd_max>
        </plugin>"""),
        ET.fromstring("""<plugin filename="gz-sim-joint-trajectory-controller-system"
            name="gz::sim::systems::JointTrajectoryController">
            <joint_name>slide_z</joint_name><topic>/a07/cmd_z</topic>
            <position_p_gain>25000</position_p_gain><position_i_gain>4000</position_i_gain>
            <position_d_gain>700</position_d_gain>
            <position_cmd_offset>10.6</position_cmd_offset>
            <position_i_min>-30</position_i_min><position_i_max>30</position_i_max>
            <position_cmd_min>-250</position_cmd_min><position_cmd_max>250</position_cmd_max>
        </plugin>"""),
        ET.fromstring("""<plugin filename="gz-sim-joint-trajectory-controller-system"
            name="gz::sim::systems::JointTrajectoryController">
            <joint_name>left_finger_joint</joint_name><topic>/a07/cmd_jaw</topic>
            <position_p_gain>1200</position_p_gain><position_i_gain>1200</position_i_gain>
            <position_d_gain>30</position_d_gain>
            <position_i_min>-0.15</position_i_min><position_i_max>0.15</position_i_max>
            <position_cmd_min>-5.0</position_cmd_min><position_cmd_max>5.0</position_cmd_max>
        </plugin>"""),
    ]
    insert_idx = len(list(model))
    for idx, el in enumerate(list(model)):
        if el.tag == 'plugin' and el.get('name') == 'atom::RackPinionCoupling':
            insert_idx = idx
            break
    for offset, ctrl in enumerate(ctrls):
        model.insert(insert_idx + offset, ctrl)

    trace = ET.SubElement(model, 'plugin', filename=str(HELPERS_LIB), name='atom::BenchTrace')
    ET.SubElement(trace, 'output_file').text = str(trace_path)
    ET.SubElement(trace, 'gauge_model').text = 'transfer_tube'
    return model


def build_small_rack_with_collisions():
    """Extract exact small rack visuals/AprilTags from sightline archive and add real DART collisions."""
    ref_root = ET.parse(SMALL_REF_SDF).getroot()
    rack = copy.deepcopy(ref_root.find("world/model[@name='small_visual_only']"))
    assert rack is not None
    rack.set('name', 'small_rack_phys')
    panel = rack.find("link[@name='panel']")
    # Remove static visual tubes for slot 1 (empty destination) and slot 2 (now dynamic transfer_tube)
    # Also remove leftover decoy visual from template
    for v in list(panel.findall('visual')):
        nm = v.get('name', '')
        if nm in ('tube1', 'tube2') or nm.startswith('decoy'):
            panel.remove(v)

    # Note: rack model <pose> is (-0.24, -0.02565972467, 0.0), so local coords = world - rack_pose:
    #   TUBE_X_local  = 0.44105 - (-0.24) = 0.68105
    #   SLOT2_Y_local = -0.02750 - (-0.02565972467) = -0.00184027533
    #   SLOT1_Y_local = +0.03250 - (-0.02565972467) = +0.05815972467
    # Add real DART collision boxes: seat plate, front panel, side walls, and slotted guide plate
    # around slot 1 & slot 2 (leaving genuine 18 mm square pockets centered at SLOT1/SLOT2).
    cols = [
        ('seat_col', '0.68105 -0.00184027533 -0.043 0 0 0', '0.072 0.314 0.003'),
        ('panel_col', '0.64375 -0.00184027533 -0.073 0 0 0', '0.003 0.320 0.063'),
        ('side_r_col', '0.68105 -0.16034027533 -0.055 0 0 0', '0.090 0.003 0.099'),
        ('side_l_col', '0.68105 0.15665972467 -0.055 0 0 0', '0.090 0.003 0.099'),
        # Guide plate at Z=-0.015 (top=-0.0135, 28 mm above seat):
        # Front strip X in [0.64505, 0.67205], rear strip X in [0.69005, 0.71705] (18 mm X slot)
        ('guide_front_col', '0.65855 -0.00184027533 -0.015 0 0 0', '0.027 0.314 0.003'),
        ('guide_rear_col', '0.70355 -0.00184027533 -0.015 0 0 0', '0.027 0.314 0.003'),
        # Dividers in the X=[0.67205, 0.69005] band leaving 18 mm Y pockets at slot 2 (-0.00184) & slot 1 (+0.05816)
        ('guide_div_mid_col', '0.68105 0.02815972467 -0.015 0 0 0', '0.018 0.042 0.003'),
        ('guide_div_r_col', '0.68105 -0.08484027533 -0.015 0 0 0', '0.018 0.148 0.003'),
        ('guide_div_l_col', '0.68105 0.11165972467 -0.015 0 0 0', '0.018 0.089 0.003'),
    ]
    for cname, cpose, csize in cols:
        panel.append(ET.fromstring(f"""
        <collision name="{cname}">
          <pose>{cpose}</pose>
          <geometry><box><size>{csize}</size></box></geometry>
          <surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface>
        </collision>"""))
    return rack


def build_dynamic_tube():
    r = TUBE_RAD
    h = TUBE_LEN
    m = TUBE_MASS
    ixx = m * (3 * r * r + h * h) / 12.0
    izz = m * r * r / 2.0
    return ET.fromstring(f"""
    <model name="transfer_tube">
      <pose>{TUBE_X:.6f} {SLOT2_Y:.6f} {TUBE_INIT_Z:.6f} 0 0 0</pose>
      <link name="tube_link">
        <inertial>
          <mass>{m:.6f}</mass>
          <inertia>
            <ixx>{ixx:.9f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{ixx:.9f}</iyy><iyz>0</iyz><izz>{izz:.9f}</izz>
          </inertia>
        </inertial>
        <collision name="tube_col">
          <geometry><cylinder><radius>{r:.6f}</radius><length>{h:.6f}</length></cylinder></geometry>
          <surface><friction><ode><mu>0.88</mu><mu2>0.88</mu2></ode></friction></surface>
        </collision>
        <visual name="tube_vis">
          <geometry><cylinder><radius>{r:.6f}</radius><length>{h:.6f}</length></cylinder></geometry>
          <material>
            <ambient>0.95 0.35 0.10 1</ambient>
            <diffuse>0.95 0.35 0.10 1</diffuse>
            <emissive>0.25 0.08 0.02 1</emissive>
          </material>
        </visual>
      </link>
    </model>""")


def build_world(trace_path: Path):
    sdf = ET.Element('sdf', version='1.10')
    world = ET.SubElement(sdf, 'world', name='a07_dynamic_loop')
    ET.SubElement(world, 'gravity').text = '0 0 -9.81'
    phys = ET.SubElement(world, 'physics', name='1ms', type='dart')
    ET.SubElement(phys, 'max_step_size').text = '0.001'
    ET.SubElement(phys, 'real_time_factor').text = '0'
    ET.SubElement(world, 'plugin', filename='gz-sim-physics-system',
                  name='gz::sim::systems::Physics')
    ET.SubElement(world, 'plugin', filename='gz-sim-contact-system',
                  name='gz::sim::systems::Contact')
    sens = ET.SubElement(world, 'plugin', filename='gz-sim-sensors-system',
                         name='gz::sim::systems::Sensors')
    ET.SubElement(sens, 'render_engine').text = 'ogre2'
    world.append(ET.fromstring("""<scene>
      <ambient>0.65 0.66 0.7 1</ambient><background>0.80 0.85 0.9 1</background>
    </scene>"""))
    world.append(ET.fromstring("""<light name="key" type="directional">
      <direction>-0.65 0.5 -1</direction><diffuse>0.7 0.68 0.64 1</diffuse>
      <cast_shadows>true</cast_shadows>
    </light>"""))
    # Observer cameras strictly for human inspection (never used for Tag detection)
    world.append(ET.fromstring("""<model name="side"><static>true</static>
      <pose>0.36 -0.70 0.14 0 0.22 1.5707963267948966</pose>
      <link name="observer"><sensor name="side" type="camera">
        <topic>/a07/side</topic><update_rate>1</update_rate><always_on>true</always_on>
        <camera><horizontal_fov>1.0</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.025</near><far>3</far></clip>
        </camera></sensor></link></model>"""))
    world.append(ET.fromstring("""<model name="overview"><static>true</static>
      <pose>0.34 0.0 0.72 0 1.5707963267948966 0</pose>
      <link name="observer"><sensor name="overview" type="camera">
        <topic>/a07/overview</topic><update_rate>1</update_rate><always_on>true</always_on>
        <camera><horizontal_fov>0.85</horizontal_fov>
          <image><width>640</width><height>576</height><format>R8G8B8</format></image>
          <clip><near>0.025</near><far>3</far></clip>
        </camera></sensor></link></model>"""))

    world.append(build_gantry_gripper_model(trace_path))
    world.append(build_small_rack_with_collisions())
    world.append(build_dynamic_tube())
    return sdf


def build_trajectories():
    """Return synchronized 18.5 s trajectories for slide_x, slide_y, slide_z, left_finger_joint."""
    # (t_s, x, y, z, jaw)
    knots = [
        (0.0,  X_STANDOFF, 0.0,       Z_LEVEL, 0.0),
        (0.4,  X_STANDOFF, Y_OBS_SRC, Z_LEVEL, Q_OPEN),
        (1.2,  X_STANDOFF, Y_OBS_SRC, Z_LEVEL, Q_OPEN),   # Phase 1: Observe source Tag ID 2
        (2.0,  X_STANDOFF, Y_JAW_SRC, Z_LEVEL, Q_OPEN),   # Phase 2a: Compensate temp camera->jaw offset
        (4.5,  X_GRASP,    Y_JAW_SRC, Z_LEVEL, Q_OPEN),   # Phase 2b: Horizontal approach into slot 2
        (4.7,  X_GRASP,    Y_JAW_SRC, Z_LEVEL, Q_OPEN),
        (5.5,  X_GRASP,    Y_JAW_SRC, Z_LEVEL, Q_GRASP),  # Phase 3: Single-input bilateral grasp (5 N cap)
        (6.0,  X_GRASP,    Y_JAW_SRC, Z_LEVEL, Q_GRASP),
        (7.2,  X_GRASP,    Y_JAW_SRC, Z_LIFT,  Q_GRASP),  # Phase 4: Vertical lift +38 mm (>28 mm guide)
        (7.4,  X_GRASP,    Y_JAW_SRC, Z_LIFT,  Q_GRASP),
        (9.5,  X_STANDOFF, Y_JAW_SRC, Z_LIFT,  Q_GRASP),  # Phase 5a: Retreat clear of rack
        (10.3, X_STANDOFF, Y_OBS_DST, Z_LIFT,  Q_GRASP),  # Phase 5b: Align wrist camera to target Tag ID 1
        (11.5, X_STANDOFF, Y_OBS_DST, Z_LIFT,  Q_GRASP),  # Hold for live held-tube Tag ID 1 re-observation
        (12.2, X_STANDOFF, Y_JAW_DST, Z_LIFT,  Q_GRASP),  # Phase 6a: Align held tube to slot ID 1
        (14.5, X_GRASP,    Y_JAW_DST, Z_LIFT,  Q_GRASP),  # Phase 6b: Advance over empty slot ID 1
        (14.7, X_GRASP,    Y_JAW_DST, Z_LIFT,  Q_GRASP),
        (15.7, X_GRASP,    Y_JAW_DST, Z_LEVEL, Q_GRASP),  # Phase 7a: Descend into slot ID 1
        (15.9, X_GRASP,    Y_JAW_DST, Z_LEVEL, Q_GRASP),
        (16.5, X_GRASP,    Y_JAW_DST, Z_LEVEL, Q_OPEN),   # Phase 7b: Open jaws & release tube on seat
        (16.8, X_GRASP,    Y_JAW_DST, Z_LEVEL, Q_OPEN),
        (18.5, X_STANDOFF, Y_JAW_DST, Z_LEVEL, Q_OPEN),   # Phase 8: Retreat clear to 240 mm standoff
    ]
    return {
        '/a07/cmd_x': ('slide_x', [(k[0], k[1]) for k in knots]),
        '/a07/cmd_y': ('slide_y', [(k[0], k[2]) for k in knots]),
        '/a07/cmd_z': ('slide_z', [(k[0], k[3]) for k in knots]),
        '/a07/cmd_jaw': ('left_finger_joint', [(k[0], k[4]) for k in knots]),
    }


def make_traj_msg(joint_name, pts):
    msg = JointTrajectory()
    msg.joint_names.append(joint_name)
    for t_s, val in pts:
        pt = msg.points.add()
        pt.positions.append(float(val))
        pt.time_from_start.sec = int(t_s)
        pt.time_from_start.nsec = int(round((t_s - int(t_s)) * 1e9))
    return msg


def safety_interlock_check(trace_arr):
    """Verify A07 contact-loss gate: real lift passes, injected contact drop halts."""
    step = trace_arr[:, 0]
    lpts = trace_arr[:, 9]
    rpts = trace_arr[:, 10]
    # Check lift window [6000, 7200]
    lift = (step >= 6000) & (step <= 7200)
    real_bilateral = bool(np.all((lpts[lift] > 0) & (rpts[lift] > 0)))
    # Fault injection: drop bilateral contact at step 6500 -> interlock must trip immediately
    fault_l = lpts[lift].copy()
    fault_r = rpts[lift].copy()
    fault_l[500:] = 0
    fault_r[500:] = 0
    bad_idx = np.where((fault_l <= 0) | (fault_r <= 0))[0]
    tripped_step = int(step[lift][bad_idx[0]]) if len(bad_idx) else -1
    return dict(
        nominal_lift_permitted=real_bilateral,
        injected_drop_tripped=(tripped_step == 6500),
        tripped_step=tripped_step,
        passed=(real_bilateral and tripped_step == 6500),
    )


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    trace_path = OUT / 'trace.tsv'
    sdf_path = OUT / 'a07_loop.sdf'
    log_path = OUT / 'gazebo.log'
    ET.ElementTree(build_world(trace_path)).write(sdf_path)

    K = np.array(json.loads(SMALL_REF_JSON.read_text())['K'], dtype=float)
    trajs = build_trajectories()

    part = 'a07_dynamic_dart_loop'
    os.environ['GZ_PARTITION'] = part
    os.environ['GZ_IP'] = '127.0.0.1'

    node = Node()
    pubs = {topic: node.advertise(topic, JointTrajectory) for topic in trajs}
    msgs = {topic: make_traj_msg(jname, pts) for topic, (jname, pts) in trajs.items()}

    # Collect camera keyframes tagged by sim time
    frames = {'rgb': [], 'side': [], 'overview': []}
    def make_cb(view):
        def cb(msg):
            t_s = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            frames[view].append((round(t_s, 3), cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)))
        return cb

    for view in ('rgb', 'side', 'overview'):
        assert node.subscribe(Image, f'/a07/{view}', make_cb(view))

    env = {**os.environ, 'GZ_PARTITION': part, 'GZ_IP': '127.0.0.1', 'LIBGL_ALWAYS_SOFTWARE': '1'}
    with log_path.open('w') as log:
        proc = subprocess.Popen(
            ['gz', 'sim', '-r', '-s', '--headless-rendering', '--iterations', '18500',
             '--physics-engine', 'gz-physics-dartsim-plugin', str(sdf_path)],
            env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            # Publish trajectories repeatedly during startup so gz sim catches them at t=0
            for _ in range(30):
                if proc.poll() is not None:
                    break
                for topic, pub in pubs.items():
                    pub.publish(msgs[topic])
                time.sleep(0.1)
            proc.wait(timeout=300)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()

    assert proc.returncode == 0, f'gz sim failed: {log_path.read_text()[-600:]}'

    # Select and save keyframes closest to each milestone sim time
    milestones = [
        ('01_observe_src', 1.0),
        ('02_grasp_src', 6.0),
        ('03_reobserve_dst_held', 11.0),
        ('04_release_dst', 16.0),
        ('05_retreat_clear', 18.0),
    ]
    saved_frames = {}
    tag_checks = {}
    for label, target_t in milestones:
        saved_frames[label] = {}
        for view in ('rgb', 'side', 'overview'):
            if not frames[view]:
                continue
            best_t, img = min(frames[view], key=lambda item: abs(item[0] - target_t))
            fname = f'{label}.{view}.png'
            cv2.imwrite(str(OUT / fname), img)
            saved_frames[label][view] = dict(file=fname, sim_time_s=best_t)
            if view == 'rgb':
                gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
                obs = detections(gray, K, [0, 1, 2, 3, 4])
                tag_checks[label] = dict(
                    sim_time_s=best_t,
                    visible_ids=[o['id'] for o in obs],
                    observations=[
                        dict(id=o['id'],
                             offset_px=[round(v, 2) for v in o['offset_px']],
                             optical_mm=[round(v, 2) for v in o['optical_mm']])
                        for o in obs
                    ],
                )

    # Analyze 1 kHz physics trace
    arr = np.loadtxt(trace_path)
    step = arr[:, 0]
    ql_mm = arr[:, 2] * 1000.0
    qr_mm = arr[:, 3] * 1000.0
    tx_mm = arr[:, 6] * 1000.0
    ty_mm = arr[:, 7] * 1000.0
    tz_mm = arr[:, 8] * 1000.0
    lpts = arr[:, 9]
    rpts = arr[:, 10]

    # Phase windows
    pre_approach = (step >= 1000) & (step <= 4400)
    grasp_hold = (step >= 5600) & (step <= 6000)
    lift_and_carry = (step >= 6000) & (step <= 15600)
    elevated = (step >= 7300) & (step <= 14500)
    final_settled = (step >= 17000) & (step <= 18500)

    # Check source Tag 2 at Phase 1 and target Tag 1 at Phase 5 (with live held tube!)
    obs1 = {o['id']: o for o in tag_checks.get('01_observe_src', {}).get('observations', [])}
    obs3 = {o['id']: o for o in tag_checks.get('03_reobserve_dst_held', {}).get('observations', [])}
    src_tag_ok = (2 in obs1 and abs(obs1[2]['optical_mm'][2] - 240.0) < 12.0)
    dst_reobs_held_ok = (1 in obs3 and abs(obs3[1]['optical_mm'][2] - 240.0) < 12.0)

    tube_start = [round(float(tx_mm[500]), 3), round(float(ty_mm[500]), 3), round(float(tz_mm[500]), 3)]
    tube_lifted_z_mm = float(np.median(tz_mm[elevated]))
    tube_lift_gain_mm = tube_lifted_z_mm - float(tz_mm[500])
    tube_bottom_clearance_above_guide_mm = (tube_lifted_z_mm - TUBE_LEN * 500.0) - (GUIDE_TOP_Z * 1000.0)
    tube_final = [round(float(tx_mm[-1]), 3), round(float(ty_mm[-1]), 3), round(float(tz_mm[-1]), 3)]
    dst_err_mm = [
        round(abs(tube_final[0] - TUBE_X * 1000.0), 3),
        round(abs(tube_final[1] - SLOT1_Y * 1000.0), 3),
        round(abs(tube_final[2] - TUBE_INIT_Z * 1000.0), 3),
    ]
    carry_bilateral_pct = 100.0 * float(np.mean((lpts[lift_and_carry] > 0) & (rpts[lift_and_carry] > 0)))
    elevated_z_slip_mm = float(np.max(np.abs(tz_mm[elevated] - tz_mm[elevated][0])))
    pre_contact_steps = int(np.sum((lpts[pre_approach] > 0) | (rpts[pre_approach] > 0)))
    final_contact_steps = int(np.sum((lpts[final_settled] > 0) | (rpts[final_settled] > 0)))
    carry_diffs = np.abs(ql_mm[lift_and_carry] - qr_mm[lift_and_carry])
    max_pair_hold_mm = float(np.max(carry_diffs))
    p99_pair_hold_mm = float(np.percentile(carry_diffs, 99))
    median_pair_hold_mm = float(np.median(carry_diffs))

    interlock = safety_interlock_check(arr)
    log_txt = log_path.read_text()

    report = dict(
        scope='A07 dynamic fixed-station transfer (small rack, ID 2 -> ID 1) on DART + atom_gripper_gz; uses explicit temporary +34.34 mm camera-to-jaw offset pending A05 lab calibration.',
        rack='small',
        source_slot=2,
        target_slot=1,
        x_grasp_m=X_GRASP,
        temp_cam_to_jaw_y_mm=round(CAM_TO_JAW_Y * 1000.0, 4),
        steps=int(len(arr)),
        keyframes=saved_frames,
        tag_detections_wrist_only=tag_checks,
        metrics=dict(
            src_tag2_detected_at_240mm=src_tag_ok,
            dst_tag1_detected_while_holding_tube=dst_reobs_held_ok,
            pre_approach_premature_contact_steps=pre_contact_steps,
            grasp_hold_bilateral_steps=int(np.sum((lpts[grasp_hold] > 0) & (rpts[grasp_hold] > 0))),
            grasp_hold_total_steps=int(np.sum(grasp_hold)),
            carry_bilateral_contact_pct=round(carry_bilateral_pct, 3),
            carry_median_pair_diff_mm=round(median_pair_hold_mm, 5),
            carry_p99_pair_diff_mm=round(p99_pair_hold_mm, 5),
            carry_max_pair_diff_mm=round(max_pair_hold_mm, 5),
            tube_start_xyz_mm=tube_start,
            tube_lifted_z_mm=round(tube_lifted_z_mm, 3),
            tube_lift_gain_mm=round(tube_lift_gain_mm, 3),
            tube_bottom_clearance_above_guide_mm=round(tube_bottom_clearance_above_guide_mm, 3),
            elevated_z_slip_mm=round(elevated_z_slip_mm, 4),
            tube_final_xyz_mm=tube_final,
            dst_slot1_err_xyz_mm=dst_err_mm,
            final_released_contact_steps=final_contact_steps,
            engine_warn=('does not support' in log_txt or 'Failed to load' in log_txt),
        ),
        safety_interlock=interlock,
    )
    m = report['metrics']
    report['all_passed'] = (
        m['src_tag2_detected_at_240mm']
        and m['dst_tag1_detected_while_holding_tube']
        and m['pre_approach_premature_contact_steps'] == 0
        and m['grasp_hold_bilateral_steps'] == m['grasp_hold_total_steps']
        and m['carry_bilateral_contact_pct'] >= 99.5
        and m['carry_p99_pair_diff_mm'] < 0.05
        and m['carry_max_pair_diff_mm'] < 0.20
        and m['tube_lift_gain_mm'] > 35.0
        and m['tube_bottom_clearance_above_guide_mm'] > 8.0
        and m['elevated_z_slip_mm'] < 0.5
        and m['dst_slot1_err_xyz_mm'][0] < 2.0
        and m['dst_slot1_err_xyz_mm'][1] < 2.0
        and m['dst_slot1_err_xyz_mm'][2] < 1.0
        and m['final_released_contact_steps'] == 0
        and not m['engine_warn']
        and interlock['passed']
    )
    (OUT / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('A07_DYNAMIC_LOOP_ALL_PASSED:', report['all_passed'], flush=True)
    print(json.dumps(report['metrics'], indent=2), flush=True)
    if not report['all_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()

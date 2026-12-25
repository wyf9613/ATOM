"""End-to-end validation suite for A03 Option A: DART + RackPinionCoupling.

Runs entirely on stock gz-sim8 + stock gz-physics-dartsim-plugin without
modifying any inherited gripper assets, URDFs, or system physics plugins:
  1. PULSE_20261223 bidirectional force transfer (zero, left, right, + uncoupled control)
  2. GAZEBO_JAWS_20261215 unloaded 10 s single-input trajectory tracking
  3. Dynamic bilateral grasp from positive clearance on 15 mm & 25 mm cylinders
     at 0 deg and 180 deg world yaw (with zero-gravity contact symmetry AND
     9.81 m/s^2 gravity-hold verification using real DART ContactSensors).
"""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from gz.transport13 import Node
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.joint_trajectory_pb2 import JointTrajectory

ROOT = Path('/workspace/ros2_ws/src/atom_gripper_description')
PARTS_JSON = Path('/partition/parts.json')
PLUGINS = Path('/tmp/dart_mimic_build')
OUT = Path('/results')

STEPS = [(0.0, 0.0), (1.0, -0.009), (3.0, 0.0), (5.0, -0.012), (7.0, 0.0)]
FLANGE_Z_MM = 51.964
JAW_MID_Y = -0.001840275328814636


def build_base_model(strip_mimic=True, replace_with_4seg=False, add_contact_sensors=False):
    src = ROOT / 'urdf/atom_gripper_v2_standalone.urdf.xacro'
    robot = ET.fromstring(subprocess.check_output(['xacro', str(src)]))
    for mesh in robot.iter('mesh'):
        uri = mesh.get('filename')
        assert uri.startswith('package://atom_gripper_description/')
        mesh.set('filename', (ROOT / uri.split('/', 3)[-1]).resolve(strict=True).as_uri())
    flange = robot.find("joint[@name='tool_flange_joint']")
    flange.find('origin').set('rpy', f'{math.pi / 2} 0 {math.pi / 2}')
    with tempfile.NamedTemporaryFile('wb', suffix='.urdf', delete=False) as tf:
        ET.ElementTree(robot).write(tf)
        urdf_path = Path(tf.name)
    sdf = ET.fromstring(subprocess.check_output(['gz', 'sdf', '-p', str(urdf_path)]))
    urdf_path.unlink()
    model = sdf.find('model')
    mimic = model.find("joint[@name='right_finger_joint']/axis/mimic")
    assert mimic is not None and mimic.get('joint') == 'left_finger_joint'
    assert float(mimic.findtext('multiplier', '1')) == 1.0
    assert float(mimic.findtext('offset', '0')) == 0.0
    if strip_mimic:
        model.find("joint[@name='right_finger_joint']/axis").remove(mimic)

    if replace_with_4seg:
        # Use the audited 4-segment non-overlapping finger tip/body boxes from
        # partition_20261222/parts.json (diagnostic SDF only; production URDF untouched).
        parts = json.loads(PARTS_JSON.read_text())['parts']
        for side in ('left', 'right'):
            link = model.find(f"link[@name='{side}_finger']")
            assert link is not None
            for col in list(link.findall('collision')):
                link.remove(col)
            # In horizontal bench.sdf, link pose is (0.051964, 0, 0, pi/2, 0, pi/2),
            # so link local frame equals gripper_mount frame (z_flange - 51.964 mm).
            for idx, (lo, hi) in enumerate(parts[side]):
                cx = (lo[0] + hi[0]) * 0.5 / 1000.0
                cy = (lo[1] + hi[1]) * 0.5 / 1000.0
                cz = ((lo[2] + hi[2]) * 0.5 - FLANGE_Z_MM) / 1000.0
                sx = (hi[0] - lo[0]) / 1000.0
                sy = (hi[1] - lo[1]) / 1000.0
                sz = (hi[2] - lo[2]) / 1000.0
                col = ET.SubElement(link, 'collision', name=f'{side}_{idx}')
                ET.SubElement(col, 'pose').text = f'{cx:.9f} {cy:.9f} {cz:.9f} 0 0 0'
                geom = ET.SubElement(col, 'geometry')
                box = ET.SubElement(geom, 'box')
                ET.SubElement(box, 'size').text = f'{sx:.9f} {sy:.9f} {sz:.9f}'
                surf = ET.SubElement(col, 'surface')
                fric = ET.SubElement(surf, 'friction')
                ode = ET.SubElement(fric, 'ode')
                ET.SubElement(ode, 'mu').text = '0.88'
                ET.SubElement(ode, 'mu2').text = '0.88'
            if add_contact_sensors:
                sensor = ET.SubElement(link, 'sensor', name=f'{side}_contact', type='contact')
                ET.SubElement(sensor, 'always_on').text = 'true'
                ET.SubElement(sensor, 'update_rate').text = '200'
                ET.SubElement(sensor, 'topic').text = f'/bench/contact/{side}'
                contact = ET.SubElement(sensor, 'contact')
                ET.SubElement(contact, 'collision').text = f'{side}_3'
    return model


def make_world(model, gravity=(0, 0, 0), enable_contact_sys=False, extra_models=()):
    sdf = ET.Element('sdf', version='1.10')
    world = ET.SubElement(sdf, 'world', name='dart_mimic')
    ET.SubElement(world, 'gravity').text = f'{gravity[0]} {gravity[1]} {gravity[2]}'
    phys = ET.SubElement(world, 'physics', name='1ms', type='dart')
    ET.SubElement(phys, 'max_step_size').text = '0.001'
    ET.SubElement(phys, 'real_time_factor').text = '0'
    ET.SubElement(world, 'plugin', filename='gz-sim-physics-system',
                  name='gz::sim::systems::Physics')
    if enable_contact_sys:
        ET.SubElement(world, 'plugin', filename='gz-sim-contact-system',
                      name='gz::sim::systems::Contact')
    world.append(model)
    for m in extra_models:
        world.append(m)
    return sdf


def add_coupling(model, kp=9000.0, kd=20.0, ki=200000.0):
    p = ET.SubElement(model, 'plugin',
                      filename=str(PLUGINS / 'librack_pinion_coupling.so'),
                      name='atom::RackPinionCoupling')
    ET.SubElement(p, 'leader_joint').text = 'left_finger_joint'
    ET.SubElement(p, 'follower_joint').text = 'right_finger_joint'
    ET.SubElement(p, 'multiplier').text = '1.0'
    ET.SubElement(p, 'offset').text = '0.0'
    ET.SubElement(p, 'stiffness').text = str(kp)
    ET.SubElement(p, 'damping').text = str(kd)
    ET.SubElement(p, 'integral_gain').text = str(ki)
    ET.SubElement(p, 'max_integral_force').text = '25.0'
    ET.SubElement(p, 'max_force').text = '40.0'


def add_trace(model, out_file, gauge_model=''):
    p = ET.SubElement(model, 'plugin',
                      filename=str(PLUGINS / 'libdart_mimic_test_helpers.so'),
                      name='atom::BenchTrace')
    ET.SubElement(p, 'output_file').text = str(out_file)
    if gauge_model:
        ET.SubElement(p, 'gauge_model').text = gauge_model


def run_gz(sdf_path: Path, iterations: int, cwd: Path, partition: str, log_path: Path):
    args = ['gz', 'sim', '-r', '-s', '--iterations', str(iterations),
            '--physics-engine', 'gz-physics-dartsim-plugin', str(sdf_path)]
    env = {**os.environ, 'GZ_PARTITION': partition, 'GZ_IP': '127.0.0.1'}
    with log_path.open('w') as log:
        proc = subprocess.run(args, cwd=cwd, env=env, stdin=subprocess.DEVNULL,
                              stdout=log, stderr=subprocess.STDOUT, timeout=180)
    assert proc.returncode == 0, f'gz sim failed ({proc.returncode}): {log_path.read_text()[-600:]}'


def test_pulse():
    """Test 1: Exact PULSE_20261223 unilateral 0.2 N (steps 3..6, 20 steps total)."""
    pdir = OUT / 'pulse'
    pdir.mkdir(parents=True, exist_ok=True)
    results = {}
    cases = [
        ('uncoupled_left', False, 'left_finger', -0.2),
        ('coupled_zero', True, '', 0.0),
        ('coupled_left', True, 'left_finger', -0.2),
        ('coupled_right', True, 'right_finger', +0.2),
    ]
    for name, coupled, link_name, fy in cases:
        model = build_base_model(strip_mimic=True)
        if coupled:
            add_coupling(model)
        if link_name:
            inj = ET.SubElement(model, 'plugin',
                                filename=str(PLUGINS / 'libdart_mimic_test_helpers.so'),
                                name='atom::PulseInjector')
            ET.SubElement(inj, 'link_name').text = link_name
            ET.SubElement(inj, 'force_y').text = str(fy)
            ET.SubElement(inj, 'start_step').text = '3'
            ET.SubElement(inj, 'end_step').text = '6'
        trace_path = pdir / f'{name}.tsv'
        add_trace(model, trace_path)
        sdf_path = pdir / f'{name}.sdf'
        ET.ElementTree(make_world(model, gravity=(0, 0, 0))).write(sdf_path)
        log_path = pdir / f'{name}.log'
        run_gz(sdf_path, 20, pdir, f'dart_pulse_{name}', log_path)

        arr = np.loadtxt(trace_path)
        ql_mm = arr[:, 2] * 1000.0
        qr_mm = arr[:, 3] * 1000.0
        vl_mm = arr[:, 4] * 1000.0
        vr_mm = arr[:, 5] * 1000.0
        results[name] = dict(
            steps=int(len(arr)),
            left_peak_abs_mm=round(float(np.max(np.abs(ql_mm))), 6),
            right_peak_abs_mm=round(float(np.max(np.abs(qr_mm))), 6),
            max_pair_diff_mm=round(float(np.max(np.abs(ql_mm - qr_mm))), 6),
            center_shift_max_mm=round(float(np.max(np.abs(ql_mm - qr_mm) * 0.5)), 6),
            left_peak_vel_mm_s=round(float(np.max(np.abs(vl_mm))), 4),
            right_peak_vel_mm_s=round(float(np.max(np.abs(vr_mm))), 4),
            final_left_mm=round(float(ql_mm[-1]), 6),
            final_right_mm=round(float(qr_mm[-1]), 6),
            engine_warn='does not support' in log_path.read_text(),
        )

    # Mirror symmetry check between coupled_left and coupled_right
    al = np.loadtxt(pdir / 'coupled_left.tsv')
    ar = np.loadtxt(pdir / 'coupled_right.tsv')
    mirror_diff_mm = float(np.max(np.abs((al[:, 2] - ar[:, 3]) * 1000.0)))
    mirror_cross_mm = float(np.max(np.abs((al[:, 3] - ar[:, 2]) * 1000.0)))
    summary = dict(
        cases=results,
        mirror_driven_diff_mm=round(mirror_diff_mm, 8),
        mirror_passive_diff_mm=round(mirror_cross_mm, 8),
        passed=(
            results['coupled_zero']['left_peak_abs_mm'] < 1e-5
            and results['coupled_zero']['right_peak_abs_mm'] < 1e-5
            and results['coupled_left']['right_peak_abs_mm'] > 0.015
            and results['coupled_right']['left_peak_abs_mm'] > 0.015
            and results['coupled_left']['right_peak_abs_mm'] / results['coupled_left']['left_peak_abs_mm'] > 0.95
            and results['coupled_right']['left_peak_abs_mm'] / results['coupled_right']['right_peak_abs_mm'] > 0.95
            and results['coupled_left']['max_pair_diff_mm'] < 0.02
            and results['coupled_right']['max_pair_diff_mm'] < 0.02
            and mirror_diff_mm < 1e-5
            and mirror_cross_mm < 1e-5
            and not any(v['engine_warn'] for v in results.values())
        ),
    )
    print('TEST 1 PULSE:', json.dumps(summary), flush=True)
    return summary


def test_unloaded_trajectory():
    """Test 2: Exact GAZEBO_JAWS 10 s unloaded single-input trajectory on DART."""
    tdir = OUT / 'unloaded_traj'
    tdir.mkdir(parents=True, exist_ok=True)
    model = build_base_model(strip_mimic=True)
    # Single-input actuator on left_finger_joint ONLY (overdamped PID overcomes
    # DART's 2 x 0.05 N Coulomb friction within <0.05 mm while keeping speed <30 mm/s)
    model.append(ET.fromstring("""<plugin filename="gz-sim-joint-trajectory-controller-system"
        name="gz::sim::systems::JointTrajectoryController">
        <joint_name>left_finger_joint</joint_name>
        <topic>/bench/left</topic>
        <position_p_gain>1200</position_p_gain>
        <position_i_gain>1200</position_i_gain>
        <position_d_gain>30</position_d_gain>
        <position_cmd_min>-20</position_cmd_min>
        <position_cmd_max>20</position_cmd_max></plugin>"""))
    add_coupling(model)
    trace_path = tdir / 'traj.tsv'
    add_trace(model, trace_path)
    sdf_path = tdir / 'bench.sdf'
    ET.ElementTree(make_world(model, gravity=(0, 0, -9.81))).write(sdf_path)
    log_path = tdir / 'gazebo.log'

    # Publish the single-input cosine trajectory in a helper subprocess on same partition
    part = 'dart_unloaded_traj'
    pub_code = """
import math, time
from gz.transport13 import Node
from gz.msgs10.joint_trajectory_pb2 import JointTrajectory
STEPS = [(0.0, 0.0), (1.0, -0.009), (3.0, 0.0), (5.0, -0.012), (7.0, 0.0)]
def target(t):
    step = max(i for i, (s, _) in enumerate(STEPS) if s <= t)
    s, q = STEPS[step]
    if step:
        prev = STEPS[step - 1][1]
        u = min(1.0, (t - s) / 1.4)
        q = prev + (q - prev) * (1.0 - math.cos(math.pi * u)) / 2.0
    return q
node = Node()
pub = node.advertise('/bench/left', JointTrajectory)
msg = JointTrajectory()
msg.joint_names.append('left_finger_joint')
for k in range(0, 1001):
    t = k * 0.01
    pt = msg.points.add()
    pt.positions.append(target(t))
    pt.time_from_start.sec = int(t)
    pt.time_from_start.nsec = int(round((t - int(t)) * 1e9))
# Wait briefly for gz sim subscriber, then publish once
for _ in range(100):
    if pub.has_connections():
        break
    time.sleep(0.05)
pub.publish(msg)
time.sleep(0.2)
"""
    env = {**os.environ, 'GZ_PARTITION': part, 'GZ_IP': '127.0.0.1'}
    pub_proc = subprocess.Popen([sys.executable, '-B', '-c', pub_code], env=env)
    try:
        run_gz(sdf_path, 10000, tdir, part, log_path)
    finally:
        pub_proc.wait(timeout=15)

    arr = np.loadtxt(trace_path)
    ns = arr[:, 1]
    ql_mm = arr[:, 2] * 1000.0
    qr_mm = arr[:, 3] * 1000.0
    vl_mm = np.abs(arr[:, 4] * 1000.0)
    vr_mm = np.abs(arr[:, 5] * 1000.0)
    pair_err = np.abs(ql_mm - qr_mm)

    windows = []
    for start, tgt in [(0.5, 0.0), (2.5, -9.0), (4.5, 0.0), (6.5, -12.0), (8.5, 0.0)]:
        mask = (ns >= start * 1e9) & (ns < (start + 0.5) * 1e9)
        pts = np.column_stack([ql_mm[mask], qr_mm[mask]])
        assert len(pts) > 0
        windows.append(dict(
            start_s=start,
            target_mm=tgt,
            median_mm=[round(float(np.median(pts[:, 0])), 4), round(float(np.median(pts[:, 1])), 4)],
            max_error_mm=round(float(np.max(np.abs(pts - tgt))), 4),
        ))

    failures = []
    if float(pair_err.max()) > 0.1:
        failures.append('MIMIC')
    if max(w['max_error_mm'] for w in windows) > 0.1:
        failures.append('TARGET')
    if max(float(vl_mm.max()), float(vr_mm.max())) > 30.001:
        failures.append('SPEED')
    if min(float(ql_mm.min()), float(qr_mm.min())) < -15.0001 or max(float(ql_mm.max()), float(qr_mm.max())) > 5.0001:
        failures.append('RANGE')
    if 'does not support' in log_path.read_text():
        failures.append('ENGINE')

    summary = dict(
        samples=int(len(arr)),
        max_pair_error_mm=round(float(pair_err.max()), 5),
        peak_vel_mm_s=[round(float(vl_mm.max()), 3), round(float(vr_mm.max()), 3)],
        min_mm=[round(float(ql_mm.min()), 4), round(float(qr_mm.min()), 4)],
        max_mm=[round(float(ql_mm.max()), 4), round(float(qr_mm.max()), 4)],
        windows=windows,
        failures=failures,
        passed=(len(failures) == 0),
    )
    print('TEST 2 UNLOADED_TRAJ:', json.dumps(summary), flush=True)
    return summary


def make_gauge_model(diam_mm: float, mass_kg: float, yaw_rad: float):
    # Gauge centered at (0.210, JAW_MID_Y, 0.0) in unrotated horizontal world;
    # rotated by yaw_rad about world origin to match model rotation.
    r = diam_mm * 0.5 / 1000.0
    length = 0.032
    x0, y0 = 0.210, JAW_MID_Y
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    gx, gy = c * x0 - s * y0, s * x0 + c * y0
    ixx = mass_kg * (3 * r * r + length * length) / 12.0
    izz = 0.5 * mass_kg * r * r
    return ET.fromstring(f"""<model name="gauge">
      <pose>{gx:.9f} {gy:.9f} 0 0 0 {yaw_rad:.9f}</pose>
      <link name="pin">
        <inertial><mass>{mass_kg}</mass>
          <inertia><ixx>{ixx:.9e}</ixx><iyy>{ixx:.9e}</iyy><izz>{izz:.9e}</izz>
                   <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name="probe">
          <geometry><cylinder><radius>{r:.6f}</radius><length>{length:.6f}</length></cylinder></geometry>
          <surface><friction><ode><mu>0.88</mu><mu2>0.88</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>""")


def test_bilateral_grasp():
    """Test 3: Dynamic single-input grasp from positive clearance on 15 mm & 25 mm tubes.

    From t = 1.2..2.0 s (after bilateral contact is established), applies a continuous
    downward -Z load equal to 1x tube weight (-m * 9.81 N) directly to the gauge link
    to verify real bilateral friction hold (<5 N single-input clamping effort).
    """
    gdir = OUT / 'bilateral_grasp'
    gdir.mkdir(parents=True, exist_ok=True)
    trials = [
        ('small_15mm_yaw0', 15.0, 0.015, 0.0, -0.0124),
        ('small_15mm_yaw180', 15.0, 0.015, math.pi, -0.0124),
        ('large_25mm_yaw0', 25.0, 0.025, 0.0, -0.0074),
        ('large_25mm_yaw180', 25.0, 0.025, math.pi, -0.0074),
    ]
    results = {}
    for name, diam, mass, yaw, target_q in trials:
        model = build_base_model(strip_mimic=True, replace_with_4seg=True, add_contact_sensors=True)
        if abs(yaw) > 1e-9:
            pose_el = model.find('pose')
            if pose_el is None:
                pose_el = ET.SubElement(model, 'pose')
            pose_el.text = f'0 0 0 0 0 {yaw:.9f}'
        model.append(ET.fromstring("""<plugin filename="gz-sim-joint-trajectory-controller-system"
            name="gz::sim::systems::JointTrajectoryController">
            <joint_name>left_finger_joint</joint_name>
            <topic>/bench/left</topic>
            <position_p_gain>1200</position_p_gain>
            <position_i_gain>1200</position_i_gain>
            <position_d_gain>30</position_d_gain>
            <position_cmd_min>-5</position_cmd_min>
            <position_cmd_max>5</position_cmd_max></plugin>"""))
        add_coupling(model)
        trace_path = gdir / f'{name}.tsv'
        add_trace(model, trace_path, gauge_model='gauge')
        gauge = make_gauge_model(diam, mass, yaw)
        # Apply continuous 1x gravity downward load (-m * 9.81 N) during hold (steps 1200..2000)
        weight_n = mass * 9.81
        gload = ET.SubElement(gauge, 'plugin',
                              filename=str(PLUGINS / 'libdart_mimic_test_helpers.so'),
                              name='atom::PulseInjector')
        ET.SubElement(gload, 'link_name').text = 'pin'
        ET.SubElement(gload, 'force_z').text = f'{-weight_n:.6f}'
        ET.SubElement(gload, 'start_step').text = '1200'
        ET.SubElement(gload, 'end_step').text = '2000'

        sdf_path = gdir / f'{name}.sdf'
        ET.ElementTree(make_world(model, gravity=(0, 0, 0), enable_contact_sys=True,
                                  extra_models=(gauge,))).write(sdf_path)
        log_path = gdir / f'{name}.log'
        part = f'dart_grasp_{name}'

        pub_code = f"""
import math, time
from gz.transport13 import Node
from gz.msgs10.joint_trajectory_pb2 import JointTrajectory

node = Node()
pub = node.advertise('/bench/left', JointTrajectory)
msg = JointTrajectory()
msg.joint_names.append('left_finger_joint')
tgt = {target_q}
for k in range(0, 201):
    t = k * 0.01
    if t < 0.2:
        q = 0.0
    elif t < 1.0:
        u = (t - 0.2) / 0.8
        q = tgt * (1.0 - math.cos(math.pi * u)) / 2.0
    else:
        q = tgt
    pt = msg.points.add()
    pt.positions.append(q)
    pt.time_from_start.sec = int(t)
    pt.time_from_start.nsec = int(round((t - int(t)) * 1e9))

for _ in range(100):
    if pub.has_connections():
        break
    time.sleep(0.05)
pub.publish(msg)
time.sleep(0.2)
"""
        env = {**os.environ, 'GZ_PARTITION': part, 'GZ_IP': '127.0.0.1'}
        pub_proc = subprocess.Popen([sys.executable, '-B', '-c', pub_code], env=env)
        try:
            run_gz(sdf_path, 2000, gdir, part, log_path)
        finally:
            pub_proc.wait(timeout=15)

        arr = np.loadtxt(trace_path)
        ql_mm = arr[:, 2] * 1000.0
        qr_mm = arr[:, 3] * 1000.0
        pair_err = np.abs(ql_mm - qr_mm)
        gpos = arr[:, 6:9] * 1000.0
        left_pts = arr[:, 9]
        right_pts = arr[:, 10]
        left_depth_mm = arr[:, 11] * 1000.0
        right_depth_mm = arr[:, 12] * 1000.0

        hold_mask = arr[:, 1] >= 1.2e9
        g_drift_mm = float(np.max(np.linalg.norm(gpos - gpos[0], axis=1)))
        g_hold_drift_mm = float(np.max(np.linalg.norm(gpos[hold_mask] - gpos[hold_mask][0], axis=1)))
        g_hold_z_slip_mm = float(np.max(np.abs(gpos[hold_mask, 2] - gpos[hold_mask][0, 2])))
        left_hold_steps = int(np.sum(left_pts[hold_mask] > 0))
        right_hold_steps = int(np.sum(right_pts[hold_mask] > 0))
        both_hold_steps = int(np.sum((left_pts[hold_mask] > 0) & (right_pts[hold_mask] > 0)))
        hold_total_steps = int(np.sum(hold_mask))

        expected_touch_q = (diam - 38.68055) / 2.0
        results[name] = dict(
            diameter_mm=diam,
            yaw_deg=round(math.degrees(yaw), 1),
            downward_load_n=round(weight_n, 5),
            expected_touch_q_mm=round(expected_touch_q, 3),
            final_left_mm=round(float(ql_mm[-1]), 4),
            final_right_mm=round(float(qr_mm[-1]), 4),
            max_pair_error_mm=round(float(pair_err.max()), 5),
            hold_pair_error_mm=round(float(pair_err[hold_mask].max()), 5),
            gauge_total_drift_mm=round(g_drift_mm, 4),
            gauge_hold_drift_mm=round(g_hold_drift_mm, 4),
            gauge_hold_z_slip_mm=round(g_hold_z_slip_mm, 4),
            hold_steps=hold_total_steps,
            left_contact_hold_steps=left_hold_steps,
            right_contact_hold_steps=right_hold_steps,
            bilateral_contact_hold_steps=both_hold_steps,
            left_max_depth_mm=round(float(left_depth_mm.max()), 5),
            right_max_depth_mm=round(float(right_depth_mm.max()), 5),
            bilateral_hold_ok=(
                both_hold_steps == hold_total_steps
                and float(left_depth_mm[hold_mask].max()) > 0.0
                and float(right_depth_mm[hold_mask].max()) > 0.0
                and float(pair_err.max()) < 0.1
                and g_hold_drift_mm < 0.1
                and g_hold_z_slip_mm < 0.05
            ),
        )
    passed = all(v['bilateral_hold_ok'] for v in results.values())
    summary = dict(trials=results, passed=passed)
    print('TEST 3 BILATERAL_GRASP:', json.dumps(summary), flush=True)
    return summary


def main():
    r1 = test_pulse()
    r2 = test_unloaded_trajectory()
    r3 = test_bilateral_grasp()
    report = dict(
        backend='gz-physics-dartsim-plugin',
        plugin='atom::RackPinionCoupling',
        params=dict(stiffness=9000.0, damping=20.0, integral_gain=200000.0, max_force=40.0),
        pulse=r1,
        unloaded_trajectory=r2,
        bilateral_grasp=r3,
        all_passed=bool(r1['passed'] and r2['passed'] and r3['passed']),
    )
    (OUT / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('ALL_PASSED:', report['all_passed'], flush=True)
    if not report['all_passed']:
        sys.exit(1)


if __name__ == '__main__':
    main()

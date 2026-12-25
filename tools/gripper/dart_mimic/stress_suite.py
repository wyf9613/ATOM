"""A03 ROS 2 package (atom_gripper_gz) integration + extreme stress test suite.

Validates the production-ready ROS 2 package `ros2_ws/src/atom_gripper_gz`:
  0. PACKAGE_URDF_CHECK : colcon-built atom_gripper_gz xacro -> URDF -> SDF check
     (verifies GZ_SIM_SYSTEM_PLUGIN_PATH hook, 4-segment collisions, no <mimic>,
     and contact sensor collision names).
  1. ECCENTRIC_GRASP    : 15 mm & 25 mm tubes with +/-1, +2, -3 mm lateral offsets
     (verifies self-centering via bidirectional coupling, 801/801 bilateral hold
     under 1x gravity, zero slip).
  2. UNILATERAL_STALL_5N: rigid fixed obstacle blocking left OR right jaw under
     sustained 5 N leader close (1.2 s), followed by full open release
     (verifies anti-windup, tight coupling during stall, clean symmetric release).
  3. SUDDEN_TUBE_DROP   : 15 mm tube grasped at 5 N cap, then yanked out by -15 N
     disturbance at t=1.4 s (verifies bounded transient velocity, preserved
     bilateral sync, clean contact drop -> 0, and jaw over-travel detection).
"""
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import numpy as np

WS_INSTALL = Path('/tmp/ws/install')
HELPERS_LIB = Path('/tmp/dart_helpers_build/libdart_mimic_test_helpers.so')
OUT = Path('/results')

JAW_MID_Y = -0.001840275328814636
TUBE_X = 0.195  # World X of tube axis in horizontal bench frame (tool_flange at origin)
TUBE_Z = 0.0005  # World Z center of finger tips (left_3/right_3 Y_mount ≈ +0.5 mm)


def expand_pkg_model():
    """Expand atom_gripper_v2_dart_standalone.urdf.xacro from installed ROS 2 pkg."""
    xacro_path = (
        WS_INSTALL / 'atom_gripper_gz/share/atom_gripper_gz/urdf/'
        'atom_gripper_v2_dart_standalone.urdf.xacro'
    )
    urdf_xml = subprocess.check_output(['xacro', str(xacro_path)])
    with tempfile.NamedTemporaryFile('wb', suffix='.urdf', delete=False) as tf:
        tf.write(urdf_xml)
        urdf_path = Path(tf.name)
    check_out = subprocess.check_output(['check_urdf', str(urdf_path)], text=True)
    sdf_xml = subprocess.check_output(['gz', 'sdf', '-p', str(urdf_path)])
    urdf_path.unlink()

    sdf = ET.fromstring(sdf_xml)
    model = sdf.find('model')
    assert model is not None
    # Resolve package:// URIs to installed file:// paths for headless SDF
    desc_share = WS_INSTALL / 'atom_gripper_description/share/atom_gripper_description'
    for uri_el in model.iter('uri'):
        if uri_el.text and uri_el.text.startswith('model://atom_gripper_description/'):
            rel = uri_el.text.split('model://atom_gripper_description/', 1)[1]
            uri_el.text = (desc_share / rel).resolve(strict=True).as_uri()
        elif uri_el.text and uri_el.text.startswith('package://atom_gripper_description/'):
            rel = uri_el.text.split('package://atom_gripper_description/', 1)[1]
            uri_el.text = (desc_share / rel).resolve(strict=True).as_uri()
    return model, check_out


def insert_controller_before_coupling(model, topic, p=1200, i=1200, d=30, i_cap=0.15, cmd_cap=5.0):
    """Insert single-input JointTrajectoryController strictly BEFORE RackPinionCoupling."""
    ctrl = ET.fromstring(f"""<plugin filename="gz-sim-joint-trajectory-controller-system"
        name="gz::sim::systems::JointTrajectoryController">
        <joint_name>left_finger_joint</joint_name>
        <topic>{topic}</topic>
        <position_p_gain>{p}</position_p_gain>
        <position_i_gain>{i}</position_i_gain>
        <position_d_gain>{d}</position_d_gain>
        <position_i_min>{-i_cap}</position_i_min>
        <position_i_max>{i_cap}</position_i_max>
        <position_cmd_min>{-cmd_cap}</position_cmd_min>
        <position_cmd_max>{cmd_cap}</position_cmd_max>
    </plugin>""")
    children = list(model)
    insert_idx = len(children)
    for idx, el in enumerate(children):
        if el.tag == 'plugin' and el.get('name') == 'atom::RackPinionCoupling':
            insert_idx = idx
            break
    model.insert(insert_idx, ctrl)


def add_trace(model, out_file, gauge_model=''):
    p = ET.SubElement(model, 'plugin',
                      filename=str(HELPERS_LIB),
                      name='atom::BenchTrace')
    ET.SubElement(p, 'output_file').text = str(out_file)
    if gauge_model:
        ET.SubElement(p, 'gauge_model').text = gauge_model


def make_world(model, extra_models=(), gravity=(0, 0, 0)):
    sdf = ET.Element('sdf', version='1.10')
    world = ET.SubElement(sdf, 'world', name='a03_stress')
    ET.SubElement(world, 'gravity').text = f'{gravity[0]} {gravity[1]} {gravity[2]}'
    phys = ET.SubElement(world, 'physics', name='1ms', type='dart')
    ET.SubElement(phys, 'max_step_size').text = '0.001'
    ET.SubElement(phys, 'real_time_factor').text = '0'
    ET.SubElement(world, 'plugin', filename='gz-sim-physics-system',
                  name='gz::sim::systems::Physics')
    ET.SubElement(world, 'plugin', filename='gz-sim-contact-system',
                  name='gz::sim::systems::Contact')
    world.append(model)
    for m in extra_models:
        world.append(m)
    return sdf


def make_tube(diam_mm, mass_kg, dy_mm, force_z_start=1200, force_z_end=2000, force_z=None):
    r = (diam_mm * 0.5) / 1000.0
    h = 0.120
    ixx = mass_kg * (3 * r * r + h * h) / 12.0
    izz = mass_kg * r * r / 2.0
    y = JAW_MID_Y + dy_mm / 1000.0
    fz = (-mass_kg * 9.81) if force_z is None else force_z
    plugin_xml = ''
    if fz != 0.0:
        plugin_xml = f"""
        <plugin filename="{HELPERS_LIB}" name="atom::PulseInjector">
          <link_name>tube_link</link_name>
          <force_y>0.0</force_y>
          <force_z>{fz:.8f}</force_z>
          <start_step>{force_z_start}</start_step>
          <end_step>{force_z_end}</end_step>
        </plugin>"""
    return ET.fromstring(f"""
    <model name="tube">
      <pose>{TUBE_X:.6f} {y:.9f} {TUBE_Z:.6f} 0 0 0</pose>
      <link name="tube_link">
        <inertial>
          <mass>{mass_kg:.6f}</mass>
          <inertia>
            <ixx>{ixx:.9f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{ixx:.9f}</iyy><iyz>0</iyz><izz>{izz:.9f}</izz>
          </inertia>
        </inertial>
        <collision name="tube_col">
          <geometry><cylinder><radius>{r:.6f}</radius><length>{h:.6f}</length></cylinder></geometry>
          <surface><friction><ode><mu>0.88</mu><mu2>0.88</mu2></ode></friction></surface>
        </collision>
      </link>{plugin_xml}
    </model>""")


def run_with_trajectory(sdf_path: Path, iterations: int, cwd: Path, partition: str,
                        topic: str, waypoints, log_path: Path):
    """Run gz sim on DART and publish a single-input trajectory from a helper process."""
    wp_json = json.dumps(waypoints)
    pub_code = f"""
import json, time
from gz.transport13 import Node
from gz.msgs10.joint_trajectory_pb2 import JointTrajectory

node = Node()
pub = node.advertise({topic!r}, JointTrajectory)
msg = JointTrajectory()
msg.joint_names.append('left_finger_joint')
for t_s, q_m in json.loads({wp_json!r}):
    pt = msg.points.add()
    pt.positions.append(float(q_m))
    pt.time_from_start.sec = int(t_s)
    pt.time_from_start.nsec = int(round((t_s - int(t_s)) * 1e9))
for _ in range(18):
    pub.publish(msg)
    time.sleep(0.05)
"""
    env = {**os.environ, 'GZ_PARTITION': partition, 'GZ_IP': '127.0.0.1'}
    pub_proc = subprocess.Popen(['python3', '-c', pub_code], env=env,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        args = ['gz', 'sim', '-r', '-s', '--iterations', str(iterations),
                '--physics-engine', 'gz-physics-dartsim-plugin', str(sdf_path)]
        with log_path.open('w') as log:
            proc = subprocess.run(args, cwd=cwd, env=env, stdin=subprocess.DEVNULL,
                                  stdout=log, stderr=subprocess.STDOUT, timeout=180)
        assert proc.returncode == 0, f'gz sim failed: {log_path.read_text()[-600:]}'
    finally:
        pub_proc.wait(timeout=15)


def test_package_urdf():
    model, check_out = expand_pkg_model()
    mimics = list(model.findall('.//mimic'))
    plugins = [
        dict(name=p.get('name'), filename=p.get('filename'))
        for p in model.findall('plugin')
    ]
    left_cols = [c.get('name') for c in model.findall("link[@name='left_finger']/collision")]
    right_cols = [c.get('name') for c in model.findall("link[@name='right_finger']/collision")]
    left_sensor_col = model.findtext("link[@name='left_finger']/sensor[@name='left_contact']/contact/collision")
    right_sensor_col = model.findtext("link[@name='right_finger']/sensor[@name='right_contact']/contact/collision")

    plugin_path = os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    lib_exists = any((Path(p) / 'libatom_rack_pinion_coupling.so').is_file()
                     for p in plugin_path.split(':') if p)

    res = dict(
        check_urdf_ok=('Successfully Parsed XML' in check_out),
        mimic_count=len(mimics),
        plugins=plugins,
        left_collisions=left_cols,
        right_collisions=right_cols,
        left_sensor_collision=left_sensor_col,
        right_sensor_collision=right_sensor_col,
        sensor_targets_exist=(left_sensor_col in left_cols and right_sensor_col in right_cols),
        plugin_path_hook_ok=lib_exists,
    )
    res['passed'] = (
        res['check_urdf_ok']
        and res['mimic_count'] == 0
        and any(p['name'] == 'atom::RackPinionCoupling'
                and p['filename'] == 'libatom_rack_pinion_coupling.so' for p in plugins)
        and len(left_cols) == 4
        and len(right_cols) == 4
        and res['sensor_targets_exist']
        and res['plugin_path_hook_ok']
    )
    print('TEST 0 PACKAGE_URDF_CHECK:', json.dumps(res), flush=True)
    return res


def test_eccentric_grasp():
    edir = OUT / 'eccentric'
    edir.mkdir(parents=True, exist_ok=True)
    cases = [
        (15, 0.015, +1.0, -0.0135),
        (15, 0.015, +2.0, -0.0135),
        (15, 0.015, -3.0, -0.0135),
        (25, 0.030, +1.0, -0.0085),
        (25, 0.030, +2.0, -0.0085),
        (25, 0.030, -3.0, -0.0085),
    ]
    results = {}
    for diam_mm, mass_kg, dy_mm, q_cmd in cases:
        tag = f'd{diam_mm}_dy{dy_mm:+.0f}mm'.replace('+', 'p').replace('-', 'm')
        model, _ = expand_pkg_model()
        insert_controller_before_coupling(model, f'/stress/ecc/{tag}', cmd_cap=5.0)
        trace_path = edir / f'{tag}.tsv'
        add_trace(model, trace_path, gauge_model='tube')
        tube = make_tube(diam_mm, mass_kg, dy_mm, force_z_start=1200, force_z_end=2000)
        sdf_path = edir / f'{tag}.sdf'
        ET.ElementTree(make_world(model, extra_models=(tube,), gravity=(0, 0, 0))).write(sdf_path)
        log_path = edir / f'{tag}.log'
        waypoints = [
            (0.0, 0.0), (0.18, 0.004), (0.98, q_cmd), (2.0, q_cmd)
        ]
        run_with_trajectory(sdf_path, 2000, edir, f'a03_ecc_{tag}',
                            f'/stress/ecc/{tag}', waypoints, log_path)

        arr = np.loadtxt(trace_path)
        ql_mm = arr[:, 2] * 1000.0
        qr_mm = arr[:, 3] * 1000.0
        ty_mm = arr[:, 7] * 1000.0
        tz_mm = arr[:, 8] * 1000.0
        lpts = arr[:, 9]
        rpts = arr[:, 10]
        ldepth_mm = arr[:, 11] * 1000.0
        rdepth_mm = arr[:, 12] * 1000.0

        hold = (arr[:, 0] >= 1200) & (arr[:, 0] <= 2000)
        both_hold = int(np.sum((lpts[hold] > 0) & (rpts[hold] > 0)))
        hold_n = int(np.sum(hold))
        final_y_err_mm = float(abs(ty_mm[-1] - JAW_MID_Y * 1000.0))
        z_slip_mm = float(np.max(np.abs(tz_mm[hold] - tz_mm[hold][0])))
        max_pair_all_mm = float(np.max(np.abs(ql_mm - qr_mm)))
        max_pair_hold_mm = float(np.max(np.abs(ql_mm[hold] - qr_mm[hold])))
        log_txt = log_path.read_text()

        row = dict(
            diam_mm=diam_mm,
            initial_dy_mm=dy_mm,
            final_center_err_mm=round(final_y_err_mm, 5),
            hold_steps=hold_n,
            bilateral_hold_steps=both_hold,
            hold_left_depth_mean_mm=round(float(np.mean(ldepth_mm[hold])), 5),
            hold_right_depth_mean_mm=round(float(np.mean(rdepth_mm[hold])), 5),
            hold_z_slip_mm=round(z_slip_mm, 5),
            max_pair_diff_all_mm=round(max_pair_all_mm, 5),
            max_pair_diff_hold_mm=round(max_pair_hold_mm, 5),
            final_q_left_mm=round(float(ql_mm[-1]), 5),
            final_q_right_mm=round(float(qr_mm[-1]), 5),
            engine_warn=('does not support' in log_txt or 'Failed to load' in log_txt),
        )
        row['passed'] = (
            row['bilateral_hold_steps'] == hold_n
            and row['final_center_err_mm'] < 0.25
            and row['hold_z_slip_mm'] < 0.05
            and row['max_pair_diff_hold_mm'] < 0.05
            and row['max_pair_diff_all_mm'] < 0.35
            and not row['engine_warn']
        )
        results[tag] = row

    summary = dict(cases=results, passed=all(v['passed'] for v in results.values()))
    print('TEST 1 ECCENTRIC_GRASP:', json.dumps(summary), flush=True)
    return summary


def test_unilateral_stall():
    """Rigid static block halts either left or right jaw under 5 N close, then releases."""
    sdir = OUT / 'unilateral_stall'
    sdir.mkdir(parents=True, exist_ok=True)
    results = {}
    # At q = 0, left_3 inner face is at Y_world = +0.0175 m, right_3 inner face is at Y_world = -0.02118 m.
    # Moving to q = -0.004 m brings left_3 inner face to +0.0135 m, right_3 inner face to -0.01718 m.
    # Place a rigid static obstacle touching ONLY one jaw at q = -0.004 m:
    #   block_right: Y in [-0.01718, -0.00718] (center -0.01218, width 0.010), clear of left_3 (+0.0135)
    #   block_left : Y in [+0.00350, +0.01350] (center +0.00850, width 0.010), clear of right_3 (-0.01718)
    configs = [
        ('block_right', -0.012180550),
        ('block_left', +0.008500000),
    ]
    for name, block_y in configs:
        model, _ = expand_pkg_model()
        insert_controller_before_coupling(model, f'/stress/stall/{name}', cmd_cap=5.0)
        trace_path = sdir / f'{name}.tsv'
        add_trace(model, trace_path, gauge_model='stall_block')
        block = ET.fromstring(f"""
        <model name="stall_block">
          <static>true</static>
          <pose>{TUBE_X:.6f} {block_y:.9f} {TUBE_Z:.6f} 0 0 0</pose>
          <link name="block_link">
            <collision name="block_col">
              <geometry><box><size>0.020 0.010 0.080</size></box></geometry>
            </collision>
          </link>
        </model>""")
        sdf_path = sdir / f'{name}.sdf'
        ET.ElementTree(make_world(model, extra_models=(block,), gravity=(0, 0, 0))).write(sdf_path)
        log_path = sdir / f'{name}.log'
        # Close hard to -12 mm (stalling on block at -4 mm from ~0.4 s to 1.4 s),
        # then open cleanly back to +4 mm (1.5 s -> 2.4 s).
        waypoints = [
            (0.0, 0.0), (0.18, 0.004), (0.55, -0.012), (1.40, -0.012),
            (1.95, 0.004), (2.60, 0.004)
        ]
        run_with_trajectory(sdf_path, 2600, sdir, f'a03_stall_{name}',
                            f'/stress/stall/{name}', waypoints, log_path)

        arr = np.loadtxt(trace_path)
        step = arr[:, 0]
        ql_mm = arr[:, 2] * 1000.0
        qr_mm = arr[:, 3] * 1000.0
        vl_mm = arr[:, 4] * 1000.0
        vr_mm = arr[:, 5] * 1000.0
        lpts = arr[:, 9]
        rpts = arr[:, 10]

        stall = (step >= 700) & (step <= 1400)
        release = (step >= 2200) & (step <= 2600)
        log_txt = log_path.read_text()

        row = dict(
            stall_q_left_mean_mm=round(float(np.mean(ql_mm[stall])), 5),
            stall_q_right_mean_mm=round(float(np.mean(qr_mm[stall])), 5),
            stall_max_pair_diff_mm=round(float(np.max(np.abs(ql_mm[stall] - qr_mm[stall]))), 5),
            all_max_pair_diff_mm=round(float(np.max(np.abs(ql_mm - qr_mm))), 5),
            stall_left_contact_steps=int(np.sum(lpts[stall] > 0)),
            stall_right_contact_steps=int(np.sum(rpts[stall] > 0)),
            release_q_left_final_mm=round(float(ql_mm[-1]), 5),
            release_q_right_final_mm=round(float(qr_mm[-1]), 5),
            release_max_err_mm=round(float(np.max(np.abs(ql_mm[release] - 4.0))), 5),
            release_max_pair_diff_mm=round(float(np.max(np.abs(ql_mm[release] - qr_mm[release]))), 5),
            peak_vel_mm_s=round(float(max(np.max(np.abs(vl_mm)), np.max(np.abs(vr_mm)))), 3),
            engine_warn=('does not support' in log_txt or 'Failed to load' in log_txt),
        )
        unilateral_ok = (
            (row['stall_right_contact_steps'] == int(np.sum(stall)) and row['stall_left_contact_steps'] == 0)
            if name == 'block_right' else
            (row['stall_left_contact_steps'] == int(np.sum(stall)) and row['stall_right_contact_steps'] == 0)
        )
        row['unilateral_contact_ok'] = unilateral_ok
        row['passed'] = (
            unilateral_ok
            and abs(row['stall_q_left_mean_mm'] + 4.0) < 0.6
            and abs(row['stall_q_right_mean_mm'] + 4.0) < 0.6
            and row['stall_max_pair_diff_mm'] < 0.05
            and row['all_max_pair_diff_mm'] < 0.55
            and abs(row['release_q_left_final_mm'] - 4.0) < 0.10
            and abs(row['release_q_right_final_mm'] - 4.0) < 0.10
            and row['release_max_pair_diff_mm'] < 0.05
            and row['peak_vel_mm_s'] < 120.0
            and not row['engine_warn']
        )
        results[name] = row

    summary = dict(cases=results, passed=all(v['passed'] for v in results.values()))
    print('TEST 2 UNILATERAL_STALL_5N:', json.dumps(summary), flush=True)
    return summary


def test_sudden_tube_drop():
    """Grasp 15 mm tube at 5 N cap, then apply -15 N pull at t=1.4 s to force drop."""
    ddir = OUT / 'tube_drop'
    ddir.mkdir(parents=True, exist_ok=True)
    model, _ = expand_pkg_model()
    insert_controller_before_coupling(model, '/stress/drop/left', cmd_cap=5.0)
    trace_path = ddir / 'drop.tsv'
    add_trace(model, trace_path, gauge_model='tube')
    # -15 N pull along -Z from step 1400..2200 overcomes max friction (~4.4 N) and yanks tube out.
    tube = make_tube(15, 0.015, 0.0, force_z_start=1400, force_z_end=2200, force_z=-15.0)
    sdf_path = ddir / 'drop.sdf'
    ET.ElementTree(make_world(model, extra_models=(tube,), gravity=(0, 0, 0))).write(sdf_path)
    log_path = ddir / 'drop.log'
    waypoints = [
        (0.0, 0.0), (0.18, 0.004), (0.98, -0.014), (2.40, -0.014)
    ]
    run_with_trajectory(sdf_path, 2400, ddir, 'a03_tube_drop',
                        '/stress/drop/left', waypoints, log_path)

    arr = np.loadtxt(trace_path)
    step = arr[:, 0]
    ql_mm = arr[:, 2] * 1000.0
    qr_mm = arr[:, 3] * 1000.0
    vl_mm = arr[:, 4] * 1000.0
    vr_mm = arr[:, 5] * 1000.0
    tz_mm = arr[:, 8] * 1000.0
    lpts = arr[:, 9]
    rpts = arr[:, 10]

    pre_drop = (step >= 1050) & (step <= 1390)
    post_drop = (step >= 1800) & (step <= 2400)
    q_hold_mm = float(np.mean(ql_mm[pre_drop]))
    # First step after 1400 where bilateral contact is lost
    after = step >= 1400
    lost_idx = np.where(after & (lpts == 0) & (rpts == 0))[0]
    first_lost_step = int(step[lost_idx[0]]) if len(lost_idx) else -1
    # First step after 1400 where jaw closes >1.0 mm past hold (loss-of-grasp trigger)
    over_idx = np.where(after & (ql_mm < q_hold_mm - 1.0))[0]
    first_overtravel_step = int(step[over_idx[0]]) if len(over_idx) else -1

    log_txt = log_path.read_text()
    res = dict(
        pre_drop_bilateral_steps=int(np.sum((lpts[pre_drop] > 0) & (rpts[pre_drop] > 0))),
        pre_drop_total_steps=int(np.sum(pre_drop)),
        pre_drop_q_hold_mm=round(q_hold_mm, 5),
        first_contact_loss_step=first_lost_step,
        first_overtravel_1mm_step=first_overtravel_step,
        post_drop_contact_steps=int(np.sum((lpts[post_drop] > 0) | (rpts[post_drop] > 0))),
        post_drop_q_left_final_mm=round(float(ql_mm[-1]), 5),
        post_drop_q_right_final_mm=round(float(qr_mm[-1]), 5),
        tube_z_drop_mm=round(float(tz_mm[-1] - tz_mm[pre_drop][0]), 3),
        max_pair_diff_all_mm=round(float(np.max(np.abs(ql_mm - qr_mm))), 5),
        peak_vel_mm_s=round(float(max(np.max(np.abs(vl_mm)), np.max(np.abs(vr_mm)))), 3),
        all_finite=bool(np.all(np.isfinite(arr))),
        engine_warn=('does not support' in log_txt or 'Failed to load' in log_txt),
    )
    res['passed'] = (
        res['all_finite']
        and res['pre_drop_bilateral_steps'] == res['pre_drop_total_steps']
        and 1400 < res['first_contact_loss_step'] < 1800
        and 1400 < res['first_overtravel_1mm_step'] < 1850
        and res['post_drop_contact_steps'] == 0
        and abs(res['post_drop_q_left_final_mm'] + 14.0) < 0.15
        and abs(res['post_drop_q_right_final_mm'] + 14.0) < 0.15
        and res['max_pair_diff_all_mm'] < 0.35
        and res['peak_vel_mm_s'] < 100.0
        and not res['engine_warn']
    )
    print('TEST 3 SUDDEN_TUBE_DROP:', json.dumps(res), flush=True)
    return res


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    r0 = test_package_urdf()
    r1 = test_eccentric_grasp()
    r2 = test_unilateral_stall()
    r3 = test_sudden_tube_drop()
    report = dict(
        package='atom_gripper_gz',
        physics_engine='gz-physics-dartsim-plugin',
        test_0_package_urdf=r0,
        test_1_eccentric_grasp=r1,
        test_2_unilateral_stall_5n=r2,
        test_3_sudden_tube_drop=r3,
        all_passed=(r0['passed'] and r1['passed'] and r2['passed'] and r3['passed']),
    )
    (OUT / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print('A03_STRESS_ALL_PASSED:', report['all_passed'], flush=True)
    if not report['all_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()

"""Milestone 1 (M1): Movable whole-robot parked 6-DOF pick, +38 mm lift & carry_stow on DART.

Runs inside offline Docker (atom-sim-offline:20261212):
  - Loads unified movable whole-robot model `atom_mobile_dart.urdf.xacro` (TRACER 2.0
    resting on floor wheels/casters + 805 mm pedestal + 6-DOF UF850 + `atom_gripper_gz`
    + wrist `sim_rgb`) parked at Station A `(0, 0, 0)`.
  - Loads MoveIt 2 FCL-verified 6-DOF trajectories from `ik_plan.json`.
  - Executes 19.0 s (19,000 DART 1 ms steps) under real `-9.81 m/s^2` gravity:
      0.0-1.5 s  : parked_zero -> stow (jaws open +4 mm)
      1.5-3.5 s  : stow -> pre_obs_src (wrist RGB centered on Tag 2 at 240 mm)
      3.5-4.5 s  : hold & observe Tag 2 via wrist RGB only (OpenCV AprilTag 36h11)
      4.5-5.5 s  : align_src (explicit temp +34.34 mm camera->jaw offset)
      5.5-8.5 s  : 6-DOF horizontal Cartesian straight-line approach to grasp_src
      8.5-10.0 s : single-input 5 N bilateral grasp -> verify bilateral contact
      10.0-12.0 s: 6-DOF vertical +38 mm lift (>28 mm guide plate)
      12.0-15.0 s: 6-DOF horizontal retreat back to 240 mm standoff
      15.0-18.0 s: 6-DOF retract to carry_stow (vertical held tube over chassis)
      18.0-19.0 s: steady hold in carry_stow verifying zero drop & base stability
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from gz.transport13 import Node
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.image_pb2 import Image
from gz.msgs10.joint_trajectory_pb2 import JointTrajectory
from gz.msgs10.twist_pb2 import Twist

sys.path.insert(0, '/workspace/ros2_ws/src/atom_xarm_sim')
sys.path.insert(0, '/workspace/tools/gripper')
sys.path.insert(0, '/workspace/tools/mobile_manip')

from wrist_reobserve import detections
from world_builder import (
    GUIDE_TOP_Z, TUBE_INIT_Z, TUBE_LEN,
    build_base_world, build_dynamic_tube, build_robot_model,
    build_station_rack, make_observer_cam,
)

SMALL_REF_JSON = Path('/workspace/output/sightline_20261224/small_centre_seat.json')
IK_PLAN_JSON = Path('/results/ik_plan.json')
OUT = Path('/results')
ARM_JOINTS = [f'joint{i}' for i in range(1, 7)]
Q_OPEN = 0.004
Q_GRASP = -0.0148


def smooth_append(pts_list, t_start, t_end, q0, q1, hz=20):
    """Append 20 Hz cosine-eased joint trajectory to avoid step-torque impulses."""
    n = max(4, int(round((t_end - t_start) * hz)))
    for i in range(n + 1):
        if i == 0 and pts_list:
            continue
        f = i / n
        s = 0.5 * (1.0 - math.cos(math.pi * f))
        q = [a + s * (b - a) for a, b in zip(q0, q1)]
        pts_list.append((t_start + (t_end - t_start) * f, q))


def append_segment(pts_list, t_start, t_end, q_list, hz=20):
    """Resample a MoveIt-verified Cartesian joint list smoothly at 20 Hz with cosine easing."""
    m = len(q_list)
    assert m >= 2
    n = max(m, int(round((t_end - t_start) * hz)))
    for i in range(n + 1):
        if i == 0 and pts_list:
            continue
        f = i / n
        s = 0.5 * (1.0 - math.cos(math.pi * f)) * (m - 1)
        lo = min(int(math.floor(s)), m - 2)
        alpha = s - lo
        q = [a + alpha * (b - a) for a, b in zip(q_list[lo], q_list[lo + 1])]
        pts_list.append((t_start + (t_end - t_start) * f, q))


def build_m1_trajectories(plan):
    poses = plan['poses']
    segs = plan['segments']

    arm_pts = []
    smooth_append(arm_pts, 0.0, 1.5, [0.0] * 6, poses['stow']['q'])
    smooth_append(arm_pts, 1.5, 3.5, poses['stow']['q'], poses['pre_obs_src']['q'])
    arm_pts.append((4.5, poses['pre_obs_src']['q']))
    smooth_append(arm_pts, 4.5, 5.5, poses['pre_obs_src']['q'], poses['align_src']['q'])
    append_segment(arm_pts, 5.5, 8.5, segs['align_to_grasp_src']['points'])
    arm_pts.append((10.8, poses['grasp_src']['q']))
    append_segment(arm_pts, 10.8, 12.8, segs['grasp_to_lift_src']['points'])
    append_segment(arm_pts, 12.8, 15.8, segs['lift_to_retreat_src']['points'])
    append_segment(arm_pts, 15.8, 18.8, segs['retreat_to_carry_stow']['points'])
    arm_pts.append((19.8, poses['carry_stow']['q']))

    jaw_pts = []
    def add_jaw(t0, t1, q0, q1):
        n = max(4, int(round((t1 - t0) * 20)))
        for i in range(n + 1):
            if i == 0 and jaw_pts:
                continue
            f = i / n
            s = 0.5 * (1.0 - math.cos(math.pi * f))
            jaw_pts.append((t0 + (t1 - t0) * f, q0 + s * (q1 - q0)))
    add_jaw(0.0, 0.8, 0.0, Q_OPEN)
    jaw_pts.append((8.7, Q_OPEN))
    add_jaw(8.7, 9.7, Q_OPEN, Q_GRASP)
    jaw_pts.append((19.8, Q_GRASP))
    return arm_pts, jaw_pts


def make_arm_msg(pts):
    msg = JointTrajectory()
    for j in ARM_JOINTS:
        msg.joint_names.append(j)
    for t_s, q in pts:
        pt = msg.points.add()
        for v in q:
            pt.positions.append(float(v))
        pt.time_from_start.sec = int(t_s)
        pt.time_from_start.nsec = int(round((t_s - int(t_s)) * 1e9))
    return msg


def make_jaw_msg(pts):
    msg = JointTrajectory()
    msg.joint_names.append('left_finger_joint')
    for t_s, q in pts:
        pt = msg.points.add()
        pt.positions.append(float(q))
        pt.time_from_start.sec = int(t_s)
        pt.time_from_start.nsec = int(round((t_s - int(t_s)) * 1e9))
    return msg


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    plan = json.loads(IK_PLAN_JSON.read_text())
    K = np.array(json.loads(SMALL_REF_JSON.read_text())['K'], dtype=float)

    trace_path = OUT / 'm1_trace.tsv'
    sdf_path = OUT / 'm1_world.sdf'
    log_path = OUT / 'm1_gazebo.log'

    robot = build_robot_model(spawn_xyz=(0.0, 0.0, 0.0005), spawn_yaw=0.0,
                              trace_path=trace_path, camera_rate=1.0)
    rack_a, bench_a = build_station_rack('station_a_rack', 0.0, 0.0,
                                         remove_tubes=('tube1', 'tube2'))
    tube = build_dynamic_tube(0.0, 0.0)
    cams = [
        make_observer_cam('side_cam', '/m1/side', '0.45 -1.85 1.15 0 0.14 1.5708', rate=1.0),
        make_observer_cam('overview_cam', '/m1/overview', '0.45 0.0 2.65 0 1.5708 0', rate=1.0),
    ]
    world = build_base_world('m1_parked_6dof',
                             extra_models=(robot, rack_a, bench_a, tube),
                             cameras=cams)
    ET.ElementTree(world).write(sdf_path)

    arm_pts, jaw_pts = build_m1_trajectories(plan)
    arm_msg = make_arm_msg(arm_pts)
    jaw_msg = make_jaw_msg(jaw_pts)

    part = 'm1_parked_6dof_sim'
    os.environ['GZ_PARTITION'] = part
    os.environ['GZ_IP'] = '127.0.0.1'

    node = Node()
    pub_arm = node.advertise('/atom/arm/traj', JointTrajectory)
    pub_jaw = node.advertise('/atom/jaw/traj', JointTrajectory)
    pub_drive = node.advertise('/sim/drive', Twist)
    zero_twist = Twist()

    frames = {'rgb': [], 'side': [], 'overview': []}
    def make_cb(view):
        def cb(msg):
            t_s = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            frames[view].append((round(t_s, 3), cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)))
        return cb

    sim_clock = [0.0]
    def on_clock(msg):
        sim_clock[0] = msg.sim.sec + msg.sim.nsec * 1e-9

    assert node.subscribe(Clock, '/world/m1_parked_6dof/clock', on_clock)
    assert node.subscribe(Image, '/atom/wrist/rgb', make_cb('rgb'))
    assert node.subscribe(Image, '/m1/side', make_cb('side'))
    assert node.subscribe(Image, '/m1/overview', make_cb('overview'))

    env = {**os.environ, 'GZ_PARTITION': part, 'GZ_IP': '127.0.0.1', 'LIBGL_ALWAYS_SOFTWARE': '1'}
    with log_path.open('w') as log:
        proc = subprocess.Popen(
            ['gz', 'sim', '-r', '-s', '--headless-rendering', '--iterations', '22000',
             '--physics-engine', 'gz-physics-dartsim-plugin', str(sdf_path)],
            env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        t0_traj = 0.0
        try:
            # Wait for sim clock to start, then publish trajectories ONCE and record exact t0
            sent_traj = False
            while proc.poll() is None:
                pub_drive.publish(zero_twist)
                if not sent_traj and sim_clock[0] > 0.01:
                    t0_traj = sim_clock[0]
                    pub_arm.publish(arm_msg)
                    pub_jaw.publish(jaw_msg)
                    sent_traj = True
                time.sleep(0.05)
            proc.wait(timeout=30)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()

    assert proc.returncode == 0, f'gz sim failed: {log_path.read_text()[-600:]}'

    milestones = [
        ('01_stow', t0_traj + 1.5),
        ('02_observe_a', t0_traj + 4.0),
        ('03_grasp_a', t0_traj + 10.5),
        ('04_lift_retreat_a', t0_traj + 15.5),
        ('05_carry_stow', t0_traj + 19.3),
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

    arr = np.loadtxt(trace_path)
    sim_s = arr[:, 1] * 1e-9 - t0_traj
    bx, by, bz, byaw = arr[:, 2], arr[:, 3], arr[:, 4], arr[:, 5]
    ql_mm, qr_mm = arr[:, 6] * 1000.0, arr[:, 7] * 1000.0
    tx_mm, ty_mm, tz_mm = arr[:, 8] * 1000.0, arr[:, 9] * 1000.0, arr[:, 10] * 1000.0
    lpts, rpts = arr[:, 11], arr[:, 12]

    pre_approach = (sim_s >= 1.0) & (sim_s <= 8.4)
    grasp_hold = (sim_s >= 10.3) & (sim_s <= 10.7)
    lift_peak = (sim_s >= 13.0) & (sim_s <= 15.6)
    carry_all = (sim_s >= 10.3) & (sim_s <= 19.6)
    carry_hold = (sim_s >= 19.0) & (sim_s <= 19.6)

    obs2 = {o['id']: o for o in tag_checks.get('02_observe_a', {}).get('observations', [])}
    src_tag2_ok = (2 in obs2 and abs(obs2[2]['optical_mm'][2] - 240.0) < 15.0)

    base_drift_mm = float(np.max(np.hypot(bx - bx[0], by - by[0])) * 1000.0)
    base_yaw_drift_deg = float(np.max(np.abs(byaw - byaw[0])) * 180.0 / math.pi)
    pre_contact = int(np.sum((lpts[pre_approach] > 0) | (rpts[pre_approach] > 0)))
    carry_bilateral_pct = 100.0 * float(np.mean((lpts[carry_all] > 0) & (rpts[carry_all] > 0)))
    carry_diffs = np.abs(ql_mm[carry_all] - qr_mm[carry_all])
    tube_lift_gain_mm = float(np.median(tz_mm[lift_peak]) - tz_mm[500])
    tube_bottom_clearance_mm = (float(np.median(tz_mm[lift_peak])) - TUBE_LEN * 500.0) - (GUIDE_TOP_Z * 1000.0)
    carry_stow_tube_xyz_mm = [
        round(float(np.median(tx_mm[carry_hold])), 2),
        round(float(np.median(ty_mm[carry_hold])), 2),
        round(float(np.median(tz_mm[carry_hold])), 2),
    ]
    carry_stow_z_drift_mm = float(np.max(np.abs(tz_mm[carry_hold] - tz_mm[carry_hold][0])))

    log_txt = log_path.read_text()
    metrics = dict(
        src_tag2_detected_wrist_only=src_tag2_ok,
        base_parked_drift_mm=round(base_drift_mm, 3),
        base_parked_yaw_drift_deg=round(base_yaw_drift_deg, 4),
        pre_approach_premature_contact_steps=pre_contact,
        grasp_hold_bilateral_steps=int(np.sum((lpts[grasp_hold] > 0) & (rpts[grasp_hold] > 0))),
        grasp_hold_total_steps=int(np.sum(grasp_hold)),
        carry_all_bilateral_pct=round(carry_bilateral_pct, 3),
        carry_median_pair_diff_mm=round(float(np.median(carry_diffs)), 5),
        carry_p99_pair_diff_mm=round(float(np.percentile(carry_diffs, 99)), 5),
        carry_max_pair_diff_mm=round(float(np.max(carry_diffs)), 5),
        tube_lift_gain_mm=round(tube_lift_gain_mm, 3),
        tube_bottom_clearance_above_guide_mm=round(tube_bottom_clearance_mm, 3),
        carry_stow_tube_xyz_mm=carry_stow_tube_xyz_mm,
        carry_stow_hold_z_drift_mm=round(carry_stow_z_drift_mm, 4),
        engine_warn=('does not support' in log_txt or 'Failed to load' in log_txt),
    )

    all_passed = (
        metrics['src_tag2_detected_wrist_only']
        and metrics['base_parked_drift_mm'] < 5.0
        and metrics['pre_approach_premature_contact_steps'] == 0
        and metrics['grasp_hold_bilateral_steps'] == metrics['grasp_hold_total_steps']
        and metrics['carry_all_bilateral_pct'] >= 99.5
        and metrics['carry_p99_pair_diff_mm'] < 0.08
        and metrics['tube_lift_gain_mm'] > 34.0
        and metrics['tube_bottom_clearance_above_guide_mm'] > 6.0
        and metrics['carry_stow_hold_z_drift_mm'] < 0.5
        and not metrics['engine_warn']
    )

    report = dict(
        scope='M1 whole-robot (TRACER 2.0 + 6-DOF UF850 + atom_gripper_gz) parked pick, +38 mm lift & carry_stow on DART.',
        steps=int(len(arr)),
        ik_fcl_checks=plan['total_fcl_checks'],
        keyframes=saved_frames,
        tag_detections_wrist_only=tag_checks,
        metrics=metrics,
        all_passed=all_passed,
    )
    (OUT / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('M1_PARKED_6DOF_ALL_PASSED:', all_passed, flush=True)
    print(json.dumps(metrics, indent=2), flush=True)
    if not all_passed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()

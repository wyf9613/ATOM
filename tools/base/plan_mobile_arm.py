#!/usr/bin/env python3
"""Whole-robot MoveIt 2 (OMPL + FCL) stow/deploy/pre-observe planning suite for A04.

Runs inside offline Docker (atom-sim-offline:20261212) with the official AgileX
TRACER 2.0 base geometry (base_top_height=0.169 m) and parked planar base:
  1. Verifies nominal zero state & link_base Z = 0.974 m (0.169 + 0.805).
  2. Verifies 4 operational poses (parked_zero, stow, pre_observe, approach_ready)
     have zero FCL self-collision and records FK for link_base, d435i_body, gripper_tcp.
  3. Verifies 2 deliberate collision negative controls (pedestal / base hit) ARE
     rejected by FCL (proving collision checking is live and non-trivial).
  4. Plans 4 OMPL trajectories:
       parked_zero -> stow -> pre_observe -> approach_ready -> stow
     and checks FCL state validity on every planned waypoint AND 5x interpolated
     sub-steps between consecutive waypoints (base strictly parked).
  5. Audits dual-layer LiDAR (sim_scan z=0.25, sim_scan_low z=0.18) & IMU sensor
     clearances above the 0.169 m TRACER 2.0 deck.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Transform
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetMotionPlan, GetPositionFK, GetStateValidity
import rclpy
import xacro
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_mobile_moveit import parameters


ARM_JOINTS = [f'joint{i}' for i in range(1, 7)]
ALL_JOINTS = ARM_JOINTS + [
    'left_wheel_joint',
    'right_wheel_joint',
    'left_finger_joint',
    'right_finger_joint',
]

# UF850 6-DOF poses (radians); tool pitch from -Z toward +X is theta = j2 - j3 + j5:
# - parked_zero    : upright nominal zero (theta = 0, pointing -Z)
# - stow           : compact transit posture tucked cleanly over pedestal
# - pre_observe    : strictly horizontal wrist facing +X (theta = pi/2 = 1.5708 rad)
# - approach_ready : extended forward horizontal wrist (+X advance, theta = pi/2)
POSES = {
    'parked_zero': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    'stow': [0.0, 0.25, -0.35, 0.0, -0.60, 0.0],
    'pre_observe': [0.0, -0.35, -1.55, 0.0, 0.3708, 0.0],
    'approach_ready': [0.0, -0.65, -1.45, 0.0, 0.7708, 0.0],
}

# Deliberate collision probes: arm pitched sharply down/inward into pedestal or chassis
NEGATIVE_CONTROLS = {
    'neg_pedestal_hit': [0.0, -0.95, -0.25, 0.0, -0.40, 0.0],
    'neg_deep_down_collision': [0.0, -1.50, -0.10, 0.0, 0.0, 0.0],
}

LEGS = [
    ('parked_zero_to_stow', 'parked_zero', 'stow'),
    ('stow_to_pre_observe', 'stow', 'pre_observe'),
    ('pre_observe_to_approach', 'pre_observe', 'approach_ready'),
    ('approach_to_stow', 'approach_ready', 'stow'),
]


def make_state(arm_q):
    state = RobotState()
    state.joint_state.name = list(ALL_JOINTS)
    state.joint_state.position = list(arm_q) + [0.0, 0.0, 0.0, 0.0]
    state.multi_dof_joint_state.header.frame_id = 'map'
    state.multi_dof_joint_state.joint_names = ['mobile_world']
    parked = Transform()
    parked.rotation.w = 1.0
    state.multi_dof_joint_state.transforms = [parked]
    return state


def sensor_clearance_audit(top_height):
    share = Path(get_package_share_directory('atom_mobile_description'))
    urdf_xml = xacro.process_file(
        str(share / 'urdf/atom_mobile.urdf.xacro'),
        mappings={'base_top_height': str(top_height), 'simulate_drive': 'true'},
    ).toxml()
    root = ET.fromstring(urdf_xml)
    base_top_z = float(root.find("joint[@name='base_top_joint']/origin").get('xyz').split()[2])
    sensors = {}
    for name in ('sim_scan', 'sim_scan_low', 'imu_link'):
        j = next((x for x in root.findall('joint')
                  if x.find('child') is not None and x.find('child').get('link') == name), None)
        assert j is not None, f'missing joint for {name}'
        xyz = [float(v) for v in j.find('origin').get('xyz').split()]
        sensors[name] = dict(
            parent=j.find('parent').get('link'),
            xyz_m=xyz,
            clearance_above_deck_mm=round((xyz[2] - base_top_z) * 1000.0, 3),
        )
    # Check sim_scan and sim_scan_low sit forward of pedestal (+X=0.25 vs pedestal half-depth 0.16)
    # and strictly above the 0.169 m TRACER 2.0 deck
    ped_half_x = 0.16
    ok = (
        math.isclose(base_top_z, top_height, abs_tol=1e-9)
        and sensors['sim_scan']['clearance_above_deck_mm'] > 50.0
        and sensors['sim_scan_low']['clearance_above_deck_mm'] > 10.0
        and sensors['sim_scan']['xyz_m'][0] > ped_half_x + 0.05
        and sensors['sim_scan_low']['xyz_m'][0] > ped_half_x + 0.05
    )
    return dict(base_top_z_m=base_top_z, pedestal_front_x_m=ped_half_x,
                sensors=sensors, passed=ok)


def run_planning(node, top_height):
    def call(kind, name, req, timeout=20):
        client = node.create_client(kind, name)
        try:
            if not client.wait_for_service(timeout_sec=45):
                raise RuntimeError(f'{name} unavailable')
            fut = client.call_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
            if not fut.done():
                raise TimeoutError(name)
            return fut.result()
        finally:
            node.destroy_client(client)

    def check_validity(arm_q):
        res = call(
            GetStateValidity, '/check_state_validity',
            GetStateValidity.Request(robot_state=make_state(arm_q)),
        )
        contacts = [
            dict(pair=[c.contact_body_1, c.contact_body_2],
                 depth_m=round(float(c.depth), 6),
                 pos_m=[round(float(c.position.x), 4),
                        round(float(c.position.y), 4),
                        round(float(c.position.z), 4)])
            for c in res.contacts
        ]
        return bool(res.valid), contacts

    def compute_fk(arm_q):
        req = GetPositionFK.Request(
            robot_state=make_state(arm_q),
            fk_link_names=['link_base', 'link_eef', 'd435i_body', 'gripper_tcp'],
        )
        req.header.frame_id = 'map'
        res = call(GetPositionFK, '/compute_fk', req)
        assert res.error_code.val == MoveItErrorCodes.SUCCESS
        out = {}
        for name, ps in zip(res.fk_link_names, res.pose_stamped):
            p = ps.pose.position
            q = ps.pose.orientation
            out[name] = dict(
                xyz_m=[round(float(p.x), 5), round(float(p.y), 5), round(float(p.z), 5)],
                quat_xyzw=[round(float(q.x), 5), round(float(q.y), 5),
                           round(float(q.z), 5), round(float(q.w), 5)],
            )
        return out

    pose_checks = {}
    for name, q in POSES.items():
        valid, contacts = check_validity(q)
        fk = compute_fk(q)
        pose_checks[name] = dict(joint_rad=q, valid=valid, contacts=contacts, fk=fk)

    neg_checks = {}
    for name, q in NEGATIVE_CONTROLS.items():
        valid, contacts = check_validity(q)
        neg_checks[name] = dict(
            joint_rad=q,
            valid=valid,
            rejected=(not valid and len(contacts) > 0),
            contact_pairs=[[c['pair'][0], c['pair'][1]] for c in contacts],
        )

    leg_results = {}
    for leg_name, start_name, goal_name in LEGS:
        q_start = POSES[start_name]
        q_goal = POSES[goal_name]
        req = GetMotionPlan.Request()
        plan = req.motion_plan_request
        plan.group_name = 'uf850'
        plan.start_state = make_state(q_start)
        plan.num_planning_attempts = 5
        plan.allowed_planning_time = 8.0
        plan.max_velocity_scaling_factor = 0.2
        plan.max_acceleration_scaling_factor = 0.2
        plan.goal_constraints = [
            Constraints(
                joint_constraints=[
                    JointConstraint(
                        joint_name=jname,
                        position=float(qv),
                        tolerance_above=0.01,
                        tolerance_below=0.01,
                        weight=1.0,
                    )
                    for jname, qv in zip(ARM_JOINTS, q_goal)
                ]
            )
        ]
        resp = call(GetMotionPlan, '/plan_kinematic_path', req, timeout=30).motion_plan_response
        code = int(resp.error_code.val)
        jt = resp.trajectory.joint_trajectory
        multi_pts = len(resp.trajectory.multi_dof_joint_trajectory.points)
        n_pts = len(jt.points)

        # Reorder every trajectory point to ARM_JOINTS and validate waypoints + 5x sub-steps
        ordered_pts = []
        for pt in jt.points:
            mapping = dict(zip(jt.joint_names, pt.positions))
            ordered_pts.append([float(mapping[j]) for j in ARM_JOINTS])

        substeps_checked = 0
        invalid_substeps = 0
        min_tcp_z = float('inf')
        max_tcp_x = float('-inf')
        first_bad = None
        for idx, q_cur in enumerate(ordered_pts):
            valid, contacts = check_validity(q_cur)
            substeps_checked += 1
            if not valid:
                invalid_substeps += 1
                if first_bad is None:
                    first_bad = dict(idx=idx, frac=0.0, contacts=contacts)
            fk = compute_fk(q_cur)
            min_tcp_z = min(min_tcp_z, fk['gripper_tcp']['xyz_m'][2])
            max_tcp_x = max(max_tcp_x, fk['gripper_tcp']['xyz_m'][0])
            if idx + 1 < len(ordered_pts):
                q_nxt = ordered_pts[idx + 1]
                for k in range(1, 5):
                    frac = k / 5.0
                    q_mid = [a + frac * (b - a) for a, b in zip(q_cur, q_nxt)]
                    valid_m, contacts_m = check_validity(q_mid)
                    substeps_checked += 1
                    if not valid_m:
                        invalid_substeps += 1
                        if first_bad is None:
                            first_bad = dict(idx=idx, frac=frac, contacts=contacts_m)

        goal_err_rad = (
            max(abs(a - b) for a, b in zip(ordered_pts[-1], q_goal))
            if ordered_pts else float('inf')
        )
        start_tcp = pose_checks[start_name]['fk']['gripper_tcp']['xyz_m']
        end_tcp = compute_fk(ordered_pts[-1])['gripper_tcp']['xyz_m'] if ordered_pts else None
        tcp_disp_m = math.dist(start_tcp, end_tcp) if end_tcp else 0.0

        leg_ok = (
            code == MoveItErrorCodes.SUCCESS
            and multi_pts == 0
            and n_pts >= 2
            and invalid_substeps == 0
            and goal_err_rad <= 0.0101
            and tcp_disp_m > 0.05
        )
        leg_results[leg_name] = dict(
            start=start_name,
            goal=goal_name,
            moveit_code=code,
            planning_time_s=round(float(resp.planning_time), 4),
            waypoints=n_pts,
            substeps_checked=substeps_checked,
            invalid_substeps=invalid_substeps,
            multi_dof_points=multi_pts,
            goal_max_err_rad=round(goal_err_rad, 6),
            tcp_displacement_m=round(tcp_disp_m, 4),
            min_tcp_z_m=round(min_tcp_z, 4),
            max_tcp_x_m=round(max_tcp_x, 4),
            first_bad=first_bad,
            passed=leg_ok,
        )

    link_base_z = pose_checks['parked_zero']['fk']['link_base']['xyz_m'][2]
    all_poses_ok = all(v['valid'] for v in pose_checks.values())
    all_neg_ok = all(v['rejected'] for v in neg_checks.values())
    all_legs_ok = all(v['passed'] for v in leg_results.values())
    return dict(
        base_top_height_m=top_height,
        link_base_z_m=link_base_z,
        link_base_z_matches=math.isclose(link_base_z, top_height + 0.805, abs_tol=1e-4),
        poses=pose_checks,
        negative_controls=neg_checks,
        legs=leg_results,
        all_poses_valid=all_poses_ok,
        all_negatives_rejected=all_neg_ok,
        all_legs_passed=all_legs_ok,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--base-top-height', type=float, default=0.169)
    args = parser.parse_args()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    sensor_audit = sensor_clearance_audit(args.base_top_height)

    with tempfile.TemporaryDirectory() as tmp, args.output.with_suffix('.log').open('w') as log:
        config = Path(tmp) / 'params.yaml'
        params = parameters(args.base_top_height)
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        cmd = [
            'ros2', 'run',
            '--prefix', 'env LD_PRELOAD=libmoveit_simple_controller_manager.so',
            'moveit_ros_move_group', 'move_group',
            '--ros-args', '--params-file', str(config),
        ]
        proc = subprocess.Popen(cmd, start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            rclpy.init()
            try:
                node = rclpy.create_node('a04_whole_robot_plan_check')
                try:
                    plan_report = run_planning(node, args.base_top_height)
                finally:
                    node.destroy_node()
            finally:
                rclpy.try_shutdown()
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=5)

    report = dict(
        scope='Stationary TRACER 2.0 (0.169 m) + UF850 + V2 gripper MoveIt 2 OMPL+FCL planning only; no execution.',
        sensor_clearance=sensor_audit,
        planning=plan_report,
        move_group_exit=proc.returncode,
    )
    report['all_passed'] = (
        sensor_audit['passed']
        and plan_report['link_base_z_matches']
        and plan_report['all_poses_valid']
        and plan_report['all_negatives_rejected']
        and plan_report['all_legs_passed']
        and proc.returncode == 0
    )
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('A04_MOVEIT_ALL_PASSED:', report['all_passed'], flush=True)
    if not report['all_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()

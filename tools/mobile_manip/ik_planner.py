#!/usr/bin/env python3
"""MoveIt 2 (IK + FK + FCL) 6-DOF trajectory planner & verifier for M1 & M2.

Runs inside offline Docker (atom-sim-offline:20261212) against ATOM_MOBILE_UF850
(base_top_height=0.169 m, link_base Z=0.974 m):
  1. Solves exact 6-DOF IK via MoveIt `/compute_ik` for all M1 (Station A pick
     & carry_stow) and M2 (Station B re-observe, place, release, stow) poses
     with strict horizontal gripper orientation quat_xyzw = (0.5, 0.5, 0.5, 0.5)
     (+Z_flange -> +X_world, +X_flange -> +Y_world, +Y_flange -> +Z_world).
  2. Generates dense straight-line Cartesian segments (approach, +38 mm vertical
     lift, retreat, elevated advance, vertical descent) and verifies EVERY point
     plus 3x interpolated joint sub-steps via MoveIt FCL `/check_state_validity`.
  3. Verifies a 3x3 base parking residual compensation grid (dX, dY in {-25, 0, +25} mm)
     at Station B to prove real parking errors are reachable & FCL collision-free.
  4. Saves the verified 6-DOF joint table & dense trajectories to JSON for M1/M2.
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

from geometry_msgs.msg import PoseStamped, Transform
from moveit_msgs.msg import MoveItErrorCodes, PositionIKRequest, RobotState
from moveit_msgs.srv import GetPositionFK, GetPositionIK, GetStateValidity
import rclpy
import yaml

sys.path.insert(0, '/workspace/tools/base')
from check_mobile_moveit import parameters

ARM_JOINTS = [f'joint{i}' for i in range(1, 7)]
ALL_JOINTS = ARM_JOINTS + [
    'left_wheel_joint', 'right_wheel_joint',
    'left_finger_joint', 'right_finger_joint',
]

# Exact horizontal gripper orientation matching small_centre_seat.sdf:
# R_world_from_flange = [[0,0,1], [1,0,0], [0,1,0]] -> quat_xyzw = (0.5, 0.5, 0.5, 0.5)
HORIZ_QUAT = (0.5, 0.5, 0.5, 0.5)

# Nominal workspace coordinates in base_link frame (link_base Z = 0.974 m):
# Rack seat top = 1.0385 m (lab bench top ~ 0.9755 m), tube center Z = 1.0635 m
X_STANDOFF = 0.480
X_GRASP = 0.712        # X_STANDOFF + 0.232 m (d435i clear of rack front panel by 7.65 mm)
Z_LEVEL = 1.080        # tool_flange Z at grasp/release (tube center Z = 1.0635 m)
Z_LIFT = 1.118         # +38 mm vertical lift (>28 mm small rack guide plate -> +10 mm margin)

# Exact slot offsets matching small_centre_seat.sdf (slot pitch 60 mm, temp cam->jaw +34.34 mm)
Y_OBS_SRC = -0.060000  # Wrist camera centered on source Tag ID 2 (slot 2 Y = -0.0275 m)
Y_JAW_SRC = -0.025660  # Jaw midline centered on source slot ID 2 tube
Y_OBS_DST = 0.000000   # Wrist camera centered on target Tag ID 1 (slot 1 Y = +0.0325 m)
Y_JAW_DST = +0.034340  # Jaw midline centered on target slot ID 1 empty hole

# Safe carry posture: keeps held tube strictly vertical at Z_LIFT (no unnecessary vertical climb)
CARRY_XYZ = (0.360, 0.000, Z_LIFT)
# Compact unloaded transit posture (verified in A04)
STOW_Q = [0.0, 0.25, -0.35, 0.0, -0.60, 0.0]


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


def run_planner(node, top_height):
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

    def check_valid(arm_q):
        res = call(GetStateValidity, '/check_state_validity',
                   GetStateValidity.Request(robot_state=make_state(arm_q)))
        contacts = [[c.contact_body_1, c.contact_body_2] for c in res.contacts]
        return bool(res.valid), contacts

    def compute_fk(arm_q):
        req = GetPositionFK.Request(
            robot_state=make_state(arm_q),
            fk_link_names=['link_base', 'link_eef', 'tool_flange', 'd435i_body', 'gripper_tcp'],
        )
        req.header.frame_id = 'map'
        res = call(GetPositionFK, '/compute_fk', req)
        assert res.error_code.val == MoveItErrorCodes.SUCCESS
        out = {}
        for nm, ps in zip(res.fk_link_names, res.pose_stamped):
            p, q = ps.pose.position, ps.pose.orientation
            out[nm] = dict(
                xyz=[float(p.x), float(p.y), float(p.z)],
                quat=[float(q.x), float(q.y), float(q.z), float(q.w)],
            )
        return out

    def solve_ik(xyz, seed_q, quat=HORIZ_QUAT, attempts=6):
        best = None
        for att in range(attempts):
            req = GetPositionIK.Request()
            ikr = PositionIKRequest()
            ikr.group_name = 'uf850'
            ikr.ik_link_name = 'link_eef'
            ikr.avoid_collisions = True
            s_q = list(seed_q)
            if att > 0:
                # Deterministic small seed perturbation only if first exact seed fails
                delta = 0.08 * ((att % 2) * 2 - 1) * ((att + 1) // 2)
                s_q[1] += delta
                s_q[2] -= delta
            ikr.robot_state = make_state(s_q)
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, xyz)
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = map(float, quat)
            ikr.pose_stamped = ps
            ikr.timeout.sec = 1
            req.ik_request = ikr
            res = call(GetPositionIK, '/compute_ik', req)
            if res.error_code.val == MoveItErrorCodes.SUCCESS:
                js = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
                q_sol = [float(js[j]) for j in ARM_JOINTS]
                valid, contacts = check_valid(q_sol)
                if not valid:
                    continue
                fk = compute_fk(q_sol)
                pos_err = math.dist(fk['link_eef']['xyz'], xyz)
                # Ensure continuous branch close to seed (no 2*pi flips)
                jump = max(abs(a - b) for a, b in zip(q_sol, seed_q))
                cand = (jump, pos_err, q_sol, fk)
                if best is None or cand[0] < best[0]:
                    best = cand
                if jump < 0.8 and pos_err < 1e-3:
                    break
        assert best is not None, f'IK failed for {xyz}'
        _, pos_err, q_sol, fk = best
        assert pos_err < 2e-3, f'IK pos error {pos_err} too high for {xyz}'
        return q_sol, fk, pos_err

    # Seed for horizontal wrist facing +X with j6 = -pi/2 (left_finger along +Y, camera underneath)
    horiz_seed = [0.0, -0.35, -1.35, 0.0, 0.57, -math.pi / 2]

    key_specs = [
        ('pre_obs_src', (X_STANDOFF, Y_OBS_SRC, Z_LEVEL)),
        ('align_src', (X_STANDOFF, Y_JAW_SRC, Z_LEVEL)),
        ('grasp_src', (X_GRASP, Y_JAW_SRC, Z_LEVEL)),
        ('lift_src', (X_GRASP, Y_JAW_SRC, Z_LIFT)),
        ('retreat_src', (X_STANDOFF, Y_JAW_SRC, Z_LIFT)),
        ('carry_stow', CARRY_XYZ),
        ('reobs_dst', (X_STANDOFF, Y_OBS_DST, Z_LIFT)),
        ('align_dst', (X_STANDOFF, Y_JAW_DST, Z_LIFT)),
        ('over_dst', (X_GRASP, Y_JAW_DST, Z_LIFT)),
        ('place_dst', (X_GRASP, Y_JAW_DST, Z_LEVEL)),
        ('retreat_dst', (X_STANDOFF, Y_JAW_DST, Z_LEVEL)),
    ]

    poses = {}
    valid_stow, c_stow = check_valid(STOW_Q)
    assert valid_stow, f'stow invalid: {c_stow}'
    poses['stow'] = dict(q=STOW_Q, fk=compute_fk(STOW_Q), pos_err_m=0.0, valid=True)

    prev_q = horiz_seed
    for name, xyz in key_specs:
        q_sol, fk, err = solve_ik(xyz, prev_q)
        # Check d435i is strictly BELOW link_eef (Z_d435i ≈ Z_eef - 0.073 m)
        dz_cam = fk['d435i_body']['xyz'][2] - fk['link_eef']['xyz'][2]
        assert abs(dz_cam + 0.073) < 0.005, f'{name} camera not underneath: dz={dz_cam}'
        poses[name] = dict(
            target_xyz=list(xyz),
            q=[round(v, 6) for v in q_sol],
            fk=fk,
            pos_err_m=round(err, 6),
            cam_dz_m=round(dz_cam, 5),
            valid=True,
        )
        prev_q = q_sol
        print(f'IK OK {name:14s}: q={[round(v,3) for v in q_sol]} cam_dz={dz_cam:.4f}m err={err*1000:.3f}mm',
              flush=True)

    # Dense Cartesian straight-line segments (solving IK at every intermediate point)
    cartesian_segs = {
        'align_to_grasp_src': ('align_src', 'grasp_src', 12),
        'grasp_to_lift_src': ('grasp_src', 'lift_src', 8),
        'lift_to_retreat_src': ('lift_src', 'retreat_src', 12),
        'retreat_to_carry_stow': ('retreat_src', 'carry_stow', 10),
        'carry_stow_to_reobs_dst': ('carry_stow', 'reobs_dst', 10),
        'reobs_to_align_dst': ('reobs_dst', 'align_dst', 5),
        'align_to_over_dst': ('align_dst', 'over_dst', 12),
        'over_to_place_dst': ('over_dst', 'place_dst', 8),
        'place_to_retreat_dst': ('place_dst', 'retreat_dst', 12),
    }

    segments = {}
    total_fcl_checks = 0
    total_fcl_invalid = 0
    for seg_name, (a_name, b_name, n_steps) in cartesian_segs.items():
        p0 = poses[a_name]['target_xyz']
        p1 = poses[b_name]['target_xyz']
        q_cur = list(poses[a_name]['q'])
        pts = [q_cur]
        max_lin_err_mm = 0.0
        for k in range(1, n_steps + 1):
            frac = k / n_steps
            xyz = [p0[i] + frac * (p1[i] - p0[i]) for i in range(3)]
            q_nxt, fk, err = solve_ik(xyz, q_cur)
            max_lin_err_mm = max(max_lin_err_mm, err * 1000.0)
            # Check 3x interpolated joint sub-steps between q_cur and q_nxt
            for s in (1, 2, 3):
                q_mid = [q_cur[i] + (s / 3.0) * (q_nxt[i] - q_cur[i]) for i in range(6)]
                ok, contacts = check_valid(q_mid)
                total_fcl_checks += 1
                if not ok:
                    total_fcl_invalid += 1
                    raise RuntimeError(f'FCL collision in {seg_name} step {k}.{s}: {contacts}')
            pts.append([round(v, 6) for v in q_nxt])
            q_cur = q_nxt
        segments[seg_name] = dict(
            start=a_name, goal=b_name, points=pts, max_ik_err_mm=round(max_lin_err_mm, 4),
        )

    # Also verify joint-space transitions stow <-> pre_obs_src and retreat_dst -> stow (10 sub-steps each)
    for jseg_name, a_name, b_name in [
        ('stow_to_pre_obs_src', 'stow', 'pre_obs_src'),
        ('pre_obs_to_align_src', 'pre_obs_src', 'align_src'),
        ('retreat_dst_to_stow', 'retreat_dst', 'stow'),
    ]:
        qa, qb = poses[a_name]['q'], poses[b_name]['q']
        for k in range(1, 13):
            frac = k / 12.0
            qm = [qa[i] + frac * (qb[i] - qa[i]) for i in range(6)]
            ok, contacts = check_valid(qm)
            total_fcl_checks += 1
            if not ok:
                total_fcl_invalid += 1
                raise RuntimeError(f'FCL collision in {jseg_name} frac={frac}: {contacts}')

    # Verify 3x3 base parking residual compensation grids (+/-30 mm) for Station A & B poses
    grid_poses = {}
    for pname in ('align_src', 'grasp_src', 'lift_src', 'retreat_src',
                  'align_dst', 'over_dst', 'place_dst', 'retreat_dst'):
        base_xyz = poses[pname]['target_xyz']
        seed_q = poses[pname]['q']
        grid_poses[pname] = {}
        for dx_mm in (-30.0, 0.0, +30.0):
            for dy_mm in (-30.0, 0.0, +30.0):
                xyz = (base_xyz[0] + dx_mm / 1000.0, base_xyz[1] + dy_mm / 1000.0, base_xyz[2])
                q_g, _, err_g = solve_ik(xyz, seed_q)
                total_fcl_checks += 1
                key = f'{int(dx_mm)}_{int(dy_mm)}'
                grid_poses[pname][key] = dict(
                    dx_mm=dx_mm, dy_mm=dy_mm,
                    q=[round(v, 6) for v in q_g],
                    pos_err_mm=round(err_g * 1000.0, 4),
                    valid=True,
                )
    grid_checks = list(grid_poses['place_dst'].values())

    return dict(
        base_top_height_m=top_height,
        link_base_z_m=round(poses['stow']['fk']['link_base']['xyz'][2], 4),
        workspace=dict(
            x_standoff_m=X_STANDOFF, x_grasp_m=X_GRASP,
            z_level_m=Z_LEVEL, z_lift_m=Z_LIFT,
            y_obs_src_m=Y_OBS_SRC, y_jaw_src_m=Y_JAW_SRC,
            y_obs_dst_m=Y_OBS_DST, y_jaw_dst_m=Y_JAW_DST,
            carry_xyz_m=list(CARRY_XYZ),
        ),
        poses=poses,
        segments=segments,
        station_b_grid=grid_poses,
        parking_residual_grid_3x3=grid_checks,
        total_fcl_checks=total_fcl_checks,
        total_fcl_invalid=total_fcl_invalid,
        all_passed=(total_fcl_invalid == 0 and len(grid_checks) == 9),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--base-top-height', type=float, default=0.169)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)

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
                node = rclpy.create_node('mobile_manip_ik_planner')
                try:
                    report = run_planner(node, args.base_top_height)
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
    report['move_group_exit'] = proc.returncode
    report['all_passed'] = report['all_passed'] and proc.returncode == 0
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('IK_PLANNER_ALL_PASSED:', report['all_passed'],
          'fcl_checks:', report['total_fcl_checks'], flush=True)
    if not report['all_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()

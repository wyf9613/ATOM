"""Counterfactual unit tests for the hardened M4 trace grader & world builders (Codex #01, #03, #04, #05).

Pure Python + NumPy + pytest (zero ROS / Gazebo runtime required).
Verifies EVERY Codex probes.py grader counterfactual plus 6D tilt clearance, controlled
insertion/release sequence, axial slip, legacy b9420ee free-fall rejection, fault-stop
trace hold/displacement audit, and timestamp-paired dual-layer LiDAR comparison.
"""
import json
import math
from pathlib import Path
import sys
from typing import Tuple
import xml.etree.ElementTree as ET
import zipfile

import numpy as np
import pytest

TOOLS_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOLS_DIR.parents[1]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from lab_world import STATION_A_POSE, STATION_B_POSE, build_chemistry_lab_world  # noqa: E402
from m4_ros2_fullstack_eval import (  # noqa: E402
    COL,
    REQUIRED_FAULT_FLAGS,
    TRACE_COLUMNS,
    TRACE_HEADER_LINE,
    TRACE_NUM_COLS,
    compare_paired_scans,
    fk_world_flange_batch,
    grade_fault_stop_trace,
    grade_nominal_trace,
    station_slot_world_xyz,
)
from world_builder import (  # noqa: E402
    GUIDE_TOP_Z,
    SEAT_TOP_Z,
    SLOT1_Y_REL,
    SLOT2_Y_REL,
    TUBE_INIT_Z,
    build_robot_model,
    build_station_rack,
)


def _solve_simple_ik_for_tube(
    base_xyz,
    base_yaw: float,
    tube_world_xyz,
    q_seed=(0.0, -0.45, -1.20, 0.0, 0.08, -1.5708),
):
    """Lightweight pure-NumPy damped-LS IK solving UF850 joints for desired tube_world_xyz."""
    # Nominal horizontal grasp: tube in flange frame = [-0.00184, -0.01650, 0.20905]
    p_fl_tube = np.array([-0.00184, -0.01650, 0.20905], dtype=np.float64)
    cy, sy = math.cos(base_yaw), math.sin(base_yaw)
    R_b = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    R_horiz = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float64)
    R_des = R_b @ R_horiz
    p_fl_des = np.asarray(tube_world_xyz, dtype=np.float64) - R_des @ p_fl_tube

    b_xyz = np.array([base_xyz], dtype=np.float64)
    b_rpy = np.array([[0.0, 0.0, base_yaw]], dtype=np.float64)
    q = np.array(q_seed, dtype=np.float64)
    eps = 1e-5
    for _ in range(30):
        p0, R0 = fk_world_flange_batch(b_xyz, b_rpy, q[None, :])
        e_p = p_fl_des - p0[0]
        R_err = R_des @ R0[0].T
        tr = max(-1.0, min(1.0, 0.5 * (float(np.trace(R_err)) - 1.0)))
        ang = math.acos(tr)
        if ang < 1e-9:
            e_w = np.zeros(3)
        else:
            e_w = (ang / (2.0 * math.sin(ang))) * np.array([
                R_err[2, 1] - R_err[1, 2],
                R_err[0, 2] - R_err[2, 0],
                R_err[1, 0] - R_err[0, 1],
            ])
        if np.linalg.norm(e_p) < 1e-7 and np.linalg.norm(e_w) < 1e-6:
            break
        J = np.zeros((6, 6), dtype=np.float64)
        for j in range(6):
            qp = q.copy()
            qp[j] += eps
            pp, Rp = fk_world_flange_batch(b_xyz, b_rpy, qp[None, :])
            J[:3, j] = (pp[0] - p0[0]) / eps
            dR = Rp[0] @ R0[0].T
            J[3:, j] = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (2.0 * eps)
        err = np.concatenate([e_p, e_w])
        dq = J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(6), err)
        q += np.clip(dq, -0.25, 0.25)
    return q


def _write_trace(path: Path, arr: np.ndarray, header: str = TRACE_HEADER_LINE):
    lines = []
    if header is not None:
        lines.append(header)
    for row in arr:
        lines.append('\t'.join(f'{v:.10g}' for v in row))
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def _build_valid_nominal_trace() -> Tuple[np.ndarray, dict]:
    """Synthesize a physically valid 1 kHz 33-col controlled pick -> carry -> insert -> release trace."""
    src_xyz = station_slot_world_xyz(STATION_A_POSE, SLOT2_Y_REL)
    dst_xyz = station_slot_world_xyz(STATION_B_POSE, SLOT1_Y_REL)

    # Pre-solve exact arm IK at Station B over_dst and place_dst so axial slip is ~0 mm
    b_xyz = (STATION_B_POSE[0], STATION_B_POSE[1], 0.0005)
    b_yaw = STATION_B_POSE[2]
    z_over = TUBE_INIT_Z + 0.055  # 1.1185 m (+27 mm above guide entry)
    q_over = _solve_simple_ik_for_tube(b_xyz, b_yaw, (dst_xyz[0], dst_xyz[1], z_over))
    q_mid = _solve_simple_ik_for_tube(b_xyz, b_yaw, (dst_xyz[0], dst_xyz[1], 0.5 * (z_over + dst_xyz[2])), q_seed=q_over)
    q_seat = _solve_simple_ik_for_tube(b_xyz, b_yaw, dst_xyz, q_seed=q_mid)

    # Solve exact IK at each millimeter of B1 descent (1000 steps = 1.0 s)
    n_pick_rest = 100
    n_pick_lift = 300
    n_carry = 400
    n_insert = 1000
    n_seat_hold = 200
    n_auth_hold = 100
    n_release_open = 100
    n_settled = 1200
    total = n_pick_rest + n_pick_lift + n_carry + n_insert + n_seat_hold + n_auth_hold + n_release_open + n_settled

    arr = np.zeros((total, TRACE_NUM_COLS), dtype=np.float64)
    arr[:, COL['step']] = np.arange(1, total + 1, dtype=np.float64)
    arr[:, COL['sim_ns']] = arr[:, COL['step']] * 1_000_000.0  # exact 1 kHz

    idx = 0
    # 1. Seated at Station A slot 2, grasped
    sl = slice(idx, idx + n_pick_rest)
    arr[sl, COL['bx']] = STATION_A_POSE[0]
    arr[sl, COL['by']] = STATION_A_POSE[1]
    arr[sl, COL['bz']] = 0.0005
    arr[sl, COL['b_yaw']] = STATION_A_POSE[2]
    arr[sl, COL['qL']] = -0.01184
    arr[sl, COL['qR']] = -0.01184
    arr[sl, COL['tx']] = src_xyz[0] + 0.00008  # +0.08 mm (< 0.30 mm)
    arr[sl, COL['ty']] = src_xyz[1] - 0.00005
    arr[sl, COL['tz']] = src_xyz[2]
    arr[sl, COL['left_pts']] = 2
    arr[sl, COL['right_pts']] = 2
    arr[sl, COL['left_depth']] = 0.00025
    arr[sl, COL['right_depth']] = 0.00025
    arr[sl, COL['seat_pts']] = 2
    arr[sl, COL['seat_depth']] = 0.0001
    idx += n_pick_rest

    # 2. Vertical lift out of A2 guide bore
    sl = slice(idx, idx + n_pick_lift)
    z_lift = np.linspace(src_xyz[2], z_over, n_pick_lift)
    arr[sl, COL['bx']] = STATION_A_POSE[0]
    arr[sl, COL['by']] = STATION_A_POSE[1]
    arr[sl, COL['bz']] = 0.0005
    arr[sl, COL['b_yaw']] = STATION_A_POSE[2]
    arr[sl, COL['qL']] = -0.01184
    arr[sl, COL['qR']] = -0.01184
    arr[sl, COL['tx']] = src_xyz[0] + 0.00010
    arr[sl, COL['ty']] = src_xyz[1] - 0.00006
    arr[sl, COL['tz']] = z_lift
    arr[sl, COL['left_pts']] = 2
    arr[sl, COL['right_pts']] = 2
    arr[sl, COL['left_depth']] = 0.00025
    arr[sl, COL['right_depth']] = 0.00025
    idx += n_pick_lift

    # 3. Carry transit from A to B (elevated above +15 mm)
    sl = slice(idx, idx + n_carry)
    frac = np.linspace(0.0, 1.0, n_carry)
    arr[sl, COL['bx']] = STATION_A_POSE[0] + frac * (STATION_B_POSE[0] - STATION_A_POSE[0])
    arr[sl, COL['by']] = STATION_A_POSE[1] + frac * (STATION_B_POSE[1] - STATION_A_POSE[1])
    arr[sl, COL['bz']] = 0.0005
    arr[sl, COL['b_yaw']] = STATION_A_POSE[2] + frac * (STATION_B_POSE[2] - STATION_A_POSE[2])
    arr[sl, COL['qL']] = -0.01184
    arr[sl, COL['qR']] = -0.011835  # 0.005 mm sync diff (< 0.10 mm)
    arr[sl, COL['tx']] = src_xyz[0] + frac * (dst_xyz[0] - src_xyz[0])
    arr[sl, COL['ty']] = src_xyz[1] + frac * (dst_xyz[1] - src_xyz[1])
    arr[sl, COL['tz']] = z_over
    arr[sl, COL['left_pts']] = 2
    arr[sl, COL['right_pts']] = 2
    arr[sl, COL['left_depth']] = 0.00025
    arr[sl, COL['right_depth']] = 0.00025
    idx += n_carry

    # 4. Controlled vertical insertion into Station B slot 1 (bilaterally held, zero slip!)
    i_insert_start = idx
    z_desc = np.linspace(z_over, dst_xyz[2], n_insert)
    # Solve exact IK every 50 steps and linearly interpolate joints (flange matches within <0.05 mm)
    knot_i = np.linspace(0, n_insert - 1, 21).astype(int)
    knot_q = []
    q_prev = q_over
    for ki in knot_i:
        q_prev = _solve_simple_ik_for_tube(b_xyz, b_yaw, (dst_xyz[0] + 0.00005, dst_xyz[1] - 0.00004, z_desc[ki]), q_seed=q_prev)
        knot_q.append(q_prev)
    knot_q = np.array(knot_q)
    q_desc = np.column_stack([np.interp(np.arange(n_insert), knot_i, knot_q[:, j]) for j in range(6)])
    p_fl_desc, R_fl_desc = fk_world_flange_batch(
        np.tile(b_xyz, (n_insert, 1)),
        np.tile([0.0, 0.0, b_yaw], (n_insert, 1)),
        q_desc,
    )
    tube_desc = p_fl_desc + np.einsum('nij,j->ni', R_fl_desc, np.array([-0.00184, -0.01650, 0.20905]))

    sl = slice(idx, idx + n_insert)
    arr[sl, COL['bx']] = b_xyz[0]
    arr[sl, COL['by']] = b_xyz[1]
    arr[sl, COL['bz']] = b_xyz[2]
    arr[sl, COL['b_yaw']] = b_yaw
    arr[sl, COL['qL']] = -0.01184
    arr[sl, COL['qR']] = -0.01184
    arr[sl, COL['tx']:COL['tz'] + 1] = tube_desc
    arr[sl, COL['left_pts']] = 2
    arr[sl, COL['right_pts']] = 2
    arr[sl, COL['left_depth']] = 0.00025
    arr[sl, COL['right_depth']] = 0.00025
    arr[sl, COL['j1']:COL['j6'] + 1] = q_desc
    idx += n_insert

    # 5. Seated on B1 seat while still bilaterally held BEFORE release authorization
    i_seat_start = idx
    sl = slice(idx, idx + n_seat_hold)
    arr[sl, COL['bx']] = b_xyz[0]
    arr[sl, COL['by']] = b_xyz[1]
    arr[sl, COL['bz']] = b_xyz[2]
    arr[sl, COL['b_yaw']] = b_yaw
    arr[sl, COL['qL']] = -0.01184
    arr[sl, COL['qR']] = -0.01184
    arr[sl, COL['tx']:COL['tz'] + 1] = tube_desc[-1]
    arr[sl, COL['left_pts']] = 2
    arr[sl, COL['right_pts']] = 2
    arr[sl, COL['left_depth']] = 0.00025
    arr[sl, COL['right_depth']] = 0.00025
    arr[sl, COL['seat_pts']] = 2
    arr[sl, COL['seat_depth']] = 0.00012
    arr[sl, COL['j1']:COL['j6'] + 1] = q_desc[-1]
    idx += n_seat_hold

    # 6. Controller authorizes release while seated & still holding, then jaws begin opening
    i_auth_start = idx
    sl = slice(idx, idx + n_auth_hold)
    arr[sl, COL['bx']] = b_xyz[0]
    arr[sl, COL['by']] = b_xyz[1]
    arr[sl, COL['bz']] = b_xyz[2]
    arr[sl, COL['b_yaw']] = b_yaw
    arr[sl, COL['qL']] = np.linspace(-0.01184, -0.0105, n_auth_hold)
    arr[sl, COL['qR']] = np.linspace(-0.01184, -0.0105, n_auth_hold)
    arr[sl, COL['tx']:COL['tz'] + 1] = tube_desc[-1]
    arr[sl, COL['left_pts']] = 2
    arr[sl, COL['right_pts']] = 2
    arr[sl, COL['left_depth']] = 0.00015
    arr[sl, COL['right_depth']] = 0.00015
    arr[sl, COL['seat_pts']] = 2
    arr[sl, COL['seat_depth']] = 0.00012
    arr[sl, COL['j1']:COL['j6'] + 1] = q_desc[-1]
    arr[sl, COL['release_auth']] = 1.0
    idx += n_auth_hold

    # 7. Jaws finish opening (contact clears, tube remains settled on seat with 0 drop)
    i_release_clear = idx
    sl = slice(idx, idx + n_release_open)
    arr[sl, COL['bx']] = b_xyz[0]
    arr[sl, COL['by']] = b_xyz[1]
    arr[sl, COL['bz']] = b_xyz[2]
    arr[sl, COL['b_yaw']] = b_yaw
    arr[sl, COL['qL']] = np.linspace(-0.0105, 0.004, n_release_open)
    arr[sl, COL['qR']] = np.linspace(-0.0105, 0.004, n_release_open)
    arr[sl, COL['tx']:COL['tz'] + 1] = tube_desc[-1]
    arr[sl, COL['seat_pts']] = 2
    arr[sl, COL['seat_depth']] = 0.00012
    arr[sl, COL['j1']:COL['j6'] + 1] = q_desc[-1]
    arr[sl, COL['release_auth']] = 1.0
    idx += n_release_open

    # 8. Post-release settled & arm retreated (>1 s with zero finger contact)
    sl = slice(idx, idx + n_settled)
    arr[sl, COL['bx']] = b_xyz[0]
    arr[sl, COL['by']] = b_xyz[1]
    arr[sl, COL['bz']] = b_xyz[2]
    arr[sl, COL['b_yaw']] = b_yaw
    arr[sl, COL['qL']] = 0.004
    arr[sl, COL['qR']] = 0.004
    arr[sl, COL['tx']:COL['tz'] + 1] = tube_desc[-1]
    arr[sl, COL['seat_pts']] = 2
    arr[sl, COL['seat_depth']] = 0.00012
    arr[sl, COL['j1']:COL['j6'] + 1] = q_over
    arr[sl, COL['release_auth']] = 0.0

    meta = dict(
        src_xyz=src_xyz,
        dst_xyz=dst_xyz,
        i_insert_start=i_insert_start,
        i_seat_start=i_seat_start,
        i_auth_start=i_auth_start,
        i_release_clear=i_release_clear,
    )
    return arr, meta


def _build_valid_fault_stop_trace() -> Tuple[np.ndarray, dict]:
    """Synthesize a valid 1 kHz 33-col fault-stop trace: holding aloft, stopped cleanly."""
    n = 1500  # 1.5 s at 1 kHz
    arr = np.zeros((n, TRACE_NUM_COLS), dtype=np.float64)
    arr[:, COL['step']] = np.arange(1, n + 1, dtype=np.float64)
    arr[:, COL['sim_ns']] = arr[:, COL['step']] * 1_000_000.0
    # Moving gently for first 0.6 s, then completely stopped for last 0.9 s
    arr[:600, COL['bx']] = np.linspace(1.55, 1.55, 600)
    arr[:600, COL['by']] = np.linspace(-0.70, -0.35, 600)
    arr[600:, COL['bx']] = 1.55
    arr[600:, COL['by']] = -0.35
    arr[:, COL['bz']] = 0.0005
    arr[:, COL['qL']] = -0.01184
    arr[:, COL['qR']] = -0.01184
    arr[:, COL['tx']] = arr[:, COL['bx']] + 0.50
    arr[:, COL['ty']] = arr[:, COL['by']]
    arr[:, COL['tz']] = 1.102  # elevated in carry_stow (+38.5 mm above seat)
    arr[:, COL['left_pts']] = 2
    arr[:, COL['right_pts']] = 2
    arr[:, COL['left_depth']] = 0.00025
    arr[:, COL['right_depth']] = 0.00025
    fault_check = {k: True for k in REQUIRED_FAULT_FLAGS}
    fault_check['injected_xy'] = [1.55, -0.35]
    return arr, fault_check


def test_valid_controlled_insertion_passes(tmp_path):
    arr, _ = _build_valid_nominal_trace()
    tr = tmp_path / 'valid.tsv'
    _write_trace(tr, arr)
    res = grade_nominal_trace(tr)
    assert res['schema_valid'] is True
    assert res['all_passed'] is True, f"Expected pass, failed checks: {res['checks']}, metrics: {res['metrics']}"
    m = res['metrics']
    assert m['pick_guide_over_0_30mm'] == 0
    assert m['place_guide_over_0_30mm'] == 0
    assert m['entered_bore_while_held'] is True
    assert m['seat_supported_before_release'] is True
    assert m['release_drop_mm'] <= 0.50
    assert m['release_max_abs_vz_m_s'] <= 0.05
    assert m['max_insert_axial_slip_mm'] <= 2.5
    assert m['neighbor_tube_contact_steps'] == 0
    assert m['final_released_contact_steps'] == 0


def test_single_033mm_sample_inside_place_guide_fails(tmp_path):
    """Codex probes.py counterfactual #1: a single 0.33 mm sample inside B1 bore MUST fail."""
    arr, meta = _build_valid_nominal_trace()
    dst_x, dst_y, _ = meta['dst_xyz']
    k = meta['i_seat_start'] + 10
    arr[k, COL['tx']] = dst_x + 0.00033  # 0.33 mm (> 0.30 mm, <= old 0.35 mm loophole!)
    arr[k, COL['ty']] = dst_y
    tr = tmp_path / 'over_033_place.tsv'
    _write_trace(tr, arr)
    res = grade_nominal_trace(tr)
    assert res['schema_valid'] is True
    assert res['metrics']['place_guide_over_0_30mm'] == 1
    assert res['metrics']['place_guide_max_radial_mm'] == pytest.approx(0.33, abs=1e-4)
    assert res['checks']['place_guide_clearance'] is False
    assert res['all_passed'] is False


def test_single_033mm_sample_inside_pick_guide_fails(tmp_path):
    """A single 0.33 mm sample inside A2 pick guide bore MUST fail."""
    arr, meta = _build_valid_nominal_trace()
    src_x, src_y, _ = meta['src_xyz']
    arr[120, COL['tx']] = src_x + 0.00033
    arr[120, COL['ty']] = src_y
    tr = tmp_path / 'over_033_pick.tsv'
    _write_trace(tr, arr)
    res = grade_nominal_trace(tr)
    assert res['metrics']['pick_guide_over_0_30mm'] == 1
    assert res['checks']['pick_guide_clearance'] is False
    assert res['all_passed'] is False


def test_tilted_tube_inside_guide_fails_6d_r_eff(tmp_path):
    """Even with tube center at r=0.00 mm, 2 deg tilt while body spans guide exceeds 0.30 mm."""
    arr, meta = _build_valid_nominal_trace()
    dst_x, dst_y, _ = meta['dst_xyz']
    # Find sample during B1 insertion where tz ~ 1.080 m (body spans entire [1.0635, 1.0665] guide)
    k = meta['i_insert_start'] + int(0.70 * (meta['i_seat_start'] - meta['i_insert_start']))
    arr[k, COL['tx']] = dst_x
    arr[k, COL['ty']] = dst_y
    arr[k, COL['tz']] = 1.080
    arr[k, COL['t_pitch']] = math.radians(2.0)  # 16.5 mm * sin(2 deg) = 0.576 mm at GUIDE_BOT_Z!
    tr = tmp_path / 'tilted.tsv'
    _write_trace(tr, arr)
    res = grade_nominal_trace(tr)
    assert res['metrics']['place_guide_over_0_30mm'] >= 1
    assert res['metrics']['place_guide_max_radial_mm'] > 0.50
    assert res['all_passed'] is False


def test_missing_column_or_bad_header_rejected(tmp_path):
    """Codex probes.py counterfactual #2: missing column 25 / wrong column count MUST fail schema."""
    arr, _ = _build_valid_nominal_trace()

    # (a) Drop column 25 (neighbor_depth) -> 32 cols
    tr_drop25 = tmp_path / 'drop_col25.tsv'
    _write_trace(tr_drop25, np.delete(arr, COL['neighbor_depth'], axis=1))
    r1 = grade_nominal_trace(tr_drop25)
    assert r1['schema_valid'] is False
    assert r1['all_passed'] is False

    # (b) Drop column 24 (neighbor_pts) and adjust header to match 32 cols -> STILL invalid schema!
    tr_drop24 = tmp_path / 'drop_col24.tsv'
    bad_hdr = '# columns: ' + ' '.join(c for c in TRACE_COLUMNS if c != 'neighbor_pts')
    _write_trace(tr_drop24, np.delete(arr, COL['neighbor_pts'], axis=1), header=bad_hdr)
    r2 = grade_nominal_trace(tr_drop24)
    assert r2['schema_valid'] is False
    assert r2['all_passed'] is False

    # (c) Valid 33 cols but missing header comment line -> rejected!
    tr_nohdr = tmp_path / 'no_header.tsv'
    _write_trace(tr_nohdr, arr, header=None)
    r3 = grade_nominal_trace(tr_nohdr)
    assert r3['schema_valid'] is False
    assert r3['all_passed'] is False


def test_nonzero_neighbor_contact_fails(tmp_path):
    """Any positive-depth neighbor tube contact (from arm, fingers, or transfer_tube) MUST fail."""
    arr, meta = _build_valid_nominal_trace()
    arr[meta['i_insert_start'] + 50, COL['neighbor_pts']] = 1
    arr[meta['i_insert_start'] + 50, COL['neighbor_depth']] = 0.0004
    tr = tmp_path / 'neighbor_hit.tsv'
    _write_trace(tr, arr)
    res = grade_nominal_trace(tr)
    assert res['schema_valid'] is True
    assert res['metrics']['neighbor_tube_contact_steps'] == 1
    assert res['checks']['neighbor_zero'] is False
    assert res['all_passed'] is False


def test_uncontrolled_drop_and_sequence_violations_fail(tmp_path):
    """Every controlled-insertion & release sequence violation MUST fail."""
    # (a) Entering B1 guide bore with 0/0 finger contact
    arr, meta = _build_valid_nominal_trace()
    z_entry = GUIDE_TOP_Z + 0.025 - 0.0002
    enter_candidates = np.flatnonzero(
        (np.arange(len(arr)) >= meta['i_insert_start']) & (arr[:, COL['tz']] <= z_entry)
    )
    k_enter = int(enter_candidates[0])
    arr[k_enter - 5:k_enter + 5, COL['left_pts']:COL['right_depth'] + 1] = 0.0
    tr_a = tmp_path / 'enter_unheld.tsv'
    _write_trace(tr_a, arr)
    ra = grade_nominal_trace(tr_a)
    assert ra['metrics']['entered_bore_while_held'] is False
    assert ra['all_passed'] is False

    # (b) Vertical release drop > 0.50 mm (2.0 mm drop after last bilateral contact)
    arr, meta = _build_valid_nominal_trace()
    # Hold tube 2.0 mm above seat at release, then drop smoothly onto seat
    k_rel = meta['i_release_clear']
    arr[meta['i_seat_start']:k_rel, COL['tz']] += 0.0020
    arr[k_rel:k_rel + 20, COL['tz']] = np.linspace(arr[k_rel - 1, COL['tz']], meta['dst_xyz'][2], 20)
    tr_b = tmp_path / 'drop_2mm.tsv'
    _write_trace(tr_b, arr)
    rb = grade_nominal_trace(tr_b)
    assert rb['metrics']['release_drop_mm'] > 1.5
    assert rb['checks']['release_drop'] is False
    assert rb['all_passed'] is False

    # (c) Fast drop |vz| > 0.05 m/s at release (0.3 mm in 1 ms = 0.30 m/s)
    arr, meta = _build_valid_nominal_trace()
    k_rel = meta['i_release_clear']
    arr[meta['i_seat_start']:k_rel, COL['tz']] += 0.0003
    # Instant 0.3 mm drop in 1 ms -> |vz| = 0.30 m/s > 0.05 m/s (even though drop_mm = 0.30 <= 0.50!)
    tr_c = tmp_path / 'fast_vz.tsv'
    _write_trace(tr_c, arr)
    rc = grade_nominal_trace(tr_c)
    assert rc['metrics']['release_max_abs_vz_m_s'] > 0.20
    assert rc['checks']['release_vz'] is False
    assert rc['all_passed'] is False

    # (d) Release authorized BEFORE tube reaches seat support
    arr, meta = _build_valid_nominal_trace()
    arr[meta['i_seat_start'] - 20:meta['i_auth_start'], COL['release_auth']] = 1.0
    tr_d = tmp_path / 'premature_auth.tsv'
    _write_trace(tr_d, arr)
    rd = grade_nominal_trace(tr_d)
    assert rd['metrics']['seat_supported_before_release'] is False
    assert rd['all_passed'] is False

    # (e) Excessive axial slip (> 2.5 mm) during B1 insertion (tube stalls while flange descends 10 mm)
    arr, meta = _build_valid_nominal_trace()
    k0 = meta['i_insert_start'] + 200
    k1 = meta['i_insert_start'] + 450
    arr[k0:k1, COL['tz']] = arr[k0, COL['tz']]  # tube stuck while arm keeps moving down
    tr_e = tmp_path / 'axial_slip.tsv'
    _write_trace(tr_e, arr)
    re_res = grade_nominal_trace(tr_e)
    assert re_res['metrics']['max_insert_axial_slip_mm'] > 10.0
    assert re_res['checks']['insert_axial_slip'] is False
    assert re_res['all_passed'] is False


def test_legacy_b9420ee_freefall_trace_fails(tmp_path):
    """Feed the REAL archived b9420ee free-fall trace into the new grader -> MUST fail both
    strict schema validation (22-col) AND physical controlled-insertion checks (when upgraded to 33-col)."""
    zip_path = REPO_ROOT / 'tmp/integrate_review_20261226/output/gemini_audit_20261231/M4_raw_b9420ee.zip'
    extracted = REPO_ROOT / 'tmp/m4_ros2_fullstack_20261231/nominal/m4_trace.tsv'

    if extracted.is_file():
        raw_path = extracted
        legacy = np.loadtxt(raw_path)
    elif zip_path.is_file():
        with zipfile.ZipFile(zip_path, 'r') as zf:
            raw_bytes = zf.read('archive/nominal/m4_trace.tsv')
        raw_path = tmp_path / 'b9420ee_nominal_22col.tsv'
        raw_path.write_bytes(raw_bytes)
        legacy = np.loadtxt(raw_path)
    else:
        pytest.skip('Archived b9420ee nominal trace not present in this checkout')

    # 1. Raw legacy 22-col trace fails strict schema check immediately
    r_raw = grade_nominal_trace(raw_path)
    assert r_raw['schema_valid'] is False
    assert r_raw['all_passed'] is False

    # 2. Even if mapped into valid 33-col format (with realistic seat_pts and release_auth at t=341.857s),
    #    the b9420ee trace MUST STILL FAIL on physical controlled-insertion & drop gates!
    #    Take a compact slice preserving Station A pick (0..82500 decimated outside critical windows)
    #    plus full 1 kHz Station B placement (336000..end).
    idx_a = np.arange(0, 82500, 10)
    idx_b = np.arange(336000, len(legacy))
    sub = legacy[np.concatenate([idx_a, idx_b])]
    up = np.zeros((len(sub), TRACE_NUM_COLS), dtype=np.float64)
    up[:, COL['step']] = sub[:, 0]
    up[:, COL['sim_ns']] = sub[:, 1]
    up[:, COL['bx']:COL['bz'] + 1] = sub[:, 2:5]
    up[:, COL['b_yaw']] = sub[:, 5]
    up[:, COL['qL']:COL['qR'] + 1] = sub[:, 6:8]
    up[:, COL['tx']:COL['tz'] + 1] = sub[:, 8:11]
    up[:, COL['left_pts']:COL['right_depth'] + 1] = sub[:, 11:15]
    up[:, COL['j1']:COL['j6'] + 1] = sub[:, 15:21]
    up[:, COL['neighbor_pts']] = sub[:, 21]
    # Give b9420ee best-case seat contact once settled and release_auth at actual release (341.857s)
    settled_mask = up[:, COL['tz']] <= (TUBE_INIT_Z + 0.001)
    up[settled_mask, COL['seat_pts']] = 1
    up[settled_mask, COL['seat_depth']] = 0.0001
    auth_mask = (up[:, COL['sim_ns']] >= 341_857_000_000) & (up[:, COL['sim_ns']] <= 342_500_000_000)
    up[auth_mask, COL['release_auth']] = 1.0

    up_path = tmp_path / 'b9420ee_upgraded_33col.tsv'
    _write_trace(up_path, up)
    r_up = grade_nominal_trace(up_path)
    assert r_up['schema_valid'] is True
    assert r_up['all_passed'] is False
    m = r_up['metrics']
    assert m['entered_bore_while_held'] is False
    assert m['seat_supported_before_release'] is False
    assert m['release_drop_mm'] > 20.0
    assert m['release_max_abs_vz_m_s'] > 0.50
    assert m['max_insert_axial_slip_mm'] > 20.0
    assert m['place_guide_over_0_30mm'] > 0


def test_fault_stop_valid_and_counterfactuals(tmp_path):
    """Codex probes.py counterfactual #3: fault-stop with dropped tube / lost contact / moving base MUST fail."""
    arr, fc = _build_valid_fault_stop_trace()
    tr_ok = tmp_path / 'fault_ok.tsv'
    _write_trace(tr_ok, arr)
    r_ok = grade_fault_stop_trace(tr_ok, fc, tf_unique=True)
    assert r_ok['schema_valid'] is True
    assert r_ok['all_passed'] is True
    assert r_ok['trace_audit']['last_400ms_continuous_bilateral'] is True
    assert r_ok['trace_audit']['tube_drop_mm'] < 0.01
    assert r_ok['trace_audit']['base_disp_last_100ms_mm'] < 0.01

    # (a) Exact Codex probes.py counterfactual: 8 flags still True, last 400 ms zero contact & dropped tube!
    bad_drop = arr.copy()
    bad_drop[-400:, COL['tz']] = 0.025
    bad_drop[-400:, COL['left_pts']:COL['right_depth'] + 1] = 0.0
    tr_drop = tmp_path / 'fault_dropped.tsv'
    _write_trace(tr_drop, bad_drop)
    r_drop = grade_fault_stop_trace(tr_drop, fc, tf_unique=True)
    assert r_drop['checks']['fault_flags_ok'] is True
    assert r_drop['checks']['last_400ms_continuous_bilateral'] is False
    assert r_drop['checks']['no_tube_drop'] is False
    assert r_drop['all_passed'] is False

    # (b) Tube drops 5 mm while spoofing 2/2 contact -> still fails no_tube_drop!
    bad_slip = arr.copy()
    bad_slip[-200:, COL['tz']] -= 0.005
    tr_slip = tmp_path / 'fault_5mm_drop.tsv'
    _write_trace(tr_slip, bad_slip)
    r_slip = grade_fault_stop_trace(tr_slip, fc, tf_unique=True)
    assert r_slip['checks']['no_tube_drop'] is False
    assert r_slip['all_passed'] is False

    # (c) Base creeps 1.2 mm in last 100 ms (> 0.5 mm limit) -> fails base_stationary_100ms!
    bad_creep = arr.copy()
    bad_creep[-100:, COL['bx']] += np.linspace(0.0, 0.0012, 100)
    tr_creep = tmp_path / 'fault_creep.tsv'
    _write_trace(tr_creep, bad_creep)
    r_creep = grade_fault_stop_trace(tr_creep, fc, tf_unique=True)
    assert r_creep['checks']['base_stationary_100ms'] is False
    assert r_creep['all_passed'] is False

    # (d) Missing column -> schema_valid=False, all_passed=False
    tr_bad_schema = tmp_path / 'fault_22col.tsv'
    _write_trace(tr_bad_schema, arr[:, :22], header=None)
    r_sch = grade_fault_stop_trace(tr_bad_schema, fc, tf_unique=True)
    assert r_sch['schema_valid'] is False
    assert r_sch['all_passed'] is False


def test_paired_scan_comparison():
    """Verify timestamp-paired & bearing-sector-matched /scan vs /scan_low audit."""
    n = 101
    angs = np.linspace(-0.6, 0.6, n)
    inc = float(angs[1] - angs[0])

    # Wall at 2.5 m everywhere on upper scan; low tray at 0.90 m around bearing 0 rad on low scan
    up_ranges = np.full(n, 2.50, dtype=np.float64)
    lo_ranges = np.full(n, 2.50, dtype=np.float64)
    lo_ranges[45:56] = 0.90

    up = dict(stamp_s=100.00, angle_min=-0.6, angle_increment=inc, range_min=0.05, range_max=10.0, ranges=up_ranges)
    lo = dict(stamp_s=100.08, angle_min=-0.6, angle_increment=inc, range_min=0.05, range_max=10.0, ranges=lo_ranges)

    res = compare_paired_scans(up, lo, max_dt_s=0.15)
    assert res is not None
    assert res['low_only_detected'] is True
    assert res['min_paired_delta_m'] == pytest.approx(-1.60, abs=1e-6)
    assert res['dt_s'] == pytest.approx(0.08, abs=1e-6)

    # Timestamp gap > 0.15 s -> MUST be rejected (None)
    lo_stale = dict(lo, stamp_s=100.25)
    assert compare_paired_scans(up, lo_stale, max_dt_s=0.15) is None

    # Same obstacle visible on BOTH scans (no low-only tray) -> low_only_detected=False
    up_same = dict(up, ranges=lo_ranges.copy())
    res_same = compare_paired_scans(up_same, lo, max_dt_s=0.15)
    assert res_same is not None
    assert res_same['low_only_detected'] is False
    assert abs(res_same['min_paired_delta_m']) < 1e-6


def test_world_builder_rack_sensors_and_lab_no_tray(monkeypatch):
    """Verify rack offline audit sensors and lab_world include_low_tray A/B toggle."""
    ref_sdf = REPO_ROOT / 'output/sightline_20261224/small_centre_seat.sdf'
    if not ref_sdf.is_file():
        pytest.skip('small_centre_seat.sdf not present')

    import world_builder  # noqa: PLC0415
    monkeypatch.setattr(world_builder, 'SMALL_REF_SDF', ref_sdf)

    # Check rack audit sensors with physical_neighbor_tubes=True
    rack, _ = build_station_rack(
        'station_a_rack', 1.55, -1.05, yaw=0.0,
        hole_mode='drawing_15_6mm', physical_neighbor_tubes=True, active_slots=(1, 2),
    )
    panel = rack.find("link[@name='panel']")
    sensors = {s.get('name'): [c.text for c in s.findall('contact/collision')] for s in panel.findall('sensor')}
    assert 'rack_guide_contact' in sensors
    assert 'rack_seat_contact' in sensors
    assert 'rack_neighbor_contact' in sensors
    assert sensors['rack_seat_contact'] == ['seat_col']
    assert len(sensors['rack_guide_contact']) > 50
    assert all(c.startswith('guide_') for c in sensors['rack_guide_contact'])
    assert set(sensors['rack_neighbor_contact']) == {'neighbor_tube0_col', 'neighbor_tube3_col', 'neighbor_tube4_col'}

    # Check lab_world include_low_tray True vs False
    dummy_robot = ET.fromstring('<model name="dummy_robot"/>')
    dummy_tube = ET.fromstring('<model name="transfer_tube"/>')
    w_on = build_chemistry_lab_world(
        'test_on', dummy_robot, dummy_tube,
        hole_mode='drawing_15_6mm', physical_neighbor_tubes=True, include_low_tray=True,
    )
    w_off = build_chemistry_lab_world(
        'test_off', dummy_robot, dummy_tube,
        hole_mode='drawing_15_6mm', physical_neighbor_tubes=True, include_low_tray=False,
    )
    models_on = {m.get('name') for m in w_on.findall('world/model')}
    models_off = {m.get('name') for m in w_off.findall('world/model')}
    assert 'low_spill_tray_obstacle' in models_on
    assert 'low_spill_tray_obstacle' not in models_off
    assert models_on - {'low_spill_tray_obstacle'} == models_off

    # Invalid finger_contact_model raises ValueError
    with pytest.raises(ValueError):
        build_robot_model(finger_contact_model='unknown_model')

#!/usr/bin/env python3
"""Milestone 4 (M4): Full-Stack Sim-to-Real ROS 2 Architecture Evaluator & Video Recorder.

Launches the REAL production launch file:
    ros2 launch atom_mobile_manip mobile_manip.launch.py backend:=gazebo use_sim_time:=true ...

Zero direct Gazebo control! Every single navigation, localization, obstacle avoidance,
fine-adjust, arm trajectory, gripper grasp, and safety-stop command travels strictly through
the real ROS 2 nodes (atom_base + Nav2 + AMCL + EKF + atom_mobile_manip).

Supports:
  - Nominal mode: full Station A (Opentrons Flex, 0 deg) -> autonomous Nav2 around island &
    unmapped 21.5 cm low spill tray -> Station B (DynaPro NanoStar, +90 deg) transfer +
    4-panel broadcast H.264 HUD video showing live Nav2 /plan, AMCL pose, wrist RGB & Livox radar.
  - --fault-stop mode: injects /atom/safety/stop=True mid-transit while carrying the tube,
    proving synchronized lockdown across velocity_gate, mission_manager, gripper_sim_bridge,
    and manip_skill_server, plus reset-without-autoresume and 1 kHz trace hold/stop verification.
  - --nav-only & --no-tray modes: identical-start/identical-waypoint low-obstacle A/B controls.
  - --finger-model v_cradle_pad|flat_audited: gripper contact model A/B control.

Trace grading functions (`grade_nominal_trace`, `grade_fault_stop_trace`, `compare_paired_scans`,
`load_and_validate_trace`) are pure Python + NumPy and importable with ZERO ROS/Gazebo dependencies.
"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple
import xml.etree.ElementTree as ET

import numpy as np

_THIS_DIR = str(Path(__file__).resolve().parent)
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

from lab_world import (  # noqa: E402
    SPAWN_POSE, STATION_A_POSE, STATION_B_POSE, build_chemistry_lab_world,
)
from world_builder import (  # noqa: E402
    GUIDE_TOP_Z, SEAT_TOP_Z, SLOT1_Y_REL, SLOT2_Y_REL, TUBE_INIT_Z, TUBE_LEN,
    TUBE_RAD, TUBE_X_REL, build_dynamic_tube, build_robot_model, make_observer_cam,
)

# Exact 33-column 1 kHz trace schema emitted by atom::MobileTrace (mobile_trace.cc).
TRACE_COLUMNS: Tuple[str, ...] = (
    'step', 'sim_ns',
    'bx', 'by', 'bz', 'b_roll', 'b_pitch', 'b_yaw',
    'qL', 'qR',
    'tx', 'ty', 'tz', 't_roll', 't_pitch', 't_yaw',
    'left_pts', 'right_pts', 'left_depth', 'right_depth',
    'guide_wall_pts', 'guide_wall_depth',
    'seat_pts', 'seat_depth',
    'neighbor_pts', 'neighbor_depth',
    'j1', 'j2', 'j3', 'j4', 'j5', 'j6',
    'release_auth',
)
TRACE_NUM_COLS = len(TRACE_COLUMNS)
assert TRACE_NUM_COLS == 33
TRACE_HEADER_PREFIX = '# columns:'
TRACE_HEADER_LINE = f'{TRACE_HEADER_PREFIX} ' + ' '.join(TRACE_COLUMNS)

COL = {name: idx for idx, name in enumerate(TRACE_COLUMNS)}

# Exact UF850 kinematic chain matching atom_mobile_dart.urdf.xacro & atom_mobile_manip/common.py.
LINK_BASE_Z_M = 0.974
UF850_JOINTS = (
    ((0.0, 0.0, 0.364), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (1.5708, -1.5708, 0.0)),
    ((0.39, 0.0, 0.0), (-3.1416, 0.0, -1.5708)),
    ((0.15, 0.426, 0.0), (-1.5708, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (-1.5708, 0.0, 0.0)),
    ((0.0, -0.09, 0.0), (1.5708, 0.0, 0.0)),
)

# Physical bore & grading thresholds (Codex #01 & #04).
BORE_CLEARANCE_LIMIT_MM = 0.30
GUIDE_ENTRY_EPS_M = 0.0002          # 0.20 mm below GUIDE_TOP_Z to ignore rim-top rest penetration
SEAT_SUPPORT_MAX_Z_MM = 0.50
RELEASE_DROP_MAX_MM = 0.50
RELEASE_MAX_ABS_VZ_M_S = 0.05
MAX_INSERT_AXIAL_SLIP_MM = 2.50
FAULT_STOP_HOLD_WINDOW_S = 0.400
FAULT_STOP_MAX_DROP_MM = 2.00
FAULT_STOP_BASE_WINDOW_S = 0.100
FAULT_STOP_MAX_BASE_DISP_MM = 0.50

REQUIRED_FAULT_FLAGS: Tuple[str, ...] = (
    'stopped_bus_latched',
    'velocity_gate_stopped',
    'velocity_gate_disabled',
    'velocity_gate_zero_cmd',
    'gripper_saw_stop',
    'manip_rejected_while_stopped',
    'reset_cleared_stop',
    'reset_kept_base_disabled',
)

REQUIRED_NODES = {
    'ekf_filter_node',
    'base_velocity_gate',
    'map_server',
    'amcl',
    'planner_server',
    'controller_server',
    'bt_navigator',
    'collision_monitor',
    'mission_manager',
    'fine_adjust_server',
    'atom_wrist_perception',
    'atom_arm_sim_bridge',
    'atom_gripper_sim_bridge',
    'atom_manip_skill_server',
    'atom_mobile_manip_coordinator',
}

RADAR_MAX_M = 2.45
DEFAULT_TRAY_X = 0.15
DEFAULT_TRAY_Y = 0.78
DEFAULT_TRAY_HALF_XY = 0.17


# ---------------------------------------------------------------------------
# Pure Python + NumPy kinematics, schema validation, and trace grading helpers
# (zero ROS / Gazebo / OpenCV dependencies)
# ---------------------------------------------------------------------------

def _rpy_matrix_scalar(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=np.float64)


def _rpy_matrix_batch(rpy: np.ndarray) -> np.ndarray:
    """Vectorized intrinsic-ZYX (roll, pitch, yaw) rotation matrices of shape (N, 3, 3)."""
    r, p, y = rpy[:, 0], rpy[:, 1], rpy[:, 2]
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    R = np.empty((len(r), 3, 3), dtype=np.float64)
    R[:, 0, 0] = cy * cp
    R[:, 0, 1] = cy * sp * sr - sy * cr
    R[:, 0, 2] = cy * sp * cr + sy * sr
    R[:, 1, 0] = sy * cp
    R[:, 1, 1] = sy * sp * sr + cy * cr
    R[:, 1, 2] = sy * sp * cr - cy * sr
    R[:, 2, 0] = -sp
    R[:, 2, 1] = cp * sr
    R[:, 2, 2] = cp * cr
    return R


def _rotz_batch(angles: np.ndarray) -> np.ndarray:
    c, s = np.cos(angles), np.sin(angles)
    R = np.zeros((len(angles), 3, 3), dtype=np.float64)
    R[:, 0, 0] = c
    R[:, 0, 1] = -s
    R[:, 1, 0] = s
    R[:, 1, 1] = c
    R[:, 2, 2] = 1.0
    return R


_UF850_FIXED_XYZ = tuple(np.array(xyz, dtype=np.float64) for xyz, _ in UF850_JOINTS)
_UF850_FIXED_R = tuple(_rpy_matrix_scalar(*rpy) for _, rpy in UF850_JOINTS)


def fk_world_flange_batch(
    base_xyz: np.ndarray,
    base_rpy: np.ndarray,
    q: np.ndarray,
    link_base_z: float = LINK_BASE_Z_M,
) -> Tuple[np.ndarray, np.ndarray]:
    """Exact vectorized 6D forward kinematics from world -> tool_flange (N, 3) & (N, 3, 3)."""
    p = np.array(base_xyz, dtype=np.float64, copy=True)
    R = _rpy_matrix_batch(np.asarray(base_rpy, dtype=np.float64))
    p += R @ np.array([0.0, 0.0, float(link_base_z)], dtype=np.float64)
    q_arr = np.asarray(q, dtype=np.float64)
    for j in range(6):
        p += R @ _UF850_FIXED_XYZ[j]
        R = (R @ _UF850_FIXED_R[j]) @ _rotz_batch(q_arr[:, j])
    return p, R


def station_slot_world_xyz(
    station_pose: Tuple[float, float, float],
    slot_y_rel: float,
    seat_top_z_m: float = SEAT_TOP_Z,
) -> Tuple[float, float, float]:
    """Exact unrounded world (x, y, z) in meters for a rack slot center from station pose."""
    bx, by, yaw = float(station_pose[0]), float(station_pose[1]), float(station_pose[2])
    c, s = math.cos(yaw), math.sin(yaw)
    wx = bx + TUBE_X_REL * c - float(slot_y_rel) * s
    wy = by + TUBE_X_REL * s + float(slot_y_rel) * c
    wz = float(seat_top_z_m) + TUBE_LEN * 0.5
    return (wx, wy, wz)


def load_and_validate_trace(trace_path: Path) -> Tuple[bool, Optional[str], Optional[np.ndarray]]:
    """Strict 33-column trace loader & schema validator. Never defaults missing columns to zero."""
    p = Path(trace_path)
    if not p.is_file():
        return False, f'trace_file_missing:{p}', None

    header_line = None
    with p.open('r', encoding='utf-8', errors='replace') as fh:
        for raw in fh:
            s = raw.strip()
            if not s:
                continue
            header_line = s
            break
    if header_line is None:
        return False, 'trace_file_empty', None
    if not header_line.startswith(TRACE_HEADER_PREFIX):
        return False, 'missing_columns_header', None
    cols = header_line[len(TRACE_HEADER_PREFIX):].strip().split()
    if tuple(cols) != TRACE_COLUMNS:
        return False, f'header_schema_mismatch:got_{len(cols)}_cols_expected_{TRACE_NUM_COLS}', None

    try:
        arr = np.loadtxt(p, comments='#', ndmin=2)
    except Exception as exc:  # noqa: BLE001
        return False, f'trace_parse_error:{exc}', None

    if arr.ndim != 2 or arr.shape[0] < 2:
        return False, f'trace_too_short:shape={arr.shape}', None
    if arr.shape[1] != TRACE_NUM_COLS:
        return False, f'column_count_mismatch:got_{arr.shape[1]}_expected_{TRACE_NUM_COLS}', None
    if not np.isfinite(arr).all():
        return False, 'non_finite_values_in_trace', None
    if not np.all(np.diff(arr[:, COL['sim_ns']]) > 0):
        return False, 'non_monotonic_sim_ns', None
    nonneg_cols = (
        'left_pts', 'right_pts', 'left_depth', 'right_depth',
        'guide_wall_pts', 'guide_wall_depth',
        'seat_pts', 'seat_depth',
        'neighbor_pts', 'neighbor_depth',
    )
    for cname in nonneg_cols:
        if np.any(arr[:, COL[cname]] < 0.0):
            return False, f'negative_value_in_{cname}', None
    return True, None, arr


def _tube_axis_unit_vectors(t_roll: np.ndarray, t_pitch: np.ndarray, t_yaw: np.ndarray):
    """Exact world-frame tube axis R_tube[:, 2] from intrinsic-ZYX (roll, pitch, yaw)."""
    cr, sr = np.cos(t_roll), np.sin(t_roll)
    cp, sp = np.cos(t_pitch), np.sin(t_pitch)
    cy, sy = np.cos(t_yaw), np.sin(t_yaw)
    ux = cy * sp * cr + sy * sr
    uy = sy * sp * cr - cy * sr
    uz = cp * cr
    return ux, uy, uz


def _bore_radial_eff_mm(
    tx: np.ndarray,
    ty: np.ndarray,
    tz: np.ndarray,
    ux: np.ndarray,
    uy: np.ndarray,
    uz: np.ndarray,
    hole_x_m: float,
    hole_y_m: float,
    guide_bot_z_m: float,
    guide_top_z_m: float,
) -> np.ndarray:
    """Effective radial excursion (mm) of a tilted cylinder intersecting [guide_bot_z, guide_top_z].

    Projects the tube centerline u = R_tube[:, 2] onto the bottom and top planes of the
    intersection interval with [guide_bot_z_m, guide_top_z_m], takes max(r_bot, r_top), and
    adds the exact horizontal-slice semi-major ellipse tilt protrusion R_tube * (1/|uz| - 1).
    """
    half_len = TUBE_LEN * 0.5
    abs_uz = np.abs(uz)
    z_min = tz - half_len * abs_uz
    z_max = tz + half_len * abs_uz
    z_lo = np.maximum(guide_bot_z_m, z_min)
    z_hi = np.minimum(guide_top_z_m, z_max)

    uz_safe = np.where(abs_uz < 1e-6, np.where(uz >= 0.0, 1e-6, -1e-6), uz)
    s_lo = np.clip((z_lo - tz) / uz_safe, -half_len, half_len)
    s_hi = np.clip((z_hi - tz) / uz_safe, -half_len, half_len)

    r_lo = np.hypot((tx + s_lo * ux) - hole_x_m, (ty + s_lo * uy) - hole_y_m)
    r_hi = np.hypot((tx + s_hi * ux) - hole_x_m, (ty + s_hi * uy) - hole_y_m)
    tilt_extra = TUBE_RAD * (1.0 / np.maximum(abs_uz, 1e-3) - 1.0)
    return (np.maximum(r_lo, r_hi) + tilt_extra) * 1000.0


def audit_tray_crossing(
    arr: np.ndarray,
    *,
    tray_x: float = DEFAULT_TRAY_X,
    tray_y: float = DEFAULT_TRAY_Y,
    tray_half_xy: float = DEFAULT_TRAY_HALF_XY,
) -> dict:
    """Compute robot Y when crossing X = tray_x in the north corridor and minimum clearance to tray."""
    bx = arr[:, COL['bx']]
    by = arr[:, COL['by']]
    north_mask = by > 0.20
    if not np.any(north_mask):
        return dict(
            crossed_tray_x=False,
            robot_xy_at_tray_x_m=None,
            robot_y_at_tray_x_m=None,
            min_base_to_tray_m=None,
        )
    idx_n = np.flatnonzero(north_mask)
    k = idx_n[int(np.argmin(np.abs(bx[idx_n] - tray_x)))]
    crossed = bool(abs(float(bx[k]) - tray_x) <= 0.15)
    tray_dist = np.hypot(
        np.maximum(np.abs(bx[idx_n] - tray_x) - tray_half_xy, 0.0),
        np.maximum(np.abs(by[idx_n] - tray_y) - tray_half_xy, 0.0),
    )
    return dict(
        crossed_tray_x=crossed,
        robot_xy_at_tray_x_m=[round(float(bx[k]), 4), round(float(by[k]), 4)] if crossed else None,
        robot_y_at_tray_x_m=round(float(by[k]), 4) if crossed else None,
        min_base_to_tray_m=round(float(np.min(tray_dist)), 4),
    )


def compare_paired_scans(
    upper_scan: dict,
    low_scan: dict,
    *,
    max_dt_s: float = 0.15,
    sector_half_rad: float = 0.045,
    max_detect_range_m: float = 2.20,
    min_delta_m: float = 0.50,
) -> Optional[dict]:
    """Compare timestamp-paired /scan and /scan_low over matching forward bearing sectors.

    Each scan dict has keys: stamp_s, angle_min, angle_increment, range_min, range_max, ranges.
    Returns None if |t_low - t_up| > max_dt_s or no overlapping bearing sectors exist.
    """
    dt_s = abs(float(low_scan['stamp_s']) - float(upper_scan['stamp_s']))
    if dt_s > max_dt_s:
        return None

    r_lo = np.asarray(low_scan['ranges'], dtype=np.float64)
    r_up = np.asarray(upper_scan['ranges'], dtype=np.float64)
    if len(r_lo) == 0 or len(r_up) == 0:
        return None

    ang_lo = float(low_scan['angle_min']) + np.arange(len(r_lo), dtype=np.float64) * float(low_scan['angle_increment'])
    ang_up = float(upper_scan['angle_min']) + np.arange(len(r_up), dtype=np.float64) * float(upper_scan['angle_increment'])

    lo_min, lo_max = float(low_scan['range_min']), float(low_scan['range_max'])
    up_min, up_max = float(upper_scan['range_min']), float(upper_scan['range_max'])

    ok_lo = np.isfinite(r_lo) & (r_lo > lo_min) & (r_lo < lo_max) & (r_lo < max_detect_range_m)
    rx_lo = r_lo * np.cos(ang_lo)
    ry_lo = r_lo * np.sin(ang_lo)
    front_lo = ok_lo & (rx_lo > 0.06) & (np.abs(ry_lo) <= 0.45)
    if not np.any(front_lo):
        return None

    # Upper rays that pass over a low obstacle report +inf or >= range_max; clamp those to up_max.
    up_valid = (~np.isnan(r_up)) & ((r_up > up_min) | np.isposinf(r_up))
    if not np.any(up_valid):
        return None
    ang_up_v = ang_up[up_valid]
    r_up_v = np.where(np.isfinite(r_up[up_valid]) & (r_up[up_valid] < up_max), r_up[up_valid], up_max)

    deltas = []
    low_ranges = []
    for a_l, d_l in zip(ang_lo[front_lo], r_lo[front_lo]):
        sec = np.abs(ang_up_v - a_l) <= sector_half_rad
        if not np.any(sec):
            continue
        r_u_sec = float(np.min(r_up_v[sec]))
        deltas.append(float(d_l) - r_u_sec)
        low_ranges.append(float(d_l))

    if not deltas:
        return None

    min_delta = float(min(deltas))
    return dict(
        dt_s=dt_s,
        matched_beams=len(deltas),
        min_paired_delta_m=min_delta,
        max_upper_minus_low_m=-min_delta,
        low_only_detected=bool(min_delta <= -min_delta_m),
        closest_low_m=float(min(low_ranges)),
    )


def grade_nominal_trace(
    trace_path: Path,
    *,
    src_station_pose: Tuple[float, float, float] = STATION_A_POSE,
    dst_station_pose: Tuple[float, float, float] = STATION_B_POSE,
    src_slot_y_rel: float = SLOT2_Y_REL,
    dst_slot_y_rel: float = SLOT1_Y_REL,
    src_xyz_m: Optional[Tuple[float, float, float]] = None,
    dst_xyz_m: Optional[Tuple[float, float, float]] = None,
    seat_top_z_m: float = SEAT_TOP_Z,
    guide_top_z_m: float = GUIDE_TOP_Z,
    require_pick_guide: bool = True,
    require_carry_window: bool = True,
    extra_checks: Optional[Dict[str, bool]] = None,
) -> dict:
    """Pure, ROS-free strict physical grader for 33-column 1 kHz manipulation traces.

    Enforces:
      - Exact 33-column schema & header validation (missing columns -> schema_valid=False, all_passed=False)
      - Raw unrounded 6D tilt bore clearance across entire tube-body intersection with [GUIDE_BOT_Z, GUIDE_TOP_Z]
      - Zero samples > 0.30 mm at BOTH pick and place guides (`pick_guide_over_0_30mm == 0` & `place_guide_over_0_30mm == 0`)
      - Controlled insertion & release order: entered_bore_while_held -> seat_supported_before_release ->
        release_auth -> release_drop_mm <= 0.50 & release_max_abs_vz_m_s <= 0.05
      - Controlled axial slip during insertion (`max_insert_axial_slip_mm <= 2.5`)
      - Zero neighbor-tube contact steps and zero final released finger contact steps
    """
    ok, schema_err, arr = load_and_validate_trace(trace_path)
    if not ok or arr is None:
        return dict(
            schema_valid=False,
            schema_error=schema_err,
            metrics={},
            checks={'schema_valid': False},
            all_passed=False,
        )

    if src_xyz_m is None:
        src_xyz_m = station_slot_world_xyz(src_station_pose, src_slot_y_rel, seat_top_z_m=seat_top_z_m)
    if dst_xyz_m is None:
        dst_xyz_m = station_slot_world_xyz(dst_station_pose, dst_slot_y_rel, seat_top_z_m=seat_top_z_m)

    src_x_m, src_y_m, _ = float(src_xyz_m[0]), float(src_xyz_m[1]), float(src_xyz_m[2])
    dst_x_m, dst_y_m, dst_z_m = float(dst_xyz_m[0]), float(dst_xyz_m[1]), float(dst_xyz_m[2])
    guide_bot_z_m = float(seat_top_z_m) + 0.025

    sim_s = arr[:, COL['sim_ns']] * 1e-9
    ql_mm = arr[:, COL['qL']] * 1000.0
    qr_mm = arr[:, COL['qR']] * 1000.0
    tx = arr[:, COL['tx']]
    ty = arr[:, COL['ty']]
    tz = arr[:, COL['tz']]
    t_roll = arr[:, COL['t_roll']]
    t_pitch = arr[:, COL['t_pitch']]
    t_yaw = arr[:, COL['t_yaw']]
    lpts = arr[:, COL['left_pts']]
    rpts = arr[:, COL['right_pts']]
    ldepth = arr[:, COL['left_depth']]
    rdepth = arr[:, COL['right_depth']]
    guide_pts = arr[:, COL['guide_wall_pts']]
    guide_depth = arr[:, COL['guide_wall_depth']]
    seat_pts = arr[:, COL['seat_pts']]
    seat_depth = arr[:, COL['seat_depth']]
    neigh_pts = arr[:, COL['neighbor_pts']]
    neigh_depth = arr[:, COL['neighbor_depth']]
    rel_auth = arr[:, COL['release_auth']]

    both = (lpts > 0.0) & (rpts > 0.0) & (ldepth > 0.0) & (rdepth > 0.0)
    any_finger = ((lpts > 0.0) & (ldepth > 0.0)) | ((rpts > 0.0) & (rdepth > 0.0))

    # Raw unrounded final position accuracy
    final_tx_mm = float(tx[-1]) * 1000.0
    final_ty_mm = float(ty[-1]) * 1000.0
    final_tz_mm = float(tz[-1]) * 1000.0
    dst_x_mm, dst_y_mm, dst_z_mm = dst_x_m * 1000.0, dst_y_m * 1000.0, dst_z_m * 1000.0
    dst_err_raw = [
        abs(final_tx_mm - dst_x_mm),
        abs(final_ty_mm - dst_y_mm),
        abs(final_tz_mm - dst_z_mm),
    ]
    dst_radial_err_raw_mm = math.hypot(final_tx_mm - dst_x_mm, final_ty_mm - dst_y_mm)

    # 6D tube axis bore clearance across every 1 kHz sample where tube body intersects [GUIDE_BOT_Z, GUIDE_TOP_Z]
    ux, uy, uz = _tube_axis_unit_vectors(t_roll, t_pitch, t_yaw)
    abs_uz = np.abs(uz)
    half_len = TUBE_LEN * 0.5
    z_axis_min = tz - half_len * abs_uz
    z_axis_max = tz + half_len * abs_uz
    body_in_guide = (
        (z_axis_min <= float(guide_top_z_m) - GUIDE_ENTRY_EPS_M)
        & (z_axis_max >= guide_bot_z_m + GUIDE_ENTRY_EPS_M)
    )

    r_src_center = np.hypot(tx - src_x_m, ty - src_y_m)
    r_dst_center = np.hypot(tx - dst_x_m, ty - dst_y_m)
    pick_mask = body_in_guide & (r_src_center < 0.025)
    place_mask = body_in_guide & (r_dst_center < 0.025)

    pick_guide_samples = int(np.sum(pick_mask))
    if pick_guide_samples > 0:
        pick_r_eff_mm = _bore_radial_eff_mm(
            tx[pick_mask], ty[pick_mask], tz[pick_mask],
            ux[pick_mask], uy[pick_mask], uz[pick_mask],
            src_x_m, src_y_m, guide_bot_z_m, float(guide_top_z_m),
        )
        pick_guide_over = int(np.sum(pick_r_eff_mm > BORE_CLEARANCE_LIMIT_MM))
        pick_guide_max_r_raw = float(np.max(pick_r_eff_mm))
    else:
        pick_guide_over = 0
        pick_guide_max_r_raw = 0.0

    place_guide_samples = int(np.sum(place_mask))
    if place_guide_samples > 0:
        place_r_eff_mm = _bore_radial_eff_mm(
            tx[place_mask], ty[place_mask], tz[place_mask],
            ux[place_mask], uy[place_mask], uz[place_mask],
            dst_x_m, dst_y_m, guide_bot_z_m, float(guide_top_z_m),
        )
        place_guide_over = int(np.sum(place_r_eff_mm > BORE_CLEARANCE_LIMIT_MM))
        place_guide_max_r_raw = float(np.max(place_r_eff_mm))
    else:
        place_guide_over = 0
        place_guide_max_r_raw = 0.0

    # Controlled insertion & authorized release sequence gate at destination hole
    n_rows = len(tz)
    arange_n = np.arange(n_rows)
    b_region_idx = np.flatnonzero(r_dst_center < 0.025)
    place_idx = np.flatnonzero(place_mask)

    entered_bore_while_held = False
    seat_supported_before_release = False
    release_auth_seen = False
    idx_bore_enter: Optional[int] = None
    idx_first_seat: Optional[int] = None
    idx_auth: Optional[int] = None
    idx_last_bilat: Optional[int] = None
    idx_last_any: Optional[int] = None
    release_drop_mm: Optional[float] = None
    release_max_abs_vz_m_s: Optional[float] = None
    max_insert_axial_slip_mm: Optional[float] = None

    if len(b_region_idx) > 0 and len(place_idx) > 0:
        idx_b_start = int(b_region_idx[0])
        idx_bore_enter = int(place_idx[0])
        entered_bore_while_held = bool(both[idx_bore_enter])

        in_b_phase = arange_n >= idx_b_start
        z_above_nom_mm = (tz - dst_z_m) * 1000.0
        b_seat_supported = (
            (r_dst_center < 0.025)
            & (seat_pts > 0.0)
            & (seat_depth > 0.0)
            & (z_above_nom_mm <= SEAT_SUPPORT_MAX_Z_MM)
            & (z_above_nom_mm >= -2.0)
        )

        auth_b_idx = np.flatnonzero(in_b_phase & (rel_auth > 0.5))
        if len(auth_b_idx) > 0:
            idx_auth = int(auth_b_idx[0])
            release_auth_seen = True

        bilat_b_idx = np.flatnonzero(in_b_phase & (r_dst_center < 0.025) & both)
        if len(bilat_b_idx) > 0:
            idx_last_bilat = int(bilat_b_idx[-1])

        any_b_idx = np.flatnonzero(in_b_phase & (r_dst_center < 0.025) & any_finger)
        if len(any_b_idx) > 0:
            idx_last_any = int(any_b_idx[-1])

        seat_b_idx = np.flatnonzero((arange_n >= idx_bore_enter) & b_seat_supported)
        if len(seat_b_idx) > 0:
            idx_first_seat = int(seat_b_idx[0])

        if (
            idx_first_seat is not None
            and idx_auth is not None
            and idx_last_bilat is not None
            and idx_bore_enter <= idx_first_seat <= idx_auth
            and idx_first_seat <= idx_last_bilat
            and idx_last_bilat >= idx_auth - 1
        ):
            upper_k = min(idx_auth, idx_last_bilat)
            seat_supported_before_release = bool(
                np.any(b_seat_supported[idx_bore_enter:upper_k + 1] & both[idx_bore_enter:upper_k + 1])
            )

        fin_settle = sim_s >= (sim_s[-1] - 0.5)
        z_final_settled_m = float(np.median(tz[fin_settle])) if np.any(fin_settle) else float(tz[-1])
        if idx_last_bilat is not None:
            drop_to_final = (float(tz[idx_last_bilat]) - z_final_settled_m) * 1000.0
            drop_to_min = (float(tz[idx_last_bilat]) - float(np.min(tz[idx_last_bilat:]))) * 1000.0
            release_drop_mm = max(0.0, drop_to_final, drop_to_min)

            rel_start = min(idx_auth, idx_last_bilat) if idx_auth is not None else idx_last_bilat
            if rel_start < n_rows - 1:
                dt_rel = np.diff(sim_s[rel_start:])
                dz_rel = np.diff(tz[rel_start:])
                good_dt = dt_rel > 1e-9
                release_max_abs_vz_m_s = (
                    float(np.max(np.abs(dz_rel[good_dt] / dt_rel[good_dt])))
                    if np.any(good_dt) else 0.0
                )
            else:
                release_max_abs_vz_m_s = 0.0

        # Axial slip relative to tool_flange during B1 insertion
        insert_z_hi_m = float(guide_top_z_m) + half_len + 0.025
        insert_mask = in_b_phase & (r_dst_center < 0.025) & (tz <= insert_z_hi_m) & both
        if idx_last_bilat is not None:
            insert_mask &= (arange_n <= idx_last_bilat)
        if np.any(insert_mask):
            idx_ins = np.flatnonzero(insert_mask)
            p_fl, R_fl = fk_world_flange_batch(
                arr[idx_ins, COL['bx']:COL['bz'] + 1],
                arr[idx_ins, COL['b_roll']:COL['b_yaw'] + 1],
                arr[idx_ins, COL['j1']:COL['j6'] + 1],
            )
            p_tube_ins = arr[idx_ins, COL['tx']:COL['tz'] + 1]
            tube_in_flange = np.einsum('nij,nj->ni', R_fl.transpose(0, 2, 1), p_tube_ins - p_fl)
            y_flange_mm = tube_in_flange[:, 1] * 1000.0
            max_insert_axial_slip_mm = float(np.max(y_flange_mm) - np.min(y_flange_mm))

    # Carry window audit (first lift above +15 mm until final descent)
    tz_mm = tz * 1000.0
    lifted = np.flatnonzero(tz_mm > (dst_z_mm + 15.0))
    if len(lifted) > 100:
        c0, c1 = int(lifted[0]), int(lifted[-1])
        carry_bilat = 100.0 * float(np.mean(both[c0:c1]))
        cdiff = np.abs(ql_mm[c0:c1] - qr_mm[c0:c1])
        med_diff = float(np.median(cdiff))
        p99_diff = float(np.percentile(cdiff, 99))
        carry_win = [round(float(sim_s[c0]), 3), round(float(sim_s[c1]), 3)]
    else:
        carry_bilat, med_diff, p99_diff, carry_win = 0.0, 99.0, 99.0, [0.0, 0.0]

    # Contact audits across entire trace
    guide_wall_total_pts = int(np.sum(guide_pts))
    guide_wall_contact_steps = int(np.sum((guide_pts > 0.0) | (guide_depth > 0.0)))
    guide_wall_max_depth_mm = float(np.max(guide_depth)) * 1000.0
    seat_contact_steps = int(np.sum((seat_pts > 0.0) | (seat_depth > 0.0)))
    seat_max_depth_mm = float(np.max(seat_depth)) * 1000.0
    neighbor_contact_steps = int(np.sum((neigh_pts > 0.0) | (neigh_depth > 0.0)))
    neighbor_max_depth_mm = float(np.max(neigh_depth)) * 1000.0

    fin = sim_s >= (sim_s[-1] - 1.0)
    final_contact = int(np.sum(any_finger[fin]))

    checks = dict(
        schema_valid=True,
        carry_bilateral=(carry_bilat >= 99.0) if require_carry_window else True,
        carry_sync=(p99_diff < 0.10) if require_carry_window else True,
        dst_radial_err=(dst_radial_err_raw_mm <= BORE_CLEARANCE_LIMIT_MM),
        dst_z_err=(dst_err_raw[2] < 1.0),
        pick_guide_present=(pick_guide_samples > 0) if require_pick_guide else True,
        pick_guide_clearance=(pick_guide_over == 0) if require_pick_guide else True,
        place_guide_present=(place_guide_samples > 0),
        place_guide_clearance=(place_guide_over == 0),
        entered_bore_while_held=bool(entered_bore_while_held),
        seat_supported_before_release=bool(seat_supported_before_release),
        release_auth_seen=bool(release_auth_seen),
        release_drop=(release_drop_mm is not None and release_drop_mm <= RELEASE_DROP_MAX_MM),
        release_vz=(release_max_abs_vz_m_s is not None and release_max_abs_vz_m_s <= RELEASE_MAX_ABS_VZ_M_S),
        insert_axial_slip=(
            max_insert_axial_slip_mm is not None
            and max_insert_axial_slip_mm <= MAX_INSERT_AXIAL_SLIP_MM
        ),
        neighbor_zero=(neighbor_contact_steps == 0),
        final_released_zero=(final_contact == 0),
    )
    if extra_checks:
        for k, v in extra_checks.items():
            checks[k] = bool(v)

    metrics = dict(
        total_sim_time_s=round(float(sim_s[-1]), 3),
        carry_window_s=carry_win,
        carry_bilateral_contact_pct=round(carry_bilat, 4),
        carry_median_pair_diff_mm=round(med_diff, 5),
        carry_p99_pair_diff_mm=round(p99_diff, 5),
        tube_final_xyz_mm=[round(final_tx_mm, 4), round(final_ty_mm, 4), round(final_tz_mm, 4)],
        dst_slot1_nominal_xyz_mm=[round(dst_x_mm, 4), round(dst_y_mm, 4), round(dst_z_mm, 4)],
        dst_slot1_err_xyz_mm=[round(v, 5) for v in dst_err_raw],
        dst_slot1_radial_err_mm=round(dst_radial_err_raw_mm, 5),
        pick_guide_samples=pick_guide_samples,
        pick_guide_over_0_30mm=pick_guide_over,
        pick_guide_max_radial_mm=round(pick_guide_max_r_raw, 5),
        place_guide_samples=place_guide_samples,
        place_guide_over_0_30mm=place_guide_over,
        place_guide_max_radial_mm=round(place_guide_max_r_raw, 5),
        entered_bore_while_held=bool(entered_bore_while_held),
        seat_supported_before_release=bool(seat_supported_before_release),
        release_auth_seen=bool(release_auth_seen),
        bore_entry_s=round(float(sim_s[idx_bore_enter]), 4) if idx_bore_enter is not None else None,
        seat_first_support_s=round(float(sim_s[idx_first_seat]), 4) if idx_first_seat is not None else None,
        release_auth_first_s=round(float(sim_s[idx_auth]), 4) if idx_auth is not None else None,
        last_bilateral_contact_s=round(float(sim_s[idx_last_bilat]), 4) if idx_last_bilat is not None else None,
        last_any_contact_s=round(float(sim_s[idx_last_any]), 4) if idx_last_any is not None else None,
        release_drop_mm=round(release_drop_mm, 5) if release_drop_mm is not None else None,
        release_max_abs_vz_m_s=round(release_max_abs_vz_m_s, 5) if release_max_abs_vz_m_s is not None else None,
        max_insert_axial_slip_mm=(
            round(max_insert_axial_slip_mm, 5) if max_insert_axial_slip_mm is not None else None
        ),
        guide_wall_pts=guide_wall_total_pts,
        guide_wall_contact_steps=guide_wall_contact_steps,
        guide_wall_max_depth_mm=round(guide_wall_max_depth_mm, 5),
        seat_contact_steps=seat_contact_steps,
        seat_max_depth_mm=round(seat_max_depth_mm, 5),
        neighbor_tube_contact_steps=neighbor_contact_steps,
        neighbor_max_depth_mm=round(neighbor_max_depth_mm, 5),
        final_released_contact_steps=final_contact,
    )
    return dict(
        schema_valid=True,
        schema_error=None,
        metrics=metrics,
        checks=checks,
        all_passed=bool(all(checks.values())),
    )


def grade_fault_stop_trace(
    trace_path: Path,
    fault_check: dict,
    *,
    tf_unique: bool = True,
    seat_top_z_m: float = SEAT_TOP_Z,
) -> dict:
    """Pure, ROS-free strict grader for --fault-stop runs (8 interlock flags + 1 kHz trace audit).

    Requires:
      - Valid 33-column trace schema
      - All 8 safety interlock boolean flags explicitly True
      - tf_unique == True
      - Last 400 ms continuous bilateral contact (2/2, positive depth on every step)
      - Zero tube drop (< 2.0 mm drop vs pre-stop carry height & within last 400 ms, tube held aloft)
      - Last 100 ms base planar displacement < 0.5 mm
      - Zero neighbor-tube contact steps
    """
    ok, schema_err, arr = load_and_validate_trace(trace_path)
    if not ok or arr is None:
        return dict(
            schema_valid=False,
            schema_error=schema_err,
            fault_check=fault_check or {},
            trace_audit={},
            checks={'schema_valid': False},
            all_passed=False,
        )

    sim_s = arr[:, COL['sim_ns']] * 1e-9
    bx = arr[:, COL['bx']]
    by = arr[:, COL['by']]
    tz_mm = arr[:, COL['tz']] * 1000.0
    lpts = arr[:, COL['left_pts']]
    rpts = arr[:, COL['right_pts']]
    ldepth = arr[:, COL['left_depth']]
    rdepth = arr[:, COL['right_depth']]
    neigh_pts = arr[:, COL['neighbor_pts']]
    neigh_depth = arr[:, COL['neighbor_depth']]

    both = (lpts > 0.0) & (rpts > 0.0) & (ldepth > 0.0) & (rdepth > 0.0)
    span_s = float(sim_s[-1] - sim_s[0])

    # Last 400 ms window (inclusive of samples covering [t_end - 0.3995, t_end])
    last_400_mask = sim_s >= (sim_s[-1] - (FAULT_STOP_HOLD_WINDOW_S - 0.0005))
    idx_400 = np.flatnonzero(last_400_mask)
    last_400_total = int(len(idx_400))
    last_400_bilat = int(np.sum(both[idx_400]))
    has_400ms_span = span_s >= (FAULT_STOP_HOLD_WINDOW_S - 0.002) and last_400_total >= 2
    continuous_bilat_400ms = bool(has_400ms_span and (last_400_bilat == last_400_total))

    # Tube drop check: compare against carry height at/before stop injection AND range within last 400 ms
    z_min_400 = float(np.min(tz_mm[idx_400]))
    z_max_400 = float(np.max(tz_mm[idx_400]))
    drop_within_400 = max(0.0, z_max_400 - z_min_400)

    k_ref = max(0, int(idx_400[0]) - 1)
    inj_xy = (fault_check or {}).get('injected_xy')
    if isinstance(inj_xy, (list, tuple)) and len(inj_xy) >= 2:
        k_inj = int(np.argmin(np.hypot(bx - float(inj_xy[0]), by - float(inj_xy[1]))))
        z_ref = max(float(tz_mm[k_inj]), float(tz_mm[k_ref]))
        z_min_after = float(np.min(tz_mm[min(k_inj, int(idx_400[0])):]))
    else:
        pre_start = max(0, int(idx_400[0]) - 500)
        z_ref = float(np.max(tz_mm[pre_start:int(idx_400[0]) + 1]))
        z_min_after = z_min_400

    drop_from_carry = max(0.0, z_ref - z_min_after)
    tube_drop_mm = max(drop_within_400, drop_from_carry)
    min_carry_z_mm = (float(seat_top_z_m) + TUBE_LEN * 0.5 + 0.015) * 1000.0
    tube_elevated_in_carry = bool(z_min_400 > min_carry_z_mm)
    no_tube_drop = bool(tube_elevated_in_carry and tube_drop_mm < FAULT_STOP_MAX_DROP_MM)

    # Last 100 ms base planar displacement (< 0.5 mm)
    last_100_mask = sim_s >= (sim_s[-1] - (FAULT_STOP_BASE_WINDOW_S - 0.0005))
    idx_100 = np.flatnonzero(last_100_mask)
    has_100ms_span = span_s >= (FAULT_STOP_BASE_WINDOW_S - 0.002) and len(idx_100) >= 2
    bx_100 = bx[idx_100]
    by_100 = by[idx_100]
    base_disp_100ms_mm = (
        float(np.max(np.hypot(bx_100 - bx_100[0], by_100 - by_100[0]))) * 1000.0
        if has_100ms_span else 999.0
    )
    base_stationary_100ms = bool(has_100ms_span and base_disp_100ms_mm < FAULT_STOP_MAX_BASE_DISP_MM)

    neighbor_contact_steps = int(np.sum((neigh_pts > 0.0) | (neigh_depth > 0.0)))
    fault_flags_ok = bool(
        isinstance(fault_check, dict)
        and all(fault_check.get(k) is True for k in REQUIRED_FAULT_FLAGS)
    )

    checks = dict(
        schema_valid=True,
        tf_unique=bool(tf_unique),
        fault_flags_ok=fault_flags_ok,
        last_400ms_continuous_bilateral=continuous_bilat_400ms,
        tube_elevated_in_carry=tube_elevated_in_carry,
        no_tube_drop=no_tube_drop,
        base_stationary_100ms=base_stationary_100ms,
        neighbor_zero=(neighbor_contact_steps == 0),
    )
    trace_audit = dict(
        total_sim_time_s=round(float(sim_s[-1]), 3),
        last_400ms_total_samples=last_400_total,
        last_400ms_bilateral_samples=last_400_bilat,
        last_400ms_continuous_bilateral=continuous_bilat_400ms,
        tube_z_min_last_400ms_mm=round(z_min_400, 4),
        tube_z_max_last_400ms_mm=round(z_max_400, 4),
        tube_drop_mm=round(tube_drop_mm, 5),
        base_disp_last_100ms_mm=round(base_disp_100ms_mm, 5),
        neighbor_tube_contact_steps=neighbor_contact_steps,
    )
    return dict(
        schema_valid=True,
        schema_error=None,
        fault_check=fault_check,
        trace_audit=trace_audit,
        checks=checks,
        all_passed=bool(all(checks.values())),
    )


# ---------------------------------------------------------------------------
# Live ROS 2 / Gazebo evaluation harness (only imported when running live eval)
# ---------------------------------------------------------------------------

def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def proc_ros_scan(msg):
    n = len(msg.ranges)
    if n == 0:
        return 12.0, np.zeros((0, 2))
    ang = msg.angle_min + np.arange(n) * msg.angle_increment
    r = np.asarray(msg.ranges, dtype=float)
    ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
    rx, ry = r * np.cos(ang), r * np.sin(ang)
    front = ok & (rx > 0.06) & (np.abs(ry) <= 0.34)
    mn = float(np.min(r[front])) if np.any(front) else 12.0
    pts = np.stack([ang[ok], r[ok]], axis=1) if np.any(ok) else np.zeros((0, 2))
    return mn, pts


def _scan_msg_to_dict(msg) -> dict:
    stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
    return dict(
        stamp_s=stamp_s,
        angle_min=float(msg.angle_min),
        angle_increment=float(msg.angle_increment),
        range_min=float(msg.range_min),
        range_max=float(msg.range_max),
        ranges=np.asarray(msg.ranges, dtype=np.float64),
    )


def _plan_y_at_x(plan_pts: Sequence[Tuple[float, float]], target_x: float) -> Optional[float]:
    """Interpolate Nav2 /plan Y coordinate where the northern corridor segment crosses X = target_x."""
    best = None
    best_dist = float('inf')
    for (x0, y0), (x1, y1) in zip(plan_pts[:-1], plan_pts[1:]):
        if max(y0, y1) < 0.20:
            continue
        if (x0 - target_x) * (x1 - target_x) <= 0.0 and abs(x1 - x0) > 1e-9:
            alpha = (target_x - x0) / (x1 - x0)
            y_cross = y0 + alpha * (y1 - y0)
            return float(y_cross)
        d = abs(x0 - target_x)
        if d < best_dist and y0 > 0.20:
            best_dist = d
            best = y0
    return float(best) if (best is not None and best_dist <= 0.15) else None


def draw_radar(upper_pts, low_pts):
    import cv2  # noqa: PLC0415

    img = np.full((300, 300, 3), 22, dtype=np.uint8)
    cx, cy, ppm = 150, 284, 100
    for rr in (0.5, 1.0, 1.5, 2.0):
        cv2.ellipse(img, (cx, cy), (int(rr * ppm), int(rr * ppm)), 0, -90 - 36, -90 + 36, (70, 70, 70), 1)
        cv2.putText(img, f'{rr:.1f}m', (cx + 4, cy - int(rr * ppm) + 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.36, (120, 120, 120), 1)
    half = math.radians(35.2)
    for sgn in (-1, 1):
        ex = int(cx + sgn * 2.4 * ppm * math.sin(half))
        ey = int(cy - 2.4 * ppm * math.cos(half))
        cv2.line(img, (cx, cy), (ex, ey), (90, 90, 90), 1)
    for pts, color in ((upper_pts, (255, 220, 0)), (low_pts, (40, 90, 255))):
        for ang, r in pts:
            if r > RADAR_MAX_M:
                continue
            px = int(cx - r * math.sin(ang) * ppm)
            py = int(cy - r * math.cos(ang) * ppm)
            if 0 <= px < 300 and 0 <= py < 300:
                cv2.circle(img, (px, py), 2, color, -1)
    cv2.rectangle(img, (cx - 12, cy - 4), (cx + 12, cy + 14), (180, 180, 180), 1)
    cv2.putText(img, 'Livox ROS /scan & /scan_low', (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (230, 230, 230), 1)
    cv2.putText(img, 'cyan=/scan (z=0.25m)', (6, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 220, 0), 1)
    cv2.putText(img, 'red =/scan_low (z=0.18m)', (6, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (40, 90, 255), 1)
    return img


def _make_observer_class():
    import cv2  # noqa: PLC0415
    from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: PLC0415
    from gz.msgs10.image_pb2 import Image as GzImage  # noqa: PLC0415
    from gz.transport13 import Node as GzNode  # noqa: PLC0415
    from nav_msgs.msg import Odometry, Path as RosPath  # noqa: PLC0415
    import rclpy  # noqa: PLC0415
    from rclpy.action import ActionClient  # noqa: PLC0415
    from rclpy.node import Node  # noqa: PLC0415
    from rclpy.parameter import Parameter  # noqa: PLC0415
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data  # noqa: PLC0415
    from sensor_msgs.msg import Image as RosImage, LaserScan  # noqa: PLC0415
    from std_msgs.msg import Bool, String  # noqa: PLC0415
    from std_srvs.srv import SetBool, Trigger  # noqa: PLC0415
    from tf2_msgs.msg import TFMessage  # noqa: PLC0415
    from tf2_ros import Buffer, TransformListener  # noqa: PLC0415
    from atom_operator_interfaces.action import ExecuteTask  # noqa: PLC0415

    class EvalObserver(Node):
        """Read-only ROS 2 observer + Gazebo observer-camera collector for HUD & grading."""

        def __init__(self, gz_partition: str, init_pose=SPAWN_POSE, tray_x: float = DEFAULT_TRAY_X):
            super().__init__(
                'm4_fullstack_observer',
                parameter_overrides=[Parameter('use_sim_time', value=True)],
            )
            self.lock = threading.Lock()
            self.init_pose = init_pose
            self.tray_x = float(tray_x)
            self.coord_state = {'state': 'BOOTING', 'detail': ''}
            self.safety_stopped = True
            self.base_state = {}
            self.gripper_state = {}
            self.mission_event = {}
            self.truth = dict(x=init_pose[0], y=init_pose[1], yaw=init_pose[2])
            self.amcl_pose = None
            self.plan_pts = []
            self.plan_count = 0
            self.max_plan_len = 0
            self.plan_y_at_tray_x_samples: List[float] = []
            self.upper_min = 12.0
            self.low_min = 12.0
            self.upper_pts = np.zeros((0, 2))
            self.low_pts = np.zeros((0, 2))
            self.upper_scan_buf = deque(maxlen=25)
            self.nav_only_b_nav_active = False

            # Paired /scan vs /scan_low audit metrics during B navigation
            self.min_low_during_b_nav = 12.0
            self.paired_scan_count = 0
            self.low_only_det_count = 0
            self.min_paired_delta_m = None
            self.max_paired_dt_s = 0.0

            self.rgb_bgr = None
            self.iso_bgr = None
            self.top_bgr = None
            self.tf_parents = {}

            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            self.stop_pub = self.create_publisher(Bool, '/atom/safety/stop', 10)
            self.brake_pub = self.create_publisher(Bool, '/atom/base/brake', 10)
            self.mission_pub = self.create_publisher(String, '/mission_cmd', 10)
            self.start_cli = self.create_client(Trigger, '/atom/coordinator/start_transfer')
            self.reset_cli = self.create_client(Trigger, '/atom/safety/reset')
            self.enable_base_cli = self.create_client(SetBool, '/atom/base/enable')
            self.select_fine_cli = self.create_client(SetBool, '/atom/base/select_fine_adjust')
            self.manip_cli = ActionClient(self, ExecuteTask, '/atom/manip/execute_task')

            self.create_subscription(String, '/atom/coordinator/state', self._on_coord, latched)
            self.create_subscription(Bool, '/atom/safety/stopped', self._on_stopped, latched)
            self.create_subscription(String, '/atom/base/control_state', self._on_base, latched)
            self.create_subscription(String, '/atom/gripper/status', self._on_grip, 10)
            self.create_subscription(String, '/mission_event', self._on_mev, latched)
            self.create_subscription(Odometry, '/sim/truth', self._on_truth, 10)
            self.create_subscription(RosPath, '/plan', self._on_plan, 10)
            self.create_subscription(LaserScan, '/scan', self._on_scan_up, qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan_low', self._on_scan_low, qos_profile_sensor_data)
            self.create_subscription(RosImage, '/camera/color/image_raw', self._on_rgb, qos_profile_sensor_data)
            self.create_subscription(TFMessage, '/tf', self._on_tf, 50)

            os.environ['GZ_PARTITION'] = gz_partition
            os.environ['GZ_IP'] = '127.0.0.1'
            self.gz_node = GzNode()
            self.gz_node.subscribe(GzImage, '/lab/iso', self._on_iso)
            self.gz_node.subscribe(GzImage, '/lab/top', self._on_top)

        def _is_b_nav_active_locked(self) -> bool:
            if self.nav_only_b_nav_active:
                return True
            st = self.coord_state.get('state', '')
            return ('STATION_B' in st) and ('NAV' in st)

        def _on_coord(self, msg):
            try:
                with self.lock:
                    self.coord_state = json.loads(msg.data)
            except json.JSONDecodeError:
                pass

        def _on_stopped(self, msg):
            with self.lock:
                self.safety_stopped = bool(msg.data)

        def _on_base(self, msg):
            try:
                with self.lock:
                    self.base_state = json.loads(msg.data)
            except json.JSONDecodeError:
                pass

        def _on_grip(self, msg):
            try:
                with self.lock:
                    self.gripper_state = json.loads(msg.data)
            except json.JSONDecodeError:
                pass

        def _on_mev(self, msg):
            try:
                with self.lock:
                    self.mission_event = json.loads(msg.data)
            except json.JSONDecodeError:
                pass

        def _on_truth(self, msg):
            with self.lock:
                self.truth = dict(
                    x=float(msg.pose.pose.position.x),
                    y=float(msg.pose.pose.position.y),
                    yaw=quat_to_yaw(msg.pose.pose.orientation),
                )

        def _on_plan(self, msg: RosPath):
            pts = [(float(ps.pose.position.x), float(ps.pose.position.y)) for ps in msg.poses]
            y_cross = _plan_y_at_x(pts, self.tray_x)
            with self.lock:
                self.plan_pts = pts
                self.plan_count += 1
                self.max_plan_len = max(self.max_plan_len, len(pts))
                if y_cross is not None and self._is_b_nav_active_locked():
                    self.plan_y_at_tray_x_samples.append(y_cross)

        def _on_scan_up(self, msg):
            mn, pts = proc_ros_scan(msg)
            sdict = _scan_msg_to_dict(msg)
            with self.lock:
                self.upper_min, self.upper_pts = mn, pts
                self.upper_scan_buf.append(sdict)

        def _on_scan_low(self, msg):
            mn, pts = proc_ros_scan(msg)
            low_dict = _scan_msg_to_dict(msg)
            with self.lock:
                self.low_min, self.low_pts = mn, pts
                in_b_nav = self._is_b_nav_active_locked()
                up_buf = list(self.upper_scan_buf) if in_b_nav else []

            if in_b_nav:
                best_up = None
                best_dt = float('inf')
                for up in up_buf:
                    dt = abs(low_dict['stamp_s'] - up['stamp_s'])
                    if dt < best_dt:
                        best_dt = dt
                        best_up = up
                paired = (
                    compare_paired_scans(best_up, low_dict, max_dt_s=0.15)
                    if best_up is not None else None
                )
                with self.lock:
                    self.min_low_during_b_nav = min(self.min_low_during_b_nav, mn)
                    if paired is not None:
                        self.paired_scan_count += 1
                        self.max_paired_dt_s = max(self.max_paired_dt_s, paired['dt_s'])
                        d_m = paired['min_paired_delta_m']
                        if self.min_paired_delta_m is None or d_m < self.min_paired_delta_m:
                            self.min_paired_delta_m = d_m
                        if paired['low_only_detected']:
                            self.low_only_det_count += 1

        def _on_rgb(self, msg: RosImage):
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if msg.encoding.lower() == 'rgb8' else arr.copy()
            with self.lock:
                self.rgb_bgr = bgr

        def _on_iso(self, msg: GzImage):
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            with self.lock:
                self.iso_bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)

        def _on_top(self, msg: GzImage):
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            with self.lock:
                self.top_bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)

        def _on_tf(self, msg: TFMessage):
            with self.lock:
                for tr in msg.transforms:
                    ch = tr.child_frame_id.lstrip('/')
                    pa = tr.header.frame_id.lstrip('/')
                    self.tf_parents.setdefault(ch, set()).add(pa)

        def query_amcl_pose(self):
            try:
                ts = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
                return (
                    float(ts.transform.translation.x),
                    float(ts.transform.translation.y),
                    quat_to_yaw(ts.transform.rotation),
                )
            except Exception:  # noqa: BLE001
                return None

        def publish_initial_pose(self):
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.pose.position.x = float(self.init_pose[0])
            msg.pose.pose.position.y = float(self.init_pose[1])
            msg.pose.pose.orientation.z = math.sin(float(self.init_pose[2]) * 0.5)
            msg.pose.pose.orientation.w = math.cos(float(self.init_pose[2]) * 0.5)
            cov = [0.0] * 36
            cov[0] = cov[7] = 0.02
            cov[35] = 0.01
            msg.pose.covariance = cov
            self.init_pub.publish(msg)

        def render_hud(self):
            with self.lock:
                iso = self.iso_bgr.copy() if self.iso_bgr is not None else None
                top = self.top_bgr.copy() if self.top_bgr is not None else None
                rgb = self.rgb_bgr.copy() if self.rgb_bgr is not None else None
                up_pts, lo_pts = self.upper_pts.copy(), self.low_pts.copy()
                up_m, lo_m = self.upper_min, self.low_min
                cs = dict(self.coord_state)
                bs = dict(self.base_state)
                gs = dict(self.gripper_state)
                tr = dict(self.truth)
                plan_pts = list(self.plan_pts)
                stopped = self.safety_stopped
            amcl = self.query_amcl_pose()
            sim_s = self.get_clock().now().nanoseconds * 1e-9

            canvas = np.full((720, 1280, 3), 24, dtype=np.uint8)

            def put(img, x, y, w, h, crop169=False):
                if img is None:
                    return
                if crop169:
                    ih, iw = img.shape[:2]
                    th = int(iw * 9 / 16)
                    off = max(0, (ih - th) // 2)
                    img = img[off:off + th]
                canvas[y:y + h, x:x + w] = cv2.resize(img, (w, h))

            put(iso, 10, 40, 640, 360, crop169=True)
            put(top, 660, 40, 610, 360, crop169=True)
            if len(plan_pts) >= 2:
                poly = []
                for wx, wy in plan_pts:
                    px = int(660 + (0.5 + (wx - 0.50) / 8.11) * 610)
                    py = int(40 + (0.5 - (wy - 0.35) / 4.56) * 360)
                    if 660 <= px < 1270 and 40 <= py < 400:
                        poly.append([px, py])
                if len(poly) >= 2:
                    cv2.polylines(canvas, [np.array(poly, dtype=np.int32)], False, (255, 60, 220), 2)
            put(rgb, 10, 410, 400, 300)
            canvas[410:710, 420:720] = draw_radar(up_pts, lo_pts)

            hdr = f'ATOM M4 Full ROS 2 Stack (Nav2+AMCL+EKF+MoveIt) | t={sim_s:5.1f}s | {cs.get("state")}'
            cv2.putText(canvas, hdr, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (240, 245, 255), 2)
            cv2.putText(canvas, 'Lab 3/4 View', (18, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (20, 20, 20), 2)
            cv2.putText(canvas, 'Top Floorplan (N up, E right)', (668, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (20, 20, 20), 2)
            cv2.putText(canvas, 'Wrist RGB (/camera/color/image_raw)', (18, 432), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 20, 20), 2)

            amcl_str = (f'x={amcl[0]:+.2f} y={amcl[1]:+.2f} yaw={math.degrees(amcl[2]):+.1f}d'
                        if amcl is not None else 'waiting...')
            lines = [
                f'AMCL pose : {amcl_str}',
                f'Truth pose: x={tr["x"]:+.2f} y={tr["y"]:+.2f} yaw={math.degrees(tr["yaw"]):+.1f}d',
                f'VelGate   : owner={bs.get("owner","-")} en={bs.get("enabled")} stop={stopped}',
                f'Nav2 /plan: {len(plan_pts)} pts | /scan={up_m:.2f}m /scan_low={lo_m:.2f}m',
                f'Gripper   : qL={gs.get("q_left_mm",0):+.2f}mm C={gs.get("left_contact_pts",0)}/{gs.get("right_contact_pts",0)} hold={gs.get("holding")}',
                f'Detail    : {str(cs.get("detail",""))[:54]}',
            ]
            for i, ln in enumerate(lines):
                cv2.putText(canvas, ln, (730, 448 + i * 38), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (180, 235, 195), 1)
            return canvas, sim_s, cs

    return EvalObserver


def _wait_ros_future(fut, timeout_s: float):
    t0 = time.monotonic()
    while not fut.done() and time.monotonic() - t0 < timeout_s:
        time.sleep(0.05)
    return fut.result() if fut.done() else None


def run_eval(
    out_dir: Path,
    *,
    fault_stop: bool = False,
    video_out: Optional[Path] = None,
    no_tray: bool = False,
    nav_only: bool = False,
    finger_model: str = 'v_cradle_pad',
):
    import cv2  # noqa: PLC0415
    import rclpy  # noqa: PLC0415
    from std_msgs.msg import Bool, String  # noqa: PLC0415
    from std_srvs.srv import SetBool, Trigger  # noqa: PLC0415
    from atom_operator_interfaces.action import ExecuteTask  # noqa: PLC0415

    if fault_stop and nav_only:
        raise ValueError('--fault-stop and --nav-only are mutually exclusive')

    out_dir.mkdir(parents=True, exist_ok=True)
    include_low_tray = not no_tray
    if fault_stop:
        world_name = 'm4_ros2_fault_stop'
    elif nav_only:
        world_name = 'm4_ros2_nav_tray_on' if include_low_tray else 'm4_ros2_nav_tray_off'
    else:
        world_name = 'm4_ros2_lab'
    trace_path = out_dir / 'm4_trace.tsv'
    sdf_path = out_dir / 'm4_world.sdf'
    launch_log = out_dir / 'm4_launch.log'

    start_pose = STATION_A_POSE if nav_only else SPAWN_POSE
    robot = build_robot_model(
        spawn_xyz=(start_pose[0], start_pose[1], 0.0005),
        spawn_yaw=start_pose[2],
        trace_path=trace_path,
        camera_rate=2.0,
        strip_gpu_lidars=False,
        finger_contact_model=finger_model,
    )
    tube = build_dynamic_tube(STATION_A_POSE[0], STATION_A_POSE[1], yaw=STATION_A_POSE[2])
    cam_rate = 1.0 if video_out is not None else 0.5
    cams = [
        make_observer_cam('iso_cam', '/lab/iso', '-1.95 -3.75 3.35 0 0.56 1.05', hfov=1.15, rate=cam_rate),
        make_observer_cam('top_cam', '/lab/top', '0.50 0.35 7.00 0 1.5708 1.5708', hfov=1.05, rate=cam_rate),
    ]
    world = build_chemistry_lab_world(
        world_name,
        robot,
        tube,
        cameras=cams,
        wide_low_block=False,
        tray_x=DEFAULT_TRAY_X,
        tray_y=DEFAULT_TRAY_Y,
        hole_mode='drawing_15_6mm',
        physical_neighbor_tubes=True,
        include_low_tray=include_low_tray,
    )
    ET.ElementTree(world).write(sdf_path)

    part = f'{world_name}_part'
    env = {**os.environ, 'GZ_PARTITION': part, 'GZ_IP': '127.0.0.1', 'LIBGL_ALWAYS_SOFTWARE': '1'}

    rclpy.init()
    EvalObserver = _make_observer_class()
    obs = EvalObserver(part, init_pose=start_pose, tray_x=DEFAULT_TRAY_X)
    spin_stop = threading.Event()

    def _spin():
        while rclpy.ok() and not spin_stop.is_set():
            rclpy.spin_once(obs, timeout_sec=0.05)

    spinner = threading.Thread(target=_spin, daemon=True)
    spinner.start()

    hud_dir = out_dir / 'hud_frames'
    if video_out is not None:
        hud_dir.mkdir(parents=True, exist_ok=True)
    hud_idx = [0]
    last_hud_s = [-1.0]
    keyframes = {}
    saved_states = set()

    def tick_capture():
        frame, sim_s, cs = obs.render_hud()
        if video_out is not None and sim_s - last_hud_s[0] >= 0.50:
            last_hud_s[0] = sim_s
            cv2.imwrite(str(hud_dir / f'frame_{hud_idx[0]:05d}.png'), frame)
            hud_idx[0] += 1
        st = cs.get('state', '')
        if st and st not in saved_states and st not in ('IDLE', 'BOOTING', 'SAFETY_RESET'):
            saved_states.add(st)
            fname = f'{len(saved_states):02d}_{st.lower()}.hud.png'
            cv2.imwrite(str(out_dir / fname), frame)
            keyframes[st] = dict(file=fname, sim_time_s=round(sim_s, 2))

    proc = None
    active_nodes = set()
    fault_check = {}
    nav_only_arrived = False
    try:
        with launch_log.open('w') as lf:
            proc = subprocess.Popen([
                'ros2', 'launch', 'atom_mobile_manip', 'mobile_manip.launch.py',
                'backend:=gazebo', 'use_sim_time:=true', 'auto_reset_on_start:=true',
                f'finger_contact_model:={finger_model}',
                f'world_sdf:={sdf_path}',
            ], env=env, stdin=subprocess.DEVNULL, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)

            # 1. Wait for all 15 required ROS 2 nodes to come up
            t0 = time.monotonic()
            while time.monotonic() - t0 < 120.0:
                names = {n.lstrip('/') for n in obs.get_node_names()}
                active_nodes |= names
                missing = REQUIRED_NODES - names
                if not missing and obs.get_clock().now().nanoseconds > 100_000_000:
                    break
                time.sleep(0.5)
            missing = sorted(REQUIRED_NODES - {n.lstrip('/') for n in obs.get_node_names()})
            assert not missing, f'Missing ROS 2 nodes: {missing}'
            print(f'  [stack] All {len(REQUIRED_NODES)} required ROS 2 nodes ONLINE!', flush=True)

            # 2. Seed AMCL initial pose and wait for map -> base_link TF
            t0 = time.monotonic()
            while time.monotonic() - t0 < 60.0:
                obs.publish_initial_pose()
                amcl = obs.query_amcl_pose()
                if amcl is not None:
                    print(
                        f'  [amcl ] map->base_link active: '
                        f'({amcl[0]:+.3f},{amcl[1]:+.3f},{math.degrees(amcl[2]):+.1f}d)',
                        flush=True,
                    )
                    break
                time.sleep(0.5)
            assert obs.query_amcl_pose() is not None, 'AMCL never published map->base_link TF'

            if nav_only:
                # Identical-start, identical-waypoint Nav2 A/B control (Station A -> via -> Station B pre_dock)
                assert obs.reset_cli.wait_for_service(timeout_sec=15.0)
                r_rst = _wait_ros_future(obs.reset_cli.call_async(Trigger.Request()), 10.0)
                assert r_rst is not None and r_rst.success, f'safety reset failed: {r_rst}'
                time.sleep(0.5)

                # Stow arm safely while base disabled & brake engaged before driving
                obs.brake_pub.publish(Bool(data=True))
                assert obs.enable_base_cli.wait_for_service(timeout_sec=10.0)
                _wait_ros_future(obs.enable_base_cli.call_async(SetBool.Request(data=False)), 5.0)
                # Wait briefly for disabled base state and fresh gripper status to propagate
                t_g = time.monotonic()
                while time.monotonic() - t_g < 5.0:
                    with obs.lock:
                        has_g = bool(obs.gripper_state)
                    if has_g:
                        break
                    time.sleep(0.05)
                time.sleep(0.25)
                assert obs.manip_cli.wait_for_server(timeout_sec=15.0)
                g_stow = ExecuteTask.Goal(request_id='nav_only_stow', operation=ExecuteTask.Goal.OBSERVE, slot_id=0)
                gh_s = _wait_ros_future(obs.manip_cli.send_goal_async(g_stow), 10.0)
                assert gh_s is not None and gh_s.accepted, 'nav_only initial stow rejected'
                res_s = _wait_ros_future(gh_s.get_result_async(), 90.0)
                assert res_s is not None and res_s.result.success, 'nav_only initial stow failed'

                waypoints = (
                    ('station_b_dynapro_via_0', (1.55, 0.85, 2.85)),
                    ('station_b_dynapro_pre', (-0.65, 1.13, math.pi / 2.0)),
                )
                with obs.lock:
                    obs.nav_only_b_nav_active = True
                obs.brake_pub.publish(Bool(data=False))
                assert obs.select_fine_cli.wait_for_service(timeout_sec=10.0)
                _wait_ros_future(obs.select_fine_cli.call_async(SetBool.Request(data=False)), 5.0)
                _wait_ros_future(obs.enable_base_cli.call_async(SetBool.Request(data=True)), 5.0)
                time.sleep(0.2)

                nav_ok = True
                for idx_wp, (label, wp) in enumerate(waypoints):
                    with obs.lock:
                        obs.mission_event = {}
                    cmd = dict(
                        cmd='goto', x=float(wp[0]), y=float(wp[1]), yaw=float(wp[2]),
                        label=label, request_id=f'nav_ab_{idx_wp}',
                        issued_ns=obs.get_clock().now().nanoseconds,
                    )
                    print(f'  [nav  ] Sending {label}: {wp} (tray={include_low_tray})', flush=True)
                    obs.mission_pub.publish(String(data=json.dumps(cmd)))
                    t_wp = time.monotonic()
                    arrived = False
                    while time.monotonic() - t_wp < 900.0:
                        tick_capture()
                        with obs.lock:
                            ev = dict(obs.mission_event)
                        if ev.get('label') == label:
                            if ev.get('state') == 'arrived':
                                arrived = True
                                break
                            if ev.get('state') in ('failed', 'cancelled'):
                                print(f'  [nav  ] {label} ended with {ev}', flush=True)
                                break
                        time.sleep(0.15)
                    if not arrived:
                        nav_ok = False
                        break
                with obs.lock:
                    obs.nav_only_b_nav_active = False
                _wait_ros_future(obs.enable_base_cli.call_async(SetBool.Request(data=False)), 5.0)
                obs.brake_pub.publish(Bool(data=True))
                time.sleep(0.5)
                tick_capture()
                nav_only_arrived = nav_ok
            else:
                # 3. Trigger coordinator via standard ROS 2 service
                assert obs.start_cli.wait_for_service(timeout_sec=15.0)
                res_start = _wait_ros_future(obs.start_cli.call_async(Trigger.Request()), 15.0)
                assert res_start is not None and res_start.success, f'start_transfer failed: {res_start}'
                print('  [coord] Started end-to-end ROS 2 transfer!', flush=True)

                # 4. Monitor mission until COMPLETE / FAULT_HOLD (or trigger fault_stop mid-transit)
                last_st = ''
                fault_injected = False
                b_nav_start_xy = None
                t_run = time.monotonic()
                while time.monotonic() - t_run < 3600.0:
                    tick_capture()
                    with obs.lock:
                        st = obs.coord_state.get('state', '')
                        detail = obs.coord_state.get('detail', '')
                        tr = dict(obs.truth)
                    if st != last_st:
                        print(f'  [state] t={obs.get_clock().now().nanoseconds*1e-9:6.1f}s {st}: {detail}', flush=True)
                        last_st = st

                    if fault_stop and not fault_injected and 'STATION_B' in st and 'NAV' in st:
                        if b_nav_start_xy is None:
                            b_nav_start_xy = (tr['x'], tr['y'])
                        if math.hypot(tr['x'] - b_nav_start_xy[0], tr['y'] - b_nav_start_xy[1]) >= 0.35:
                            fault_injected = True
                            print('  [fault] Injecting /atom/safety/stop=True mid-transit while holding tube!', flush=True)
                            obs.stop_pub.publish(Bool(data=True))
                            time.sleep(2.0)
                            tick_capture()
                            with obs.lock:
                                stopped_bus = obs.safety_stopped
                                bs_after = dict(obs.base_state)
                                gs_after = dict(obs.gripper_state)
                            # Verify manip_skill_server rejects new goal while stopped
                            g_test = ExecuteTask.Goal(request_id='stop_test', operation=0, slot_id=1)
                            assert obs.manip_cli.wait_for_server(timeout_sec=5.0)
                            gh_res = _wait_ros_future(obs.manip_cli.send_goal_async(g_test), 5.0)
                            manip_rejected = (gh_res is not None and not gh_res.accepted)

                            # Reset stop and verify NO auto-resume!
                            assert obs.reset_cli.wait_for_service(timeout_sec=5.0)
                            _wait_ros_future(obs.reset_cli.call_async(Trigger.Request()), 5.0)
                            time.sleep(1.5)
                            with obs.lock:
                                bs_reset = dict(obs.base_state)
                                stopped_after_reset = obs.safety_stopped
                            fault_check = dict(
                                injected_xy=[round(tr['x'], 3), round(tr['y'], 3)],
                                stopped_bus_latched=bool(stopped_bus),
                                velocity_gate_stopped=bool(bs_after.get('stopped')),
                                velocity_gate_disabled=not bool(bs_after.get('enabled', True)),
                                velocity_gate_zero_cmd=(bs_after.get('v') == 0.0 and bs_after.get('w') == 0.0),
                                gripper_saw_stop=bool(gs_after.get('system_stopped')),
                                manip_rejected_while_stopped=bool(manip_rejected),
                                reset_cleared_stop=not bool(stopped_after_reset),
                                reset_kept_base_disabled=not bool(bs_reset.get('enabled', True)),
                            )
                            break

                    if st in ('COMPLETE', 'FAULT_HOLD'):
                        time.sleep(1.0)
                        tick_capture()
                        break
                    time.sleep(0.15)
    finally:
        spin_stop.set()
        if proc is not None and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        obs.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    # Encode 4-panel H.264 video if requested
    video_info = None
    if video_out is not None and hud_idx[0] > 5:
        video_out.parent.mkdir(parents=True, exist_ok=True)
        fps = 10.0
        writer = cv2.VideoWriter(str(video_out), cv2.VideoWriter_fourcc(*'avc1'), fps, (1280, 720))
        assert writer.isOpened()
        for idx in range(hud_idx[0]):
            fr = cv2.imread(str(hud_dir / f'frame_{idx:05d}.png'))
            assert fr is not None and fr.shape[:2] == (720, 1280)
            writer.write(fr)
        writer.release()
        cap = cv2.VideoCapture(str(video_out))
        fourcc_int = int(cap.get(cv2.CAP_PROP_FOURCC))
        codec = ''.join(chr((fourcc_int >> (8 * i)) & 0xFF) for i in range(4))
        dec_n = 0
        while cap.read()[0]:
            dec_n += 1
        cap.release()
        assert dec_n == hud_idx[0] and codec in ('avc1', 'h264', 'H264')
        video_info = dict(
            file=str(video_out), codec=codec, width=1280, height=720,
            fps=fps, decoded_frames=dec_n, bytes=video_out.stat().st_size,
        )

    tf_audit = {k: sorted(v) for k, v in obs.tf_parents.items()}
    tf_unique = (
        all(len(v) == 1 for v in tf_audit.values())
        and tf_audit.get('odom') == ['map']
        and tf_audit.get('base_link') == ['odom']
    )

    with obs.lock:
        plan_y_samples = list(obs.plan_y_at_tray_x_samples)
        paired_scan_count = int(obs.paired_scan_count)
        low_only_det_count = int(obs.low_only_det_count)
        min_paired_delta_m = obs.min_paired_delta_m
        max_paired_dt_s = float(obs.max_paired_dt_s)
        min_low_b_nav = float(obs.min_low_during_b_nav)

    low_obs_summary = dict(
        include_low_tray=include_low_tray,
        tray_xy_m=[DEFAULT_TRAY_X, DEFAULT_TRAY_Y],
        paired_scan_count_during_b_nav=paired_scan_count,
        scan_low_only_detections_during_b_nav=low_only_det_count,
        min_paired_delta_m=round(float(min_paired_delta_m), 4) if min_paired_delta_m is not None else None,
        max_paired_dt_s=round(max_paired_dt_s, 4),
        min_scan_low_during_b_nav_m=round(min_low_b_nav, 3),
        plan_y_at_tray_x_median_m=(
            round(float(np.median(plan_y_samples)), 4) if plan_y_samples else None
        ),
        plan_y_at_tray_x_samples=len(plan_y_samples),
    )

    if fault_stop:
        graded = grade_fault_stop_trace(trace_path, fault_check, tf_unique=tf_unique)
        report = dict(
            mode='m4_ros2_safety_stop_interlock',
            finger_contact_model=finger_model,
            required_nodes_present=sorted(REQUIRED_NODES & active_nodes),
            tf_unique=tf_unique,
            tf_parents=tf_audit,
            schema_valid=graded['schema_valid'],
            schema_error=graded['schema_error'],
            fault_check=graded['fault_check'],
            trace_audit=graded['trace_audit'],
            checks=graded['checks'],
            keyframes=keyframes,
            all_passed=graded['all_passed'],
        )
    elif nav_only:
        schema_ok, schema_err, arr = load_and_validate_trace(trace_path)
        tray_cross = audit_tray_crossing(arr) if (schema_ok and arr is not None) else {}
        low_obs_summary.update(tray_cross)
        checks = dict(
            schema_valid=schema_ok,
            required_nodes_online=(len(REQUIRED_NODES & active_nodes) == len(REQUIRED_NODES)),
            tf_unique=tf_unique,
            arrived_b_pre=bool(nav_only_arrived),
            nav2_plans=(obs.plan_count >= 2),
            crossed_tray_x=bool(tray_cross.get('crossed_tray_x')),
            low_obstacle_paired_detected=(low_only_det_count >= 1) if include_low_tray else True,
            tray_clearance=(
                tray_cross.get('min_base_to_tray_m') is not None
                and tray_cross['min_base_to_tray_m'] > 0.30
            ) if include_low_tray else True,
        )
        metrics = dict(
            finger_contact_model=finger_model,
            required_nodes_online=len(REQUIRED_NODES & active_nodes),
            required_nodes_total=len(REQUIRED_NODES),
            tf_unique=tf_unique,
            arrived_b_pre=bool(nav_only_arrived),
            nav2_plans_received=obs.plan_count,
            nav2_max_plan_poses=obs.max_plan_len,
            total_sim_time_s=round(float(arr[-1, COL['sim_ns']] * 1e-9), 3) if (schema_ok and arr is not None) else 0.0,
            **low_obs_summary,
        )
        report = dict(
            mode='m4_ros2_nav_ab_control',
            schema_valid=schema_ok,
            schema_error=schema_err,
            metrics=metrics,
            checks=checks,
            tf_parents=tf_audit,
            keyframes=keyframes,
            video=video_info,
            all_passed=bool(all(checks.values())),
        )
    else:
        final_coord_state = obs.coord_state.get('state')
        extra = dict(
            coordinator_complete=(final_coord_state == 'COMPLETE'),
            required_nodes_online=(len(REQUIRED_NODES & active_nodes) == len(REQUIRED_NODES)),
            tf_unique=tf_unique,
            nav2_plans=(obs.plan_count >= 2),
            low_obstacle_paired_detected=(low_only_det_count >= 1) if include_low_tray else True,
        )
        graded = grade_nominal_trace(trace_path, extra_checks=extra)
        schema_ok, _, arr = load_and_validate_trace(trace_path)
        tray_cross = audit_tray_crossing(arr) if (schema_ok and arr is not None) else {}
        low_obs_summary.update(tray_cross)
        metrics = dict(
            coordinator_final_state=final_coord_state,
            finger_contact_model=finger_model,
            hole_mode='drawing_15_6mm',
            physical_neighbor_tubes=True,
            required_nodes_online=len(REQUIRED_NODES & active_nodes),
            required_nodes_total=len(REQUIRED_NODES),
            tf_unique=tf_unique,
            nav2_plans_received=obs.plan_count,
            nav2_max_plan_poses=obs.max_plan_len,
            fine_adjust_runs=obs.coord_state.get('metrics', {}).get('fine_adjust_runs', []),
            station_obs=obs.coord_state.get('metrics', {}).get('station_obs', {}),
            **low_obs_summary,
            **graded['metrics'],
        )
        report = dict(
            mode='m4_ros2_fullstack_nominal',
            schema_valid=graded['schema_valid'],
            schema_error=graded['schema_error'],
            metrics=metrics,
            checks=graded['checks'],
            tf_parents=tf_audit,
            coordinator_history=obs.coord_state.get('history', []),
            keyframes=keyframes,
            video=video_info,
            all_passed=graded['all_passed'],
        )

    (out_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False, default=float) + '\n')
    print(f'M4_{world_name.upper()}_ALL_PASSED:', report['all_passed'], flush=True)
    print(json.dumps(report.get('metrics', report.get('fault_check', {})), indent=2, default=float), flush=True)
    if not report['all_passed']:
        raise SystemExit(1)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--fault-stop', action='store_true')
    p.add_argument('--video', type=Path, default=None)
    p.add_argument('--no-tray', action='store_true',
                   help='Omit the low spill tray for identical-start/identical-waypoint A/B control')
    p.add_argument('--nav-only', action='store_true',
                   help='Run Station A -> corridor -> Station B pre_dock Nav2 A/B control without manipulation')
    p.add_argument('--finger-model', choices=('v_cradle_pad', 'flat_audited'), default='v_cradle_pad',
                   help='Gripper finger contact model passed to xacro')
    args = p.parse_args()
    run_eval(
        args.out,
        fault_stop=args.fault_stop,
        video_out=args.video,
        no_tray=args.no_tray,
        nav_only=args.nav_only,
        finger_model=args.finger_model,
    )


if __name__ == '__main__':
    main()

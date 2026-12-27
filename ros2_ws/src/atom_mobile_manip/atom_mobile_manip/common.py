"""Pure-Python math, kinematics interpolation, and AprilTag utilities shared across nodes.

Zero Gazebo dependencies so every helper is unit-testable and identical between Sim & Real.
"""
import math
from typing import Dict, List, Sequence, Tuple

import cv2
import numpy as np

ARM_JOINTS = [f'joint{i}' for i in range(1, 7)]
Q_OPEN_M = 0.004
Q_GRASP_M = -0.0148
ENC_CLOSE = 2000
ENC_OPEN = 2600
NOMINAL_TAG_Z_MM = 243.0
TAG_SIZE_M = 0.040


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def enc_to_jaw_m(position: int) -> float:
    frac = max(0.0, min(1.0, (float(position) - ENC_CLOSE) / float(ENC_OPEN - ENC_CLOSE)))
    return Q_GRASP_M + frac * (Q_OPEN_M - Q_GRASP_M)


def jaw_m_to_enc(q_m: float) -> int:
    frac = max(0.0, min(1.0, (float(q_m) - Q_GRASP_M) / (Q_OPEN_M - Q_GRASP_M)))
    return int(round(ENC_CLOSE + frac * (ENC_OPEN - ENC_CLOSE)))


def interp_grid_q(grid_for_pose: Dict[str, dict], dx_mm: float, dy_mm: float) -> List[float]:
    """Bilinear interpolation over MoveIt-verified {-30, 0, +30} mm 3x3 6-DOF IK grid."""
    dx = max(-30.0, min(30.0, float(dx_mm)))
    dy = max(-30.0, min(30.0, float(dy_mm)))
    x0, x1 = (-30, 0) if dx < 0.0 else (0, 30)
    y0, y1 = (-30, 0) if dy < 0.0 else (0, 30)
    u = (dx - x0) / 30.0
    v = (dy - y0) / 30.0
    q00 = np.array(grid_for_pose[f'{x0}_{y0}']['q'], dtype=float)
    q10 = np.array(grid_for_pose[f'{x1}_{y0}']['q'], dtype=float)
    q01 = np.array(grid_for_pose[f'{x0}_{y1}']['q'], dtype=float)
    q11 = np.array(grid_for_pose[f'{x1}_{y1}']['q'], dtype=float)
    q = (1 - u) * (1 - v) * q00 + u * (1 - v) * q10 + (1 - u) * v * q01 + u * v * q11
    return [float(x) for x in q]


def cosine_joint_trajectory(q_start: Sequence[float], q_end: Sequence[float],
                            duration_s: float, hz: int = 20) -> List[Tuple[float, List[float]]]:
    n = max(12, int(round(duration_s * hz)))
    pts = []
    for i in range(n + 1):
        f = i / n
        s = 0.5 * (1.0 - math.cos(math.pi * f))
        q = [float(a + s * (b - a)) for a, b in zip(q_start, q_end)]
        pts.append((duration_s * f, q))
    return pts


def shifted_cartesian_trajectory(seg_pts: Sequence[Sequence[float]],
                                 q_start: Sequence[float], q_end: Sequence[float],
                                 duration_s: float, hz: int = 20) -> List[Tuple[float, List[float]]]:
    m = len(seg_pts)
    n = max(m, int(round(duration_s * hz)))
    dq0 = [a - b for a, b in zip(q_start, seg_pts[0])]
    dq1 = [a - b for a, b in zip(q_end, seg_pts[-1])]
    pts = []
    for i in range(n + 1):
        f = i / n
        s = 0.5 * (1.0 - math.cos(math.pi * f))
        pos = s * (m - 1)
        lo = min(int(math.floor(pos)), m - 2)
        alpha = pos - lo
        q_nom = [a + alpha * (b - a) for a, b in zip(seg_pts[lo], seg_pts[lo + 1])]
        q = [float(q_nom[k] + (1.0 - s) * dq0[k] + s * dq1[k]) for k in range(6)]
        pts.append((duration_s * f, q))
    return pts


def detect_apriltags_36h11(gray: np.ndarray, K: np.ndarray,
                           allowed_ids: Sequence[int] = (0, 1, 2, 3, 4),
                           tag_size_m: float = TAG_SIZE_M) -> List[dict]:
    """Detect AprilTag 36h11 markers purely from grayscale pixels & camera matrix K.
    Uses the exact dense-rack OpenCV parameters proven in atom_xarm_sim/perception/markers.py."""
    gray = np.ascontiguousarray(gray, dtype=np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    modern = hasattr(cv2.aruco, 'ArucoDetector')
    params = cv2.aruco.DetectorParameters() if modern else cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
    params.minMarkerDistanceRate = 0.01
    params.minCornerDistanceRate = 0.02
    params.minMarkerPerimeterRate = 0.01
    params.maxMarkerPerimeterRate = 4.0
    if modern:
        corners, ids, _ = cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
    if ids is None:
        return []

    dist = np.zeros(5, dtype=np.float64)
    cx, cy = float(K[0, 2]), float(K[1, 2])
    size_mm = float(tag_size_m) * 1000.0
    seen = set()
    out = []
    for c, tid_arr in zip(corners, ids.ravel()):
        tid = int(tid_arr)
        if tid not in allowed_ids or tid in seen:
            continue
        seen.add(tid)
        quad = c.reshape(1, 4, 2).astype(np.float32)
        rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers([quad], size_mm, K, dist)
        t_mm = tvec.reshape(3)
        if not np.isfinite(t_mm).all() or float(t_mm[2]) <= 0.0:
            continue
        mean_uv = quad.reshape(4, 2).mean(axis=0)
        R, _ = cv2.Rodrigues(rvec.reshape(3, 1))
        nz = R[:, 2]
        tag_yaw_rad = math.atan2(float(nz[0]), float(-nz[2]))
        out.append(dict(
            id=tid,
            offset_px=[round(float(mean_uv[0] - cx), 2), round(float(mean_uv[1] - cy), 2)],
            optical_mm=[round(float(t_mm[0]), 2), round(float(t_mm[1]), 2), round(float(t_mm[2]), 2)],
            tag_yaw_rad=round(float(tag_yaw_rad), 4),
        ))
    out.sort(key=lambda o: o['id'])
    return out


def visual_residual_mm(tag_obs: dict, nominal_z_mm: float = NOMINAL_TAG_Z_MM) -> Tuple[float, float]:
    """Convert observed Tag optical_mm -> robot base_link residual (dx_mm, dy_mm) needed to center."""
    ox, _, oz = tag_obs['optical_mm']
    return (float(oz) - float(nominal_z_mm), -float(ox))


def visual_dock_pose_in_odom(base_odom: Tuple[float, float, float],
                             optical_mm: Sequence[float],
                             y_obs_m: float,
                             dyaw_rad: float = 0.0,
                             cam_x_from_base_m: float = 0.642,
                             nominal_z_m: float = 0.243) -> Tuple[float, float, float]:
    """Exact 2D rigid-body dock pose in odom frame compensating both (dx, dy) AND lever-arm yaw."""
    bx, by, byaw = base_odom
    ox_m = float(optical_mm[0]) / 1000.0
    oz_m = float(optical_mm[2]) / 1000.0
    # Observed tag position in current base_link frame -> odom frame
    tb_x = cam_x_from_base_m + oz_m
    tb_y = y_obs_m - ox_m
    cb, sb = math.cos(byaw), math.sin(byaw)
    tag_ox = bx + tb_x * cb - tb_y * sb
    tag_oy = by + tb_x * sb + tb_y * cb
    # Desired dock pose in odom frame at heading byaw + dyaw_rad so tag sits at (cam_x + nominal_z, y_obs)
    gyaw = wrap_angle(byaw + dyaw_rad)
    cg, sg = math.cos(gyaw), math.sin(gyaw)
    nom_x = cam_x_from_base_m + nominal_z_m
    nom_y = y_obs_m
    gx = tag_ox - (nom_x * cg - nom_y * sg)
    gy = tag_oy - (nom_x * sg + nom_y * cg)
    return (gx, gy, gyaw)

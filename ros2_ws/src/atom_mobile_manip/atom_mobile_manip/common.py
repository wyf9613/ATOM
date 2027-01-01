"""Pure-Python math, kinematics interpolation, and AprilTag utilities shared across nodes.

Zero Gazebo dependencies so every helper is unit-testable and identical between Sim & Real.
"""
import math
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

ARM_JOINTS = [f'joint{i}' for i in range(1, 7)]
Q_OPEN_M = 0.004
Q_GRASP_M = -0.0148
ENC_CLOSE = 2000
ENC_OPEN = 2600
NOMINAL_TAG_Z_MM = 240.02
TAG_SIZE_M = 0.040
LINK_BASE_Z_M = 0.974

# Exact UF850 revolute joint chain from uf850_default_kinematics.yaml (verified <0.0005 mm vs MoveIt FK).
UF850_JOINTS = (
    ((0.0, 0.0, 0.364), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (1.5708, -1.5708, 0.0)),
    ((0.39, 0.0, 0.0), (-3.1416, 0.0, -1.5708)),
    ((0.15, 0.426, 0.0), (-1.5708, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (-1.5708, 0.0, 0.0)),
    ((0.0, -0.09, 0.0), (1.5708, 0.0, 0.0)),
)
UF850_JOINT_LIMITS = (
    (-6.10, 6.10), (-2.25, 2.25), (-4.15, 0.05),
    (-6.10, 6.10), (-2.15, 2.15), (-6.10, 6.10),
)
# Nominal horizontal gripper orientation: +Z_flange -> +X_base, +X_flange -> +Y_base, +Y_flange -> +Z_base.
R_HORIZ_NOM = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float64)
# Wrist camera optical frame (+X right, +Y down, +Z forward) in tool_flange frame (provisional A05).
T_FLANGE_OPT = np.array([
    [-1.0, 0.0, 0.0, 0.0325],
    [0.0, -1.0, 0.0, -0.0730],
    [0.0, 0.0, 1.0, 0.16205],
    [0.0, 0.0, 0.0, 1.0],
], dtype=np.float64)
# Tube axis center inside closed gripper jaws in tool_flange frame (exact match to small_centre_seat.sdf).
P_FLANGE_TUBE = np.array([-0.00184, -0.01650, 0.20905], dtype=np.float64)
# Small rack Tag-face center -> Slot tube center in rack frame (+X into rack, +Y left, +Z up).
TAG_TO_TUBE_DEPTH_M = 0.03898
TAG_TO_TUBE_UP_M = 0.05650

# Verified physical/CAD rack tag layouts (from hardware/试管架/v1/parameters.json,
# small_centre_seat.sdf, large_search_seat.sdf, and four-slot spec).
# signed_pitch_mm = d(optical_x_mm) / d(tag_id) when viewing the front face upright.
RACK_SPECS: Dict[str, dict] = {
    'small': dict(
        allowed_ids=(0, 1, 2, 3, 4),
        signed_pitch_mm=60.0,
        pitch_tol_mm=8.0,
        min_visible_tags=2,
        max_row_dy_mm=15.0,
        max_pair_dz_mm=65.0,
        tag_to_tube_depth_m=0.03898,
        tag_to_tube_up_m=0.05650,
    ),
    'large': dict(
        allowed_ids=(5, 6, 7, 8, 9),
        signed_pitch_mm=60.0,
        pitch_tol_mm=8.0,
        min_visible_tags=2,
        max_row_dy_mm=15.0,
        max_pair_dz_mm=65.0,
        tag_to_tube_depth_m=0.03898,
        tag_to_tube_up_m=0.06900,
    ),
    'four': dict(
        allowed_ids=(0, 1, 2, 3),
        signed_pitch_mm=-70.0,
        pitch_tol_mm=8.0,
        min_visible_tags=2,
        max_row_dy_mm=15.0,
        max_pair_dz_mm=65.0,
        tag_to_tube_depth_m=0.03898,
        tag_to_tube_up_m=0.05650,
    ),
}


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


def _rpy_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=np.float64)


def _rot_z3(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _tf4(xyz: Sequence[float], rpy: Sequence[float]) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = _rpy_mat(rpy[0], rpy[1], rpy[2])
    T[:3, 3] = xyz
    return T


def _rotz4(q: float) -> np.ndarray:
    c, s = math.cos(q), math.sin(q)
    T = np.eye(4, dtype=np.float64)
    T[0, 0], T[0, 1], T[1, 0], T[1, 1] = c, -s, s, c
    return T


_UF850_FIXED_TF = tuple(_tf4(xyz, rpy) for xyz, rpy in UF850_JOINTS)


def uf850_fk_eef(q: Sequence[float], link_base_z: float = LINK_BASE_Z_M) -> np.ndarray:
    """Exact 4x4 homogeneous transform T_base_from_flange for UF850 in base_link frame."""
    T = np.eye(4, dtype=np.float64)
    T[2, 3] = float(link_base_z)
    for qi, Tf in zip(q, _UF850_FIXED_TF):
        T = T @ Tf @ _rotz4(float(qi))
    return T


def uf850_jacobian(q: Sequence[float], link_base_z: float = LINK_BASE_Z_M) -> Tuple[np.ndarray, np.ndarray]:
    """Compute exact 6x6 geometric Jacobian [Jv; Jw] and T_base_from_flange."""
    T = np.eye(4, dtype=np.float64)
    T[2, 3] = float(link_base_z)
    origins = []
    axes = []
    for qi, Tf in zip(q, _UF850_FIXED_TF):
        T = T @ Tf
        origins.append(T[:3, 3].copy())
        axes.append(T[:3, 2].copy())
        T = T @ _rotz4(float(qi))
    p_eef = T[:3, 3]
    J = np.zeros((6, 6), dtype=np.float64)
    for i in range(6):
        J[:3, i] = np.cross(axes[i], p_eef - origins[i])
        J[3:, i] = axes[i]
    return J, T


def uf850_solve_ik(target_xyz: Sequence[float], target_R: np.ndarray, q_seed: Sequence[float],
                   link_base_z: float = LINK_BASE_Z_M, max_iter: int = 40,
                   pos_tol_m: float = 1e-6, rot_tol_rad: float = 1e-5) -> List[float]:
    """Fast damped-least-squares 6-DOF IK seeded from MoveIt-verified configuration (<1 ms)."""
    q = np.array(q_seed, dtype=np.float64)
    p_des = np.array(target_xyz, dtype=np.float64)
    R_des = np.array(target_R, dtype=np.float64)
    lam2 = 1e-6
    I6 = np.eye(6, dtype=np.float64)
    for _ in range(max_iter):
        J, T = uf850_jacobian(q, link_base_z=link_base_z)
        e_p = p_des - T[:3, 3]
        R_err = R_des @ T[:3, :3].T
        # Exact axis-angle orientation error via Rodrigues
        tr = max(-1.0, min(1.0, 0.5 * (float(np.trace(R_err)) - 1.0)))
        ang = math.acos(tr)
        if ang < 1e-9:
            e_w = np.zeros(3, dtype=np.float64)
        else:
            e_w = (ang / (2.0 * math.sin(ang))) * np.array([
                R_err[2, 1] - R_err[1, 2],
                R_err[0, 2] - R_err[2, 0],
                R_err[1, 0] - R_err[0, 1],
            ], dtype=np.float64)
        if float(np.linalg.norm(e_p)) < pos_tol_m and float(np.linalg.norm(e_w)) < rot_tol_rad:
            break
        err = np.concatenate([e_p, e_w])
        dq = J.T @ np.linalg.solve(J @ J.T + lam2 * I6, err)
        step_max = float(np.max(np.abs(dq)))
        if step_max > 0.25:
            dq *= 0.25 / step_max
        q = q + dq
        for i, (lo, hi) in enumerate(UF850_JOINT_LIMITS):
            q[i] = max(lo, min(hi, float(q[i])))
    T_fin = uf850_fk_eef(q, link_base_z=link_base_z)
    fin_p = float(np.linalg.norm(p_des - T_fin[:3, 3]))
    if fin_p > 5e-4:
        raise ValueError(f'UF850 IK failed to converge: pos_err={fin_p*1000:.3f}mm')
    return [float(v) for v in q]


def cartesian_ik_trajectory(p_start: Sequence[float], p_end: Sequence[float],
                            yaw_start: float, yaw_end: float, q_seed: Sequence[float],
                            duration_s: float, hz: int = 25,
                            link_base_z: float = LINK_BASE_Z_M) -> List[Tuple[float, List[float]]]:
    """Generate a smooth cosine-timed strict straight-line Cartesian 6-DOF IK trajectory."""
    n = max(16, int(round(duration_s * hz)))
    p0 = np.array(p_start, dtype=np.float64)
    p1 = np.array(p_end, dtype=np.float64)
    dyaw = wrap_angle(yaw_end - yaw_start)
    pts = []
    q_prev = list(q_seed)
    for i in range(n + 1):
        f = i / n
        s = 0.5 * (1.0 - math.cos(math.pi * f))
        p_i = p0 + s * (p1 - p0)
        yaw_i = yaw_start + s * dyaw
        R_i = _rot_z3(yaw_i) @ R_HORIZ_NOM
        q_i = uf850_solve_ik(p_i, R_i, q_prev, link_base_z=link_base_z)
        q_prev = q_i
        pts.append((duration_s * f, q_i))
    return pts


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
                           allowed_ids: Sequence[int] = (0, 1, 2, 3, 4, 5, 6, 7, 8, 9),
                           tag_size_m: float = TAG_SIZE_M) -> List[dict]:
    """Detect AprilTag 36h11 markers purely from grayscale pixels & camera matrix K.
    Rejects the entire frame (returns []) if any duplicate tag ID appears in the same image.
    Uses the dense-rack OpenCV parameters proven in atom_xarm_sim/perception/markers.py."""
    gray = np.ascontiguousarray(gray, dtype=np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    modern = hasattr(cv2.aruco, 'ArucoDetector')
    params = cv2.aruco.DetectorParameters() if modern else cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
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

    raw_ids = [int(x) for x in ids.ravel()]
    # Group raw detections by ID: collapse strictly concentric nested inner-border contours
    # produced by OpenCV at close range (<200 mm, >110 px tags), keeping the true outer 40 mm
    # border quad, while STILL strictly rejecting the entire frame (return []) whenever two
    # distinct (non-concentric) physical markers share the same ID.
    grouped: Dict[int, List[np.ndarray]] = {}
    for c, tid in zip(corners, raw_ids):
        grouped.setdefault(tid, []).append(c.reshape(4, 2).astype(np.float32))

    dedup_pairs: List[Tuple[np.ndarray, int]] = []
    for tid, quads in grouped.items():
        if len(quads) == 1:
            dedup_pairs.append((quads[0], tid))
            continue
        scored = []
        for q in quads:
            area = abs(float(cv2.contourArea(q)))
            perim = float(sum(np.linalg.norm(q[(i + 1) % 4] - q[i]) for i in range(4)))
            scored.append((area, perim / 4.0, q.mean(axis=0), q))
        scored.sort(key=lambda item: (item[0], item[1]), reverse=True)
        outer_area, outer_side, outer_ctr, outer_q = scored[0]
        if outer_side <= 1e-6 or outer_area <= 1e-6:
            return []
        for area_i, side_i, ctr_i, q_i in scored[1:]:
            ctr_dist = float(np.linalg.norm(ctr_i - outer_ctr))
            # Every duplicate must be strictly nested & concentric inside the outer border quad.
            inside_outer = all(
                cv2.pointPolygonTest(outer_q, (float(pt[0]), float(pt[1])), False) >= 0.0
                for pt in q_i
            )
            if not (inside_outer and ctr_dist < 0.15 * outer_side and area_i < outer_area):
                return []
        dedup_pairs.append((outer_q, tid))

    dist = np.zeros(5, dtype=np.float64)
    cx, cy = float(K[0, 2]), float(K[1, 2])
    size_mm = float(tag_size_m) * 1000.0
    out = []
    for q_pts, tid in dedup_pairs:
        if tid not in allowed_ids:
            continue
        quad = q_pts.reshape(1, 4, 2).astype(np.float32)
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
            center_px=[round(float(mean_uv[0]), 3), round(float(mean_uv[1]), 3)],
            corners_px=[[round(float(pt[0]), 3), round(float(pt[1]), 3)] for pt in quad.reshape(4, 2)],
            optical_mm=[round(float(t_mm[0]), 2), round(float(t_mm[1]), 2), round(float(t_mm[2]), 2)],
            tag_yaw_rad=round(float(tag_yaw_rad), 4),
        ))
    out.sort(key=lambda o: o['id'])
    return out


def validate_rack_observations(observations: Sequence[dict],
                               rack_type: str = 'small',
                               expected_id: Optional[int] = None) -> Tuple[bool, str, Optional[float]]:
    """Verify multi-tag rack identity (ID set, uniqueness, signed pitch, row coplanarity)
    and return (ok, reason, fitted_dyaw_to_normal_rad).

    Rejects wrong rack types that share overlapping IDs (e.g. old 4-slot rack has pitch -70 mm
    vs small 5-slot rack pitch +60 mm) as well as duplicate IDs or single-tag ambiguity.
    fitted_dyaw_to_normal_rad is the robot yaw correction (+CCW) needed to align camera +Z
    perpendicular to the rack front face, fitted across the multi-tag baseline.
    """
    if rack_type not in RACK_SPECS:
        return False, f'unknown_rack_type:{rack_type}', None
    spec = RACK_SPECS[rack_type]
    if not observations:
        return False, 'no_observations', None

    seen_ids = set()
    by_id: Dict[int, dict] = {}
    for o in observations:
        tid = int(o['id'])
        if tid in seen_ids:
            return False, f'duplicate_tag_id:{tid}', None
        if tid not in spec['allowed_ids']:
            return False, f'unexpected_tag_id:{tid}_for_{rack_type}', None
        seen_ids.add(tid)
        by_id[tid] = o

    if expected_id is not None and int(expected_id) not in by_id:
        return False, f'expected_id_missing:{expected_id}', None

    if len(by_id) < spec['min_visible_tags']:
        return False, f'insufficient_tags_for_rack_verify:{len(by_id)}<{spec["min_visible_tags"]}', None

    ordered = [by_id[k] for k in sorted(by_id)]
    pitch_nom = float(spec['signed_pitch_mm'])
    pitch_tol = float(spec['pitch_tol_mm'])
    for i in range(len(ordered)):
        for j in range(i + 1, len(ordered)):
            a, b = ordered[i], ordered[j]
            di = int(b['id']) - int(a['id'])
            ox_a, oy_a, oz_a = [float(v) for v in a['optical_mm']]
            ox_b, oy_b, oz_b = [float(v) for v in b['optical_mm']]
            # Signed lateral spacing per ID step distinguishes +60 mm small rack from -70 mm 4-slot rack!
            step_x = (ox_b - ox_a) / di
            if abs(step_x - pitch_nom) > pitch_tol:
                return False, f'rack_pitch_mismatch:{step_x:.1f}mm_vs_{pitch_nom:.1f}mm', None
            if abs(oy_b - oy_a) > spec['max_row_dy_mm']:
                return False, f'rack_row_dy_mismatch:{oy_b - oy_a:.1f}mm', None
            if abs(oz_b - oz_a) > spec['max_pair_dz_mm'] * di:
                return False, f'rack_depth_mismatch:{oz_b - oz_a:.1f}mm', None

    # Least-squares line fit across visible tags in optical (x, z) plane:
    # For a robot turned +theta (CCW) from rack normal, right-side tags (+ox) are closer (dz/dx = -tan(theta)),
    # so dyaw_to_normal = -theta = +atan2(dz, dx) for positive-pitch racks (and negated for negative-pitch).
    xs = np.array([float(o['optical_mm'][0]) for o in ordered], dtype=np.float64)
    zs = np.array([float(o['optical_mm'][2]) for o in ordered], dtype=np.float64)
    xm, zm = float(xs.mean()), float(zs.mean())
    dx_v, dz_v = xs - xm, zs - zm
    denom = float(np.dot(dx_v, dx_v))
    if denom > 1.0:
        slope = float(np.dot(dx_v, dz_v)) / denom
        dyaw_to_normal = math.atan(slope)
    else:
        dyaw_to_normal = 0.0
    return True, 'ok', round(float(dyaw_to_normal), 5)


def interpolate_joint_state(history: Sequence[Tuple[int, Sequence[float]]],
                            target_stamp_ns: int,
                            max_gap_s: float = 0.25,
                            max_extrap_s: float = 0.05) -> Optional[List[float]]:
    """Linearly interpolate a timestamped (stamp_ns, q) joint history at target_stamp_ns.

    Returns None when history is empty, target_stamp_ns <= 0, target_stamp_ns falls
    outside [t_min - max_extrap_s, t_max + max_extrap_s], or the bracketing sample gap
    exceeds max_gap_s. Within [t_min - max_extrap_s, t_min) or (t_max, t_max + max_extrap_s],
    returns the nearest boundary sample rather than extrapolating noise.
    """
    t_tgt = int(target_stamp_ns)
    if not history or t_tgt <= 0 or max_gap_s <= 0.0 or max_extrap_s < 0.0:
        return None

    max_gap_ns = int(round(float(max_gap_s) * 1e9))
    max_extrap_ns = int(round(float(max_extrap_s) * 1e9))

    # Fast path for already-ordered monotonic buffers (e.g. 2500-sample 1 kHz /joint_states deque):
    # inspect endpoints and binary-search directly without O(N log N) dict/sort overhead.
    fast_ok = False
    n = len(history)
    if n >= 1:
        first_item = history[0]
        last_item = history[-1]
        if (len(first_item) == 2 and len(last_item) == 2
                and int(first_item[0]) > 0 and int(last_item[0]) >= int(first_item[0])):
            # Check strict monotonicity only if small or validate around bracket
            fast_ok = True
            prev_t = 0
            for item in history:
                if len(item) != 2:
                    fast_ok = False
                    break
                ti = int(item[0])
                qi = item[1]
                if ti <= prev_t or qi is None or len(qi) == 0:
                    fast_ok = False
                    break
                prev_t = ti

    if fast_ok:
        t_min, t_max = int(history[0][0]), int(history[-1][0])
        if t_tgt < t_min:
            return [float(v) for v in history[0][1]] if (t_min - t_tgt) <= max_extrap_ns else None
        if t_tgt > t_max:
            return [float(v) for v in history[-1][1]] if (t_tgt - t_max) <= max_extrap_ns else None
        lo, hi = 0, n - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if int(history[mid][0]) <= t_tgt:
                lo = mid
            else:
                hi = mid - 1
        t0 = int(history[lo][0])
        if t0 == t_tgt:
            return [float(v) for v in history[lo][1]]
        t1 = int(history[lo + 1][0])
        dt = t1 - t0
        if dt <= 0 or dt > max_gap_ns:
            return None
        q0, q1 = history[lo][1], history[lo + 1][1]
        if len(q0) != len(q1):
            return None
        alpha = float(t_tgt - t0) / float(dt)
        return [float(a + alpha * (b - a)) for a, b in zip(q0, q1)]

    dedup: Dict[int, List[float]] = {}
    for item in history:
        if len(item) != 2:
            continue
        t_ns, q = int(item[0]), item[1]
        if t_ns > 0 and q is not None and len(q) > 0:
            dedup[t_ns] = [float(v) for v in q]
    if not dedup:
        return None

    stamps = sorted(dedup.keys())
    t_min, t_max = stamps[0], stamps[-1]

    if t_tgt < t_min:
        if (t_min - t_tgt) <= max_extrap_ns:
            return list(dedup[t_min])
        return None
    if t_tgt > t_max:
        if (t_tgt - t_max) <= max_extrap_ns:
            return list(dedup[t_max])
        return None

    # Exact match or bracketing linear interpolation in [t_min, t_max]
    lo, hi = 0, len(stamps) - 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if stamps[mid] <= t_tgt:
            lo = mid
        else:
            hi = mid - 1

    t0 = stamps[lo]
    if t0 == t_tgt:
        return list(dedup[t0])
    t1 = stamps[lo + 1]
    dt = t1 - t0
    if dt <= 0 or dt > max_gap_ns:
        return None
    q0, q1 = dedup[t0], dedup[t1]
    if len(q0) != len(q1):
        return None
    alpha = float(t_tgt - t0) / float(dt)
    return [float(a + alpha * (b - a)) for a, b in zip(q0, q1)]


def estimate_rack_pose_in_base(observations: Sequence[dict], K: np.ndarray,
                               T_base_flange: np.ndarray,
                               rack_type: str, expected_id: int,
                               require_min_tags: int = 2) -> Tuple[bool, dict]:
    """High-precision multi-tag rack pose in base_link frame using tag-centroid pinhole Gauss-Newton
    (immune to black-border anti-aliasing erosion for N>=3 tags) with real 8-corner cv2.solvePnP
    fallback for N==2 (when require_min_tags <= 2).

    Returns (ok, info) with exact 3D tag_base_xyz, tube_base_xyz, rack_yaw_rad,
    reproj_rmse_px (or None if uncomputed), rmse_computed, and tag_count.
    """
    ok, reason, dyaw_init = validate_rack_observations(observations, rack_type=rack_type, expected_id=expected_id)
    if not ok:
        return False, dict(reason=reason)

    spec = RACK_SPECS[rack_type]
    pitch_m = float(spec['signed_pitch_mm']) / 1000.0
    depth_m = float(spec.get('tag_to_tube_depth_m', TAG_TO_TUBE_DEPTH_M))
    up_m = float(spec.get('tag_to_tube_up_m', TAG_TO_TUBE_UP_M))
    ordered = sorted(observations, key=lambda o: int(o['id']))
    if len(ordered) < int(require_min_tags):
        return False, dict(reason=f'insufficient_tags_for_precision_pnp:{len(ordered)}<{int(require_min_tags)}')

    by_id = {int(o['id']): o for o in ordered}
    target_obs = by_id[int(expected_id)]

    T_base_opt = np.array(T_base_flange, dtype=np.float64) @ T_FLANGE_OPT
    R_opt_base = T_base_opt[:3, :3].T
    t_opt_base = -R_opt_base @ T_base_opt[:3, 3]

    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])

    # Initial seed in base_link from single-tag optical_mm and multi-tag slope fit
    t_opt_init = np.array(target_obs['optical_mm'], dtype=np.float64) / 1000.0
    p_base_init = T_base_opt[:3, :3] @ t_opt_init + T_base_opt[:3, 3]
    # Note: for robot turned +theta (CCW), rack normal in base_link has yaw = dyaw_init
    yaw_init = float(dyaw_init or 0.0)

    has_centers = all('center_px' in o for o in ordered)
    has_corners = all(
        isinstance(o.get('corners_px'), (list, tuple)) and len(o['corners_px']) == 4
        for o in ordered
    )
    rmse_px: Optional[float]
    rmse_computed: bool
    if has_centers and len(ordered) >= 3:
        # 4-DOF Gauss-Newton over horizontal rack model (tx_b, ty_b, tz_b, yaw_b):
        # Tag i center in base_link = [tx_b, ty_b, tz_b] + s_i * [sin(yaw_b), -cos(yaw_b), 0]
        # (At yaw_b=0, positive pitch_m moves along -Y_base = +X_opt = right in image!)
        s_vals = np.array([(int(o['id']) - int(expected_id)) * pitch_m for o in ordered], dtype=np.float64)
        uv_obs = np.array([o['center_px'] for o in ordered], dtype=np.float64)
        state = np.array([p_base_init[0], p_base_init[1], p_base_init[2], yaw_init], dtype=np.float64)

        def _residual(st):
            tx, ty, tz, yaw = st
            sy, cy_a = math.sin(yaw), math.cos(yaw)
            res = np.zeros(2 * len(ordered), dtype=np.float64)
            for k, sv in enumerate(s_vals):
                pb = np.array([tx + sv * sy, ty - sv * cy_a, tz], dtype=np.float64)
                po = R_opt_base @ pb + t_opt_base
                if po[2] <= 0.02:
                    res[2 * k] = 1e4
                    res[2 * k + 1] = 1e4
                else:
                    res[2 * k] = (cx + fx * po[0] / po[2]) - uv_obs[k, 0]
                    res[2 * k + 1] = (cy + fy * po[1] / po[2]) - uv_obs[k, 1]
            return res

        eps = np.array([1e-5, 1e-5, 1e-5, 1e-5], dtype=np.float64)
        for _ in range(15):
            r0 = _residual(state)
            J = np.zeros((len(r0), 4), dtype=np.float64)
            for j in range(4):
                st_p = state.copy()
                st_p[j] += eps[j]
                J[:, j] = (_residual(st_p) - r0) / eps[j]
            H = J.T @ J + 1e-8 * np.eye(4)
            dx = -np.linalg.solve(H, J.T @ r0)
            state += dx
            if float(np.linalg.norm(dx[:3])) < 1e-7 and abs(dx[3]) < 1e-7:
                break

        r_fin = _residual(state).reshape(-1, 2)
        rmse_px = float(np.sqrt(np.mean(np.sum(r_fin * r_fin, axis=1))))
        if rmse_px > 2.0 or abs(state[3]) > math.radians(20.0):
            return False, dict(reason=f'rack_pnp_high_reproj:{rmse_px:.2f}px')
        tag_base = state[:3]
        rack_yaw = wrap_angle(float(state[3]))
        rmse_computed = True
        method = 'multi_tag_centroid_gn'
    elif has_corners:
        # Real 8-corner (or 4*N-corner) planar cv2.solvePnP when N==2 (or center_px absent).
        # Never fabricates reproj_rmse_px = 0.0.
        half = TAG_SIZE_M * 0.5
        obj_pts = []
        img_pts = []
        quads_valid = True
        for o in ordered:
            s_i = (int(o['id']) - int(expected_id)) * pitch_m
            cpx = np.array(o['corners_px'], dtype=np.float64).reshape(4, 2)
            mean_uv = cpx.mean(axis=0)
            seen_quads = set()
            for uv in cpx:
                sx = 1.0 if float(uv[0] - mean_uv[0]) >= 0.0 else -1.0
                sy = 1.0 if float(uv[1] - mean_uv[1]) >= 0.0 else -1.0
                seen_quads.add((sx, sy))
                obj_pts.append([s_i + sx * half, sy * half, 0.0])
                img_pts.append([float(uv[0]), float(uv[1])])
            if len(seen_quads) != 4:
                quads_valid = False
                break
        if not quads_valid:
            return False, dict(reason='corner_pnp_degenerate_quad')
        obj_arr = np.array(obj_pts, dtype=np.float64)
        img_arr = np.array(img_pts, dtype=np.float64)
        dist = np.zeros(5, dtype=np.float64)
        ok_pnp, rvec, tvec = cv2.solvePnP(obj_arr, img_arr, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok_pnp or tvec is None or not np.isfinite(tvec).all():
            return False, dict(reason='corner_pnp_failed')
        t_opt = tvec.reshape(3)
        if float(t_opt[2]) <= 0.02:
            return False, dict(reason='corner_pnp_failed')
        proj, _ = cv2.projectPoints(obj_arr, rvec, tvec, K, dist)
        err_px = proj.reshape(-1, 2) - img_arr
        rmse_px = float(np.sqrt(np.mean(np.sum(err_px * err_px, axis=1))))
        R_opt_rack, _ = cv2.Rodrigues(rvec)
        tag_base = T_base_opt[:3, :3] @ t_opt + T_base_opt[:3, 3]
        x_rack_b = T_base_opt[:3, :3] @ R_opt_rack[:, 0]
        rack_yaw = wrap_angle(math.atan2(float(x_rack_b[0]), float(-x_rack_b[1])))
        if rmse_px > 2.5 or abs(rack_yaw) > math.radians(20.0):
            return False, dict(reason=f'corner_pnp_high_reproj:{rmse_px:.2f}px')
        rmse_computed = True
        method = 'multi_tag_corner_pnp_fallback'
    else:
        # Legacy observations without corners_px/center_px: never fabricate 0.0 px RMSE.
        tag_base = p_base_init
        rack_yaw = wrap_angle(yaw_init)
        rmse_px = None
        rmse_computed = False
        method = 'multi_tag_slope_fallback'

    u_in = np.array([math.cos(rack_yaw), math.sin(rack_yaw), 0.0], dtype=np.float64)
    tube_base = tag_base + depth_m * u_in + np.array([0.0, 0.0, up_m], dtype=np.float64)
    return True, dict(
        method=method,
        tag_base_xyz=[round(float(v), 6) for v in tag_base],
        tube_base_xyz=[round(float(v), 6) for v in tube_base],
        rack_yaw_rad=round(float(rack_yaw), 5),
        reproj_rmse_px=None if rmse_px is None else round(float(rmse_px), 3),
        rmse_computed=bool(rmse_computed),
        tag_count=len(ordered),
    )


def visual_residual_mm(tag_obs: dict, nominal_z_mm: float = NOMINAL_TAG_Z_MM) -> Tuple[float, float]:
    """Convert observed Tag optical_mm -> robot base_link residual (dx_mm, dy_mm) needed to center."""
    ox, _, oz = tag_obs['optical_mm']
    return (float(oz) - float(nominal_z_mm), -float(ox))


def visual_dock_pose_in_odom(base_odom: Tuple[float, float, float],
                             optical_mm: Sequence[float],
                             y_obs_m: float,
                             dyaw_rad: float = 0.0,
                             cam_x_from_base_m: float = 0.64205,
                             nominal_z_m: float = 0.24002) -> Tuple[float, float, float]:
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

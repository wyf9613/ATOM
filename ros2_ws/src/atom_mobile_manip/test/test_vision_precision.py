"""Dedicated unit & adversarial tests for vision precision, timestamp pairing,
rack geometry offsets, 2-tag rejection, and manip_skill_server safety interlocks.

Closes Codex Review #01, #02, and #05 requirements.
"""
import ast
from collections import deque
import json
import math
from pathlib import Path
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

from atom_mobile_manip.common import (
    ARM_JOINTS,
    P_FLANGE_TUBE,
    R_HORIZ_NOM,
    RACK_SPECS,
    TAG_TO_TUBE_DEPTH_M,
    TAG_TO_TUBE_UP_M,
    cartesian_ik_trajectory,
    cosine_joint_trajectory,
    detect_apriltags_36h11,
    estimate_rack_pose_in_base,
    interpolate_joint_state,
    uf850_fk_eef,
    uf850_solve_ik,
    validate_rack_observations,
    visual_residual_mm,
    wrap_angle,
)

PKG_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG_ROOT.parents[2]


def _extract_method(module_name: str, fn_name: str, **deps):
    code = (PKG_ROOT / 'atom_mobile_manip' / f'{module_name}.py').read_text()
    tree = ast.parse(code)
    funcs = [
        n for cls in tree.body if isinstance(cls, ast.ClassDef)
        for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == fn_name
    ]
    assert len(funcs) == 1, f'Expected 1 {fn_name} in {module_name}.py'
    script = 'from __future__ import annotations\n' + ast.get_source_segment(code, funcs[0])
    env = dict(json=json, math=math, np=np, **deps)
    exec(compile(script, f'{module_name}.py', 'exec'), env)
    return env[fn_name]


def _load_K_and_poses():
    K = np.array(
        json.loads((PKG_ROOT / 'config/wrist_intrinsics_provisional.json').read_text())['K'],
        dtype=np.float64,
    )
    poses = json.loads((PKG_ROOT / 'config/ik_plan.json').read_text())['poses']
    return K, poses


# ---------------------------------------------------------------------------
# 1. Two-tag fallback RMSE honesty & strict >=3-tag precision rejection (#05)
# ---------------------------------------------------------------------------

def test_two_tag_fallback_never_fakes_zero_rmse_and_precision_rejects_pairs():
    """Reproduces Codex pair.json & vision.json:
    - With corners_px (2 tags, require_min_tags=2): computes REAL 8-corner cv2.solvePnP RMSE (> 0, rmse_computed=True).
    - Without corners_px (legacy 2 tags, require_min_tags=2): returns reproj_rmse_px=None, rmse_computed=False (NEVER 0.0).
    - Precision planner (_plan_precision_slot_motion, require_min_tags=3): STRICTLY REJECTS all 2-tag subsets
      while accepting full >=3-tag detections!
    """
    K, poses = _load_K_and_poses()
    plan_fn = _extract_method(
        'manip_skill_server_node', '_plan_precision_slot_motion',
        R_HORIZ_NOM=R_HORIZ_NOM, P_FLANGE_TUBE=P_FLANGE_TUBE,
        uf850_fk_eef=uf850_fk_eef, uf850_solve_ik=uf850_solve_ik,
        estimate_rack_pose_in_base=estimate_rack_pose_in_base,
    )
    stub = NS(MAX_COMP_MM=30.0, poses=poses, VIS_CHECK_STANDOFF_M=0.180)

    # Archived M1 02_observe_a.rgb.png (always present in clean offline build)
    img_a = REPO_ROOT / 'output/m1_parked_6dof_20261225/02_observe_a.rgb.png'
    assert img_a.is_file()
    obs_a = detect_apriltags_36h11(cv2.imread(str(img_a), cv2.IMREAD_GRAYSCALE), K)
    assert len(obs_a) == 5
    q_a = poses['pre_obs_src']['q']
    T_a = uf850_fk_eef(q_a)

    # Full 5-tag set passes precision planner with real computed RMSE
    ok_full, plan_full = plan_fn(
        stub, dict(camera_K=K.tolist(), observations=obs_a, q_obs=q_a, rack_type='small'), 2, is_place=False)
    assert ok_full, plan_full
    assert plan_full['pose_info']['method'] == 'multi_tag_centroid_gn'
    assert plan_full['pose_info']['rmse_computed'] is True
    assert plan_full['pose_info']['reproj_rmse_px'] > 0.0
    assert 'p_vis' in plan_full and 'q_vis' in plan_full

    # Every 2-tag subset of 02_observe_a.rgb.png MUST:
    # (a) return non-zero real RMSE when called with require_min_tags=2 (with corners_px)
    # (b) return None / rmse_computed=False when corners_px stripped (NEVER fake 0.0!)
    # (c) be STRICTLY REJECTED by require_min_tags=3 AND by _plan_precision_slot_motion!
    for other in obs_a:
        if other['id'] == 2:
            continue
        pair = [o for o in obs_a if o['id'] in (2, other['id'])]
        ok2, info2 = estimate_rack_pose_in_base(pair, K, T_a, 'small', 2, require_min_tags=2)
        assert ok2, info2
        assert info2['method'] == 'multi_tag_corner_pnp_fallback'
        assert info2['rmse_computed'] is True
        assert info2['reproj_rmse_px'] is not None and info2['reproj_rmse_px'] > 0.0

        pair_no_corners = [{k: v for k, v in o.items() if k != 'corners_px'} for o in pair]
        ok2_nc, info2_nc = estimate_rack_pose_in_base(pair_no_corners, K, T_a, 'small', 2, require_min_tags=2)
        assert ok2_nc, info2_nc
        assert info2_nc['method'] == 'multi_tag_slope_fallback'
        assert info2_nc['rmse_computed'] is False
        assert info2_nc['reproj_rmse_px'] is None

        ok3, info3 = estimate_rack_pose_in_base(pair, K, T_a, 'small', 2, require_min_tags=3)
        assert not ok3 and 'insufficient_tags_for_precision_pnp:2<3' in info3['reason']

        ok_p, err_p = plan_fn(
            stub, dict(camera_K=K.tolist(), observations=pair, q_obs=q_a, rack_type='small'), 2, is_place=False)
        assert not ok_p and 'insufficient_tags_for_precision_pnp' in str(err_p)

    # Also reproduce Codex pair.json on 04_lift_retreat_a.rgb.png if present in checkout
    img_b = REPO_ROOT / 'output/m1_parked_6dof_20261225/04_lift_retreat_a.rgb.png'
    if img_b.is_file():
        obs_b = detect_apriltags_36h11(cv2.imread(str(img_b), cv2.IMREAD_GRAYSCALE), K)
        q_b = poses['reobs_dst']['q']
        ok_fb, _ = plan_fn(
            stub, dict(camera_K=K.tolist(), observations=obs_b, q_obs=q_b, rack_type='small'), 1, is_place=True)
        assert ok_fb
        for other in obs_b:
            if other['id'] == 1:
                continue
            pair_b = [o for o in obs_b if o['id'] in (1, other['id'])]
            ok_pb, err_pb = plan_fn(
                stub, dict(camera_K=K.tolist(), observations=pair_b, q_obs=q_b, rack_type='small'), 1, is_place=True)
            assert not ok_pb and 'insufficient_tags_for_precision_pnp' in str(err_pb)

    # Missing camera_K or missing center_px MUST return explicit error, NEVER 'fallback_grid'!
    ok_nok, err_nok = plan_fn(
        stub, dict(camera_K=None, observations=obs_a, q_obs=q_a, rack_type='small'), 2, is_place=False)
    assert not ok_nok and err_nok != 'fallback_grid'
    obs_no_center = [{k: v for k, v in o.items() if k != 'center_px'} for o in obs_a]
    ok_noc, err_noc = plan_fn(
        stub, dict(camera_K=K.tolist(), observations=obs_no_center, q_obs=q_a, rack_type='small'), 2, is_place=False)
    assert not ok_noc and err_noc != 'fallback_grid'


# ---------------------------------------------------------------------------
# 2. Large-rack 69.0 mm geometry offset & intrinsics zero-bias check (#05 & #01)
# ---------------------------------------------------------------------------

def test_large_rack_69mm_offset_and_intrinsics_zero_bias():
    """Verify RACK_SPECS offsets (small=56.50mm, large=69.00mm -> +12.5mm) and empirically
    verify wrist_intrinsics_provisional.json principal point against sightline ground truth."""
    assert RACK_SPECS['small']['tag_to_tube_depth_m'] == pytest.approx(0.03898)
    assert RACK_SPECS['small']['tag_to_tube_up_m'] == pytest.approx(0.05650)
    assert RACK_SPECS['large']['tag_to_tube_depth_m'] == pytest.approx(0.03898)
    assert RACK_SPECS['large']['tag_to_tube_up_m'] == pytest.approx(0.06900)
    assert RACK_SPECS['four']['tag_to_tube_depth_m'] == pytest.approx(0.03898)
    assert RACK_SPECS['four']['tag_to_tube_up_m'] == pytest.approx(0.05650)
    assert TAG_TO_TUBE_DEPTH_M == pytest.approx(0.03898)
    assert TAG_TO_TUBE_UP_M == pytest.approx(0.05650)

    K, poses = _load_K_and_poses()
    T_reobs = uf850_fk_eef(poses['reobs_dst']['q'])
    sl_dir = REPO_ROOT / 'output/sightline_20261224'
    small_img = sl_dir / 'small_centre_seat.rgb.png'
    large_img = sl_dir / 'large_centre_seat.rgb.png'
    assert small_img.is_file() and large_img.is_file()

    obs_s = detect_apriltags_36h11(cv2.imread(str(small_img), cv2.IMREAD_GRAYSCALE), K)
    obs_l = detect_apriltags_36h11(cv2.imread(str(large_img), cv2.IMREAD_GRAYSCALE), K)

    ok_s, info_s = estimate_rack_pose_in_base(obs_s, K, T_reobs, rack_type='small', expected_id=1, require_min_tags=3)
    ok_l, info_l = estimate_rack_pose_in_base(obs_l, K, T_reobs, rack_type='large', expected_id=6, require_min_tags=3)
    assert ok_s and ok_l

    # Large rack tube Z MUST be exactly tag_z + 0.06900 m (12.50 mm above small rack's +0.05650 m)!
    dz_small = info_s['tube_base_xyz'][2] - info_s['tag_base_xyz'][2]
    dz_large = info_l['tube_base_xyz'][2] - info_l['tag_base_xyz'][2]
    assert dz_small == pytest.approx(0.05650, abs=1e-6)
    assert dz_large == pytest.approx(0.06900, abs=1e-6)
    assert (dz_large - dz_small) == pytest.approx(0.01250, abs=1e-6)

    # Empirical zero-bias verification of wrist_intrinsics_provisional.json (cx=399.5, cy=299.5):
    # Tag 1 / Tag 6 sit exactly on optical axis -> Y_base ground truth = 0.03250 m.
    err_y_3995 = abs(info_s['tag_base_xyz'][1] - 0.03250)
    K_400 = K.copy()
    K_400[0, 2], K_400[1, 2] = 400.0, 300.0
    obs_s_400 = detect_apriltags_36h11(cv2.imread(str(small_img), cv2.IMREAD_GRAYSCALE), K_400)
    ok_400, info_400 = estimate_rack_pose_in_base(obs_s_400, K_400, T_reobs, rack_type='small', expected_id=1)
    assert ok_400
    err_y_4000 = abs(info_400['tag_base_xyz'][1] - 0.03250)
    assert err_y_3995 < 0.00005  # < 0.05 mm (measured 0.013 mm!)
    assert err_y_3995 < err_y_4000  # 399.5 is empirically strictly lower bias than 400.0


# ---------------------------------------------------------------------------
# 3. Timestamp-paired joint interpolation (#05)
# ---------------------------------------------------------------------------

def test_interpolate_joint_state_accuracy_bounds_and_gaps():
    """Verify linear interpolation accuracy, clamping within max_extrap_s, out-of-range
    rejection, and bracket gap rejection."""
    hist = [
        (1_000_000_000, [0.0, 1.0, 2.0, 3.0, 4.0, 5.0]),
        (1_100_000_000, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]),
        (1_500_000_000, [5.0, 6.0, 7.0, 8.0, 9.0, 10.0]),  # 0.40 s gap > default 0.25 s
        (1_600_000_000, [6.0, 7.0, 8.0, 9.0, 10.0, 11.0]),
    ]
    # Exact stamp hit
    assert interpolate_joint_state(hist, 1_000_000_000) == pytest.approx([0.0, 1.0, 2.0, 3.0, 4.0, 5.0])
    # Quarter-way linear interpolation between 1.0s and 1.1s
    q_mid = interpolate_joint_state(hist, 1_025_000_000)
    assert q_mid == pytest.approx([0.25, 1.25, 2.25, 3.25, 4.25, 5.25], abs=1e-9)
    # Within max_extrap_s (0.05 s) before t_min and after t_max -> clamped nearest boundary
    assert interpolate_joint_state(hist, 960_000_000) == pytest.approx(hist[0][1])
    assert interpolate_joint_state(hist, 1_640_000_000) == pytest.approx(hist[-1][1])
    # Outside [t_min - max_extrap, t_max + max_extrap] -> None
    assert interpolate_joint_state(hist, 940_000_000) is None
    assert interpolate_joint_state(hist, 1_660_000_000) is None
    # Inside 0.40 s gap (> max_gap_s=0.25) -> None!
    assert interpolate_joint_state(hist, 1_300_000_000) is None
    # Same stamp succeeds if max_gap_s explicitly raised to 0.50 s
    assert interpolate_joint_state(hist, 1_300_000_000, max_gap_s=0.50) == pytest.approx(
        [3.0, 4.0, 5.0, 6.0, 7.0, 8.0], abs=1e-9)
    # Empty or invalid stamp -> None
    assert interpolate_joint_state([], 1_000_000_000) is None
    assert interpolate_joint_state(hist, 0) is None

    # 1 kHz /joint_states buffer coverage check: 2500 samples covers 2.5 s (> MAX_TAG_AGE_S=0.50 s)
    src = (PKG_ROOT / 'atom_mobile_manip/manip_skill_server_node.py').read_text()
    tree = ast.parse(src)
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ManipSkillServerNode')
    consts = {
        x.targets[0].id: ast.literal_eval(x.value)
        for x in cls.body if isinstance(x, ast.Assign) and isinstance(x.value, ast.Constant)
    }
    assert consts['JOINT_HISTORY_LEN'] >= 2500
    hist_1khz = [(1_000_000_000 + i * 1_000_000, [i * 1e-4] * 6) for i in range(2500)]
    q_lag = interpolate_joint_state(hist_1khz, 1_000_000_000 + 2_050_500_000)  # 450 ms before latest sample
    assert q_lag == pytest.approx([2050.5 * 1e-4] * 6, abs=1e-9)


def test_wait_fresh_tag_pairs_timestamped_joints_and_rejects_unmatched():
    """Verify _wait_fresh_tag uses interpolate_joint_state(joint_history, det['stamp_ns'])
    rather than grabbing latest self.arm_q, and rejects frames outside joint history."""
    times_ok = iter([0.0, 0.1, 100.0])
    fn = _extract_method(
        'manip_skill_server_node', '_wait_fresh_tag',
        validate_rack_observations=validate_rack_observations,
        interpolate_joint_state=interpolate_joint_state,
        time=NS(monotonic=lambda: next(times_ok), sleep=lambda t: None),
    )
    obs = [
        dict(id=1, optical_mm=[-60.0, 0.0, 243.0]),
        dict(id=2, optical_mm=[0.0, 0.0, 243.0]),
    ]
    node = NS(
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=3_000_000_000)),
        lock=threading.RLock(), system_stopped=False, MAX_TAG_AGE_S=0.50,
        expected_rack_type='small',
        arm_q=[9.9] * 6,  # Latest arm_q moved far away! MUST NOT be returned!
        joint_history=deque([
            (2_800_000_000, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (2_900_000_000, [0.2, 0.4, 0.6, 0.8, 1.0, 1.2]),
            (3_000_000_000, [9.9] * 6),
        ], maxlen=200),
        last_tags=dict(stamp_ns=2_850_000_000, observations=obs, visible_ids=[1, 2]),
    )
    hit = fn(node, 2, min_advance_s=-0.35)
    assert hit is not None
    assert hit['q_obs'] == pytest.approx([0.1, 0.2, 0.3, 0.4, 0.5, 0.6], abs=1e-9)

    # Frame whose stamp_ns falls outside joint_history MUST be rejected!
    times_miss = iter([0.0, 0.1, 100.0])
    fn_miss = _extract_method(
        'manip_skill_server_node', '_wait_fresh_tag',
        validate_rack_observations=validate_rack_observations,
        interpolate_joint_state=interpolate_joint_state,
        time=NS(monotonic=lambda: next(times_miss), sleep=lambda t: None),
    )
    node.joint_history = deque([(2_500_000_000, [0.0] * 6)], maxlen=200)
    assert fn_miss(node, 2, min_advance_s=-0.35) is None


# ---------------------------------------------------------------------------
# 4. manip_skill_server safety interlocks, OBSERVE(0/98), and RELEASE window (#02)
# ---------------------------------------------------------------------------

def _make_exec_tasks():
    return NS(Goal=NS(OBSERVE=0, PICK=1, PLACE=2), Result=NS, Feedback=NS)


def _fresh_unloaded_gripper(now_ns=2_000_000_000):
    return dict(
        stamp_ns=now_ns - 20_000_000,
        sensor_stamp_ns=now_ns - 20_000_000,
        sensor_fresh=True,
        holding=False,
        grasp_verified=False,
        left_contact_pts=0,
        right_contact_pts=0,
        fault=None,
    )


def test_observe0_strict_interlocks_and_observe98_arm_only_stow():
    """Reproduces Codex #02 manip_skill_server probe across BOTH _on_goal AND _execute:
    - OBSERVE(0) REJECTED & ABORTED when base_enabled=True
    - OBSERVE(0) REJECTED & ABORTED when last_gripper is None (unknown) or stale or sensor_fresh=False
    - OBSERVE(0) REJECTED & ABORTED when holding=True, grasp_verified=True, or contacts != 0 (never calls arm/open!)
    - OBSERVE(0) ACCEPTED & SUCCEEDS ONLY when base_enabled=False and fresh unloaded 0/0 gripper
    - OBSERVE(98) moves arm to STOW WITHOUT calling gripper (even while holding or unknown gripper!)
    """
    tasks = _make_exec_tasks()
    on_goal = _extract_method(
        'manip_skill_server_node', '_on_goal',
        ExecuteTask=tasks, GoalResponse=NS(REJECT=False, ACCEPT=True),
    )
    execute = _extract_method(
        'manip_skill_server_node', '_execute',
        ExecuteTask=tasks, cosine_joint_trajectory=cosine_joint_trajectory,
    )
    now_ns = 2_000_000_000

    def make_node(base_enabled=False, last_gripper=None):
        phases = []
        rel_auth = []
        b = NS(
            lock=threading.RLock(), arm_q=[0.1] * 6, system_stopped=False,
            base_enabled=base_enabled, active_handle=None,
            MAX_JOINT_AGE_S=0.50, GRIPPER_CLOCK_SKEW_S=0.025,
            get_clock=lambda: NS(now=lambda: NS(nanoseconds=now_ns)),
            _joints_fresh=lambda: True, last_gripper=last_gripper,
            _set_arm_state=Mock(), _publish_fb=Mock(),
            _set_phase=lambda p: phases.append(p),
            _set_release_authorized=lambda v: rel_auth.append(bool(v)),
            poses={'stow': {'q': [0.0] * 6}, 'carry_stow': {'q': [0.0] * 6}},
            _send_arm_pts=Mock(return_value=True),
            _call_gripper=Mock(return_value=NS(success=True)),
            get_logger=Mock(),
        )
        return b, phases, rel_auth

    # (a) base_enabled=True -> REJECTED in _on_goal AND ABORTED in _execute without arm/open!
    b, _, _ = make_node(base_enabled=True, last_gripper=_fresh_unloaded_gripper(now_ns))
    assert on_goal(b, NS(operation=0, slot_id=0)) is False
    h = Mock(request=NS(operation=0, slot_id=0), is_cancel_requested=False)
    res = execute(b, h)
    assert res.success is False and res.error_code == 'BASE_ENABLED'
    assert h.abort.called and not b._send_arm_pts.called and not b._call_gripper.called

    # (b) last_gripper=None (unknown holding state) -> REJECTED & ABORTED without arm/open!
    b, _, _ = make_node(base_enabled=False, last_gripper=None)
    assert on_goal(b, NS(operation=0, slot_id=0)) is False
    h = Mock(request=NS(operation=0, slot_id=0), is_cancel_requested=False)
    res = execute(b, h)
    assert res.success is False and res.error_code == 'UNSAFE_OPEN_STATE'
    assert h.abort.called and not b._send_arm_pts.called and not b._call_gripper.called

    # (c) holding=True (Codex probe) -> REJECTED & ABORTED without arm/open!
    g_hold = _fresh_unloaded_gripper(now_ns)
    g_hold.update(holding=True, grasp_verified=True, left_contact_pts=2, right_contact_pts=2)
    b, _, _ = make_node(base_enabled=False, last_gripper=g_hold)
    assert on_goal(b, NS(operation=0, slot_id=0)) is False
    h = Mock(request=NS(operation=0, slot_id=0), is_cancel_requested=False)
    res = execute(b, h)
    assert res.success is False and res.error_code == 'UNSAFE_OPEN_STATE'
    assert h.abort.called and not b._send_arm_pts.called and not b._call_gripper.called

    # (d) Non-zero contact even if holding=False -> REJECTED & ABORTED!
    g_contact = _fresh_unloaded_gripper(now_ns)
    g_contact['left_contact_pts'] = 1
    b, _, _ = make_node(base_enabled=False, last_gripper=g_contact)
    assert on_goal(b, NS(operation=0, slot_id=0)) is False
    h = Mock(request=NS(operation=0, slot_id=0), is_cancel_requested=False)
    res = execute(b, h)
    assert res.success is False and not b._call_gripper.called

    # (e) Stale gripper status (age=1.0 s > 0.50 s) -> REJECTED & ABORTED!
    g_stale = _fresh_unloaded_gripper(now_ns)
    g_stale['stamp_ns'] = now_ns - 1_000_000_000
    g_stale['sensor_stamp_ns'] = now_ns - 1_000_000_000
    b, _, _ = make_node(base_enabled=False, last_gripper=g_stale)
    assert on_goal(b, NS(operation=0, slot_id=0)) is False
    h = Mock(request=NS(operation=0, slot_id=0), is_cancel_requested=False)
    res = execute(b, h)
    assert res.success is False and not b._call_gripper.called

    # (f) base_enabled=False + fresh confirmed unloaded 0/0 gripper -> ACCEPTED & SUCCEEDS!
    b, phases, _ = make_node(base_enabled=False, last_gripper=_fresh_unloaded_gripper(now_ns))
    assert on_goal(b, NS(operation=0, slot_id=0)) is True
    h = Mock(request=NS(operation=0, slot_id=0), is_cancel_requested=False)
    res = execute(b, h)
    assert res.success is True and h.succeed.called
    assert b._send_arm_pts.call_count == 1
    assert [c.args[0] for c in b._call_gripper.call_args_list] == ['arm', 'open']
    assert 'STOW' in phases and phases[-1] == 'IDLE'

    # (g) OBSERVE(98): pure arm-only move to STOW without touching gripper!
    b, phases, _ = make_node(base_enabled=False, last_gripper=None)
    assert on_goal(b, NS(operation=0, slot_id=98)) is True
    h = Mock(request=NS(operation=0, slot_id=98), is_cancel_requested=False)
    res = execute(b, h)
    assert res.success is True and h.succeed.called
    assert b._send_arm_pts.call_count == 1
    assert b._call_gripper.call_count == 0
    assert b._set_arm_state.call_args.args[0] == 'STOW'
    assert 'STOW' in phases and phases[-1] == 'IDLE'

    # OBSERVE(98) STILL requires base_enabled=False!
    b, _, _ = make_node(base_enabled=True, last_gripper=None)
    assert on_goal(b, NS(operation=0, slot_id=98)) is False


def test_place_release_authorized_window_precision_tols_and_early_tag_loss():
    """Verify PLACE:
    1. Sets release_authorized=True ONLY immediately before _call_gripper('open') (during RELEASE
       after place_dst settles with 5.0 s / 30 Hz and precision Cartesian tolerances) and ALWAYS
       clears release_authorized=False in finally (even when open fails or raises!).
    2. Aborts cleanly with EARLY_TAG_LOSS_IN_VISIBLE_WINDOW when tags vanish at -180 mm standoff,
       without advancing into the rack or setting release_authorized=True.
    """
    K, poses = _load_K_and_poses()
    tasks = _make_exec_tasks()
    execute = _extract_method(
        'manip_skill_server_node', '_execute',
        ExecuteTask=tasks, R_HORIZ_NOM=R_HORIZ_NOM,
        uf850_fk_eef=uf850_fk_eef,
        cartesian_ik_trajectory=cartesian_ik_trajectory,
        cosine_joint_trajectory=cosine_joint_trajectory,
        visual_residual_mm=visual_residual_mm,
    )
    plan_fn = _extract_method(
        'manip_skill_server_node', '_plan_precision_slot_motion',
        R_HORIZ_NOM=R_HORIZ_NOM, P_FLANGE_TUBE=P_FLANGE_TUBE,
        uf850_fk_eef=uf850_fk_eef, uf850_solve_ik=uf850_solve_ik,
        estimate_rack_pose_in_base=estimate_rack_pose_in_base,
    )

    nom_pose = dict(
        method='multi_tag_centroid_gn_avg2',
        tag_base_xyz=[0.88207, 0.03250, 1.00700],
        tube_base_xyz=[0.92105, 0.03250, 1.06350],
        rack_yaw_rad=0.0,
        reproj_rmse_px=0.05,
        rmse_computed=True,
        tag_count=4,
    )
    fake_hit = dict(
        tag=dict(id=1, optical_mm=[0.0, 38.0, 240.02]),
        observations=[], camera_K=K.tolist(),
        q_obs=poses['reobs_dst']['q'], rack_type='small',
    )

    def run_place(open_behavior='succeed', lose_vis=False):
        events = []
        arm_calls = []
        auth_state = {'val': False}
        phase_state = {'val': 'IDLE'}

        def set_phase(p):
            phase_state['val'] = p
            events.append(('phase', p))

        def set_auth(v):
            auth_state['val'] = bool(v)
            events.append(('auth', bool(v), phase_state['val']))

        def fake_send_arm(pts, **kwargs):
            # release_authorized MUST NEVER be True during any arm motion!
            assert auth_state['val'] is False
            arm_calls.append((phase_state['val'], len(pts), pts[-1][0], kwargs))
            events.append(('arm', phase_state['val'], round(pts[-1][0], 2)))
            # Track end pose so q_vis_cur reflects settled vis_check pose
            b.arm_q = list(pts[-1][1])
            return True

        def fake_gripper(cmd, **kwargs):
            events.append(('gripper', cmd, auth_state['val'], phase_state['val']))
            if open_behavior == 'raise':
                raise RuntimeError('simulated_open_exception')
            return NS(success=(open_behavior == 'succeed'))

        obs_calls = {'n': 0}

        def fake_observe(slot_id, handle=None, min_first_advance_s=-0.35, wait_s=25.0):
            obs_calls['n'] += 1
            if obs_calls['n'] == 2 and lose_vis:
                return False, 'no_fresh_verified_tags_slot_1', None
            return True, dict(hit=fake_hit, pose_info=nom_pose, spread_mm=0.05, frames=2), None

        b = NS(
            lock=threading.RLock(), arm_q=list(poses['reobs_dst']['q']),
            system_stopped=False, base_enabled=False, active_handle=None,
            MAX_COMP_MM=30.0, PRECISION_POS_TOL_M=0.00025, PRECISION_ROT_TOL_RAD=0.0025,
            VIS_CHECK_STANDOFF_M=0.180, VIS_REFINE_MAX_JUMP_MM=5.0,
            _joints_fresh=lambda: True, last_gripper=None,
            _set_arm_state=Mock(), _publish_fb=Mock(),
            _set_phase=set_phase, _set_release_authorized=set_auth,
            _sleep_sim=lambda d, handle=None: events.append(('sleep', d)),
            _observe_multiframe_pose=fake_observe,
            _send_arm_pts=fake_send_arm, _call_gripper=fake_gripper,
            poses=poses, get_logger=Mock(),
        )
        b._plan_precision_slot_motion = lambda hit, s, is_place, pose_override=None: plan_fn(
            b, hit, s, is_place, pose_override=pose_override)
        h = Mock(request=NS(operation=2, slot_id=1), is_cancel_requested=False)
        res = execute(b, h)
        return res, h, events, arm_calls, auth_state

    # 1. Nominal PLACE: release_authorized=True ONLY around gripper('open') in RELEASE, then cleared!
    res, h, events, arm_calls, auth_state = run_place('succeed')
    assert res.success is True and h.succeed.called
    assert auth_state['val'] is False
    true_auth_events = [e for e in events if e[0] == 'auth' and e[1] is True]
    assert true_auth_events == [('auth', True, 'RELEASE')]
    grip_events = [e for e in events if e[0] == 'gripper']
    assert grip_events == [('gripper', 'open', True, 'RELEASE')]
    # Verify over_dst uses gentler 4.8 s @ 30 Hz braking and place_dst uses 5.0 s @ 30 Hz
    # with compliant 0.7 mm seat-touchdown offset and strict Cartesian precision tolerances
    over_calls = [c for c in arm_calls if c[0] == 'PLACE_APPROACH' and c[2] == pytest.approx(4.8)]
    assert len(over_calls) == 1 and over_calls[0][1] >= 144
    descent_calls = [c for c in arm_calls if c[0] == 'PLACE_DESCENT']
    assert len(descent_calls) == 1
    assert descent_calls[0][1] >= 150
    assert descent_calls[0][2] == pytest.approx(5.0)
    assert descent_calls[0][3]['cartesian_pos_tol_m'] == pytest.approx(0.00025)
    assert descent_calls[0][3]['cartesian_rot_tol_rad'] == pytest.approx(0.0025)
    ok_pl, pl_info = plan_fn(
        NS(MAX_COMP_MM=30.0, poses=poses, VIS_CHECK_STANDOFF_M=0.180, PLACE_SEAT_TOUCHDOWN_M=0.0007),
        fake_hit, 1, is_place=True, pose_override=nom_pose,
    )
    assert ok_pl
    assert (pl_info['p_over'][2] - pl_info['p_place'][2]) == pytest.approx(0.0387, abs=1e-6)
    assert (pl_info['p_place'][2] - pl_info['p_retreat'][2]) == pytest.approx(0.0, abs=1e-6)

    # 2. Failed open -> aborts AND release_authorized cleared back to False!
    res_f, h_f, _, _, auth_f = run_place('fail')
    assert res_f.success is False and res_f.error_code == 'RELEASE_FAILED' and h_f.abort.called
    assert auth_f['val'] is False

    # 3. Exception inside open -> finally STILL clears release_authorized back to False!
    with pytest.raises(RuntimeError, match='simulated_open_exception'):
        run_place('raise')

    # 4. Early tag loss at visible standoff (-180 mm) -> aborts cleanly, NEVER opens or authorizes!
    res_l, h_l, events_l, arm_l, auth_l = run_place('succeed', lose_vis=True)
    assert res_l.success is False and res_l.error_code == 'EARLY_TAG_LOSS_IN_VISIBLE_WINDOW'
    assert h_l.abort.called
    assert auth_l['val'] is False
    assert not any(e[0] == 'gripper' for e in events_l)
    assert not any(e[0] == 'auth' and e[1] is True for e in events_l)
    assert not any(c[0] == 'PLACE_DESCENT' for c in arm_l)


def test_observe_multiframe_pose_averages_and_rejects_disagreement():
    """Verify _observe_multiframe_pose averages 2 agreeing >=3-tag frames and rejects
    frames disagreeing by > 0.4 mm."""
    K, poses = _load_K_and_poses()
    img_a = REPO_ROOT / 'output/m1_parked_6dof_20261225/02_observe_a.rgb.png'
    obs_a = detect_apriltags_36h11(cv2.imread(str(img_a), cv2.IMREAD_GRAYSCALE), K)
    q_a = poses['pre_obs_src']['q']

    fn = _extract_method(
        'manip_skill_server_node', '_observe_multiframe_pose',
        uf850_fk_eef=uf850_fk_eef,
        estimate_rack_pose_in_base=estimate_rack_pose_in_base,
        wrap_angle=wrap_angle,
        time=NS(monotonic=lambda: 0.0, sleep=lambda t: None),
    )

    # Case 1: Two consistent frames -> averaged cleanly with spread <= 0.4 mm
    hits = iter([
        dict(tag=obs_a[2], observations=obs_a, camera_K=K.tolist(), q_obs=q_a, rack_type='small', stamp_ns=1_000_000_000),
        dict(tag=obs_a[2], observations=obs_a, camera_K=K.tolist(), q_obs=q_a, rack_type='small', stamp_ns=1_500_000_000),
    ])
    node = NS(
        MULTIFRAME_COUNT=2, MULTIFRAME_MAX_SPREAD_MM=0.40,
        _aborted_or_canceled=lambda h: False,
        _wait_fresh_tag=lambda *a, **kw: next(hits, None),
    )
    ok, res, _ = fn(node, 2)
    assert ok, res
    assert res['frames'] == 2 and res['spread_mm'] <= 0.40
    assert res['pose_info']['method'] == 'multi_tag_centroid_gn_avg2'

    # Case 2: Frames disagree by > 0.4 mm (shifted q_obs by 5 mrad -> ~4.5 mm!) -> REJECTED!
    q_shifted = list(q_a)
    q_shifted[0] += 0.005
    hits_bad = iter([
        dict(tag=obs_a[2], observations=obs_a, camera_K=K.tolist(), q_obs=q_a, rack_type='small', stamp_ns=1_000_000_000),
        dict(tag=obs_a[2], observations=obs_a, camera_K=K.tolist(), q_obs=q_shifted, rack_type='small', stamp_ns=1_500_000_000),
        dict(tag=obs_a[2], observations=obs_a, camera_K=K.tolist(), q_obs=q_a, rack_type='small', stamp_ns=2_000_000_000),
        dict(tag=obs_a[2], observations=obs_a, camera_K=K.tolist(), q_obs=q_shifted, rack_type='small', stamp_ns=2_500_000_000),
    ])
    node_bad = NS(
        MULTIFRAME_COUNT=2, MULTIFRAME_MAX_SPREAD_MM=0.40,
        _aborted_or_canceled=lambda h: False,
        _wait_fresh_tag=lambda *a, **kw: next(hits_bad, None),
    )
    ok_bad, err_bad, _ = fn(node_bad, 2)
    assert not ok_bad and 'multiframe_pose_disagreement' in str(err_bad)

    # Case 3: Frame 2 timeout yields explicit frame-2 timeout diagnostic while keeping MAX_TAG_AGE_S=0.50
    hits_one = iter([
        dict(tag=obs_a[2], observations=obs_a, camera_K=K.tolist(), q_obs=q_a, rack_type='small', stamp_ns=1_000_000_000),
    ])
    node_one = NS(
        MULTIFRAME_COUNT=2, MULTIFRAME_MAX_SPREAD_MM=0.40,
        _aborted_or_canceled=lambda h: False,
        _wait_fresh_tag=lambda *a, **kw: next(hits_one, None),
    )
    ok_one, err_one, _ = fn(node_one, 2)
    assert not ok_one and err_one == 'multiframe_frame_2_timeout_slot_2'


def test_on_joints_timestamp_buffer_and_send_arm_precision_tolerances():
    """Verify _on_joints records exact header stamp (falling back to node clock only when 0)
    and _send_arm_pts attaches __cartesian_pos__ / __cartesian_rot__ JointTolerance goals."""
    on_joints = _extract_method('manip_skill_server_node', '_on_joints', ARM_JOINTS=ARM_JOINTS)
    node = NS(
        lock=threading.RLock(), arm_q=[0.0] * 6, joints_seen=False, joints_stamp_ns=0,
        joint_history=deque(maxlen=200),
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=5_000_000_000)),
    )
    msg_hdr = NS(
        name=list(ARM_JOINTS), position=[0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
        header=NS(stamp=NS(sec=4, nanosec=950_000_000)),
    )
    on_joints(node, msg_hdr)
    assert node.joints_seen is True
    assert list(node.joint_history)[-1] == (4_950_000_000, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])

    msg_zero = NS(
        name=list(ARM_JOINTS), position=[0.2] * 6,
        header=NS(stamp=NS(sec=0, nanosec=0)),
    )
    on_joints(node, msg_zero)
    assert list(node.joint_history)[-1] == (5_000_000_000, [0.2] * 6)

    # Verify _send_arm_pts populates __cartesian_pos__ and __cartesian_rot__ JointTolerance
    sent_goals = []

    class FakeGoal:
        def __init__(self):
            self.trajectory = NS(joint_names=[], points=[])
            self.goal_tolerance = []

    class FakePoint:
        def __init__(self):
            self.positions = []
            self.time_from_start = None

    class FakeFJT:
        Goal = FakeGoal
        Result = NS(SUCCESSFUL=0)

    def fake_wait(fut, timeout_s):
        return fut

    send_fn = _extract_method(
        'manip_skill_server_node', '_send_arm_pts',
        ARM_JOINTS=ARM_JOINTS,
        FollowJointTrajectory=FakeFJT,
        JointTrajectoryPoint=FakePoint,
        JointTolerance=lambda name, position: NS(name=name, position=position),
        Duration=lambda sec, nanosec: NS(sec=sec, nanosec=nanosec),
        _wait_future=fake_wait,
        time=NS(monotonic=lambda: 0.0, sleep=lambda t: None),
    )

    class FakeGH:
        accepted = True

        def get_result_async(self):
            return NS(done=lambda: True, result=lambda: NS(status=4, result=NS(error_code=0)))

    arm_cli = NS(
        wait_for_server=lambda timeout_sec: True,
        send_goal_async=lambda g: (sent_goals.append(g), FakeGH())[1],
    )
    arm_node = NS(arm_client=arm_cli, _aborted_or_canceled=lambda h: False)
    ok = send_fn(
        arm_node, [(0.0, [0.0] * 6), (1.0, [0.1] * 6)],
        cartesian_pos_tol_m=0.00025, cartesian_rot_tol_rad=0.0025,
    )
    assert ok is True and len(sent_goals) == 1
    tols = {t.name: t.position for t in sent_goals[0].goal_tolerance}
    assert tols == {'__cartesian_pos__': 0.00025, '__cartesian_rot__': 0.0025}


def test_detect_apriltags_collapses_concentric_nested_quads_but_rejects_distinct_duplicates():
    """Regression for Stage 2A close-range (~188 mm, ~121 px) AprilTag detection:
    - Concentric nested inner-border contours for the same ID MUST collapse to the outer 40 mm quad.
    - Two distinct non-concentric physical markers with the same ID MUST still reject the frame ([]).
    """
    K, _ = _load_K_and_poses()
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)

    def _draw_tag(tid: int, size_px: int) -> np.ndarray:
        if hasattr(cv2.aruco, 'generateImageMarker'):
            return cv2.aruco.generateImageMarker(dictionary, tid, size_px)
        return cv2.aruco.drawMarker(dictionary, tid, size_px)

    # 1. Synthetic close-range 120 px row of 4 tags (0, 1, 2, 3) with nested inner contour
    # reproducing OpenCV's concentric outer+inner border detection on sharp 188 mm renders.
    canvas = np.full((600, 800), 180, dtype=np.uint8)
    for k, tid in enumerate((0, 1, 2, 3)):
        cx_i = 139 + k * 182
        cy_i = 300
        # White quiet-zone paper (150x150) + 120x120 AprilTag (8x8 cells -> 15 px/cell)
        canvas[cy_i - 75:cy_i + 75, cx_i - 75:cx_i + 75] = 255
        tag_img = _draw_tag(tid, 120)
        canvas[cy_i - 60:cy_i + 60, cx_i - 60:cx_i + 60] = tag_img
        # Thin highlight ring inside the black border guarantees raw OpenCV emits outer + inner quads
        cv2.rectangle(canvas, (cx_i - 54, cy_i - 54), (cx_i + 53, cy_i + 53), 220, 1)

    obs = detect_apriltags_36h11(canvas, K)
    assert [o['id'] for o in obs] == [0, 1, 2, 3]
    for o in obs:
        c = np.array(o['corners_px'], dtype=np.float64)
        side = float(np.mean([np.linalg.norm(c[(i + 1) % 4] - c[i]) for i in range(4)]))
        assert side > 115.0, f'Expected outer ~120 px quad, got {side:.1f} px'
    ok_rack, reason, _ = validate_rack_observations(obs, rack_type='small', expected_id=2)
    assert ok_rack, reason

    # 2. Two distinct physical markers with the SAME ID (tid=2) side-by-side MUST still return []!
    dup_canvas = np.full((600, 800), 180, dtype=np.uint8)
    tag2 = _draw_tag(2, 100)
    for cx_i in (250, 550):
        dup_canvas[230:370, cx_i - 70:cx_i + 70] = 255
        dup_canvas[250:350, cx_i - 50:cx_i + 50] = tag2
    assert detect_apriltags_36h11(dup_canvas, K) == []



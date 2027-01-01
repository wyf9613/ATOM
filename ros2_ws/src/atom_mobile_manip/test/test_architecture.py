"""Unit & adversarial regression tests for atom_mobile_manip Sim-to-Real contracts,
safety interlocks, rack identity verification, freshness bounds, and HAL separation."""
import ast
import json
import math
from pathlib import Path
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock
import yaml

import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG_ROOT.parents[2]


def _extract_class_constants(module_name: str, pkg_dir: Path = PKG_ROOT / 'atom_mobile_manip') -> dict:
    code = (pkg_dir / f'{module_name}.py').read_text()
    tree = ast.parse(code)
    classes = [n for n in tree.body if isinstance(n, ast.ClassDef)]
    assert len(classes) == 1, f'Expected 1 class in {module_name}.py'
    out = {}
    for stmt in classes[0].body:
        if isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and isinstance(stmt.targets[0], ast.Name):
            if isinstance(stmt.value, ast.Constant):
                out[stmt.targets[0].id] = ast.literal_eval(stmt.value)
    return out


def _extract_method(module_name: str, fn_name: str, pkg_dir: Path = PKG_ROOT / 'atom_mobile_manip', **deps):
    code = (pkg_dir / f'{module_name}.py').read_text()
    tree = ast.parse(code)
    funcs = [
        n for cls in tree.body if isinstance(cls, ast.ClassDef)
        for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == fn_name
    ]
    assert len(funcs) == 1, f'Expected 1 {fn_name} in {module_name}.py'
    script = 'from __future__ import annotations\n' + ast.get_source_segment(code, funcs[0])
    env = dict(json=json, math=math, **deps)
    exec(compile(script, f'{module_name}.py', 'exec'), env)
    return env[fn_name]


def test_upper_nodes_have_zero_gazebo_imports():
    """Verify Sim-to-Real HAL boundary: upper nodes never import gz.* or Gazebo APIs."""
    for fname in ('common.py', 'wrist_perception_node.py', 'manip_skill_server_node.py', 'coordinator_node.py'):
        src = (PKG_ROOT / 'atom_mobile_manip' / fname).read_text()
        tree = ast.parse(src)
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert not alias.name.startswith('gz'), f'Forbidden gz import in {fname}: {alias.name}'
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert not node.module.startswith('gz'), f'Forbidden gz import in {fname}: {node.module}'


def test_static_lab_map_excludes_temporary_low_spill_tray():
    """Ensure the exported static lab map has free space where the unmapped low spill tray sits."""
    yml = yaml.safe_load((PKG_ROOT / 'maps/chem_lab_20261225.yaml').read_text())
    assert yml['resolution'] == pytest.approx(0.05)
    ox, oy, _ = yml['origin']
    raw = (PKG_ROOT / 'maps' / yml['image']).read_bytes()
    parts = raw.split(b'\n', 3)
    assert parts[0] == b'P5'
    w, h = map(int, parts[1].split())
    grid = parts[3]
    assert len(grid) == w * h

    def cell_val(wx, wy):
        col = int((wx - ox) / yml['resolution'])
        row = h - 1 - int((wy - oy) / yml['resolution'])
        return grid[row * w + col]

    assert cell_val(-0.05, -0.90) == 254
    assert cell_val(0.225, 0.05) == 0
    stations = yaml.safe_load((PKG_ROOT / 'config/chem_lab_stations.yaml').read_text())['stations']
    for st in stations.values():
        assert cell_val(st['pre_dock'][0], st['pre_dock'][1]) == 254
        assert cell_val(st['dock'][0], st['dock'][1]) == 254


def test_common_kinematics_fine_adjust_and_rack_normal_fit():
    from atom_mobile_manip.common import (
        enc_to_jaw_m, interp_grid_q, jaw_m_to_enc,
        validate_rack_observations, visual_dock_pose_in_odom, visual_residual_mm,
    )
    assert jaw_m_to_enc(enc_to_jaw_m(2600)) == 2600
    assert jaw_m_to_enc(enc_to_jaw_m(2000)) == 2000
    dx, dy = visual_residual_mm({'optical_mm': [-12.5, 0.0, 260.02]})
    assert dx == pytest.approx(20.0)
    assert dy == pytest.approx(12.5)

    gx, gy, gyaw = visual_dock_pose_in_odom((-0.65, 1.05, math.pi / 2.0), [-30.0, 0.0, 440.02], y_obs_m=0.0, dyaw_rad=0.0)
    assert gx == pytest.approx(-0.68, abs=1e-6)
    assert gy == pytest.approx(1.25, abs=1e-6)
    assert gyaw == pytest.approx(math.pi / 2.0, abs=1e-6)

    # Lever-arm yaw coupling check
    ang = 0.10
    nom_x, nom_y = 0.64205 + 0.24002, -0.060
    tb_x = nom_x * math.cos(-ang) - nom_y * math.sin(-ang)
    tb_y = nom_x * math.sin(-ang) + nom_y * math.cos(-ang)
    oz_mm = (tb_x - 0.64205) * 1000.0
    ox_mm = (nom_y - tb_y) * 1000.0
    rx, ry, ryaw = visual_dock_pose_in_odom((0.0, 0.0, ang), [ox_mm, 0.0, oz_mm], y_obs_m=nom_y, dyaw_rad=-ang)
    assert rx == pytest.approx(0.0, abs=1e-6)
    assert ry == pytest.approx(0.0, abs=1e-6)
    assert ryaw == pytest.approx(0.0, abs=1e-6)

    # Multi-tag rack normal yaw fit check: robot turned +4 deg CCW sees right tags closer (dz = -ds * sin(+4 deg))
    theta = math.radians(4.0)
    obs_rot = [
        dict(id=i, optical_mm=[round((i - 2) * 60.0 * math.cos(theta), 2), 0.0,
                               round(250.0 - (i - 2) * 60.0 * math.sin(theta), 2)])
        for i in range(5)
    ]
    ok, reason, dyaw = validate_rack_observations(obs_rot, rack_type='small', expected_id=2)
    assert ok and reason == 'ok'
    assert dyaw == pytest.approx(-theta, abs=1e-3)

    # Wrong rack (4-slot pitch -70 mm) and duplicate ID MUST be rejected for small rack!
    obs_four = [dict(id=i, optical_mm=[round((1 - i) * 70.0, 2), 0.0, 245.0]) for i in range(4)]
    ok_four, reason_four, _ = validate_rack_observations(obs_four, rack_type='small', expected_id=1)
    assert not ok_four and 'rack_pitch_mismatch' in reason_four

    obs_dup = [dict(id=1, optical_mm=[0.0, 0.0, 243.0]), dict(id=1, optical_mm=[60.0, 0.0, 243.0])]
    ok_dup, reason_dup, _ = validate_rack_observations(obs_dup, rack_type='small', expected_id=1)
    assert not ok_dup and 'duplicate_tag_id' in reason_dup

    plan = json.loads((PKG_ROOT / 'config/ik_plan.json').read_text())
    q_mid = interp_grid_q(plan['station_b_grid']['place_dst'], 15.0, -15.0)
    assert len(q_mid) == 6 and all(math.isfinite(v) for v in q_mid)


def test_apriltag_detector_and_rack_rejection_on_archived_frames():
    """Verify small rack passes while archived 4-slot and large rack images are strictly rejected."""
    import cv2
    import numpy as np
    from atom_mobile_manip.common import detect_apriltags_36h11, validate_rack_observations

    K = np.array(json.loads((PKG_ROOT / 'config/wrist_intrinsics_provisional.json').read_text())['K'], dtype=float)
    img_m1 = REPO_ROOT / 'output/m1_parked_6dof_20261225/02_observe_a.rgb.png'
    gray = cv2.imread(str(img_m1), cv2.IMREAD_GRAYSCALE)
    assert gray is not None
    obs = detect_apriltags_36h11(gray, K)
    ok, _, _ = validate_rack_observations(obs, rack_type='small', expected_id=2)
    assert ok
    tag2 = next(o for o in obs if o['id'] == 2)
    assert 235.0 < tag2['optical_mm'][2] < 252.0

    # If sightline archive exists in checkout, verify small passes and 4-slot / large fail!
    sl_dir = REPO_ROOT / 'output/sightline_20261224'
    if (sl_dir / 'small_centre_seat.rgb.png').exists():
        obs_s = detect_apriltags_36h11(cv2.imread(str(sl_dir / 'small_centre_seat.rgb.png'), 0), K)
        assert validate_rack_observations(obs_s, rack_type='small', expected_id=1)[0]
        for wrong in ('four_search_seat.rgb.png', 'four_search_jaw.rgb.png',
                      'four_search_axis.rgb.png', 'large_search_seat.rgb.png'):
            obs_w = detect_apriltags_36h11(cv2.imread(str(sl_dir / wrong), 0), K)
            assert not validate_rack_observations(obs_w, rack_type='small', expected_id=1)[0], f'Failed to reject {wrong}'


def test_arm_bridge_rejects_stuck_missing_feedback_and_stop_race():
    """Regression for Codex #02 & #01: use REAL ArmSimBridgeNode class constants (no overrides!),
    reject 0.040 rad (36.9 mm) & 0.006 rad with continuously fresh feedback, enforce Cartesian FK
    pose error and optional __cartesian_pos__/__cartesian_rot__ goal_tolerance, and never publish on stop race."""
    from atom_mobile_manip.common import uf850_fk_eef

    class Result:
        SUCCESSFUL = 0
        INVALID_GOAL = -1
        GOAL_TOLERANCE_VIOLATED = -5

    names = [f'joint{i}' for i in range(1, 7)]
    arm_consts = _extract_class_constants('arm_sim_bridge_node')
    assert arm_consts['GOAL_TOL_RAD'] <= 0.005
    assert arm_consts['SETTLE_TOL_RAD'] <= 0.0005
    assert arm_consts['GOAL_POS_TOL_M'] <= 0.0012
    assert arm_consts['SETTLE_POS_TOL_M'] <= 0.00025

    fn = _extract_method(
        'arm_sim_bridge_node', '_execute',
        ARM_JOINTS=names, FollowJointTrajectory=NS(Result=Result),
        uf850_fk_eef=uf850_fk_eef,
        _make_gz_arm_msg=lambda x: x, time=NS(sleep=lambda dt: None),
    )
    q_ref = json.loads((PKG_ROOT / 'config/ik_plan.json').read_text())['poses']['place_dst']['q']

    def run_case(j1_err, feedback=True, stop=False, goal_tolerance=None):
        pts = [NS(positions=list(q_ref), time_from_start=NS(sec=t, nanosec=0)) for t in (0, 1)]
        req = NS(trajectory=NS(joint_names=names, points=pts))
        if goal_tolerance is not None:
            req.goal_tolerance = goal_tolerance
        goal = Mock(request=req, is_cancel_requested=False)
        measured = list(q_ref)
        measured[0] += j1_err
        bridge = NS(
            lock=threading.RLock(), system_stopped=stop,
            joint_pos=dict(zip(names, measured)),
            joints_seen=feedback, joints_stamp_ns=0,
            gz_pub=Mock(), _hold_current_pose=Mock(),
            **arm_consts,
        )
        times = iter((1_000_000_000, 2_600_000_000, 4_600_000_000))

        def tick():
            t = next(times)
            if feedback:
                bridge.joints_stamp_ns = t
            return NS(nanoseconds=t)

        bridge.get_clock = lambda: NS(now=tick)
        res = fn(bridge, goal)
        return res, goal, bridge

    # Exact target reached -> succeeds
    r, g, _ = run_case(0.0)
    assert g.succeed.called and not g.abort.called and r.error_code == Result.SUCCESSFUL

    # Codex #02 probe: 0.040 rad (~36.9 mm at B1) with continuously fresh feedback -> MUST ABORT (-5)!
    r, g, _ = run_case(0.040)
    assert g.abort.called and not g.succeed.called and r.error_code == Result.GOAL_TOLERANCE_VIOLATED

    # 0.006 rad (> GOAL_TOL_RAD=0.005) with fresh feedback -> MUST ABORT (-5)!
    r, g, _ = run_case(0.006)
    assert g.abort.called and not g.succeed.called and r.error_code == Result.GOAL_TOLERANCE_VIOLATED

    # 0.002 rad (within 0.005 rad joint tol, but ~1.44 mm > GOAL_POS_TOL_M=1.2 mm FK flange tol) -> MUST ABORT (-5)!
    r, g, _ = run_case(0.002)
    assert g.abort.called and not g.succeed.called and r.error_code == Result.GOAL_TOLERANCE_VIOLATED

    # Custom precision Cartesian tolerance (__cartesian_pos__=0.3 mm): 0.0008 rad (~0.58 mm) MUST ABORT (-5)!
    prec_tols = [
        NS(name='__cartesian_pos__', position=0.0003),
        NS(name='__cartesian_rot__', position=0.003),
    ]
    r, g, _ = run_case(0.0008, goal_tolerance=prec_tols)
    assert g.abort.called and not g.succeed.called and r.error_code == Result.GOAL_TOLERANCE_VIOLATED

    # Stuck 0.5 rad -> MUST ABORT (-5)
    r, g, _ = run_case(0.5)
    assert g.abort.called and not g.succeed.called and r.error_code == Result.GOAL_TOLERANCE_VIOLATED

    # Missing feedback -> MUST abort without publishing!
    r, g, b = run_case(0.5, feedback=False)
    assert g.abort.called and not g.succeed.called and b.gz_pub.publish.call_count == 0

    # Stale j_stamp == 0 when now_ns > 0 (joint feedback stopped at t=0) -> MUST abort even at 0.0 err!
    pts0 = [NS(positions=list(q_ref), time_from_start=NS(sec=t, nanosec=0)) for t in (0, 1)]
    goal0 = Mock(request=NS(trajectory=NS(joint_names=names, points=pts0)), is_cancel_requested=False)
    times0 = iter((1_000_000_000, 2_600_000_000, 4_600_000_000))
    b_zero = NS(
        lock=threading.RLock(), system_stopped=False,
        joint_pos=dict(zip(names, q_ref)), joints_seen=True, joints_stamp_ns=0,
        gz_pub=Mock(), _hold_current_pose=Mock(),
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=next(times0))),
        **arm_consts,
    )
    r_zero = fn(b_zero, goal0)
    assert goal0.abort.called and not goal0.succeed.called and r_zero.error_code == Result.GOAL_TOLERANCE_VIOLATED

    # Stop race at entry -> MUST abort WITHOUT publishing trajectory!
    r, g, b = run_case(0.5, feedback=True, stop=True)
    assert g.abort.called and not g.succeed.called and b.gz_pub.publish.call_count == 0

    # Verify >= 200 Hz (dt <= 5 ms) dense resampling of coarse 20 Hz multi-point trajectories
    q_end = list(q_ref)
    q_end[4] += 0.40
    coarse_pts = []
    for i in range(53):  # 2.6 s at 20 Hz (50 ms steps)
        t_s = 2.6 * (i / 52.0)
        sec = int(t_s)
        nsec = int(round((t_s - sec) * 1e9))
        s = 0.5 * (1.0 - math.cos(math.pi * i / 52.0))
        qi = [a + s * (b - a) for a, b in zip(q_ref, q_end)]
        coarse_pts.append(NS(positions=qi, time_from_start=NS(sec=sec, nanosec=nsec)))
    goal_dense = Mock(request=NS(trajectory=NS(joint_names=names, points=coarse_pts)), is_cancel_requested=False)
    times_d = iter((1_000_000_000, 4_200_000_000))
    b_dense = NS(
        lock=threading.RLock(), system_stopped=False,
        joint_pos=dict(zip(names, q_end)), joints_seen=True, joints_stamp_ns=0,
        gz_pub=Mock(), _hold_current_pose=Mock(), **arm_consts,
    )

    def tick_d():
        t = next(times_d)
        b_dense.joints_stamp_ns = t
        return NS(nanoseconds=t)

    b_dense.get_clock = lambda: NS(now=tick_d)
    r_d = fn(b_dense, goal_dense)
    assert goal_dense.succeed.called and r_d.error_code == Result.SUCCESSFUL
    sent_pts = b_dense.gz_pub.publish.call_args.args[0]
    assert len(sent_pts) >= 521  # >= 200 Hz over 2.6 s
    assert sent_pts[0][0] == pytest.approx(0.0, abs=1e-9)
    assert sent_pts[0][1] == pytest.approx(q_ref, abs=1e-9)
    assert sent_pts[-1][0] == pytest.approx(2.6, abs=1e-9)
    assert sent_pts[-1][1] == pytest.approx(q_end, abs=1e-9)
    dts = [b[0] - a[0] for a, b in zip(sent_pts, sent_pts[1:])]
    assert all(0.0 < dt <= 0.005001 for dt in dts)
    # Linear midpoint consistency check on joint5
    mid = sent_pts[len(sent_pts) // 2]
    assert mid[0] == pytest.approx(1.3, abs=1e-6)
    assert mid[1][4] == pytest.approx(0.5 * (q_ref[4] + q_end[4]), abs=1e-6)


def test_gripper_bridge_rejects_jammed_open_and_unverified_move():
    """Regression for Codex #02: jammed open (-11.84 mm, L=2, R=2) MUST fail, keep holding=True,
    and set release_failed fault; move MUST verify final position within MOVE_POS_TOL_MM."""
    from atom_mobile_manip.common import Q_OPEN_M, enc_to_jaw_m, jaw_m_to_enc

    grip_consts = _extract_class_constants('gripper_sim_bridge_node')
    assert grip_consts['OPEN_POS_TOL_MM'] <= 1.5
    assert grip_consts['MOVE_POS_TOL_MM'] <= 1.5

    fn_exec = _extract_method(
        'gripper_sim_bridge_node', '_execute',
        ControlGripper=NS(Result=NS), Q_OPEN_M=Q_OPEN_M, Q_GRASP_M=-0.0148,
        enc_to_jaw_m=enc_to_jaw_m, jaw_m_to_enc=jaw_m_to_enc,
        _make_gz_jaw_msg=lambda *args: None,
    )
    fn_tick = _extract_method('gripper_sim_bridge_node', '_tick_status', String=NS, jaw_m_to_enc=jaw_m_to_enc)

    def run_open(stuck: bool, stale: bool = False):
        b = NS(
            lock=threading.RLock(),
            get_clock=lambda: NS(now=lambda: NS(nanoseconds=2_000_000_000)),
            armed=True, holding=True, releasing=False, system_stopped=False,
            control_owner='caller', gz_pub=Mock(),
            q_left_mm=-11.84, q_hold_ref_mm=-11.84, fault=None,
            last_gz_sample_ns=1_000_000_000 if stale else 1_999_000_000,
            last_bilateral_ns=1_999_000_000,
            left_pts=2, right_pts=2, **grip_consts,
        )

        def wait(*args, **kwargs):
            # During open wait, holding stays True and releasing=True suppresses spurious contact_lost
            assert b.holding is True
            assert b.releasing is True
            if not stuck:
                b.left_pts = b.right_pts = 0
                b.q_left_mm = 4.0
            return True, 'ok'

        b._wait_sim = wait
        req = Mock(request=NS(command='open', control_owner='caller'), is_cancel_requested=False)
        res = fn_exec(b, req)
        return res, req, b

    # Codex #02 probe: jammed closed (-11.84 mm, L=2, R=2) MUST FAIL and preserve holding=True!
    res, req, b = run_open(stuck=True)
    assert res.success is False
    assert res.position_verified is False
    assert b.holding is True
    assert b.q_hold_ref_mm == pytest.approx(-11.84)
    assert b.fault and b.fault.startswith('release_failed')
    assert b.releasing is False
    assert req.abort.called and not req.succeed.called

    # Stale sensor during open MUST FAIL even if cached q=4.0 and 0/0!
    res, req, b = run_open(stuck=False, stale=True)
    assert res.success is False and res.position_verified is False and b.holding is True
    assert req.abort.called and not req.succeed.called

    # Genuine clean open (fresh, q=4.0 mm, L=0, R=0) -> SUCCEEDS and clears holding!
    res, req, b = run_open(stuck=False, stale=False)
    assert res.success is True and res.position_verified is True
    assert b.holding is False and b.q_hold_ref_mm is None and b.fault is None
    assert req.succeed.called and not req.abort.called

    # Verify _tick_status during active releasing=True does not emit spurious contact_lost fault
    pub = Mock()
    sim_rel = NS(
        get_clock=lambda: NS(now=lambda: NS(nanoseconds=2_000_000_000)),
        lock=threading.RLock(), left_pts=0, right_pts=0,
        last_bilateral_ns=1_000_000_000, last_gz_sample_ns=1_999_000_000,
        holding=True, releasing=True, q_left_mm=1.0, q_hold_ref_mm=-11.84,
        fault=None, system_stopped=False, armed=True, status_pub=pub, **grip_consts,
    )
    fn_tick(sim_rel)
    rel_payload = json.loads(pub.publish.call_args.args[0].data)
    assert rel_payload['fault'] is None and rel_payload['grasp_verified'] is False

    # Move verification: stuck far from target MUST fail; within MOVE_POS_TOL_MM MUST succeed
    def run_move(final_q_mm: float):
        b = NS(
            lock=threading.RLock(),
            get_clock=lambda: NS(now=lambda: NS(nanoseconds=2_000_000_000)),
            armed=True, holding=False, releasing=False, system_stopped=False,
            control_owner='caller', gz_pub=Mock(),
            q_left_mm=-10.0, q_hold_ref_mm=None, fault=None,
            last_gz_sample_ns=1_999_000_000, left_pts=0, right_pts=0, **grip_consts,
        )

        def wait(*args, **kwargs):
            b.q_left_mm = final_q_mm
            return True, 'ok'

        b._wait_sim = wait
        req = Mock(request=NS(command='move', position=2600, control_owner='caller'), is_cancel_requested=False)
        res = fn_exec(b, req)
        return res, req, b

    r_bad, q_bad, _ = run_move(-5.0)
    assert r_bad.success is False and r_bad.position_verified is False and q_bad.abort.called
    r_ok, q_ok, _ = run_move(3.5)
    assert r_ok.success is True and r_ok.position_verified is True and q_ok.succeed.called


def test_gripper_bridge_faults_when_contact_updates_go_stale():
    """Regression for GPT Review #3: stopping contact updates for 10 s MUST drop grasp_verified and fault."""
    fn = _extract_method('gripper_sim_bridge_node', '_tick_status', String=NS, jaw_m_to_enc=lambda v: 0)

    def tick(positive, gap_s, sample_gap_s=None):
        pub = Mock()
        s_gap = gap_s if sample_gap_s is None else sample_gap_s
        now_ns = 1_000_000_000 + int(gap_s * 1e9)
        sim = NS(
            get_clock=lambda: NS(now=lambda: NS(nanoseconds=now_ns)),
            lock=threading.RLock(), left_pts=int(positive), right_pts=int(positive),
            last_bilateral_ns=1_000_000_000, last_gz_sample_ns=now_ns - int(s_gap * 1e9),
            holding=True, q_left_mm=-11.8, q_hold_ref_mm=-11.8,
            OVERTRAVEL_MM=1.0, CONTACT_DEBOUNCE_S=0.15, FEEDBACK_STALE_S=0.50,
            fault=None, system_stopped=False, armed=True, status_pub=pub,
        )
        fn(sim)
        return json.loads(pub.publish.call_args.args[0].data)

    assert tick(True, 0.01)['grasp_verified'] is True
    stale = tick(True, 10.0)
    assert stale['grasp_verified'] is False
    assert stale['sensor_fresh'] is False
    assert stale['fault'] and 'stale' in stale['fault']
    zero = tick(False, 10.0, sample_gap_s=0.01)
    assert zero['grasp_verified'] is False
    assert zero['fault'] and 'contact_lost' in zero['fault']


def test_tag_freshness_rejects_future_and_stale_frames():
    """Regression for GPT Review #4: reject future (-50 ms) and stale (900 ms, 1100 ms) frames."""
    import atom_mobile_manip.common as _common

    def check_age(age_s):
        times = iter([0.0, 0.1, 100.0])
        deps = dict(
            validate_rack_observations=_common.validate_rack_observations,
            time=NS(monotonic=lambda: next(times), sleep=lambda t: None),
        )
        if hasattr(_common, 'interpolate_joint_state'):
            deps['interpolate_joint_state'] = _common.interpolate_joint_state
        fn = _extract_method('manip_skill_server_node', '_wait_fresh_tag', **deps)
        obs = [
            dict(id=1, optical_mm=[-60.0, 0.0, 243.0]),
            dict(id=2, optical_mm=[0.0, 0.0, 243.0]),
        ]
        node = NS(
            get_clock=lambda: NS(now=lambda: NS(nanoseconds=3_000_000_000)),
            lock=threading.RLock(), system_stopped=False, MAX_TAG_AGE_S=0.50,
            expected_rack_type='small',
            arm_q=[0.0] * 6,
            joint_history=[(2_900_000_000, [0.0] * 6), (3_000_000_000, [0.0] * 6)],
            last_tags=dict(stamp_ns=3_000_000_000 - int(age_s * 1e9), observations=obs, visible_ids=[1, 2]),
        )
        return fn(node, 2, min_advance_s=-0.35) is not None

    assert check_age(-0.05) is False
    assert check_age(0.05) is True
    assert check_age(0.90) is False
    assert check_age(1.10) is False


def test_coordinator_refuses_auto_reset_and_open_while_holding_tube():
    """Regression for GPT Review #2: restarting while holding_tube=True MUST NOT reset or open gripper."""
    fn = _extract_method(
        'coordinator_node', '_run_transfer_worker',
        time=NS(sleep=lambda t: None, monotonic=lambda: 0.0), ExecuteTask=NS(Goal=NS(OBSERVE=0)),
    )
    state = NS(
        lock=threading.RLock(), holding_tube=True, fault_latched=False,
        gripper_status=None, system_stopped=True, running=True, auto_reset=True,
        _set_state=Mock(), reset_cli=Mock(), enable_base_cli=Mock(), _set_brake=Mock(),
        _call_bool=Mock(return_value=True), _call_trigger=Mock(return_value=True),
        _call_manip=Mock(return_value=None),
    )
    fn(state)
    assert not state._call_trigger.called
    assert not state._call_manip.called
    assert state._set_state.call_args.args[0] == 'FAULT_HOLD'


def test_coordinator_init_stow_disables_base_and_checks_gripper_before_observe0():
    """Regression for Codex #02: INIT_STOW MUST disable base and engage brake before OBSERVE(0)."""
    call_order = []
    fn = _extract_method(
        'coordinator_node', '_run_transfer_worker',
        time=NS(sleep=lambda t: None, monotonic=lambda: 0.0), ExecuteTask=NS(Goal=NS(OBSERVE=0)),
    )
    state = NS(
        lock=threading.RLock(), holding_tube=False, fault_latched=False,
        gripper_status=dict(holding=False, sensor_fresh=True),
        system_stopped=False, running=True, auto_reset=False,
        src_name='a', dst_name='b', stations={},
        _set_state=Mock(), reset_cli=Mock(), enable_base_cli='enable_cli',
        _call_trigger=Mock(return_value=True),
    )

    def fake_bool(cli, val, timeout_s=5.0):
        call_order.append(('enable_base', cli, val))
        return True

    def fake_brake(engaged):
        call_order.append(('brake', engaged))

    def fake_manip(op, slot, timeout_s=180.0):
        call_order.append(('manip', op, slot))
        return NS(success=False, message='stop_after_init')

    state._call_bool = fake_bool
    state._set_brake = fake_brake
    state._call_manip = fake_manip
    fn(state)
    assert call_order[:3] == [
        ('enable_base', 'enable_cli', False),
        ('brake', True),
        ('manip', 0, 0),
    ]


def test_coordinator_safety_monitor_covers_mid_pick_and_place_descent():
    """Regression for Codex #02: monitor mid-PICK (holding_tube=False & gs.holding=True) AND
    enforce grasp_verified during PLACE_B descent; ONLY permit unverified grasp during RELEASE."""
    import time as _time

    coord_consts = _extract_class_constants('coordinator_node')
    fn = _extract_method('coordinator_node', '_tick_safety_monitor', String=NS, Bool=NS, time=_time)

    def run_monitor(stage, held_flag, gs_holding=True, fault=None, verified=False,
                    manip_phase='IDLE', place_release_seen=False):
        gs = dict(
            stamp_ns=1_000_000_000, sensor_stamp_ns=1_000_000_000,
            holding=gs_holding, fault=fault, sensor_fresh=True, grasp_verified=verified,
        )
        node = NS(
            lock=threading.RLock(),
            get_parameter=lambda _: NS(value=True),
            state=stage, holding_tube=held_flag, manip_phase=manip_phase,
            place_release_seen=place_release_seen,
            get_clock=lambda: NS(now=lambda: NS(nanoseconds=1_000_000_000)),
            system_stopped=False, gripper_status=gs, gripper_rx_mono=_time.monotonic(),
            stop_pub=Mock(), mission_pub=Mock(), get_logger=Mock(),
            _set_state=Mock(), _set_brake=Mock(), **coord_consts,
        )
        fn(node)
        return node.stop_pub.publish.called

    # Codex probe (b): mid-PICK lift/retreat explicit fault while holding_tube=False & gs.holding=True -> STOP!
    assert run_monitor('PICK_A', False, gs_holding=True, fault='contact_lost', verified=False,
                       manip_phase='PICK_LIFT_RETREAT') is True
    assert run_monitor('PICK_A', False, gs_holding=True, fault=None, verified=False,
                       manip_phase='PICK_LIFT_RETREAT') is True

    # Codex probe (c): PLACE_B unverified grasp during PLACE_DESCENT or pre-RELEASE IDLE/PLACE_RETREAT -> STOP!
    assert run_monitor('PLACE_B', True, gs_holding=True, fault=None, verified=False,
                       manip_phase='PLACE_DESCENT', place_release_seen=False) is True
    assert run_monitor('PLACE_B', True, gs_holding=False, fault=None, verified=False,
                       manip_phase='IDLE', place_release_seen=False) is True
    assert run_monitor('PLACE_B', True, gs_holding=False, fault=None, verified=False,
                       manip_phase='PLACE_RETREAT', place_release_seen=False) is True

    # Authorized RELEASE window permits grasp_verified=False (if no explicit fault and fresh)
    assert run_monitor('PLACE_B', True, gs_holding=True, fault=None, verified=False,
                       manip_phase='RELEASE', place_release_seen=True) is False
    # Explicit release_failed fault during RELEASE STILL triggers STOP!
    assert run_monitor('PLACE_B', True, gs_holding=True, fault='release_failed', verified=False,
                       manip_phase='RELEASE', place_release_seen=True) is True
    # Post-RELEASE empty retreat/stow/idle (before _call_manip(PLACE) clears holding_tube) -> ALLOWED!
    for post_phase in ('PLACE_RETREAT', 'STOW', 'IDLE'):
        assert run_monitor('PLACE_B', True, gs_holding=False, fault=None, verified=False,
                           manip_phase=post_phase, place_release_seen=True) is False
    # Post-RELEASE with gripper STILL holding -> MUST STILL STOP!
    assert run_monitor('PLACE_B', True, gs_holding=True, fault=None, verified=False,
                       manip_phase='IDLE', place_release_seen=True) is True

    # Also verify _on_manip_phase sets place_release_seen ONLY during PLACE_B + RELEASE
    fn_phase = _extract_method('coordinator_node', '_on_manip_phase')
    p_node = NS(lock=threading.RLock(), state='PICK_A', manip_phase='IDLE', place_release_seen=False)
    fn_phase(p_node, NS(data='RELEASE'))
    assert p_node.place_release_seen is False
    p_node.state = 'PLACE_B'
    fn_phase(p_node, NS(data='PLACE_DESCENT'))
    assert p_node.place_release_seen is False
    fn_phase(p_node, NS(data='RELEASE'))
    assert p_node.place_release_seen is True


def test_coordinator_dock_and_observe_enforces_unified_release_gate():
    """Regression for Codex #05: _dock_and_observe MUST NOT exit early on trim_idx=1 when
    dx=10 mm (<15 mm) but dy=28 mm (>20 mm), and MUST fail if limits still exceeded after trim loop."""
    fn = _extract_method('coordinator_node', '_dock_and_observe', ExecuteTask=NS(Goal=NS(OBSERVE=0)))

    def make_coord(obs_sequence):
        obs_iter = iter(obs_sequence)
        c = NS(
            stations={'st': dict(pre_dock=[0.0, 0.0, 0.0], dock=[0.0, 0.0, 0.0], transit_via=[])},
            metrics=dict(station_obs={}),
            _set_state=Mock(),
            _nav_to_pose=Mock(return_value=True),
            _run_fine_adjust=Mock(return_value=True),
            _call_manip=Mock(side_effect=lambda op, slot: NS(success=True, message=json.dumps(next(obs_iter)))),
            get_logger=Mock(),
        )
        return c

    # Pass 0 sees dx=150, dy=10 -> fine adjust #1 -> pass 1 sees dx=10 (<15!) & dy=28 (>20!) -> MUST NOT break!
    # Runs fine adjust #2 -> pass 2 sees dx=8, dy=5, dyaw=0.3 deg -> passes unified release gate!
    c1 = make_coord([
        dict(dx_vis_mm=150.0, dy_vis_mm=10.0, rack_dyaw_rad=0.002),
        dict(dx_vis_mm=10.0, dy_vis_mm=28.0, rack_dyaw_rad=0.002),
        dict(dx_vis_mm=8.0, dy_vis_mm=5.0, rack_dyaw_rad=0.005),
    ])
    res1 = fn(c1, 'st', 1, False)
    assert res1 is not None
    assert c1._run_fine_adjust.call_count == 2
    assert res1['dy_vis_mm'] == 5.0

    # If still outside gate after 3 passes (dy=25 mm or dyaw=2.2 deg), MUST return None!
    c2 = make_coord([
        dict(dx_vis_mm=120.0, dy_vis_mm=30.0, rack_dyaw_rad=0.0),
        dict(dx_vis_mm=10.0, dy_vis_mm=28.0, rack_dyaw_rad=0.0),
        dict(dx_vis_mm=8.0, dy_vis_mm=25.0, rack_dyaw_rad=0.0),
        dict(dx_vis_mm=5.0, dy_vis_mm=22.0, rack_dyaw_rad=0.0),
    ])
    assert fn(c2, 'st', 1, False) is None
    assert c2._run_fine_adjust.call_count == 3

    c3 = make_coord([
        dict(dx_vis_mm=5.0, dy_vis_mm=5.0, rack_dyaw_rad=math.radians(2.2)),
        dict(dx_vis_mm=5.0, dy_vis_mm=5.0, rack_dyaw_rad=math.radians(2.0)),
        dict(dx_vis_mm=5.0, dy_vis_mm=5.0, rack_dyaw_rad=math.radians(1.9)),
        dict(dx_vis_mm=5.0, dy_vis_mm=5.0, rack_dyaw_rad=math.radians(1.8)),
    ])
    assert fn(c3, 'st', 1, False) is None


def test_velocity_gate_suppresses_duplicate_stamp_and_sim_clock_race():
    """Regression for Codex #05: VelocityGate.tick() never publishes duplicate non-increasing
    stamp_ns during active fine_adjust lease, and conservatively lags under use_sim_time without
    relaxing atom_base.measurements.fresh()."""
    import sys as _sys
    import time as _time

    base_pkg_root = REPO_ROOT / 'ros2_ws/src/atom_base'
    if str(base_pkg_root) not in _sys.path:
        _sys.path.insert(0, str(base_pkg_root))
    from atom_base.measurements import fresh as _fresh
    from atom_base.velocity_policy import VelocityPolicy

    base_dir = base_pkg_root / 'atom_base'
    vg_consts = _extract_class_constants('velocity_gate', pkg_dir=base_dir)
    fn_tick = _extract_method(
        'velocity_gate', 'tick', pkg_dir=base_dir,
        fresh=_fresh, time=_time,
        Twist=lambda: NS(linear=NS(x=0.0), angular=NS(z=0.0)),
        Bool=lambda data: NS(data=data),
        String=lambda data: NS(data=data),
    )

    def make_gate(use_sim: bool):
        policy = VelocityPolicy(require_scan=False)
        policy.reset()
        policy.select('fine')
        policy.enable(True)
        now_box = [5_000_000_000]
        g = NS(
            policy=policy, scan_stamp_ns=0,
            _last_status_stamp_ns=0, _last_status_state=None, _state_change_ns=5_000_000_000,
            pub=Mock(), stopped_pub=Mock(), legacy_pub=Mock(), status_pub=Mock(),
            get_parameter=lambda name: NS(value=use_sim if name == 'use_sim_time' else False),
            get_clock=lambda: NS(now=lambda: NS(nanoseconds=now_box[0])),
            **vg_consts,
        )
        return g, now_box

    # Real hardware (use_sim_time=False): exact stamp_ns, duplicate same-now tick suppressed!
    g_hw, t_hw = make_gate(use_sim=False)
    fn_tick(g_hw)
    assert g_hw.status_pub.publish.call_count == 1
    assert json.loads(g_hw.status_pub.publish.call_args.args[0].data)['stamp_ns'] == 5_000_000_000
    fn_tick(g_hw)  # duplicate timestamp -> suppressed!
    assert g_hw.status_pub.publish.call_count == 1
    t_hw[0] = 5_050_000_000
    fn_tick(g_hw)  # strictly newer -> published!
    assert g_hw.status_pub.publish.call_count == 2
    assert json.loads(g_hw.status_pub.publish.call_args.args[0].data)['stamp_ns'] == 5_050_000_000

    # Simulation (use_sim_time=True): conservative lag strictly post-enable, duplicate suppressed, stop immediate!
    g_sim, t_sim = make_gate(use_sim=True)
    t_sim[0] = 5_010_000_000  # pub_ns = 4.99 s <= _state_change_ns (5.00 s) -> waits
    fn_tick(g_sim)
    assert g_sim.status_pub.publish.call_count == 0
    t_sim[0] = 5_050_000_000  # pub_ns = 5.03 s > 5.00 s -> emits conservatively behind 5.05 s!
    fn_tick(g_sim)
    assert g_sim.status_pub.publish.call_count == 1
    emitted = json.loads(g_sim.status_pub.publish.call_args.args[0].data)['stamp_ns']
    assert emitted == 5_030_000_000
    assert _fresh(emitted, 5_040_000_000, 0.5)  # fine_adjust 10 ms behind /clock still accepts!
    fn_tick(g_sim)  # catchup burst at identical sim clock -> suppressed!
    assert g_sim.status_pub.publish.call_count == 1
    # Software stop ALWAYS publishes immediately even at same timestamp!
    g_sim.policy.stop()
    fn_tick(g_sim)
    assert g_sim.status_pub.publish.call_count == 2
    assert json.loads(g_sim.status_pub.publish.call_args.args[0].data)['stopped'] is True


def test_launch_bridge_and_external_hardware_guards():
    """Verify launch bridge omits /sim/tf and backend:=external refuses simulation/provisional defaults."""
    src = (PKG_ROOT / 'launch/mobile_manip.launch.py').read_text()
    assert "'/sim/tf'" not in src
    assert "'/odometry/filtered'" not in src
    assert "'/odom'" in src and "'/imu/data'" in src
    assert "'/camera/color/image_raw'" in src
    assert 'backend:=external requires explicit calibrated paths' in src

    # Verify wrist_perception drops unstamped images rather than fabricating current time
    wp_src = (PKG_ROOT / 'atom_mobile_manip/wrist_perception_node.py').read_text()
    assert 'Dropping unstamped wrist image' in wp_src
    # Verify manip_skill_server publishes gripper owner lease heartbeat
    ms_src = (PKG_ROOT / 'atom_mobile_manip/manip_skill_server_node.py').read_text()
    assert '/atom/gripper/control_heartbeat' in ms_src


def test_uf850_fk_ik_and_strict_vertical_cartesian_straightness():
    """Verify pure-NumPy UF850 FK matches MoveIt ik_plan.json (<0.005 mm), 6-DOF IK handles
    yawed+shifted targets (<0.01 mm), and vertical insertion/lift keeps XY straight (<0.005 mm)."""
    import numpy as np
    from atom_mobile_manip.common import R_HORIZ_NOM, cartesian_ik_trajectory, uf850_fk_eef, uf850_solve_ik

    plan = json.loads((PKG_ROOT / 'config/ik_plan.json').read_text())
    for name, d in plan['poses'].items():
        T = uf850_fk_eef(d['q'])
        ref = np.array(d['fk']['link_eef']['xyz'], dtype=float)
        assert float(np.linalg.norm(T[:3, 3] - ref)) < 5e-6, f'FK mismatch on {name}'

    yaw = math.radians(-2.5)
    c, s = math.cos(yaw), math.sin(yaw)
    R_des = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]) @ R_HORIZ_NOM
    p_over = np.array([0.725, 0.025, 1.118])
    p_place = np.array([0.725, 0.025, 1.080])
    q_over = uf850_solve_ik(p_over, R_des, plan['poses']['over_dst']['q'])
    T_over = uf850_fk_eef(q_over)
    assert float(np.linalg.norm(T_over[:3, 3] - p_over)) < 1e-5
    assert float(np.linalg.norm(T_over[:3, :3] - R_des)) < 1e-4

    pts = cartesian_ik_trajectory(p_over, p_place, yaw, yaw, q_over, 3.0)
    assert len(pts) >= 50
    for _, qi in pts:
        Ti = uf850_fk_eef(qi)
        xy_dev = math.hypot(Ti[0, 3] - p_over[0], Ti[1, 3] - p_over[1])
        assert xy_dev < 5e-6, f'Vertical descent XY bow {xy_dev*1000:.4f} mm'


def test_multi_tag_centroid_pnp_small_large_and_four_rejection():
    """Verify multi-tag centroid Gauss-Newton PnP hits <0.25 mm on small & large racks while
    rejecting 4-slot rack images."""
    import cv2
    import numpy as np
    from atom_mobile_manip.common import detect_apriltags_36h11, estimate_rack_pose_in_base, uf850_fk_eef

    sight_dir = REPO_ROOT / 'output/sightline_20261224'
    small_img = sight_dir / 'small_centre_seat.rgb.png'
    large_img = sight_dir / 'large_centre_seat.rgb.png'
    four_img = sight_dir / 'four_search_seat.rgb.png'
    if not (small_img.is_file() and large_img.is_file() and four_img.is_file()):
        pytest.skip('Sightline archived PNGs not present')

    K = np.array(json.loads((PKG_ROOT / 'config/wrist_intrinsics_provisional.json').read_text())['K'], dtype=np.float64)
    plan = json.loads((PKG_ROOT / 'config/ik_plan.json').read_text())
    T_reobs = uf850_fk_eef(plan['poses']['reobs_dst']['q'])

    obs_s = detect_apriltags_36h11(cv2.imread(str(small_img), cv2.IMREAD_GRAYSCALE), K)
    ok_s, info_s = estimate_rack_pose_in_base(obs_s, K, T_reobs, rack_type='small', expected_id=1)
    assert ok_s, info_s
    assert info_s['method'] == 'multi_tag_centroid_gn'
    assert info_s['reproj_rmse_px'] < 0.5
    assert abs(info_s['tag_base_xyz'][0] - 0.88207) < 0.00025
    assert abs(info_s['tag_base_xyz'][1] - 0.03250) < 0.00025
    assert abs(math.degrees(info_s['rack_yaw_rad'])) < 0.2

    obs_l = detect_apriltags_36h11(cv2.imread(str(large_img), cv2.IMREAD_GRAYSCALE), K)
    ok_l, info_l = estimate_rack_pose_in_base(obs_l, K, T_reobs, rack_type='large', expected_id=6)
    assert ok_l, info_l
    assert info_l['method'] == 'multi_tag_centroid_gn'
    assert abs(info_l['tag_base_xyz'][0] - 0.88207) < 0.00025
    assert abs(math.degrees(info_l['rack_yaw_rad'])) < 0.2

    obs_f = detect_apriltags_36h11(cv2.imread(str(four_img), cv2.IMREAD_GRAYSCALE), K)
    ok_fs, _ = estimate_rack_pose_in_base(obs_f, K, T_reobs, rack_type='small', expected_id=1)
    ok_fl, _ = estimate_rack_pose_in_base(obs_f, K, T_reobs, rack_type='large', expected_id=6)
    assert not ok_fs and not ok_fl


def test_drawing_15_6mm_circular_hole_and_neighbor_tube_geometry():
    """Verify drawing_15_6mm guide plate builds exact 15.60 mm inscribed bores (r=7.800 mm)
    with zero collision intrusion inside the bore and real neighbor tube collisions."""
    import sys as _sys
    small_ref = REPO_ROOT / 'output/sightline_20261224/small_centre_seat.sdf'
    if not small_ref.is_file():
        pytest.skip('small_centre_seat.sdf not present')
    _sys.path.insert(0, str(REPO_ROOT / 'tools/mobile_manip'))
    import world_builder as wb
    orig_ref = wb.SMALL_REF_SDF
    try:
        wb.SMALL_REF_SDF = small_ref
        rack, _ = wb.build_station_rack(
            'test_rack', 0.0, 0.0, yaw=0.0,
            remove_tubes=('tube1',), hole_mode='drawing_15_6mm', physical_neighbor_tubes=True,
        )
    finally:
        wb.SMALL_REF_SDF = orig_ref

    panel = rack.find("link[@name='panel']")
    col_names = [c.get('name', '') for c in panel.findall('collision')]
    hole_segs = [n for n in col_names if n.startswith('guide_hole')]
    assert len(hole_segs) == 120
    nbr_cols = sorted(n for n in col_names if n.startswith('neighbor_tube'))
    assert nbr_cols == ['neighbor_tube0_col', 'neighbor_tube2_col', 'neighbor_tube3_col', 'neighbor_tube4_col']

    hx = 0.68105
    slot_ys = [-0.00184027533 + (2 - k) * 0.060 for k in range(5)]
    for c in panel.findall('collision'):
        nm = c.get('name', '')
        if not nm.startswith('guide_'):
            continue
        p = [float(v) for v in c.findtext('pose').split()]
        sz = [float(v) for v in c.findtext('geometry/box/size').split()]
        cx, cy, yaw = p[0], p[1], p[5]
        ca, sa = math.cos(-yaw), math.sin(-yaw)
        hx_b, hy_b = sz[0] * 0.5, sz[1] * 0.5
        for hy in slot_ys:
            dx, dy = hx - cx, hy - cy
            lx = dx * ca - dy * sa
            ly = dx * sa + dy * ca
            qx, qy = max(abs(lx) - hx_b, 0.0), max(abs(ly) - hy_b, 0.0)
            dist_m = math.hypot(qx, qy)
            assert dist_m >= 0.007799, f'{nm} intrudes into 15.60 mm bore: dist={dist_m*1000:.4f} mm'

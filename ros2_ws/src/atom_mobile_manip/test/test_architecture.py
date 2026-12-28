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


def _extract_method(module_name: str, fn_name: str, **deps):
    code = (PKG_ROOT / 'atom_mobile_manip' / f'{module_name}.py').read_text()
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
    """Regression for GPT Review #2: never succeed on timeout/stuck/missing feedback; never publish on stop race."""
    class Result:
        SUCCESSFUL = 0
        INVALID_GOAL = -1
        GOAL_TOLERANCE_VIOLATED = -5

    names = [f'joint{i}' for i in range(1, 7)]
    fn = _extract_method(
        'arm_sim_bridge_node', '_execute',
        ARM_JOINTS=names, FollowJointTrajectory=NS(Result=Result),
        _make_gz_arm_msg=lambda x: x, time=NS(sleep=lambda dt: None),
    )

    def run_case(end, measured, feedback, stop=False):
        pts = [NS(positions=[v] * 6, time_from_start=NS(sec=t, nanosec=0)) for t, v in [(0, 0.0), (1, end)]]
        goal = Mock(request=NS(trajectory=NS(joint_names=names, points=pts)), is_cancel_requested=False)
        clock = Mock()
        clock.now.side_effect = [NS(nanoseconds=t) for t in (0, 1_600_000_000, 3_600_000_000)]
        bridge = NS(
            lock=threading.RLock(), system_stopped=stop, joint_pos=dict.fromkeys(names, measured),
            joints_seen=feedback, joints_stamp_ns=1_600_000_000 if feedback else 0,
            gz_pub=Mock(), get_clock=lambda: clock, _hold_current_pose=Mock(),
            GOAL_TOL_RAD=0.025, SETTLE_TOL_RAD=0.008, JOINT_STALE_S=0.50,
        )
        res = fn(bridge, goal)
        return res, goal, bridge

    # Control: reaches target -> succeeds
    r, g, b = run_case(0.5, 0.5, True, False)
    assert g.succeed.called and not g.abort.called and r.error_code == 0

    # Stuck at 0.0 rad -> MUST abort, NEVER succeed!
    r, g, b = run_case(0.5, 0.0, True, False)
    assert g.abort.called and not g.succeed.called and r.error_code != 0

    # Missing feedback -> MUST abort without publishing!
    r, g, b = run_case(0.5, 0.0, False, False)
    assert g.abort.called and not g.succeed.called and b.gz_pub.publish.call_count == 0

    # Stop race at entry -> MUST abort WITHOUT publishing trajectory!
    r, g, b = run_case(0.5, 0.0, True, True)
    assert g.abort.called and not g.succeed.called and b.gz_pub.publish.call_count == 0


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
    from atom_mobile_manip.common import validate_rack_observations

    def check_age(age_s):
        times = iter([0.0, 0.1, 100.0])
        fn = _extract_method(
            'manip_skill_server_node', '_wait_fresh_tag',
            validate_rack_observations=validate_rack_observations,
            time=NS(monotonic=lambda: next(times), sleep=lambda t: None),
        )
        obs = [
            dict(id=1, optical_mm=[-60.0, 0.0, 243.0]),
            dict(id=2, optical_mm=[0.0, 0.0, 243.0]),
        ]
        node = NS(
            get_clock=lambda: NS(now=lambda: NS(nanoseconds=3_000_000_000)),
            lock=threading.RLock(), system_stopped=False, MAX_TAG_AGE_S=0.50,
            expected_rack_type='small',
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
        time=NS(sleep=lambda t: None), ExecuteTask=NS(Goal=NS(OBSERVE=0)),
    )
    state = NS(
        lock=threading.RLock(), holding_tube=True, fault_latched=False,
        gripper_status=None, system_stopped=True, running=True, auto_reset=True,
        _set_state=Mock(), reset_cli=Mock(), _set_brake=Mock(),
        _call_trigger=Mock(return_value=True), _call_manip=Mock(return_value=None),
    )
    fn(state)
    assert not state._call_trigger.called
    assert not state._call_manip.called
    assert state._set_state.call_args.args[0] == 'FAULT_HOLD'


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

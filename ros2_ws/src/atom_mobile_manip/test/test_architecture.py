"""Unit tests for atom_mobile_manip Sim-to-Real contracts, map export, and HAL separation."""
import ast
import json
import math
from pathlib import Path
import yaml

import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG_ROOT.parents[2]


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

    # Temporary low spill tray at (-0.05, -0.90) MUST be FREE (254) in static map!
    assert cell_val(-0.05, -0.90) == 254
    # Central island at (+0.225, +0.05) MUST be OCCUPIED (0) in static map!
    assert cell_val(0.225, 0.05) == 0
    # Both Station A & B pre_dock and dock poses MUST be FREE (254)!
    stations = yaml.safe_load((PKG_ROOT / 'config/chem_lab_stations.yaml').read_text())['stations']
    for st in stations.values():
        assert cell_val(st['pre_dock'][0], st['pre_dock'][1]) == 254
        assert cell_val(st['dock'][0], st['dock'][1]) == 254


def test_common_kinematics_and_fine_adjust_transform():
    from atom_mobile_manip.common import (
        enc_to_jaw_m, interp_grid_q, jaw_m_to_enc, visual_dock_pose_in_odom, visual_residual_mm,
    )
    assert jaw_m_to_enc(enc_to_jaw_m(2600)) == 2600
    assert jaw_m_to_enc(enc_to_jaw_m(2000)) == 2000
    dx, dy = visual_residual_mm({'optical_mm': [-12.5, 0.0, 263.0]})
    assert dx == pytest.approx(20.0)
    assert dy == pytest.approx(12.5)

    # Orthogonal +90 deg station with zero yaw error: oz=443 mm -> +0.20 m forward (+Y in odom)
    gx, gy, gyaw = visual_dock_pose_in_odom((-0.65, 1.05, math.pi / 2.0), [-30.0, 0.0, 443.0], y_obs_m=0.0, dyaw_rad=0.0)
    assert gx == pytest.approx(-0.68, abs=1e-6)
    assert gy == pytest.approx(1.25, abs=1e-6)
    assert gyaw == pytest.approx(math.pi / 2.0, abs=1e-6)

    # Lever-arm yaw coupling check: robot at dock xy=(0,0) but yaw=+0.10 rad sees tag shifted right (+ox)
    # Rotating back by dyaw=-0.10 rad MUST recover exact dock xy=(0, 0, 0)!
    ang = 0.10
    nom_x, nom_y = 0.885, -0.060
    tb_x = nom_x * math.cos(-ang) - nom_y * math.sin(-ang)
    tb_y = nom_x * math.sin(-ang) + nom_y * math.cos(-ang)
    oz_mm = (tb_x - 0.642) * 1000.0
    ox_mm = (nom_y - tb_y) * 1000.0
    rx, ry, ryaw = visual_dock_pose_in_odom((0.0, 0.0, ang), [ox_mm, 0.0, oz_mm], y_obs_m=nom_y, dyaw_rad=-ang)
    assert rx == pytest.approx(0.0, abs=1e-6)
    assert ry == pytest.approx(0.0, abs=1e-6)
    assert ryaw == pytest.approx(0.0, abs=1e-6)

    plan = json.loads((PKG_ROOT / 'config/ik_plan.json').read_text())
    q_mid = interp_grid_q(plan['station_b_grid']['place_dst'], 15.0, -15.0)
    assert len(q_mid) == 6 and all(math.isfinite(v) for v in q_mid)


def test_apriltag_detector_smoke_on_archived_m1_frame():
    """Verify detect_apriltags_36h11 decodes Tag 2 cleanly on OpenCV 4.6 without segfault."""
    import cv2
    import numpy as np
    from atom_mobile_manip.common import detect_apriltags_36h11
    K = np.array(json.loads((PKG_ROOT / 'config/wrist_intrinsics_provisional.json').read_text())['K'], dtype=float)
    img_path = REPO_ROOT / 'output/m1_parked_6dof_20261225/02_observe_a.rgb.png'
    gray = cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE)
    assert gray is not None
    obs = detect_apriltags_36h11(gray, K)
    ids = [o['id'] for o in obs]
    assert 2 in ids
    tag2 = next(o for o in obs if o['id'] == 2)
    assert 235.0 < tag2['optical_mm'][2] < 252.0


def test_launch_bridge_does_not_duplicate_odom_tf():
    """Verify launch bridge omits /sim/tf so EKF is the sole odom->base_link TF publisher."""
    src = (PKG_ROOT / 'launch/mobile_manip.launch.py').read_text()
    assert "'/sim/tf'" not in src
    assert "'/odometry/filtered'" not in src  # published by ekf_filter_node, not bridge
    assert "'/odom'" in src and "'/imu/data'" in src
    assert "'/camera/color/image_raw'" in src

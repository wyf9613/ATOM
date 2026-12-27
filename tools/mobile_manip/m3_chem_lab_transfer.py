"""Milestone 3 (M3): Complex Chemistry Automation Laboratory whole-robot transfer on DART.

Runs inside offline Docker (atom-sim-offline:20261212). Uses ONLY the robot's existing onboard
sensors for control: forward Livox dual-layer scans (/sim/scan @ z=0.25 m, /sim/scan_low @ z=0.18 m),
IMU (/sim/imu), wheel odometry (/sim/odom), wrist RGB (/atom/wrist/rgb) and gripper feedback.
/sim/truth is used for REPORTING only, never for control.

Mission (nominal):
  Station A (East bench, Opentrons Flex, yaw 0) -> vision pick Tag 2 -> carry_stow ->
  reverse, spin to face West -> drive West; forward /sim/scan_low (only) detects the low spill tray ->
  autonomous detour around tray / central island / west cabinets ->
  dock to Station B (North bench, DynaPro NanoStar, yaw +90 deg) -> held-tube Tag 1 re-observation ->
  visually compensated place -> retreat/stow.
Control run (--fault-low-obstacle): wide low barrier across the South aisle; upper scan reads clear,
scan_low latches FAULT_HOLD before contact.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

sys.path.insert(0, '/workspace/ros2_ws/src/atom_xarm_sim')
sys.path.insert(0, '/workspace/tools/gripper')
sys.path.insert(0, '/workspace/tools/mobile_manip')

from lab_world import (  # noqa: E402
    SPAWN_POSE, STATION_A_POSE, STATION_B_POSE, build_chemistry_lab_world,
)
from m2_station_a_to_b import (  # noqa: E402
    LiveRig, Q_GRASP, Q_OPEN, SMALL_REF_JSON, interp_grid_q, wrap_angle,
)
from supervisor import ArmState, MissionState, MobileManipSupervisor, Telemetry  # noqa: E402
from wrist_reobserve import detections  # noqa: E402
from world_builder import (  # noqa: E402
    SLOT1_Y_REL, TUBE_INIT_Z, TUBE_X_REL, build_dynamic_tube, build_robot_model, make_observer_cam,
)

LOW_TRIGGER_M = 0.72
RADAR_MAX_M = 2.45
DETOUR_Y = -1.55   # clears tray edge (y=-1.19) by ~70 mm and keeps >0.5 m to the South curb


class LabRig(LiveRig):
    """LiveRig + lab observer cams + forward dual-layer Livox scans (control uses fused odom+IMU)."""

    def __init__(self, node, world_name):
        super().__init__(node, world_name)
        self.fused = dict(x=SPAWN_POSE[0], y=SPAWN_POSE[1], yaw=SPAWN_POSE[2], seen=False)
        self.truth = dict(x=SPAWN_POSE[0], y=SPAWN_POSE[1], yaw=SPAWN_POSE[2], seen=False)
        self.upper_min = 12.0
        self.low_min = 12.0
        self.upper_pts = np.zeros((0, 2))
        self.low_pts = np.zeros((0, 2))
        self.last_bilateral_t = -10.0
        assert node.subscribe(Image, '/lab/iso', self._on_side)
        assert node.subscribe(Image, '/lab/top', self._on_overview)
        assert node.subscribe(LaserScan, '/sim/scan', self._on_scan_up)
        assert node.subscribe(LaserScan, '/sim/scan_low', self._on_scan_low)

    @staticmethod
    def _proc_scan(msg):
        n = len(msg.ranges)
        if n == 0:
            return 12.0, np.zeros((0, 2))
        ang = msg.angle_min + np.arange(n) * msg.angle_step
        r = np.asarray(msg.ranges, dtype=float)
        ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
        rx, ry = r * np.cos(ang), r * np.sin(ang)
        front = ok & (rx > 0.06) & (np.abs(ry) <= 0.34)
        mn = float(np.min(r[front])) if np.any(front) else 12.0
        pts = np.stack([ang[ok], r[ok]], axis=1) if np.any(ok) else np.zeros((0, 2))
        return mn, pts

    def _on_scan_up(self, msg):
        mn, pts = self._proc_scan(msg)
        with self.lock:
            self.upper_min, self.upper_pts = mn, pts

    def _on_scan_low(self, msg):
        mn, pts = self._proc_scan(msg)
        with self.lock:
            self.low_min, self.low_pts = mn, pts

    def _on_grasp_status(self, msg):
        super()._on_grasp_status(msg)
        with self.lock:
            if self.contact_l_pts > 0 and self.contact_r_pts > 0:
                self.last_bilateral_t = self.sim_time

    def snapshot(self):
        snap = super().snapshot()
        with self.lock:
            snap['upper_min'] = self.upper_min
            snap['low_min'] = self.low_min
            snap['upper_pts'] = self.upper_pts.copy()
            snap['low_pts'] = self.low_pts.copy()
            snap['last_bilateral_t'] = self.last_bilateral_t
        return snap


def draw_radar(snap, hold_note=''):
    img = np.full((300, 300, 3), 22, dtype=np.uint8)
    cx, cy, ppm = 150, 284, 100
    for rr in (0.5, 1.0, 1.5, 2.0):
        cv2.ellipse(img, (cx, cy), (int(rr * ppm), int(rr * ppm)), 0, -90 - 36, -90 + 36, (70, 70, 70), 1)
        cv2.putText(img, f'{rr:.1f}m', (cx + 4, cy - int(rr * ppm) + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (120, 120, 120), 1)
    half = math.radians(35.2)
    for sgn in (-1, 1):
        ex = int(cx + sgn * 2.4 * ppm * math.sin(half))
        ey = int(cy - 2.4 * ppm * math.cos(half))
        cv2.line(img, (cx, cy), (ex, ey), (90, 90, 90), 1)
    cv2.ellipse(img, (cx, cy), (int(LOW_TRIGGER_M * ppm), int(LOW_TRIGGER_M * ppm)), 0, -90 - 36, -90 + 36, (0, 140, 255), 1)
    for pts, color in ((snap['upper_pts'], (255, 220, 0)), (snap['low_pts'], (40, 90, 255))):
        for ang, r in pts:
            if r > RADAR_MAX_M:
                continue
            px = int(cx - r * math.sin(ang) * ppm)
            py = int(cy - r * math.cos(ang) * ppm)
            if 0 <= px < 300 and 0 <= py < 300:
                cv2.circle(img, (px, py), 2, color, -1)
    cv2.rectangle(img, (cx - 12, cy - 4), (cx + 12, cy + 14), (180, 180, 180), 1)
    cv2.putText(img, 'Livox fwd +-35.2deg', (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1)
    cv2.putText(img, 'cyan=/sim/scan z.25', (6, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 220, 0), 1)
    cv2.putText(img, 'red =/sim/scan_low z.18', (6, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (40, 90, 255), 1)
    return img


def compose_lab_hud(snap, state_label, holding, note, speed_note):
    canvas = np.full((720, 1280, 3), 24, dtype=np.uint8)

    def put(img, x, y, w, h, crop169=False):
        if img is None:
            return
        if crop169:
            ih, iw = img.shape[:2]
            target_h = int(iw * 9 / 16)
            off = max(0, (ih - target_h) // 2)
            img = img[off:off + target_h]
        canvas[y:y + h, x:x + w] = cv2.resize(img, (w, h))

    put(snap['side'], 10, 40, 640, 360, crop169=True)
    put(snap['overview'], 660, 40, 610, 360, crop169=True)
    put(snap['rgb'], 10, 410, 400, 300)
    canvas[410:710, 420:720] = draw_radar(snap)
    tr = snap['fused']
    truth = snap['truth']
    hdr = (f'ATOM M3 Chemistry Lab Transfer (DART) | t={snap["sim_time"]:6.1f}s | {state_label} | {speed_note}')
    cv2.putText(canvas, hdr, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (240, 245, 255), 2)
    cv2.putText(canvas, 'Lab 3/4 View', (18, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 2)
    cv2.putText(canvas, 'Top Floorplan (N up, E right)', (668, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (20, 20, 20), 2)
    cv2.putText(canvas, 'Wrist RGB', (18, 432), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (20, 20, 20), 2)
    lines = [
        f'Onboard fused pose: x={tr["x"]:+.3f} y={tr["y"]:+.3f} yaw={math.degrees(tr["yaw"]):+6.1f}deg',
        f'(report-only truth : x={truth["x"]:+.3f} y={truth["y"]:+.3f})',
        f'Fwd min range  /sim/scan={snap["upper_min"]:5.2f}m  /sim/scan_low={snap["low_min"]:5.2f}m',
        f'Jaws 1:1 qL={snap["qL_mm"]:+.2f} qR={snap["qR_mm"]:+.2f}mm  C={snap["l_pts"]}/{snap["r_pts"]}',
        f'Tube held: {"YES" if holding else "NO"}',
        f'Note: {note[:58]}',
    ]
    for i, ln in enumerate(lines):
        cv2.putText(canvas, ln, (730, 450 + i * 34), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (180, 235, 195), 1)
    return canvas


def run_mission(out_dir, ik_plan_path, fault_low=False, video_out=None):
    out_dir.mkdir(parents=True, exist_ok=True)
    plan = json.loads(ik_plan_path.read_text())
    poses, segs, grids = plan['poses'], plan['segments'], plan['station_b_grid']
    K = np.array(json.loads(SMALL_REF_JSON.read_text())['K'], dtype=float)

    world_name = 'm3_lab_fault_low' if fault_low else 'm3_lab_transfer'
    trace_path = out_dir / 'm3_trace.tsv'
    sdf_path = out_dir / 'm3_world.sdf'
    log_path = out_dir / 'm3_gazebo.log'

    robot = build_robot_model(
        spawn_xyz=(SPAWN_POSE[0], SPAWN_POSE[1], 0.0005), spawn_yaw=SPAWN_POSE[2],
        trace_path=trace_path, camera_rate=2.0, strip_gpu_lidars=False,
    )
    tube = build_dynamic_tube(STATION_A_POSE[0], STATION_A_POSE[1], yaw=STATION_A_POSE[2])
    cams = [
        make_observer_cam('iso_cam', '/lab/iso', '-1.95 -3.75 3.35 0 0.56 1.05', hfov=1.15, rate=2.0),
        make_observer_cam('top_cam', '/lab/top', '0.50 0.35 7.00 0 1.5708 1.5708', hfov=1.05, rate=2.0),
    ]
    world = build_chemistry_lab_world(world_name, robot, tube, cameras=cams, wide_low_block=fault_low)
    ET.ElementTree(world).write(sdf_path)

    part = f'{world_name}_part'
    os.environ['GZ_PARTITION'] = part
    os.environ['GZ_IP'] = '127.0.0.1'
    node = Node()
    rig = LabRig(node, world_name)
    sup = MobileManipSupervisor(expected_rack='small', src_tag=2, dst_tag=1)

    hud_dir = out_dir / 'hud_frames'
    if video_out is not None:
        hud_dir.mkdir(parents=True, exist_ok=True)
    hud_idx, last_hud_t = [0], [-1.0]
    status_note = ['Starting mission']
    holding_flag = [False]
    q_hold_ref = [None]
    arm_state_cur = [ArmState.STOW]
    base_locked = [True]
    lidar_thr = [None]
    speed_note = ['x5 playback']

    def make_tel(snap, tag_id=None, tag_rack=None, tag_age=0.0):
        thr = lidar_thr[0]
        blocked = thr is not None and min(snap['upper_min'], snap['low_min']) < thr
        # 150 ms contact-solver bounce debounce while keeping jaw_overtravel & lidar_blocked instantaneous
        lp, rp = snap['l_pts'], snap['r_pts']
        if holding_flag[0] and (lp <= 0 or rp <= 0) and (snap['sim_time'] - snap['last_bilateral_t']) < 0.15:
            lp, rp = max(lp, 1), max(rp, 1)
        return Telemetry(
            sim_time_s=snap['sim_time'], base_v_mps=snap['odom']['vx'], base_w_rps=snap['odom']['wz'],
            base_drive_locked=base_locked[0], arm_state=arm_state_cur[0], holding_tube=holding_flag[0],
            left_contact_pts=lp, right_contact_pts=rp,
            q_left_mm=snap['qL_mm'], q_right_mm=snap['qR_mm'], q_hold_ref_mm=q_hold_ref[0],
            lidar_blocked=blocked, tag_id=tag_id, tag_rack=tag_rack, tag_age_s=tag_age,
        )

    def tick_hud(snap):
        if video_out is not None and snap['sim_time'] - last_hud_t[0] >= 0.5:
            last_hud_t[0] = snap['sim_time']
            img = compose_lab_hud(snap, sup.state.value, holding_flag[0], status_note[0], speed_note[0])
            cv2.imwrite(str(hud_dir / f'frame_{hud_idx[0]:05d}.png'), img)
            hud_idx[0] += 1

    def wait_sim(dur_s, *, monitor_carry=False):
        t0 = rig.snapshot()['sim_time']
        while True:
            snap = rig.snapshot()
            tick_hud(snap)
            if base_locked[0]:
                rig.send_drive(0.0, 0.0)
            if monitor_carry and holding_flag[0]:
                dec = sup.check_carry_step(make_tel(snap))
                if dec.state == MissionState.FAULT_HOLD:
                    rig.send_drive(0.0, 0.0)
                    return False
            if snap['sim_time'] - t0 >= dur_s:
                return True
            time.sleep(0.02)

    def save_keyframe(label):
        snap = rig.snapshot()
        saved = {}
        for view, key in (('rgb', 'rgb'), ('iso', 'side'), ('top', 'overview')):
            if snap[key] is not None:
                fname = f'{label}.{view}.png'
                cv2.imwrite(str(out_dir / fname), snap[key])
                saved[view] = dict(file=fname, sim_time_s=round(snap['sim_time'], 3))
        return saved

    events = {}

    def drive_to(gx, gy, *, reverse=False, hard_stop=None, stop_on_low=None,
                 tol_m=0.008, max_sim_s=45.0, mid_cb=None):
        """Closed-loop straight segment on onboard fused odom+IMU pose ONLY.
        Returns True (arrived), False (supervisor refused/fault) or 'LOW_OBSTACLE'."""
        s0 = rig.snapshot()
        ox0, oy0 = s0['fused']['x'], s0['fused']['y']
        total = math.hypot(gx - ox0, gy - oy0)
        if total < tol_m:
            return True
        heading = math.atan2(gy - oy0, gx - ox0)
        robot_yaw_ref = wrap_angle(heading + math.pi) if reverse else heading
        sign = -1.0 if reverse else 1.0
        lidar_thr[0] = None if reverse else hard_stop
        t_start = s0['sim_time']
        mid_fired = False
        result = True
        while True:
            snap = rig.snapshot()
            tick_hud(snap)
            dec = sup.check_base_drive(make_tel(snap))
            if not dec.base_drive_permitted:
                rig.send_drive(0.0, 0.0)
                result = False
                break
            if stop_on_low is not None and not reverse and snap['low_min'] < stop_on_low:
                rig.send_drive(0.0, 0.0)
                events['low_obstacle'] = dict(
                    sim_time_s=round(snap['sim_time'], 3),
                    low_min_m=round(snap['low_min'], 3), upper_min_m=round(snap['upper_min'], 3),
                    fused_xy=[round(snap['fused']['x'], 3), round(snap['fused']['y'], 3)],
                    truth_xy=[round(snap['truth']['x'], 3), round(snap['truth']['y'], 3)],
                )
                result = 'LOW_OBSTACLE'
                break
            f = snap['fused']
            dist = (gx - f['x']) * math.cos(heading) + (gy - f['y']) * math.sin(heading)
            if mid_cb is not None and not mid_fired and dist <= 0.5 * total:
                mid_fired = True
                mid_cb()
            if abs(dist) <= tol_m or (snap['sim_time'] - t_start) > max_sim_s:
                rig.send_drive(0.0, 0.0)
                break
            v_mag = max(0.025, min(0.11, abs(dist) * 0.8))
            v_cmd = sign * v_mag if dist > 0 else -sign * 0.025
            yaw_err = wrap_angle(robot_yaw_ref - f['yaw'])
            w_cmd = max(-0.18, min(0.18, 1.5 * yaw_err))
            rig.send_drive(v_cmd, w_cmd)
            time.sleep(0.015)
        lidar_thr[0] = None
        s1 = rig.snapshot()
        print(f'  [drive] t={s1["sim_time"]:6.1f}s -> {result} fused=({s1["fused"]["x"]:+.3f},{s1["fused"]["y"]:+.3f},'
              f'{math.degrees(s1["fused"]["yaw"]):+.1f}d) truth=({s1["truth"]["x"]:+.3f},{s1["truth"]["y"]:+.3f},'
              f'{math.degrees(s1["truth"]["yaw"]):+.1f}d) low={s1["low_min"]:.2f} up={s1["upper_min"]:.2f}', flush=True)
        settled = wait_sim(0.6, monitor_carry=holding_flag[0])
        if result is True:
            return settled
        return result

    def turn_to(target_yaw, tol_rad=0.010, max_sim_s=20.0):
        t_start = rig.snapshot()['sim_time']
        while True:
            snap = rig.snapshot()
            tick_hud(snap)
            dec = sup.check_base_drive(make_tel(snap))
            if not dec.base_drive_permitted:
                rig.send_drive(0.0, 0.0)
                return False
            err = wrap_angle(target_yaw - snap['fused']['yaw'])
            if abs(err) <= tol_rad or (snap['sim_time'] - t_start) > max_sim_s:
                rig.send_drive(0.0, 0.0)
                break
            w = math.copysign(max(0.04, min(0.32, abs(err) * 1.0)), err)
            rig.send_drive(0.0, w)
            time.sleep(0.015)
        s1 = rig.snapshot()
        print(f'  [turn ] t={s1["sim_time"]:6.1f}s fused_yaw={math.degrees(s1["fused"]["yaw"]):+.1f}d '
              f'truth_yaw={math.degrees(s1["truth"]["yaw"]):+.1f}d', flush=True)
        return wait_sim(0.5, monitor_carry=holding_flag[0])

    def observe_wrist_tag(expected_id, wait_s=1.2):
        t_req = rig.snapshot()['sim_time']
        deadline = t_req + wait_s + 2.5
        while True:
            snap = rig.snapshot()
            tick_hud(snap)
            if snap['rgb'] is not None and snap['rgb_t'] >= t_req + 0.35:
                gray = cv2.cvtColor(snap['rgb'], cv2.COLOR_BGR2GRAY)
                obs = detections(gray, K, [0, 1, 2, 3, 4])
                hit = next((o for o in obs if o['id'] == expected_id), None)
                age = max(0.0, snap['sim_time'] - snap['rgb_t'])
                if hit is not None:
                    return hit, obs, age
            if snap['sim_time'] > deadline:
                return None, [], 9.9
            time.sleep(0.03)

    def truth_local_err(station):
        tr = rig.snapshot()['truth']
        d = (tr['x'] - station[0], tr['y'] - station[1])
        c, s = math.cos(station[2]), math.sin(station[2])
        along = d[0] * c + d[1] * s
        lateral = -d[0] * s + d[1] * c
        return [round(along * 1000.0, 2), round(lateral * 1000.0, 2)]

    env = {**os.environ, 'GZ_PARTITION': part, 'GZ_IP': '127.0.0.1', 'LIBGL_ALWAYS_SOFTWARE': '1'}
    keyframes, tag_log, parking_comp = {}, {}, {}
    fault_caught = False
    fault_info = {}
    detour_done = False

    with log_path.open('w') as log:
        proc = subprocess.Popen(
            ['gz', 'sim', '-r', '-s', '--headless-rendering',
             '--physics-engine', 'gz-physics-dartsim-plugin', str(sdf_path)],
            env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            wall_t0 = time.monotonic()
            while time.monotonic() - wall_t0 < 90.0:
                s = rig.snapshot()
                if s['sim_time'] > 0.1 and s['odom']['seen']:
                    break
                time.sleep(0.05)
            assert rig.snapshot()['odom']['seen'], 'Gazebo odom did not start'
            # wait for both Livox layers to be live
            wall_t0 = time.monotonic()
            while time.monotonic() - wall_t0 < 60.0:
                s = rig.snapshot()
                if len(s['upper_pts']) > 0 and len(s['low_pts']) > 0:
                    break
                time.sleep(0.05)
            snap0 = rig.snapshot()
            assert len(snap0['upper_pts']) > 0 and len(snap0['low_pts']) > 0, \
                'forward Livox /sim/scan or /sim/scan_low produced no rays'

            status_note[0] = 'Init arm -> stow'
            rig.send_arm([0.0] * 6, poses['stow']['q'], 1.4)
            rig.send_jaw(0.0, Q_OPEN, 0.8)
            wait_sim(1.6)
            arm_state_cur[0] = ArmState.STOW
            keyframes['01_lab_start'] = save_keyframe('01_lab_start')

            # 1. Spawn -> Station A (East bench)
            status_note[0] = 'Driving to Station A (Opentrons)'
            base_locked[0] = False
            rig.set_brake(False)
            dec = sup.transition(MissionState.DRIVE_TO_A, make_tel(rig.snapshot()))
            assert dec.base_drive_permitted, f'DRIVE_TO_A rejected: {dec}'
            assert drive_to(STATION_A_POSE[0], STATION_A_POSE[1], hard_stop=0.42) is True
            base_locked[0] = True
            rig.send_drive(0.0, 0.0)
            rig.set_brake(True)
            wait_sim(0.5)
            sup.transition(MissionState.PARKED_AT_A, make_tel(rig.snapshot()))

            # 2. Observe Tag 2
            status_note[0] = 'Observing Station A Tag 2'
            assert sup.transition(MissionState.OBSERVE_A, make_tel(rig.snapshot())).arm_deploy_permitted
            arm_state_cur[0] = ArmState.DEPLOYED
            rig.send_arm(poses['stow']['q'], poses['pre_obs_src']['q'], 2.2)
            wait_sim(2.5)
            hit_a, obs_a, age_a = observe_wrist_tag(2)
            assert hit_a is not None, f'Station A Tag 2 not detected: {obs_a}'
            dx_a = hit_a['optical_mm'][2] - 243.0
            dy_a = -hit_a['optical_mm'][0]
            parking_comp['station_a'] = dict(
                dx_vis_mm=round(dx_a, 2), dy_vis_mm=round(dy_a, 2),
                optical_mm=[round(v, 2) for v in hit_a['optical_mm']],
                truth_local_err_mm=truth_local_err(STATION_A_POSE),
            )
            tag_log['station_a_obs'] = dict(visible_ids=[o['id'] for o in obs_a], tag2=hit_a)
            keyframes['02_observe_a'] = save_keyframe('02_observe_a')

            # 3. Pick
            status_note[0] = f'Pick A (comp dx={dx_a:+.1f} dy={dy_a:+.1f}mm)'
            dec = sup.transition(MissionState.PICK_A,
                                 make_tel(rig.snapshot(), tag_id=2, tag_rack='small', tag_age=age_a))
            assert dec.arm_deploy_permitted, f'PICK_A rejected: {dec}'
            q_align_a = interp_grid_q(grids['align_src'], dx_a, dy_a)
            q_grasp_a = interp_grid_q(grids['grasp_src'], dx_a, dy_a)
            q_lift_a = interp_grid_q(grids['lift_src'], dx_a, dy_a)
            q_retreat_a = interp_grid_q(grids['retreat_src'], dx_a, dy_a)
            rig.send_arm(poses['pre_obs_src']['q'], q_align_a, 1.0)
            wait_sim(1.2)
            rig.send_shifted_segment(segs['align_to_grasp_src']['points'], q_align_a, q_grasp_a, 2.8)
            wait_sim(3.1)
            rig.send_jaw(Q_OPEN, Q_GRASP, 1.0)
            wait_sim(1.6)
            snap_g = rig.snapshot()
            print(f'  [grasp] t={snap_g["sim_time"]:6.1f}s qL={snap_g["qL_mm"]:+.2f}mm '
                  f'C={snap_g["l_pts"]}/{snap_g["r_pts"]} compA=({dx_a:+.1f},{dy_a:+.1f})mm', flush=True)
            holding_flag[0] = True
            q_hold_ref[0] = snap_g['qL_mm']
            keyframes['03_grasp_a'] = save_keyframe('03_grasp_a')

            status_note[0] = 'Lift +38mm & retract -> carry_stow'
            assert sup.transition(MissionState.LIFT_RETREAT_A, make_tel(rig.snapshot())).arm_deploy_permitted
            rig.send_shifted_segment(segs['grasp_to_lift_src']['points'], q_grasp_a, q_lift_a, 2.0)
            assert wait_sim(2.2, monitor_carry=True)
            rig.send_shifted_segment(segs['lift_to_retreat_src']['points'], q_lift_a, q_retreat_a, 2.6)
            assert wait_sim(2.8, monitor_carry=True)
            rig.send_shifted_segment(segs['retreat_to_carry_stow']['points'], q_retreat_a,
                                     poses['carry_stow']['q'], 2.6)
            assert wait_sim(2.9, monitor_carry=True)
            arm_state_cur[0] = ArmState.CARRY_STOW
            sup.transition(MissionState.CARRY_STOW, make_tel(rig.snapshot()))
            keyframes['04_carry_stow'] = save_keyframe('04_carry_stow')

            # 4. Transit A -> B through the lab
            status_note[0] = 'Reverse out of Station A'
            base_locked[0] = False
            rig.set_brake(False)
            dec = sup.transition(MissionState.DRIVE_TO_B, make_tel(rig.snapshot()))
            assert dec.base_drive_permitted, f'DRIVE_TO_B rejected: {dec}'

            def ok_of(res):
                return res is True

            ok = ok_of(drive_to(STATION_A_POSE[0] - 0.40, STATION_A_POSE[1], reverse=True))
            if ok:
                status_note[0] = 'Spin to face West (clockwise)'
                ok = turn_to(-math.pi / 2.0) and turn_to(math.pi)
            res = None
            if ok and fault_low:
                status_note[0] = 'Driving West along South aisle (wide low barrier ahead)'
                res = drive_to(-1.15, STATION_A_POSE[1], hard_stop=0.68)
                ok = ok_of(res)
            elif ok:
                status_note[0] = 'Driving West along South aisle (scan_low watch)'
                res = drive_to(-1.15, STATION_A_POSE[1], hard_stop=0.42, stop_on_low=LOW_TRIGGER_M)
                if res == 'LOW_OBSTACLE':
                    status_note[0] = 'scan_low detected low spill tray -> detour'
                    keyframes['05_low_obs_detected'] = save_keyframe('05_low_obs_detected')
                    f = rig.snapshot()['fused']
                    xs = f['x']
                    ok = turn_to(-math.pi / 2.0)
                    if ok:
                        ok = ok_of(drive_to(xs, DETOUR_Y, hard_stop=0.36))
                    if ok:
                        status_note[0] = 'Detour West below the spill tray'
                        ok = turn_to(math.pi)
                    if ok:
                        ok = ok_of(drive_to(
                            -1.15, DETOUR_Y, hard_stop=0.42,
                            mid_cb=lambda: keyframes.__setitem__('06_detour_west', save_keyframe('06_detour_west'))))
                    if ok:
                        status_note[0] = 'North along West aisle (cabinets / island)'
                        ok = turn_to(math.pi / 2.0)
                    if ok:
                        ok = ok_of(drive_to(
                            -1.15, 0.95, hard_stop=0.42,
                            mid_cb=lambda: keyframes.__setitem__('07_west_aisle', save_keyframe('07_west_aisle'))))
                    if ok:
                        status_note[0] = 'East toward Station B lane'
                        ok = turn_to(0.0)
                    if ok:
                        ok = ok_of(drive_to(STATION_B_POSE[0], 0.95, hard_stop=0.42))
                    if ok:
                        status_note[0] = 'Docking to Station B (DynaPro)'
                        ok = turn_to(math.pi / 2.0)
                    if ok:
                        ok = ok_of(drive_to(STATION_B_POSE[0], STATION_B_POSE[1], hard_stop=0.42))
                    if ok:
                        ok = turn_to(STATION_B_POSE[2])
                    detour_done = ok
                else:
                    ok = False  # tray not detected -> mission invalid (checked in metrics)

            if not ok:
                fault_caught = (sup.state == MissionState.FAULT_HOLD)
                s_stop = rig.snapshot()
                fault_info = dict(
                    reason=sup.fault_reason,
                    upper_min_at_stop_m=round(s_stop['upper_min'], 3),
                    low_min_at_stop_m=round(s_stop['low_min'], 3),
                    truth_xy=[round(s_stop['truth']['x'], 3), round(s_stop['truth']['y'], 3)],
                )
                status_note[0] = f'FAULT_HOLD: {sup.fault_reason}'
                base_locked[0] = True
                rig.send_drive(0.0, 0.0)
                rig.set_brake(True)
                wait_sim(1.2)
                keyframes['05_fault_low_obs'] = save_keyframe('05_fault_low_obs')
            else:
                # 5. Park & lock at Station B
                base_locked[0] = True
                rig.send_drive(0.0, 0.0)
                rig.set_brake(True)
                wait_sim(0.6, monitor_carry=True)
                sup.transition(MissionState.PARKED_AT_B, make_tel(rig.snapshot()))

                status_note[0] = 'Re-observing Station B Tag 1 (holding tube)'
                assert sup.transition(MissionState.REOBSERVE_B, make_tel(rig.snapshot())).arm_deploy_permitted
                arm_state_cur[0] = ArmState.DEPLOYED
                rig.send_shifted_segment(segs['carry_stow_to_reobs_dst']['points'],
                                         poses['carry_stow']['q'], poses['reobs_dst']['q'], 2.6)
                assert wait_sim(2.9, monitor_carry=True)
                hit_b, obs_b, age_b = observe_wrist_tag(1)
                assert hit_b is not None, f'Station B Tag 1 not detected while holding tube: {obs_b}'
                dx_b = hit_b['optical_mm'][2] - 243.0
                dy_b = -hit_b['optical_mm'][0]
                fine_adjust = None
                if 22.0 < abs(dx_b) <= 120.0:
                    status_note[0] = f'Visual fine-adjust along dock axis ({dx_b:+.1f}mm)'
                    fine_adjust = dict(initial_dx_mm=round(dx_b, 2), initial_dy_mm=round(dy_b, 2))
                    rig.send_shifted_segment(segs['carry_stow_to_reobs_dst']['points'][::-1],
                                             poses['reobs_dst']['q'], poses['carry_stow']['q'], 2.6)
                    assert wait_sim(2.9, monitor_carry=True)
                    arm_state_cur[0] = ArmState.CARRY_STOW
                    base_locked[0] = False
                    rig.set_brake(False)
                    f = rig.snapshot()['fused']
                    nx = f['x'] + math.cos(STATION_B_POSE[2]) * dx_b / 1000.0
                    ny = f['y'] + math.sin(STATION_B_POSE[2]) * dx_b / 1000.0
                    assert ok_of(drive_to(nx, ny, reverse=(dx_b < 0.0), tol_m=0.004, hard_stop=0.42))
                    base_locked[0] = True
                    rig.send_drive(0.0, 0.0)
                    rig.set_brake(True)
                    wait_sim(0.8, monitor_carry=True)
                    assert sup.transition(MissionState.REOBSERVE_B, make_tel(rig.snapshot())).arm_deploy_permitted
                    arm_state_cur[0] = ArmState.DEPLOYED
                    rig.send_shifted_segment(segs['carry_stow_to_reobs_dst']['points'],
                                             poses['carry_stow']['q'], poses['reobs_dst']['q'], 2.6)
                    assert wait_sim(2.9, monitor_carry=True)
                    hit_b, obs_b, age_b = observe_wrist_tag(1)
                    assert hit_b is not None, f'Tag 1 lost after fine-adjust: {obs_b}'
                    dx_b = hit_b['optical_mm'][2] - 243.0
                    dy_b = -hit_b['optical_mm'][0]
                    fine_adjust.update(final_dx_mm=round(dx_b, 2), final_dy_mm=round(dy_b, 2))
                parking_comp['station_b'] = dict(
                    dx_vis_mm=round(dx_b, 2), dy_vis_mm=round(dy_b, 2),
                    optical_mm=[round(v, 2) for v in hit_b['optical_mm']],
                    truth_local_err_mm=truth_local_err(STATION_B_POSE),
                    fine_adjust=fine_adjust,
                )
                print(f'  [reobsB] t={rig.snapshot()["sim_time"]:6.1f}s compB=({dx_b:+.1f},{dy_b:+.1f})mm '
                      f'truth_local_err={parking_comp["station_b"]["truth_local_err_mm"]}', flush=True)
                tag_log['station_b_reobs_held'] = dict(visible_ids=[o['id'] for o in obs_b], tag1=hit_b)
                keyframes['08_reobs_b_held'] = save_keyframe('08_reobs_b_held')

                status_note[0] = f'Place B slot 1 (comp dx={dx_b:+.1f} dy={dy_b:+.1f}mm)'
                dec = sup.transition(MissionState.PLACE_B,
                                     make_tel(rig.snapshot(), tag_id=1, tag_rack='small', tag_age=age_b))
                assert dec.arm_deploy_permitted, f'PLACE_B rejected: {dec}'
                q_align_b = interp_grid_q(grids['align_dst'], dx_b, dy_b)
                q_over_b = interp_grid_q(grids['over_dst'], dx_b, dy_b)
                q_place_b = interp_grid_q(grids['place_dst'], dx_b, dy_b)
                q_retreat_b = interp_grid_q(grids['retreat_dst'], dx_b, dy_b)
                rig.send_arm(poses['reobs_dst']['q'], q_align_b, 1.0)
                assert wait_sim(1.2, monitor_carry=True)
                rig.send_shifted_segment(segs['align_to_over_dst']['points'], q_align_b, q_over_b, 2.6)
                assert wait_sim(2.9, monitor_carry=True)
                rig.send_shifted_segment(segs['over_to_place_dst']['points'], q_over_b, q_place_b, 2.0)
                assert wait_sim(2.2, monitor_carry=True)
                holding_flag[0] = False
                q_hold_ref[0] = None
                rig.send_jaw(Q_GRASP, Q_OPEN, 0.9)
                wait_sim(1.2)
                keyframes['09_release_b'] = save_keyframe('09_release_b')

                status_note[0] = 'Retreat & stow at Station B'
                assert sup.transition(MissionState.RETREAT_STOW_B, make_tel(rig.snapshot())).arm_deploy_permitted
                rig.send_shifted_segment(segs['place_to_retreat_dst']['points'], q_place_b, q_retreat_b, 2.4)
                wait_sim(2.6)
                rig.send_arm(q_retreat_b, poses['stow']['q'], 2.4)
                wait_sim(2.6)
                arm_state_cur[0] = ArmState.STOW
                sup.transition(MissionState.COMPLETE, make_tel(rig.snapshot()))
                status_note[0] = 'COMPLETE: Tube placed in Station B ID 1'
                wait_sim(0.8)
                keyframes['10_complete_b'] = save_keyframe('10_complete_b')
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()

    video_info = None
    if video_out is not None and hud_idx[0] > 5:
        video_out.parent.mkdir(parents=True, exist_ok=True)
        fps = 10.0
        writer = cv2.VideoWriter(str(video_out), cv2.VideoWriter_fourcc(*'avc1'), fps, (1280, 720))
        assert writer.isOpened(), f'Failed to open avc1 VideoWriter for {video_out}'
        for idx in range(hud_idx[0]):
            frame = cv2.imread(str(hud_dir / f'frame_{idx:05d}.png'))
            assert frame is not None and frame.shape[:2] == (720, 1280)
            writer.write(frame)
        writer.release()
        cap = cv2.VideoCapture(str(video_out))
        fourcc_int = int(cap.get(cv2.CAP_PROP_FOURCC))
        codec = ''.join(chr((fourcc_int >> (8 * i)) & 0xFF) for i in range(4))
        w_out, h_out = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        decoded = 0
        while True:
            ok_f, _ = cap.read()
            if not ok_f:
                break
            decoded += 1
        cap.release()
        assert decoded == hud_idx[0] and codec in ('avc1', 'h264', 'H264'), \
            f'Video verification failed: decoded={decoded}/{hud_idx[0]}, codec={codec}'
        video_info = dict(file=str(video_out), codec=codec, width=w_out, height=h_out, fps=fps,
                          decoded_frames=decoded, bytes=video_out.stat().st_size,
                          playback='sim time x5 (HUD sampled every 0.5 s sim)')

    arr = np.loadtxt(trace_path)
    bx, by = arr[:, 2], arr[:, 3]
    ql_mm, qr_mm = arr[:, 6] * 1000.0, arr[:, 7] * 1000.0
    tx_mm, ty_mm, tz_mm = arr[:, 8] * 1000.0, arr[:, 9] * 1000.0, arr[:, 10] * 1000.0
    lpts, rpts = arr[:, 11], arr[:, 12]
    sim_s = arr[:, 1] * 1e-9
    log_txt = log_path.read_text()
    engine_warn = ('does not support' in log_txt or 'Failed to load' in log_txt)

    if fault_low:
        lo = events.get('low_obstacle')
        all_passed = bool(
            fault_caught
            and sup.state == MissionState.FAULT_HOLD
            and sup.fault_reason == 'lidar_obstacle_or_timeout'
            and fault_info.get('upper_min_at_stop_m', 0.0) > 1.30
            and fault_info.get('low_min_at_stop_m', 9.0) < LOW_TRIGGER_M
            and fault_info.get('truth_xy', [0, 0])[0] > 0.45
            and not engine_warn
        )
        report = dict(
            mode='fault_low_obstacle_scan_low_hold', steps=int(len(arr)),
            final_state=sup.state.value, fault_reason=sup.fault_reason,
            fault_caught=fault_caught, fault_info=fault_info,
            history=sup.history, keyframes=keyframes, engine_warn=engine_warn, all_passed=all_passed,
        )
    else:
        sy = STATION_B_POSE[2]
        c, s = math.cos(sy), math.sin(sy)
        dst_x_mm = (STATION_B_POSE[0] + TUBE_X_REL * c - SLOT1_Y_REL * s) * 1000.0
        dst_y_mm = (STATION_B_POSE[1] + TUBE_X_REL * s + SLOT1_Y_REL * c) * 1000.0
        dst_z_mm = TUBE_INIT_Z * 1000.0
        final_tube = [round(float(tx_mm[-1]), 2), round(float(ty_mm[-1]), 2), round(float(tz_mm[-1]), 2)]
        dst_err = [round(abs(final_tube[0] - dst_x_mm), 2), round(abs(final_tube[1] - dst_y_mm), 2),
                   round(abs(final_tube[2] - dst_z_mm), 2)]
        t_lift = next((h['t_s'] for h in sup.history if h['detail'] == 'LIFT_RETREAT_A'), None)
        t_rel_raw = next((h['t_s'] for h in sup.history if h['detail'] == 'RETREAT_STOW_B'), None)
        if t_lift is None or t_rel_raw is None:
            report = dict(mode='nominal_chem_lab_transfer', steps=int(len(arr)),
                          incomplete=True, final_state=sup.state.value, fault_reason=sup.fault_reason,
                          events=events, supervisor_history=sup.history, keyframes=keyframes,
                          all_passed=False)
            (out_dir / 'report.json').write_text(json.dumps(report, indent=2, default=float) + '\n')
            print('M3_INCOMPLETE final_state=', sup.state.value, sup.fault_reason, events, flush=True)
            raise SystemExit(2)
        t_rel = t_rel_raw - 1.3
        carry_mask = (sim_s >= t_lift) & (sim_s <= t_rel)
        carry_bilateral_pct = 100.0 * float(np.mean((lpts[carry_mask] > 0) & (rpts[carry_mask] > 0)))
        carry_diffs = np.abs(ql_mm[carry_mask] - qr_mm[carry_mask])
        final_mask = sim_s >= (sim_s[-1] - 1.0)
        final_contact = int(np.sum((lpts[final_mask] > 0) | (rpts[final_mask] > 0)))
        lo = events.get('low_obstacle')
        metrics = dict(
            mission_final_state=sup.state.value,
            total_sim_time_s=round(float(sim_s[-1]), 2),
            station_a_tag2_detected=('station_a_obs' in tag_log),
            station_b_tag1_detected_while_holding=('station_b_reobs_held' in tag_log),
            low_obstacle_event=lo,
            low_obstacle_detected_by_scan_low_only=bool(
                lo is not None and lo['low_min_m'] < 0.75 and lo['upper_min_m'] > 1.30),
            detour_completed=detour_done,
            parking_compensation=parking_comp,
            carry_window_s=[round(t_lift, 2), round(t_rel, 2)],
            carry_bilateral_contact_pct=round(carry_bilateral_pct, 3),
            carry_median_pair_diff_mm=round(float(np.median(carry_diffs)), 5),
            carry_p99_pair_diff_mm=round(float(np.percentile(carry_diffs, 99)), 5),
            tube_final_xyz_mm=final_tube,
            dst_slot1_nominal_xyz_mm=[round(dst_x_mm, 2), round(dst_y_mm, 2), round(dst_z_mm, 2)],
            dst_slot1_err_xyz_mm=dst_err,
            final_released_contact_steps=final_contact,
            engine_warn=engine_warn,
        )
        all_passed = bool(
            sup.state == MissionState.COMPLETE
            and metrics['station_a_tag2_detected']
            and metrics['station_b_tag1_detected_while_holding']
            and metrics['low_obstacle_detected_by_scan_low_only']
            and detour_done
            and metrics['carry_bilateral_contact_pct'] >= 99.0
            and metrics['carry_p99_pair_diff_mm'] < 0.10
            and dst_err[0] < 3.5 and dst_err[1] < 3.5 and dst_err[2] < 1.5
            and final_contact == 0
            and not engine_warn
        )
        report = dict(
            mode='nominal_chem_lab_transfer', steps=int(len(arr)), metrics=metrics, tag_log=tag_log,
            supervisor_history=sup.history, keyframes=keyframes, video=video_info, all_passed=all_passed,
        )

    (out_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False, default=float) + '\n')
    print(f'M3_{world_name.upper()}_ALL_PASSED:', report['all_passed'], flush=True)
    summary = report['metrics'] if not fault_low else {
        k: report[k] for k in ('final_state', 'fault_reason', 'fault_info', 'all_passed')}
    print(json.dumps(summary, indent=2, default=float), flush=True)
    if not report['all_passed']:
        raise SystemExit(1)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ik-plan', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--fault-low-obstacle', action='store_true')
    p.add_argument('--video', type=Path, default=None)
    args = p.parse_args()
    run_mission(args.out, args.ik_plan, fault_low=args.fault_low_obstacle, video_out=args.video)


if __name__ == '__main__':
    main()

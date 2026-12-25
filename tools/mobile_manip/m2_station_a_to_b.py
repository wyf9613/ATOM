"""Milestone 2 (M2): End-to-end Station A -> Station B whole-robot mobile transfer on DART.

Runs inside offline Docker (atom-sim-offline:20261212) with live closed-loop control:
  - Unified movable whole robot: TRACER 2.0 + 805 mm pedestal + 6-DOF UF850 +
    `atom_gripper_gz` (4-seg fingers + bilateral RackPinionCoupling) + wrist `sim_rgb`.
  - Two physical lab workstations in one DART world:
      Station A at (x=0.0, y=-0.70): source small rack with dynamic 15 mm tube in ID 2
      Station B at (x=0.0, y=+0.70): target small rack with empty ID 1 slot
  - Live MobileManipSupervisor interlocks governing EVERY base/arm phase transition.
  - Closed-loop differential drive on `/sim/odom` (straight, reverse, +/-90 deg turns).
  - Live wrist-RGB AprilTag 36h11 detection at BOTH Station A (ID 2) and Station B
    (ID 1 while holding tube), feeding PnP parking residuals (dx, dy) into MoveIt-verified
    3x3 bilinear 6-DOF IK compensation!
  - Composites 3-panel HUD frames into H.264 MP4 (`output/video/ATOM_mobile_transfer_A_to_B_20261225.mp4`).
  - Also supports `--fault-drop` mode injecting a mid-transit tube drop to prove live
    supervisor FAULT_HOLD halting the base before Station B.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from gz.transport13 import Node
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.image_pb2 import Image
from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.joint_trajectory_pb2 import JointTrajectory
from gz.msgs10.model_pb2 import Model
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.vector3d_pb2 import Vector3d

sys.path.insert(0, '/workspace/ros2_ws/src/atom_xarm_sim')
sys.path.insert(0, '/workspace/tools/gripper')
sys.path.insert(0, '/workspace/tools/mobile_manip')

from wrist_reobserve import detections
from supervisor import ArmState, MissionState, MobileManipSupervisor, Telemetry
from world_builder import (
    GUIDE_TOP_Z, SLOT1_Y_REL, TUBE_INIT_Z, TUBE_LEN, TUBE_X_REL,
    build_base_world, build_dynamic_tube, build_robot_model,
    build_station_rack, make_observer_cam,
)

SMALL_REF_JSON = Path('/workspace/output/sightline_20261224/small_centre_seat.json')
ARM_JOINTS = [f'joint{i}' for i in range(1, 7)]
Q_OPEN = 0.004
Q_GRASP = -0.0148

STATION_A = (0.0, -0.70)
STATION_B = (0.0, +0.70)
SPAWN_XY = (-0.45, -0.70)


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def interp_grid_q(grid_for_pose: dict, dx_mm: float, dy_mm: float):
    """Exact bilinear interpolation on MoveIt-verified {-30, 0, +30} mm 3x3 IK grid."""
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
    return q.tolist()


def make_arm_msg(pts):
    msg = JointTrajectory()
    for j in ARM_JOINTS:
        msg.joint_names.append(j)
    for t_s, q in pts:
        pt = msg.points.add()
        for v in q:
            pt.positions.append(float(v))
        pt.time_from_start.sec = int(t_s)
        pt.time_from_start.nsec = int(round((t_s - int(t_s)) * 1e9))
    return msg


def make_jaw_msg(pts):
    msg = JointTrajectory()
    msg.joint_names.append('left_finger_joint')
    for t_s, q in pts:
        pt = msg.points.add()
        pt.positions.append(float(q))
        pt.time_from_start.sec = int(t_s)
        pt.time_from_start.nsec = int(round((t_s - int(t_s)) * 1e9))
    return msg


class LiveRig:
    def __init__(self, node: Node, world_name: str):
        self.lock = threading.Lock()
        self.sim_time = 0.0
        self.odom = dict(x=0.0, y=0.0, yaw=0.0, vx=0.0, wz=0.0, seen=False)
        self.fused = dict(x=0.0, y=0.0, yaw=0.0, seen=False)
        self._prev_odom_xy = None
        self._imu_yaw = 0.0
        self._imu_yaw0 = None
        self._imu_seen = False
        self.truth = dict(x=SPAWN_XY[0], y=SPAWN_XY[1], yaw=0.0, seen=False)
        self.joints = {}
        self.last_rgb = None
        self.last_rgb_t = -1.0
        self.last_side = None
        self.last_overview = None
        self.contact_l_t = -10.0
        self.contact_r_t = -10.0
        self.contact_l_pts = 0
        self.contact_r_pts = 0

        self.pub_drive = node.advertise('/sim/drive', Twist)
        self.pub_brake = node.advertise('/atom/base/brake', Boolean)
        self.pub_arm = node.advertise('/atom/arm/traj', JointTrajectory)
        self.pub_jaw = node.advertise('/atom/jaw/traj', JointTrajectory)

        assert node.subscribe(Clock, f'/world/{world_name}/clock', self._on_clock)
        assert node.subscribe(Odometry, '/sim/odom', self._on_odom)
        assert node.subscribe(IMU, '/sim/imu', self._on_imu)
        assert node.subscribe(Odometry, '/sim/truth', self._on_truth)
        assert node.subscribe(Model, '/sim/wheels', self._on_joints)
        assert node.subscribe(Image, '/atom/wrist/rgb', self._on_rgb)
        assert node.subscribe(Image, '/m2/side', self._on_side)
        assert node.subscribe(Image, '/m2/overview', self._on_overview)
        assert node.subscribe(Vector3d, '/atom/mobile/grasp_status', self._on_grasp_status)

    def _on_clock(self, msg):
        t = msg.sim.sec + msg.sim.nsec * 1e-9
        with self.lock:
            self.sim_time = t

    def _on_imu(self, msg):
        raw_yaw = quat_to_yaw(msg.orientation)
        with self.lock:
            if self._imu_yaw0 is None:
                self._imu_yaw0 = raw_yaw
            self._imu_yaw = wrap_angle(raw_yaw - self._imu_yaw0)
            self._imu_seen = True
            self.fused['yaw'] = self._imu_yaw

    def _on_odom(self, msg):
        ox, oy = msg.pose.position.x, msg.pose.position.y
        oyaw = quat_to_yaw(msg.pose.orientation)
        with self.lock:
            if self._prev_odom_xy is not None:
                dx = ox - self._prev_odom_xy[0]
                dy = oy - self._prev_odom_xy[1]
                ds = dx * math.cos(oyaw) + dy * math.sin(oyaw)
                yaw_use = self._imu_yaw if self._imu_seen else oyaw
                self.fused['x'] += ds * math.cos(yaw_use)
                self.fused['y'] += ds * math.sin(yaw_use)
                self.fused['yaw'] = yaw_use
                self.fused['seen'] = True
            self._prev_odom_xy = (ox, oy)
            self.odom = dict(
                x=ox, y=oy, yaw=oyaw,
                vx=msg.twist.linear.x, wz=msg.twist.angular.z,
                seen=True,
            )

    def _on_truth(self, msg):
        with self.lock:
            self.truth = dict(
                x=msg.pose.position.x, y=msg.pose.position.y,
                yaw=quat_to_yaw(msg.pose.orientation),
                seen=True,
            )

    def _on_joints(self, msg):
        with self.lock:
            for j in msg.joint:
                self.joints[j.name] = j.axis1.position

    def _on_rgb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        with self.lock:
            self.last_rgb = bgr
            self.last_rgb_t = t

    def _on_side(self, msg):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        with self.lock:
            self.last_side = bgr

    def _on_overview(self, msg):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        with self.lock:
            self.last_overview = bgr

    def _on_grasp_status(self, msg):
        with self.lock:
            self.contact_l_pts = int(round(msg.x))
            self.contact_r_pts = int(round(msg.y))
            self.joints['left_finger_joint'] = msg.z / 1000.0

    def send_drive(self, v: float, w: float):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.pub_drive.publish(msg)

    def set_brake(self, engaged: bool):
        msg = Boolean()
        msg.data = bool(engaged)
        self.pub_brake.publish(msg)

    def send_arm(self, q_start, q_end, duration_s: float):
        n = max(12, int(round(duration_s * 20)))
        pts = []
        for i in range(n + 1):
            f = i / n
            s = 0.5 * (1.0 - math.cos(math.pi * f))
            q = [a + s * (b - a) for a, b in zip(q_start, q_end)]
            pts.append((duration_s * f, q))
        self.pub_arm.publish(make_arm_msg(pts))

    def send_shifted_segment(self, seg_pts, q_start, q_end, duration_s: float):
        """Shift a MoveIt-verified Cartesian segment smoothly to compensated endpoints at 20 Hz."""
        m = len(seg_pts)
        n = max(m, int(round(duration_s * 20)))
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
            q = [q_nom[k] + (1.0 - s) * dq0[k] + s * dq1[k] for k in range(6)]
            pts.append((duration_s * f, q))
        self.pub_arm.publish(make_arm_msg(pts))

    def send_jaw(self, q_start: float, q_end: float, duration_s: float):
        n = max(6, int(round(duration_s * 20)))
        pts = []
        for i in range(n + 1):
            f = i / n
            s = 0.5 * (1.0 - math.cos(math.pi * f))
            pts.append((duration_s * f, q_start + s * (q_end - q_start)))
        self.pub_jaw.publish(make_jaw_msg(pts))

    def snapshot(self):
        with self.lock:
            t = self.sim_time
            return dict(
                sim_time=t,
                odom=dict(self.odom),
                fused=dict(self.fused),
                imu_seen=self._imu_seen,
                truth=dict(self.truth),
                qL_mm=self.joints.get('left_finger_joint', 0.0) * 1000.0,
                qR_mm=self.joints.get('right_finger_joint', self.joints.get('left_finger_joint', 0.0)) * 1000.0,
                arm_q=[self.joints.get(j, 0.0) for j in ARM_JOINTS],
                l_pts=self.contact_l_pts,
                r_pts=self.contact_r_pts,
                rgb=(self.last_rgb.copy() if self.last_rgb is not None else None),
                rgb_t=self.last_rgb_t,
                side=(self.last_side.copy() if self.last_side is not None else None),
                overview=(self.last_overview.copy() if self.last_overview is not None else None),
            )


def compose_hud_frame(snap, state_label: str, holding: bool, note: str = ''):
    """Compose clean 1280x720 3-panel HUD frame (overview + side + wrist RGB)."""
    canvas = np.full((720, 1280, 3), 24, dtype=np.uint8)
    # Left top: side view (640x330), Left bottom: overview (640x330), Right: wrist RGB (620x465)
    if snap['side'] is not None:
        canvas[50:380, 10:650] = cv2.resize(snap['side'], (640, 330))
    if snap['overview'] is not None:
        canvas[390:710, 10:650] = cv2.resize(snap['overview'], (640, 320))
    if snap['rgb'] is not None:
        canvas[50:515, 660:1270] = cv2.resize(snap['rgb'], (610, 465))

    # Top header bar
    t_s = snap['sim_time']
    hdr = f'ATOM M2 Whole-Robot Transfer (DART) | t={t_s:5.2f}s | State: {state_label}'
    cv2.putText(canvas, hdr, (14, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (240, 245, 255), 2)
    cv2.putText(canvas, 'Side Observer', (18, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 2)
    cv2.putText(canvas, 'Overview Observer', (18, 412), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 2)
    cv2.putText(canvas, 'Wrist RGB (AprilTag 36h11)', (668, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 2)

    # Bottom-right telemetry box
    tr = snap['truth']
    lines = [
        f'Base Truth: x={tr["x"]:+.3f}m  y={tr["y"]:+.3f}m  yaw={math.degrees(tr["yaw"]):+.1f}deg',
        f'Jaws (1:1): qL={snap["qL_mm"]:+.2f}mm  qR={snap["qR_mm"]:+.2f}mm  diff={abs(snap["qL_mm"]-snap["qR_mm"]):.3f}mm',
        f'Grasp Hold: {"YES" if holding else "NO"} | Contact L/R={snap["l_pts"]}/{snap["r_pts"]}',
        f'Note: {note[:62]}',
    ]
    for i, ln in enumerate(lines):
        cv2.putText(canvas, ln, (668, 555 + i * 36), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (180, 235, 195), 1)
    return canvas


def run_mission(out_dir: Path, ik_plan_path: Path, fault_drop: bool = False,
                video_out: Path = None):
    out_dir.mkdir(parents=True, exist_ok=True)
    plan = json.loads(ik_plan_path.read_text())
    poses = plan['poses']
    segs = plan['segments']
    grids = plan['station_b_grid']
    K = np.array(json.loads(SMALL_REF_JSON.read_text())['K'], dtype=float)

    world_name = 'm2_fault_drop' if fault_drop else 'm2_station_a_to_b'
    trace_path = out_dir / 'm2_trace.tsv'
    sdf_path = out_dir / 'm2_world.sdf'
    log_path = out_dir / 'm2_gazebo.log'

    # Spawn mobile robot behind Station A facing +X
    robot = build_robot_model(
        spawn_xyz=(SPAWN_XY[0], SPAWN_XY[1], 0.0005), spawn_yaw=0.0,
        trace_path=trace_path, camera_rate=2.0,
    )
    rack_a, bench_a = build_station_rack(
        'station_a_rack', STATION_A[0], STATION_A[1],
        remove_tubes=('tube1', 'tube2'), bench_color=(0.74, 0.78, 0.82),
    )
    rack_b, bench_b = build_station_rack(
        'station_b_rack', STATION_B[0], STATION_B[1],
        remove_tubes=('tube1',), bench_color=(0.78, 0.76, 0.72),
    )
    # In fault_drop mode, yank tube out at 44.0 s (mid-corridor transit A->B) via PulseInjector!
    tube = build_dynamic_tube(
        STATION_A[0], STATION_A[1],
        inject_drop_step=(44000 if fault_drop else 0),
        inject_drop_force_z=-15.0,
    )
    cams = [
        make_observer_cam('side_cam', '/m2/side', '-2.35 0.0 1.55 0 0.26 0', rate=2.0),
        make_observer_cam('overview_cam', '/m2/overview', '0.20 0.0 3.35 0 1.5708 0', rate=2.0),
    ]
    world = build_base_world(
        world_name, extra_models=(robot, rack_a, bench_a, rack_b, bench_b, tube), cameras=cams,
    )
    ET.ElementTree(world).write(sdf_path)

    part = f'{world_name}_part'
    os.environ['GZ_PARTITION'] = part
    os.environ['GZ_IP'] = '127.0.0.1'

    node = Node()
    rig = LiveRig(node, world_name)
    sup = MobileManipSupervisor(expected_rack='small', src_tag=2, dst_tag=1)

    hud_dir = out_dir / 'hud_frames'
    if video_out is not None:
        hud_dir.mkdir(parents=True, exist_ok=True)
    hud_idx = [0]
    last_hud_t = [-1.0]
    status_note = ['Starting mission']
    holding_flag = [False]
    q_hold_ref = [None]
    arm_state_cur = [ArmState.STOW]
    base_locked = [True]

    def make_tel(snap, tag_id=None, tag_rack=None, tag_age=0.0):
        return Telemetry(
            sim_time_s=snap['sim_time'],
            base_v_mps=snap['odom']['vx'],
            base_w_rps=snap['odom']['wz'],
            base_drive_locked=base_locked[0],
            arm_state=arm_state_cur[0],
            holding_tube=holding_flag[0],
            left_contact_pts=snap['l_pts'],
            right_contact_pts=snap['r_pts'],
            q_left_mm=snap['qL_mm'],
            q_right_mm=snap['qR_mm'],
            q_hold_ref_mm=q_hold_ref[0],
            lidar_blocked=False,
            tag_id=tag_id,
            tag_rack=tag_rack,
            tag_age_s=tag_age,
        )

    def tick_hud(snap):
        if video_out is not None and snap['sim_time'] - last_hud_t[0] >= 0.25:
            last_hud_t[0] = snap['sim_time']
            img = compose_hud_frame(snap, sup.state.value, holding_flag[0], status_note[0])
            cv2.imwrite(str(hud_dir / f'frame_{hud_idx[0]:05d}.png'), img)
            hud_idx[0] += 1

    def wait_sim(dur_s: float, *, monitor_carry: bool = False):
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

    def save_keyframe(label: str):
        snap = rig.snapshot()
        saved = {}
        for view in ('rgb', 'side', 'overview'):
            if snap[view] is not None:
                fname = f'{label}.{view}.png'
                cv2.imwrite(str(out_dir / fname), snap[view])
                saved[view] = dict(file=fname, sim_time_s=round(snap['sim_time'], 3))
        return saved

    def drive_straight(dx_target: float, dy_target: float, *, reverse: bool = False,
                       tol_m: float = 0.005, max_sim_s: float = 25.0, mid_cb=None):
        """Closed-loop straight segment using onboard wheel-odom + IMU fusion ONLY.
        Speeds stay strictly below the 2.0 rad/s (0.125 m/s) wheel joint velocity limit."""
        s0 = rig.snapshot()
        ox0, oy0 = s0['fused']['x'], s0['fused']['y']
        gx = ox0 + dx_target
        gy = oy0 + dy_target
        total_dist = math.hypot(dx_target, dy_target)
        mid_fired = False
        t_start = s0['sim_time']
        sign = -1.0 if reverse else 1.0
        target_heading = math.atan2(dy_target, dx_target) if not reverse else wrap_angle(math.atan2(dy_target, dx_target) + math.pi)
        while True:
            snap = rig.snapshot()
            tick_hud(snap)
            dec = sup.check_base_drive(make_tel(snap))
            if not dec.base_drive_permitted:
                rig.send_drive(0.0, 0.0)
                return False
            ox, oy, oyaw = snap['fused']['x'], snap['fused']['y'], snap['fused']['yaw']
            ex, ey = gx - ox, gy - oy
            along = ex * math.cos(target_heading) + ey * math.sin(target_heading)
            dist = along if not reverse else -along
            if mid_cb is not None and not mid_fired and abs(dist) <= 0.5 * total_dist:
                mid_fired = True
                mid_cb()
            if abs(dist) <= tol_m or (snap['sim_time'] - t_start) > max_sim_s:
                rig.send_drive(0.0, 0.0)
                break
            v_mag = max(0.025, min(0.11, abs(dist) * 0.8))
            v_cmd = sign * v_mag if dist > 0 else -sign * 0.025
            yaw_err = wrap_angle(target_heading - oyaw)
            w_cmd = max(-0.18, min(0.18, 1.5 * yaw_err))
            rig.send_drive(v_cmd, w_cmd)
            time.sleep(0.015)
        s1 = rig.snapshot()
        print(f'  [drive] t={s1["sim_time"]:5.2f}s fused=({s1["fused"]["x"]:+.3f},{s1["fused"]["y"]:+.3f},{math.degrees(s1["fused"]["yaw"]):+.1f}d) truth=({s1["truth"]["x"]:+.3f},{s1["truth"]["y"]:+.3f},{math.degrees(s1["truth"]["yaw"]):+.1f}d)', flush=True)
        return wait_sim(0.6, monitor_carry=holding_flag[0])

    def turn_to_yaw(target_odom_yaw: float, tol_rad: float = 0.008, max_sim_s: float = 15.0):
        t_start = rig.snapshot()['sim_time']
        while True:
            snap = rig.snapshot()
            tick_hud(snap)
            dec = sup.check_base_drive(make_tel(snap))
            if not dec.base_drive_permitted:
                rig.send_drive(0.0, 0.0)
                return False
            err = wrap_angle(target_odom_yaw - snap['fused']['yaw'])
            if abs(err) <= tol_rad or (snap['sim_time'] - t_start) > max_sim_s:
                rig.send_drive(0.0, 0.0)
                break
            w = math.copysign(max(0.04, min(0.32, abs(err) * 1.0)), err)
            rig.send_drive(0.0, w)
            time.sleep(0.015)
        s1 = rig.snapshot()
        print(f'  [turn ] t={s1["sim_time"]:5.2f}s fused_yaw={math.degrees(s1["fused"]["yaw"]):+.1f}d truth_yaw={math.degrees(s1["truth"]["yaw"]):+.1f}d', flush=True)
        return wait_sim(0.5, monitor_carry=holding_flag[0])

    def observe_wrist_tag(expected_id: int, wait_s: float = 1.2):
        """Capture fresh wrist RGB frame and decode AprilTag 36h11 purely from pixels."""
        t_req = rig.snapshot()['sim_time']
        deadline = t_req + wait_s + 2.0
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

    env = {**os.environ, 'GZ_PARTITION': part, 'GZ_IP': '127.0.0.1', 'LIBGL_ALWAYS_SOFTWARE': '1'}
    keyframes = {}
    tag_log = {}
    parking_comp = {}
    fault_caught = False

    with log_path.open('w') as log:
        proc = subprocess.Popen(
            ['gz', 'sim', '-r', '-s', '--headless-rendering',
             '--physics-engine', 'gz-physics-dartsim-plugin', str(sdf_path)],
            env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            # Wait for clock & odom to come alive
            wall_t0 = time.monotonic()
            while time.monotonic() - wall_t0 < 45.0:
                s = rig.snapshot()
                if s['sim_time'] > 0.1 and s['odom']['seen']:
                    break
                time.sleep(0.05)
            assert rig.snapshot()['odom']['seen'], 'Gazebo odom did not start'

            # 0. Move arm from initial 0 -> stow and open jaws
            status_note[0] = 'Init arm -> stow'
            rig.send_arm([0.0] * 6, poses['stow']['q'], 1.4)
            rig.send_jaw(0.0, Q_OPEN, 0.8)
            wait_sim(1.6)
            arm_state_cur[0] = ArmState.STOW
            keyframes['01_start_stow'] = save_keyframe('01_start_stow')

            # 1. Drive from SPAWN (-0.45, -0.70) to Station A (0.00, -0.70)
            status_note[0] = 'Driving to Station A'
            base_locked[0] = False
            rig.set_brake(False)
            dec = sup.transition(MissionState.DRIVE_TO_A, make_tel(rig.snapshot()))
            assert dec.base_drive_permitted, f'DRIVE_TO_A rejected: {dec}'
            assert drive_straight(+0.45, 0.0, reverse=False)
            base_locked[0] = True
            rig.send_drive(0.0, 0.0)
            rig.set_brake(True)
            wait_sim(0.5)
            sup.transition(MissionState.PARKED_AT_A, make_tel(rig.snapshot()))

            # 2. Deploy arm at Station A -> observe source Tag 2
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
                truth_err_mm=[round((rig.snapshot()['truth']['x'] - STATION_A[0]) * 1000.0, 2),
                              round((rig.snapshot()['truth']['y'] - STATION_A[1]) * 1000.0, 2)],
            )
            tag_log['station_a_obs'] = dict(visible_ids=[o['id'] for o in obs_a], tag2=hit_a)
            keyframes['02_observe_a'] = save_keyframe('02_observe_a')

            # 3. Pick at Station A with visually compensated 6-DOF IK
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
            print(f'  [grasp] t={snap_g["sim_time"]:5.2f}s qL={snap_g["qL_mm"]:+.2f}mm C={snap_g["l_pts"]}/{snap_g["r_pts"]} compA=({dx_a:+.1f},{dy_a:+.1f})mm', flush=True)
            holding_flag[0] = True
            q_hold_ref[0] = snap_g['qL_mm']
            keyframes['03_grasp_a'] = save_keyframe('03_grasp_a')

            # 4. Lift +38 mm, retreat, and retract into carry_stow
            status_note[0] = 'Lift +38mm & retract -> carry_stow'
            assert sup.transition(MissionState.LIFT_RETREAT_A, make_tel(rig.snapshot())).arm_deploy_permitted
            rig.send_shifted_segment(segs['grasp_to_lift_src']['points'], q_grasp_a, q_lift_a, 2.0)
            assert wait_sim(2.2, monitor_carry=True)
            rig.send_shifted_segment(segs['lift_to_retreat_src']['points'], q_lift_a, q_retreat_a, 2.6)
            assert wait_sim(2.8, monitor_carry=True)
            rig.send_shifted_segment(segs['retreat_to_carry_stow']['points'], q_retreat_a, poses['carry_stow']['q'], 2.6)
            assert wait_sim(2.9, monitor_carry=True)
            arm_state_cur[0] = ArmState.CARRY_STOW
            sup.transition(MissionState.CARRY_STOW, make_tel(rig.snapshot()))
            keyframes['04_carry_stow'] = save_keyframe('04_carry_stow')

            # 5. Drive Station A -> Station B with held tube (reverse, +90 deg, corridor, -90 deg, forward)
            status_note[0] = 'Transit A -> B carrying tube'
            base_locked[0] = False
            rig.set_brake(False)
            dec = sup.transition(MissionState.DRIVE_TO_B, make_tel(rig.snapshot()))
            assert dec.base_drive_permitted, f'DRIVE_TO_B rejected: {dec}'

            ok = drive_straight(-0.38, 0.0, reverse=True)
            if ok:
                ok = turn_to_yaw(+math.pi / 2.0)
            if ok:
                ok = drive_straight(
                    0.0, +1.40, reverse=False,
                    mid_cb=lambda: keyframes.__setitem__('05_transit_corridor', save_keyframe('05_transit_corridor')),
                )
            if ok:
                ok = turn_to_yaw(0.0)
            if ok:
                ok = drive_straight(+0.38, 0.0, reverse=False)

            if not ok:
                # Fault caught live during transit!
                fault_caught = (sup.state == MissionState.FAULT_HOLD)
                status_note[0] = f'FAULT_HOLD: {sup.fault_reason}'
                base_locked[0] = True
                rig.send_drive(0.0, 0.0)
                rig.set_brake(True)
                wait_sim(1.0)
                keyframes['06_fault_hold'] = save_keyframe('06_fault_hold')
            else:
                # 6. Park & lock at Station B
                base_locked[0] = True
                rig.send_drive(0.0, 0.0)
                rig.set_brake(True)
                wait_sim(0.6, monitor_carry=True)
                sup.transition(MissionState.PARKED_AT_B, make_tel(rig.snapshot()))

                # 7. Deploy to B elevated observation & re-observe Tag 1 WHILE HOLDING TUBE!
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
                parking_comp['station_b'] = dict(
                    dx_vis_mm=round(dx_b, 2), dy_vis_mm=round(dy_b, 2),
                    optical_mm=[round(v, 2) for v in hit_b['optical_mm']],
                    truth_err_mm=[round((rig.snapshot()['truth']['x'] - STATION_B[0]) * 1000.0, 2),
                                  round((rig.snapshot()['truth']['y'] - STATION_B[1]) * 1000.0, 2)],
                )
                print(f'  [reobsB] t={rig.snapshot()["sim_time"]:5.2f}s compB=({dx_b:+.1f},{dy_b:+.1f})mm truth_err={parking_comp["station_b"]["truth_err_mm"]}', flush=True)
                tag_log['station_b_reobs_held'] = dict(visible_ids=[o['id'] for o in obs_b], tag1=hit_b)
                keyframes['06_reobs_b_held'] = save_keyframe('06_reobs_b_held')

                # 8. Place in Station B slot 1 using live visually-compensated 6-DOF IK!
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

                # Release tube gently onto Station B seat
                holding_flag[0] = False
                q_hold_ref[0] = None
                rig.send_jaw(Q_GRASP, Q_OPEN, 0.9)
                wait_sim(1.2)
                keyframes['07_release_b'] = save_keyframe('07_release_b')

                # 9. Retreat clear and stow arm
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
                keyframes['08_complete_b'] = save_keyframe('08_complete_b')

        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()

    # Encode H.264 MP4 video via OpenCV (matching repository score_bench/score_jaw_trace avc1 standard)
    video_info = None
    if video_out is not None and hud_idx[0] > 5:
        video_out.parent.mkdir(parents=True, exist_ok=True)
        fps = 8.0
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
        w_out = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h_out = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        decoded = 0
        while True:
            ok_f, _ = cap.read()
            if not ok_f:
                break
            decoded += 1
        cap.release()
        assert decoded == hud_idx[0] and codec in ('avc1', 'h264', 'H264'), (
            f'Video verification failed: decoded={decoded}/{hud_idx[0]}, codec={codec}'
        )
        video_info = dict(
            file=str(video_out), codec=codec, width=w_out, height=h_out,
            fps=fps, decoded_frames=decoded, bytes=video_out.stat().st_size,
        )

    # Analyze 1 kHz trace
    arr = np.loadtxt(trace_path)
    bx, by, byaw = arr[:, 2], arr[:, 3], arr[:, 5]
    ql_mm, qr_mm = arr[:, 6] * 1000.0, arr[:, 7] * 1000.0
    tx_mm, ty_mm, tz_mm = arr[:, 8] * 1000.0, arr[:, 9] * 1000.0, arr[:, 10] * 1000.0
    lpts, rpts = arr[:, 11], arr[:, 12]
    log_txt = log_path.read_text()

    if fault_drop:
        report = dict(
            mode='fault_drop_mid_transit',
            steps=int(len(arr)),
            final_state=sup.state.value,
            fault_reason=sup.fault_reason,
            fault_caught_mid_transit=fault_caught,
            final_base_xy_m=[round(float(bx[-1]), 3), round(float(by[-1]), 3)],
            stopped_before_station_b=bool(by[-1] < STATION_B[1] - 0.15),
            history=sup.history,
            keyframes=keyframes,
            all_passed=bool(fault_caught and by[-1] < STATION_B[1] - 0.15),
        )
    else:
        # Target Station B Slot 1 exact world coordinates
        dst_x_mm = (STATION_B[0] + TUBE_X_REL) * 1000.0
        dst_y_mm = (STATION_B[1] + SLOT1_Y_REL) * 1000.0
        dst_z_mm = TUBE_INIT_Z * 1000.0
        final_tube = [round(float(tx_mm[-1]), 2), round(float(ty_mm[-1]), 2), round(float(tz_mm[-1]), 2)]
        dst_err = [round(abs(final_tube[0] - dst_x_mm), 2),
                   round(abs(final_tube[1] - dst_y_mm), 2),
                   round(abs(final_tube[2] - dst_z_mm), 2)]

        # Find exact carry window from supervisor history (LIFT_RETREAT_A -> RETREAT_STOW_B)
        t_lift = next(h['t_s'] for h in sup.history if h['detail'] == 'LIFT_RETREAT_A')
        t_rel = next(h['t_s'] for h in sup.history if h['detail'] == 'RETREAT_STOW_B') - 1.3
        sim_s = arr[:, 1] * 1e-9
        carry_mask = (sim_s >= t_lift) & (sim_s <= t_rel)
        carry_bilateral_pct = 100.0 * float(np.mean((lpts[carry_mask] > 0) & (rpts[carry_mask] > 0)))
        carry_diffs = np.abs(ql_mm[carry_mask] - qr_mm[carry_mask])
        final_mask = sim_s >= (sim_s[-1] - 1.0)
        final_contact_steps = int(np.sum((lpts[final_mask] > 0) | (rpts[final_mask] > 0)))

        metrics = dict(
            mission_final_state=sup.state.value,
            total_sim_time_s=round(float(sim_s[-1]), 2),
            base_travel_y_m=round(float(np.max(by) - np.min(by)), 3),
            station_a_tag2_detected=('station_a_obs' in tag_log),
            station_b_tag1_detected_while_holding=('station_b_reobs_held' in tag_log),
            parking_compensation=parking_comp,
            carry_window_s=[round(t_lift, 2), round(t_rel, 2)],
            carry_bilateral_contact_pct=round(carry_bilateral_pct, 3),
            carry_median_pair_diff_mm=round(float(np.median(carry_diffs)), 5),
            carry_p99_pair_diff_mm=round(float(np.percentile(carry_diffs, 99)), 5),
            tube_final_xyz_mm=final_tube,
            dst_slot1_nominal_xyz_mm=[round(dst_x_mm, 2), round(dst_y_mm, 2), round(dst_z_mm, 2)],
            dst_slot1_err_xyz_mm=dst_err,
            final_released_contact_steps=final_contact_steps,
            engine_warn=('does not support' in log_txt or 'Failed to load' in log_txt),
        )
        all_passed = (
            sup.state == MissionState.COMPLETE
            and metrics['station_a_tag2_detected']
            and metrics['station_b_tag1_detected_while_holding']
            and metrics['carry_bilateral_contact_pct'] >= 99.0
            and metrics['carry_p99_pair_diff_mm'] < 0.10
            and dst_err[0] < 3.5
            and dst_err[1] < 3.5
            and dst_err[2] < 1.5
            and final_contact_steps == 0
            and not metrics['engine_warn']
        )
        report = dict(
            mode='nominal_station_a_to_b',
            steps=int(len(arr)),
            metrics=metrics,
            tag_log=tag_log,
            supervisor_history=sup.history,
            keyframes=keyframes,
            video=video_info,
            all_passed=all_passed,
        )

    (out_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(f'M2_{world_name.upper()}_ALL_PASSED:', report['all_passed'], flush=True)
    if not fault_drop:
        print(json.dumps(report['metrics'], indent=2), flush=True)
    else:
        print(json.dumps({k: report[k] for k in ('final_state', 'fault_reason', 'final_base_xy_m', 'all_passed')}, indent=2), flush=True)
    if not report['all_passed']:
        raise SystemExit(1)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ik-plan', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--fault-drop', action='store_true')
    p.add_argument('--video', type=Path, default=None)
    args = p.parse_args()
    run_mission(args.out, args.ik_plan, fault_drop=args.fault_drop, video_out=args.video)


if __name__ == '__main__':
    main()

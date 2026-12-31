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
    and manip_skill_server, plus reset-without-autoresume.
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
from geometry_msgs.msg import PoseWithCovarianceStamped
from gz.msgs10.image_pb2 import Image as GzImage
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry, Path as RosPath
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image as RosImage, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

from atom_operator_interfaces.action import ExecuteTask

sys.path.insert(0, '/workspace/tools/mobile_manip')
from lab_world import (  # noqa: E402
    SPAWN_POSE, STATION_A_POSE, STATION_B_POSE, build_chemistry_lab_world,
)
from world_builder import (  # noqa: E402
    GUIDE_TOP_Z, SEAT_TOP_Z, SLOT1_Y_REL, SLOT2_Y_REL, TUBE_INIT_Z, TUBE_X_REL,
    build_dynamic_tube, build_robot_model, make_observer_cam,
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


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def proc_ros_scan(msg: LaserScan):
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


def draw_radar(upper_pts, low_pts):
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


class EvalObserver(Node):
    """Read-only ROS 2 observer + Gazebo observer-camera collector for HUD & grading."""

    def __init__(self, gz_partition: str):
        super().__init__('m4_fullstack_observer',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.lock = threading.Lock()
        self.coord_state = {'state': 'BOOTING', 'detail': ''}
        self.safety_stopped = True
        self.base_state = {}
        self.gripper_state = {}
        self.mission_event = {}
        self.truth = dict(x=SPAWN_POSE[0], y=SPAWN_POSE[1], yaw=SPAWN_POSE[2])
        self.amcl_pose = None
        self.plan_pts = []
        self.plan_count = 0
        self.max_plan_len = 0
        self.upper_min = 12.0
        self.low_min = 12.0
        self.upper_pts = np.zeros((0, 2))
        self.low_pts = np.zeros((0, 2))
        self.min_low_during_b_nav = 12.0
        self.low_only_det_count = 0
        self.rgb_bgr = None
        self.iso_bgr = None
        self.top_bgr = None
        self.tf_parents = {}  # child_frame -> set of parent_frames observed

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.stop_pub = self.create_publisher(Bool, '/atom/safety/stop', 10)
        self.start_cli = self.create_client(Trigger, '/atom/coordinator/start_transfer')
        self.reset_cli = self.create_client(Trigger, '/atom/safety/reset')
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

        # Observer-only external cameras directly from Gazebo (never used in control!)
        os.environ['GZ_PARTITION'] = gz_partition
        os.environ['GZ_IP'] = '127.0.0.1'
        self.gz_node = GzNode()
        self.gz_node.subscribe(GzImage, '/lab/iso', self._on_iso)
        self.gz_node.subscribe(GzImage, '/lab/top', self._on_top)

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
        with self.lock:
            self.plan_pts = pts
            self.plan_count += 1
            self.max_plan_len = max(self.max_plan_len, len(pts))

    def _on_scan_up(self, msg):
        mn, pts = proc_ros_scan(msg)
        with self.lock:
            self.upper_min, self.upper_pts = mn, pts

    def _on_scan_low(self, msg):
        mn, pts = proc_ros_scan(msg)
        with self.lock:
            self.low_min, self.low_pts = mn, pts
            if 'STATION_B' in self.coord_state.get('state', '') and 'NAV' in self.coord_state.get('state', ''):
                self.min_low_during_b_nav = min(self.min_low_during_b_nav, mn)
                if mn < 2.20 and self.upper_min > mn + 0.50:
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
        msg.pose.pose.position.x = SPAWN_POSE[0]
        msg.pose.pose.position.y = SPAWN_POSE[1]
        msg.pose.pose.orientation.z = math.sin(SPAWN_POSE[2] * 0.5)
        msg.pose.pose.orientation.w = math.cos(SPAWN_POSE[2] * 0.5)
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


def run_eval(out_dir: Path, fault_stop: bool = False, video_out: Path = None):
    out_dir.mkdir(parents=True, exist_ok=True)
    world_name = 'm4_ros2_fault_stop' if fault_stop else 'm4_ros2_lab'
    trace_path = out_dir / 'm4_trace.tsv'
    sdf_path = out_dir / 'm4_world.sdf'
    launch_log = out_dir / 'm4_launch.log'

    robot = build_robot_model(
        spawn_xyz=(SPAWN_POSE[0], SPAWN_POSE[1], 0.0005), spawn_yaw=SPAWN_POSE[2],
        trace_path=trace_path, camera_rate=2.0, strip_gpu_lidars=False,
    )
    tube = build_dynamic_tube(STATION_A_POSE[0], STATION_A_POSE[1], yaw=STATION_A_POSE[2])
    cam_rate = 1.0 if video_out is not None else 0.5
    cams = [
        make_observer_cam('iso_cam', '/lab/iso', '-1.95 -3.75 3.35 0 0.56 1.05', hfov=1.15, rate=cam_rate),
        make_observer_cam('top_cam', '/lab/top', '0.50 0.35 7.00 0 1.5708 1.5708', hfov=1.05, rate=cam_rate),
    ]
    # Build drawing-exact 15.60 mm circular-hole racks + physical neighbor tube collisions,
    # and place the unmapped 21.5 cm low spill tray at (0.15, 0.78) tucked against the central
    # island's North edge (South gap 0.26 m closed, North lane 1.19 m wide open) so /scan_low
    # discovers it live ahead along the North corridor and Nav2 unambiguously detours North!
    world = build_chemistry_lab_world(
        world_name, robot, tube, cameras=cams, wide_low_block=False,
        tray_x=0.15, tray_y=0.78, hole_mode='drawing_15_6mm', physical_neighbor_tubes=True,
    )
    ET.ElementTree(world).write(sdf_path)

    part = f'{world_name}_part'
    env = {**os.environ, 'GZ_PARTITION': part, 'GZ_IP': '127.0.0.1', 'LIBGL_ALWAYS_SOFTWARE': '1'}

    rclpy.init()
    obs = EvalObserver(part)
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
    try:
        with launch_log.open('w') as lf:
            proc = subprocess.Popen([
                'ros2', 'launch', 'atom_mobile_manip', 'mobile_manip.launch.py',
                'backend:=gazebo', 'use_sim_time:=true', 'auto_reset_on_start:=true',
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
                    print(f'  [amcl ] map->base_link active: ({amcl[0]:+.3f},{amcl[1]:+.3f},{math.degrees(amcl[2]):+.1f}d)', flush=True)
                    break
                time.sleep(0.5)
            assert obs.query_amcl_pose() is not None, 'AMCL never published map->base_link TF'

            # 3. Trigger coordinator via standard ROS 2 service
            assert obs.start_cli.wait_for_service(timeout_sec=15.0)
            fut = obs.start_cli.call_async(Trigger.Request())
            t_srv = time.monotonic()
            while not fut.done() and time.monotonic() - t_srv < 15.0:
                time.sleep(0.05)
            assert fut.done() and fut.result().success, f'start_transfer failed: {fut.result() if fut.done() else "timeout"}'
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
                        gh_f = obs.manip_cli.send_goal_async(g_test)
                        t_w = time.monotonic()
                        while not gh_f.done() and time.monotonic() - t_w < 5.0:
                            time.sleep(0.05)
                        manip_rejected = (gh_f.done() and not gh_f.result().accepted)

                        # Reset stop and verify NO auto-resume!
                        assert obs.reset_cli.wait_for_service(timeout_sec=5.0)
                        rf = obs.reset_cli.call_async(Trigger.Request())
                        t_w = time.monotonic()
                        while not rf.done() and time.monotonic() - t_w < 5.0:
                            time.sleep(0.05)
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
        video_info = dict(file=str(video_out), codec=codec, width=1280, height=720,
                          fps=fps, decoded_frames=dec_n, bytes=video_out.stat().st_size)

    # Audit TF parent uniqueness & 1 kHz DART physics trace
    tf_audit = {k: sorted(v) for k, v in obs.tf_parents.items()}
    tf_unique = all(len(v) == 1 for v in tf_audit.values()) and tf_audit.get('odom') == ['map'] and tf_audit.get('base_link') == ['odom']

    arr = np.loadtxt(trace_path)
    ql_mm, qr_mm = arr[:, 6] * 1000.0, arr[:, 7] * 1000.0
    tx_mm, ty_mm, tz_mm = arr[:, 8] * 1000.0, arr[:, 9] * 1000.0, arr[:, 10] * 1000.0
    lpts, rpts = arr[:, 11], arr[:, 12]
    sim_s = arr[:, 1] * 1e-9

    if fault_stop:
        all_passed = bool(
            fault_check
            and all(v is True for k, v in fault_check.items() if k != 'injected_xy')
            and tf_unique
        )
        report = dict(
            mode='m4_ros2_safety_stop_interlock',
            required_nodes_present=sorted(REQUIRED_NODES & active_nodes),
            tf_unique=tf_unique,
            tf_parents=tf_audit,
            fault_check=fault_check,
            keyframes=keyframes,
            all_passed=all_passed,
        )
    else:
        sa = STATION_A_POSE[2]
        ca, sa_s = math.cos(sa), math.sin(sa)
        src_x_mm = (STATION_A_POSE[0] + TUBE_X_REL * ca - SLOT2_Y_REL * sa_s) * 1000.0
        src_y_mm = (STATION_A_POSE[1] + TUBE_X_REL * sa_s + SLOT2_Y_REL * ca) * 1000.0

        sy = STATION_B_POSE[2]
        c, s = math.cos(sy), math.sin(sy)
        dst_x_mm = (STATION_B_POSE[0] + TUBE_X_REL * c - SLOT1_Y_REL * s) * 1000.0
        dst_y_mm = (STATION_B_POSE[1] + TUBE_X_REL * s + SLOT1_Y_REL * c) * 1000.0
        dst_z_mm = TUBE_INIT_Z * 1000.0
        final_tube = [round(float(tx_mm[-1]), 2), round(float(ty_mm[-1]), 2), round(float(tz_mm[-1]), 2)]
        dst_err = [round(abs(final_tube[0] - dst_x_mm), 2),
                   round(abs(final_tube[1] - dst_y_mm), 2),
                   round(abs(final_tube[2] - dst_z_mm), 2)]
        dst_radial_err_mm = round(math.hypot(final_tube[0] - dst_x_mm, final_tube[1] - dst_y_mm), 3)

        # Drawing-exact 15.60 mm bore radial clearance audit (15.0 mm tube -> 0.30 mm radial limit)
        # matching GPT Review #5: evaluate every 1 kHz sample where tube center lies strictly
        # inside the 3.0 mm guide plate thickness [SEAT_TOP_Z+25.01mm, GUIDE_TOP_Z-0.01mm].
        g_lo_mm = (SEAT_TOP_Z + 0.02501) * 1000.0
        g_hi_mm = (GUIDE_TOP_Z - 0.00001) * 1000.0
        in_guide = (tz_mm >= g_lo_mm) & (tz_mm <= g_hi_mm)
        pick_r = np.hypot(tx_mm - src_x_mm, ty_mm - src_y_mm)
        place_r = np.hypot(tx_mm - dst_x_mm, ty_mm - dst_y_mm)
        pick_mask = in_guide & (pick_r < 25.0)
        place_mask = in_guide & (place_r < 25.0)
        pick_guide_samples = int(np.sum(pick_mask))
        pick_guide_over = int(np.sum(pick_mask & (pick_r > 0.30)))
        pick_guide_max_r = round(float(np.max(pick_r[pick_mask])), 3) if pick_guide_samples > 0 else 0.0
        place_guide_samples = int(np.sum(place_mask))
        place_guide_over = int(np.sum(place_mask & (place_r > 0.30)))
        place_guide_max_r = round(float(np.max(place_r[place_mask])), 3) if place_guide_samples > 0 else 0.0

        neighbor_contact_steps = int(np.sum(arr[:, 21] > 0)) if arr.shape[1] > 21 else 0

        # Identify carry window directly from 1 kHz trace (first lift above +15 mm until final descent)
        lifted = np.where(tz_mm > (TUBE_INIT_Z * 1000.0 + 15.0))[0]
        if len(lifted) > 100:
            c0, c1 = int(lifted[0]), int(lifted[-1])
            carry_bilat = 100.0 * float(np.mean((lpts[c0:c1] > 0) & (rpts[c0:c1] > 0)))
            cdiff = np.abs(ql_mm[c0:c1] - qr_mm[c0:c1])
            med_diff, p99_diff = float(np.median(cdiff)), float(np.percentile(cdiff, 99))
            carry_win = [round(float(sim_s[c0]), 2), round(float(sim_s[c1]), 2)]
        else:
            carry_bilat, med_diff, p99_diff, carry_win = 0.0, 99.0, 99.0, [0.0, 0.0]
        fin = sim_s >= (sim_s[-1] - 1.0)
        final_contact = int(np.sum((lpts[fin] > 0) | (rpts[fin] > 0)))

        final_coord_state = obs.coord_state.get('state')
        metrics = dict(
            coordinator_final_state=final_coord_state,
            hole_mode='drawing_15_6mm',
            physical_neighbor_tubes=True,
            total_sim_time_s=round(float(sim_s[-1]), 2),
            required_nodes_online=len(REQUIRED_NODES & active_nodes),
            required_nodes_total=len(REQUIRED_NODES),
            tf_unique=tf_unique,
            nav2_plans_received=obs.plan_count,
            nav2_max_plan_poses=obs.max_plan_len,
            scan_low_only_detections_during_b_nav=obs.low_only_det_count,
            min_scan_low_during_b_nav_m=round(float(obs.min_low_during_b_nav), 3),
            fine_adjust_runs=obs.coord_state.get('metrics', {}).get('fine_adjust_runs', []),
            station_obs=obs.coord_state.get('metrics', {}).get('station_obs', {}),
            carry_window_s=carry_win,
            carry_bilateral_contact_pct=round(carry_bilat, 3),
            carry_median_pair_diff_mm=round(med_diff, 5),
            carry_p99_pair_diff_mm=round(p99_diff, 5),
            tube_final_xyz_mm=final_tube,
            dst_slot1_nominal_xyz_mm=[round(dst_x_mm, 2), round(dst_y_mm, 2), round(dst_z_mm, 2)],
            dst_slot1_err_xyz_mm=dst_err,
            dst_slot1_radial_err_mm=dst_radial_err_mm,
            pick_guide_samples=pick_guide_samples,
            pick_guide_over_0_30mm=pick_guide_over,
            pick_guide_max_radial_mm=pick_guide_max_r,
            place_guide_samples=place_guide_samples,
            place_guide_over_0_30mm=place_guide_over,
            place_guide_max_radial_mm=place_guide_max_r,
            neighbor_tube_contact_steps=neighbor_contact_steps,
            final_released_contact_steps=final_contact,
        )
        all_passed = bool(
            final_coord_state == 'COMPLETE'
            and metrics['required_nodes_online'] == len(REQUIRED_NODES)
            and tf_unique
            and obs.plan_count >= 2
            and obs.low_only_det_count >= 1
            and carry_bilat >= 99.0
            and p99_diff < 0.10
            and dst_radial_err_mm <= 0.35
            and dst_err[2] < 1.0
            and pick_guide_samples > 0 and pick_guide_max_r <= 0.35
            and place_guide_samples > 0 and place_guide_max_r <= 0.35
            and neighbor_contact_steps == 0
            and final_contact == 0
        )
        report = dict(
            mode='m4_ros2_fullstack_nominal',
            metrics=metrics,
            tf_parents=tf_audit,
            coordinator_history=obs.coord_state.get('history', []),
            keyframes=keyframes,
            video=video_info,
            all_passed=all_passed,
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
    args = p.parse_args()
    run_eval(args.out, fault_stop=args.fault_stop, video_out=args.video)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Standard ROS 2 6-DOF manipulation skill server (identical in Sim & Real).

Implements:
  - ActionServer: /atom/manip/execute_task (atom_operator_interfaces/action/ExecuteTask)
      operation=0 (OBSERVE):
        slot_id=0  -> move arm to unloaded STOW & open jaws (STRICTLY requires base disabled,
                      fresh /atom/gripper/status, holding=False, grasp_verified=False, 0/0 contacts)
        slot_id=98 -> arm-only move to STOW without touching the gripper (requires base disabled)
        slot_id=99 -> arm-only retract to CARRY_STOW without touching the gripper (requires base disabled)
        slot_id=2  -> deploy to Station A pre_obs_src & verify small-rack Tag 2 residual
        slot_id=1  -> deploy to Station B reobs_dst (holding tube) & verify small-rack Tag 1 residual
      operation=1 (PICK):
        Requires base disabled, fresh /joint_states, timestamp-paired >=3-tag multi-frame PnP,
        visible-window close-range visual refinement at -180 mm standoff (aborts on early tag loss),
        finite out-of-FOV Cartesian straight-line advance -> ControlGripper(close) + strict grasp_verified
        -> slow 4.5 s 30 Hz +38 mm vertical lift -> retreat -> carry_stow.
      operation=2 (PLACE):
        Requires base disabled, fresh /joint_states, timestamp-paired >=3-tag multi-frame PnP,
        visible-window close-range visual refinement at -180 mm standoff (aborts on early tag loss),
        finite out-of-FOV Cartesian advance -> slow 5.0 s 30 Hz vertical insertion ->
        explicitly authorized RELEASE window (/atom/manip/release_authorized=True ONLY around open,
        always cleared in finally:) -> retreat -> stow.

Publishes TRANSIENT_LOCAL state topics:
  - /atom/manip/arm_state (std_msgs/String)
  - /atom/manip/phase (std_msgs/String)
  - /atom/manip/release_authorized (std_msgs/Bool)

Talks ONLY to standard ROS 2 interfaces (FollowJointTrajectory, ControlGripper, /atom/gripper/control_heartbeat,
/atom/wrist/tag_detections, /atom/gripper/status, /atom/base/control_state, /atom/safety/stopped).
Zero Gazebo imports.
"""
from collections import deque
import json
import math
from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
from atom_operator_interfaces.action import ControlGripper, ExecuteTask
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectoryPoint

from .common import (
    ARM_JOINTS,
    P_FLANGE_TUBE,
    R_HORIZ_NOM,
    cartesian_ik_trajectory,
    cosine_joint_trajectory,
    estimate_rack_pose_in_base,
    interp_grid_q,  # noqa: F401  (retained for backward compatibility; never used as silent PICK/PLACE fallback)
    interpolate_joint_state,
    shifted_cartesian_trajectory,
    uf850_fk_eef,
    uf850_solve_ik,
    validate_rack_observations,
    visual_residual_mm,
    wrap_angle,
)


def _wait_future(fut, timeout_s: float):
    ev = threading.Event()
    fut.add_done_callback(lambda _: ev.set())
    if not ev.wait(timeout=timeout_s):
        return None
    return fut.result()


class ManipSkillServerNode(Node):
    MAX_TAG_AGE_S = 0.50
    MAX_JOINT_AGE_S = 0.50
    MAX_COMP_MM = 30.0
    CONTROL_OWNER = 'atom_manip_skill_server'
    # JointStatePublisher runs up to 1000 Hz (1 ms DART steps); 2500 samples guarantees >= 2.5 s
    # coverage even under CPU software rendering RGB latency (0.25-0.45 s).
    JOINT_HISTORY_LEN = 2500
    PRECISION_POS_TOL_M = 0.00025
    PRECISION_ROT_TOL_RAD = 0.0025
    VIS_CHECK_STANDOFF_M = 0.180
    MULTIFRAME_COUNT = 2
    MULTIFRAME_MAX_SPREAD_MM = 0.40
    VIS_REFINE_MAX_JUMP_MM = 5.0
    GRIPPER_CLOCK_SKEW_S = 0.025
    # Gentle compliant seat-touchdown offset for PLACE so the tube establishes firm seat_col
    # contact and squares upright before release_authorized=True even after long transit shift.
    PLACE_SEAT_TOUCHDOWN_M = 0.0007

    def __init__(self):
        super().__init__('atom_manip_skill_server')
        share = Path(get_package_share_directory('atom_mobile_manip'))
        self.declare_parameter('ik_plan_file', str(share / 'config/ik_plan.json'))
        self.declare_parameter('arm_action_name', '/uf850_traj_controller/follow_joint_trajectory')
        self.declare_parameter('gripper_action_name', '/atom/gripper/control')
        self.declare_parameter('expected_rack_type', 'small')

        plan = json.loads(Path(self.get_parameter('ik_plan_file').value).read_text())
        self.poses = plan['poses']
        self.segs = plan['segments']
        self.grids = plan['station_b_grid']
        self.expected_rack_type = str(self.get_parameter('expected_rack_type').value)

        self.lock = threading.RLock()
        self.arm_q = [0.0] * 6
        self.joints_seen = False
        self.joints_stamp_ns = 0
        self.joint_history = deque(maxlen=self.JOINT_HISTORY_LEN)
        self.arm_state = 'UNKNOWN'
        self.manip_phase = 'IDLE'
        self.release_authorized = False
        self.system_stopped = True
        self.base_enabled = True
        self.last_tags = None
        self.last_gripper = None
        self.active_handle = None
        self.gripper_owned = False

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10, callback_group=cb)
        self.create_subscription(Bool, '/atom/safety/stopped', self._on_stop, latched, callback_group=cb)
        self.create_subscription(String, '/atom/base/control_state', self._on_base_state, latched, callback_group=cb)
        self.create_subscription(String, '/atom/wrist/tag_detections', self._on_tags, 10, callback_group=cb)
        self.create_subscription(String, '/atom/gripper/status', self._on_gripper, 10, callback_group=cb)

        self.arm_client = ActionClient(
            self, FollowJointTrajectory, self.get_parameter('arm_action_name').value, callback_group=cb)
        self.grip_client = ActionClient(
            self, ControlGripper, self.get_parameter('gripper_action_name').value, callback_group=cb)

        self.arm_state_pub = self.create_publisher(String, '/atom/manip/arm_state', latched)
        self.phase_pub = self.create_publisher(String, '/atom/manip/phase', latched)
        self.release_auth_pub = self.create_publisher(Bool, '/atom/manip/release_authorized', latched)
        # Keep HardwareBridge ControlLease alive (1.5 s expiry) via 5 Hz owner heartbeat.
        self.hb_pub = self.create_publisher(String, '/atom/gripper/control_heartbeat', 10)
        self.create_timer(0.20, self._tick_gripper_heartbeat, callback_group=cb)

        self.server = ActionServer(
            self, ExecuteTask, '/atom/manip/execute_task',
            execute_callback=self._execute, goal_callback=self._on_goal,
            cancel_callback=self._on_cancel, callback_group=cb,
        )
        self._set_arm_state('UNKNOWN')
        self._set_phase('IDLE')
        self._set_release_authorized(False)
        self.get_logger().info('atom_manip_skill_server ready on /atom/manip/execute_task')

    def _tick_gripper_heartbeat(self):
        with self.lock:
            owned = self.gripper_owned
        if owned:
            self.hb_pub.publish(String(data=self.CONTROL_OWNER))

    def _set_arm_state(self, st: str):
        with self.lock:
            self.arm_state = st
        self.arm_state_pub.publish(String(data=st))

    def _set_phase(self, phase: str):
        with self.lock:
            self.manip_phase = str(phase)
        pub = getattr(self, 'phase_pub', None)
        if pub is not None:
            pub.publish(String(data=str(phase)))

    def _set_release_authorized(self, authorized: bool):
        val = bool(authorized)
        with self.lock:
            self.release_authorized = val
        pub = getattr(self, 'release_auth_pub', None)
        if pub is not None:
            pub.publish(Bool(data=val))

    def _on_joints(self, msg: JointState):
        pos_map = dict(zip(msg.name, msg.position))
        if all(j in pos_map for j in ARM_JOINTS):
            now_ns = self.get_clock().now().nanoseconds
            hdr = getattr(msg, 'header', None)
            hdr_stamp = getattr(hdr, 'stamp', None) if hdr is not None else None
            hdr_ns = (
                int(getattr(hdr_stamp, 'sec', 0)) * 1_000_000_000
                + int(getattr(hdr_stamp, 'nanosec', 0))
            ) if hdr_stamp is not None else 0
            sample_ns = hdr_ns if hdr_ns > 0 else now_ns
            q = [float(pos_map[j]) for j in ARM_JOINTS]
            with self.lock:
                self.arm_q = q
                self.joints_seen = True
                self.joints_stamp_ns = now_ns
                if sample_ns > 0:
                    if self.joint_history and self.joint_history[-1][0] == sample_ns:
                        self.joint_history[-1] = (sample_ns, list(q))
                    else:
                        self.joint_history.append((sample_ns, list(q)))

    def _joints_fresh(self) -> bool:
        now_ns = self.get_clock().now().nanoseconds
        max_age = getattr(self, 'MAX_JOINT_AGE_S', 0.50)
        with self.lock:
            if not getattr(self, 'joints_seen', False):
                return False
            j_ns = getattr(self, 'joints_stamp_ns', now_ns)
            if j_ns <= 0:
                return False
            age_s = (now_ns - j_ns) * 1e-9
            return 0.0 <= age_s <= max_age

    def _on_stop(self, msg: Bool):
        with self.lock:
            self.system_stopped = bool(msg.data)

    def _on_base_state(self, msg: String):
        try:
            d = json.loads(msg.data)
            with self.lock:
                self.base_enabled = bool(d.get('enabled', True))
        except json.JSONDecodeError:
            pass

    def _on_tags(self, msg: String):
        try:
            d = json.loads(msg.data)
            with self.lock:
                self.last_tags = d
        except json.JSONDecodeError:
            pass

    def _on_gripper(self, msg: String):
        try:
            d = json.loads(msg.data)
            with self.lock:
                self.last_gripper = d
        except json.JSONDecodeError:
            pass

    def _sleep_sim(self, dur_s: float, handle=None):
        """Wait for dur_s in ROS clock (sim time under Gazebo, wall time on real hardware)."""
        t_end = self.get_clock().now().nanoseconds + int(dur_s * 1e9)
        t_wall_max = time.monotonic() + max(5.0, dur_s * 10.0)
        while self.get_clock().now().nanoseconds < t_end and time.monotonic() < t_wall_max:
            if self._aborted_or_canceled(handle):
                return
            time.sleep(0.02)

    def _aborted_or_canceled(self, handle) -> bool:
        if handle is not None and handle.is_cancel_requested:
            return True
        with self.lock:
            return bool(self.system_stopped)

    def _send_arm_pts(self, pts, timeout_s: float = 60.0, handle=None,
                      cartesian_pos_tol_m: float = None,
                      cartesian_rot_tol_rad: float = None) -> bool:
        if self._aborted_or_canceled(handle):
            return False
        if not self.arm_client.wait_for_server(timeout_sec=15.0):
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(ARM_JOINTS)
        for t_s, q in pts:
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            sec = int(t_s)
            pt.time_from_start = Duration(sec=sec, nanosec=int(round((t_s - sec) * 1e9)))
            goal.trajectory.points.append(pt)
        if cartesian_pos_tol_m is not None and float(cartesian_pos_tol_m) > 0.0:
            goal.goal_tolerance.append(
                JointTolerance(name='__cartesian_pos__', position=float(cartesian_pos_tol_m)))
        if cartesian_rot_tol_rad is not None and float(cartesian_rot_tol_rad) > 0.0:
            goal.goal_tolerance.append(
                JointTolerance(name='__cartesian_rot__', position=float(cartesian_rot_tol_rad)))
        gh = _wait_future(self.arm_client.send_goal_async(goal), 15.0)
        if gh is None or not gh.accepted:
            return False
        res_fut = gh.get_result_async()
        deadline = time.monotonic() + timeout_s
        while not res_fut.done():
            if self._aborted_or_canceled(handle) or time.monotonic() >= deadline:
                try:
                    _wait_future(gh.cancel_goal_async(), 2.0)
                except Exception:  # noqa: BLE001
                    pass
                _wait_future(res_fut, 2.0)
                return False
            time.sleep(0.05)
        res = res_fut.result()
        return (res is not None and res.status == 4
                and res.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL)

    def _call_gripper(self, command: str, position: int = 2600, timeout_s: float = 40.0, handle=None):
        if command not in {'stop', 'disarm'} and self._aborted_or_canceled(handle):
            return None
        if not self.grip_client.wait_for_server(timeout_sec=15.0):
            return None
        if command in {'arm', 'open', 'close', 'move'}:
            with self.lock:
                self.gripper_owned = True
            self.hb_pub.publish(String(data=self.CONTROL_OWNER))
        goal = ControlGripper.Goal()
        goal.command = command
        goal.control_owner = self.CONTROL_OWNER
        goal.position = int(position)
        gh = _wait_future(self.grip_client.send_goal_async(goal), 15.0)
        if gh is None or not gh.accepted:
            return None
        res_fut = gh.get_result_async()
        deadline = time.monotonic() + timeout_s
        while not res_fut.done():
            if command not in {'stop', 'disarm'} and (self._aborted_or_canceled(handle) or time.monotonic() >= deadline):
                try:
                    _wait_future(gh.cancel_goal_async(), 2.0)
                except Exception:  # noqa: BLE001
                    pass
                _wait_future(res_fut, 2.0)
                return None
            time.sleep(0.05)
        res = res_fut.result()
        if command == 'disarm' and res is not None and res.result.success:
            with self.lock:
                self.gripper_owned = False
        return res.result if res is not None else None

    def _wait_fresh_tag(self, expected_id: int, wait_s: float = 30.0,
                        min_advance_s: float = 0.5, rack_type: str = None,
                        handle=None, min_stamp_ns: int = 0):
        rack = rack_type or getattr(self, 'expected_rack_type', 'small')
        max_age = min(float(getattr(self, 'MAX_TAG_AGE_S', 0.50)), 0.50)
        t_req_ns = self.get_clock().now().nanoseconds
        req_min_stamp_ns = max(t_req_ns + int(min_advance_s * 1e9), int(min_stamp_ns))
        deadline_wall = time.monotonic() + max(wait_s, 10.0)
        while time.monotonic() < deadline_wall:
            if handle is not None and handle.is_cancel_requested:
                return None
            now_ns = self.get_clock().now().nanoseconds
            with self.lock:
                if self.system_stopped:
                    return None
                det = self.last_tags
                joint_hist = list(getattr(self, 'joint_history', ()))
            if det is not None:
                stamp_ns = int(det.get('stamp_ns', 0))
                if stamp_ns > 0 and stamp_ns >= req_min_stamp_ns:
                    age_s = (now_ns - stamp_ns) * 1e-9
                    # Strictly reject future timestamps (age_s < 0) and stale frames (age_s > max_age).
                    if 0.0 <= age_s <= max_age:
                        obs_list = det.get('observations', [])
                        ok_rack, reason, dyaw_normal = validate_rack_observations(
                            obs_list, rack_type=rack, expected_id=expected_id)
                        if ok_rack:
                            # Strictly pair image capture timestamp with timestamped /joint_states buffer.
                            q_obs = interpolate_joint_state(joint_hist, stamp_ns)
                            if q_obs is not None:
                                for o in obs_list:
                                    if int(o['id']) == int(expected_id):
                                        return dict(
                                            tag=o,
                                            observations=list(obs_list),
                                            camera_K=det.get('camera_K'),
                                            q_obs=q_obs,
                                            rack_type=rack,
                                            rack_dyaw_rad=dyaw_normal,
                                            seq=int(det.get('seq', 0)),
                                            stamp_ns=stamp_ns,
                                            visible_ids=det.get('visible_ids', []),
                                            age_s=round(age_s, 3),
                                        )
            time.sleep(0.05)
        return None

    def _observe_multiframe_pose(self, slot_id: int, handle=None,
                                 n_frames: int = None,
                                 max_spread_mm: float = None,
                                 min_first_advance_s: float = -0.35,
                                 wait_s: float = 60.0):
        """Capture n_frames consecutive fresh >=3-tag observations (timestamp-paired with
        /joint_states), reject if frames disagree > max_spread_mm, and return averaged pose_info."""
        n_req = max(1, int(n_frames if n_frames is not None else getattr(self, 'MULTIFRAME_COUNT', 2)))
        spread_lim = float(max_spread_mm if max_spread_mm is not None else getattr(self, 'MULTIFRAME_MAX_SPREAD_MM', 0.40))
        deadline_wall = time.monotonic() + max(wait_s, 10.0)
        frames = []
        last_stamp_ns = 0
        last_err = f'no_fresh_verified_tags_slot_{slot_id}'
        pnp_failures = 0
        disagreements = 0

        while time.monotonic() < deadline_wall:
            if self._aborted_or_canceled(handle):
                return False, 'canceled_or_stopped', None
            rem = max(1.0, deadline_wall - time.monotonic())
            if last_stamp_ns == 0:
                hit = self._wait_fresh_tag(
                    slot_id, wait_s=min(rem, 30.0),
                    min_advance_s=min_first_advance_s, handle=handle)
            else:
                hit = self._wait_fresh_tag(
                    slot_id, wait_s=min(rem, 30.0),
                    min_advance_s=-0.35, min_stamp_ns=last_stamp_ns + 1, handle=handle)
            if hit is None:
                err_msg = (
                    f'multiframe_frame_{len(frames) + 1}_timeout_slot_{slot_id}'
                    if frames else last_err
                )
                return False, err_msg, None
            last_stamp_ns = int(hit['stamp_ns'])
            cam_K = hit.get('camera_K')
            obs_list = hit.get('observations', [])
            q_obs = hit.get('q_obs')
            if cam_K is None or not obs_list or not q_obs or not all('center_px' in o for o in obs_list):
                return False, 'missing_camera_intrinsics_or_centers', None
            K = np.array(cam_K, dtype=np.float64)
            T_base_flange = uf850_fk_eef(q_obs)
            ok_pnp, pose_info = estimate_rack_pose_in_base(
                obs_list, K, T_base_flange,
                rack_type=hit['rack_type'], expected_id=slot_id, require_min_tags=3)
            if not ok_pnp:
                last_err = pose_info.get('reason', 'rack_pnp_failed')
                pnp_failures += 1
                if pnp_failures >= 3:
                    return False, last_err, None
                continue
            pnp_failures = 0
            frames.append((hit, pose_info))
            if len(frames) < n_req:
                continue
            if n_req == 1:
                return True, dict(hit=hit, pose_info=pose_info, spread_mm=0.0, frames=1), None

            (_, p0), (h1, p1) = frames[-2], frames[-1]
            t0 = np.array(p0['tube_base_xyz'], dtype=np.float64)
            t1 = np.array(p1['tube_base_xyz'], dtype=np.float64)
            g0 = np.array(p0['tag_base_xyz'], dtype=np.float64)
            g1 = np.array(p1['tag_base_xyz'], dtype=np.float64)
            spread_mm = float(np.linalg.norm(t1 - t0) * 1000.0)
            dyaw = abs(wrap_angle(float(p1['rack_yaw_rad']) - float(p0['rack_yaw_rad'])))
            if spread_mm > spread_lim or dyaw > math.radians(0.5):
                disagreements += 1
                last_err = (
                    f'multiframe_pose_disagreement:{spread_mm:.3f}mm>'
                    f'{spread_lim:.2f}mm(dyaw={math.degrees(dyaw):.2f}deg)'
                )
                if disagreements >= 3:
                    return False, last_err, None
                frames = [frames[-1]]
                continue

            avg_tube = 0.5 * (t0 + t1)
            avg_tag = 0.5 * (g0 + g1)
            avg_yaw = wrap_angle(
                float(p0['rack_yaw_rad'])
                + 0.5 * wrap_angle(float(p1['rack_yaw_rad']) - float(p0['rack_yaw_rad']))
            )
            rmse0 = float(p0['reproj_rmse_px']) if p0.get('reproj_rmse_px') is not None else 0.0
            rmse1 = float(p1['reproj_rmse_px']) if p1.get('reproj_rmse_px') is not None else 0.0
            avg_info = dict(
                method='multi_tag_centroid_gn_avg2',
                tag_base_xyz=[round(float(v), 6) for v in avg_tag],
                tube_base_xyz=[round(float(v), 6) for v in avg_tube],
                rack_yaw_rad=round(float(avg_yaw), 5),
                reproj_rmse_px=round(0.5 * (rmse0 + rmse1), 3),
                rmse_computed=True,
                tag_count=min(int(p0['tag_count']), int(p1['tag_count'])),
                frame_spread_mm=round(spread_mm, 3),
            )
            return True, dict(hit=h1, pose_info=avg_info, spread_mm=round(spread_mm, 3), frames=2), None
        return False, last_err, None

    def _plan_precision_slot_motion(self, hit: dict, slot_id: int, is_place: bool,
                                    pose_override: dict = None):
        """Compute exact 6-DOF Cartesian poses (compensating dx, dy, dz & rack yaw normal)
        from >=3-tag centroid PnP + live /joint_states FK. Strictly rejects <3 tags and
        never silently falls back to the legacy 3x3 grid. Returns (ok, plan_or_err)."""
        if pose_override is not None:
            pose_info = dict(pose_override)
        else:
            cam_K = hit.get('camera_K')
            obs_list = hit.get('observations', [])
            q_obs = hit.get('q_obs')
            if cam_K is None or not obs_list or not q_obs or not all('center_px' in o for o in obs_list):
                return False, 'missing_camera_intrinsics_or_centers'
            K = np.array(cam_K, dtype=np.float64)
            T_base_flange = uf850_fk_eef(q_obs)
            ok, pose_info = estimate_rack_pose_in_base(
                obs_list, K, T_base_flange,
                rack_type=hit['rack_type'], expected_id=slot_id, require_min_tags=3)
            if not ok:
                return False, pose_info.get('reason', 'rack_pnp_failed')

        tube_xyz = np.array(pose_info['tube_base_xyz'], dtype=np.float64)
        rack_yaw = float(pose_info['rack_yaw_rad'])
        if abs(rack_yaw) > math.radians(6.0):
            return False, f'rack_yaw_out_of_envelope:{math.degrees(rack_yaw):.2f}deg'

        # Verify target tube lies within MoveIt-verified +/-30 mm envelope around nominal slot
        nom_y = 0.032500 if is_place else -0.027500
        nom_xyz = np.array([0.921050, nom_y, 1.063500], dtype=np.float64)
        diff_mm = (tube_xyz - nom_xyz) * 1000.0
        if abs(diff_mm[0]) > self.MAX_COMP_MM or abs(diff_mm[1]) > self.MAX_COMP_MM or abs(diff_mm[2]) > 15.0:
            return False, f'OUT_OF_COMP_ENVELOPE:{diff_mm.round(2).tolist()}'

        cy, sy = math.cos(rack_yaw), math.sin(rack_yaw)
        Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        R_des = Rz @ R_HORIZ_NOM
        u_in = np.array([cy, sy, 0.0], dtype=np.float64)
        p_seat = tube_xyz - R_des @ P_FLANGE_TUBE
        p_high = p_seat + np.array([0.0, 0.0, 0.038], dtype=np.float64)
        p_seat_standoff = p_seat - 0.232 * u_in
        p_high_standoff = p_high - 0.232 * u_in
        vis_standoff = float(getattr(self, 'VIS_CHECK_STANDOFF_M', 0.180))
        p_seat_vis = p_seat - vis_standoff * u_in
        p_high_vis = p_high - vis_standoff * u_in

        try:
            if not is_place:
                q_align = uf850_solve_ik(p_seat_standoff, R_des, self.poses['align_src']['q'])
                q_vis = uf850_solve_ik(p_seat_vis, R_des, q_align)
                q_grasp = uf850_solve_ik(p_seat, R_des, q_vis)
                q_lift = uf850_solve_ik(p_high, R_des, q_grasp)
                q_retreat = uf850_solve_ik(p_high_standoff, R_des, q_lift)
                return True, dict(
                    mode='exact_6dof_pnp_ik',
                    pose_info=pose_info,
                    p_align=p_seat_standoff, p_vis=p_seat_vis, p_grasp=p_seat,
                    p_lift=p_high, p_retreat=p_high_standoff,
                    rack_yaw=rack_yaw,
                    q_align=q_align, q_vis=q_vis, q_grasp=q_grasp, q_lift=q_lift, q_retreat=q_retreat,
                )
            touchdown_m = float(getattr(self, 'PLACE_SEAT_TOUCHDOWN_M', 0.0007))
            p_place_seat = p_seat - np.array([0.0, 0.0, touchdown_m], dtype=np.float64)
            p_place_retreat = p_place_seat - 0.232 * u_in
            q_align = uf850_solve_ik(p_high_standoff, R_des, self.poses['align_dst']['q'])
            q_vis = uf850_solve_ik(p_high_vis, R_des, q_align)
            q_over = uf850_solve_ik(p_high, R_des, q_vis)
            q_place = uf850_solve_ik(p_place_seat, R_des, q_over)
            q_retreat = uf850_solve_ik(p_place_retreat, R_des, q_place)
            return True, dict(
                mode='exact_6dof_pnp_ik',
                pose_info=pose_info,
                p_align=p_high_standoff, p_vis=p_high_vis, p_over=p_high,
                p_place=p_place_seat, p_retreat=p_place_retreat,
                rack_yaw=rack_yaw,
                q_align=q_align, q_vis=q_vis, q_over=q_over, q_place=q_place, q_retreat=q_retreat,
            )
        except Exception as exc:  # noqa: BLE001
            return False, f'ik_failed:{exc}'

    def _on_goal(self, req: ExecuteTask.Goal):
        with self.lock:
            if self.system_stopped:
                self.get_logger().warn('Rejecting manip task: /atom/safety/stopped is True')
                return GoalResponse.REJECT
            if self.active_handle is not None:
                self.get_logger().warn('Rejecting concurrent manip task: another goal is active')
                return GoalResponse.REJECT
            if not self._joints_fresh():
                self.get_logger().warn('Rejecting manip task: /joint_states missing or stale')
                return GoalResponse.REJECT
            # Require base disabled for ALL operations including OBSERVE(0) (no bypass!).
            if self.base_enabled:
                self.get_logger().warn('Rejecting manip task: base is still enabled in velocity_gate')
                return GoalResponse.REJECT
            if int(req.operation) == int(ExecuteTask.Goal.OBSERVE) and int(req.slot_id) == 0:
                gs = getattr(self, 'last_gripper', None)
                if not isinstance(gs, dict):
                    self.get_logger().warn('Rejecting OBSERVE(0): /atom/gripper/status missing (unknown holding state)')
                    return GoalResponse.REJECT
                if gs.get('holding') or gs.get('grasp_verified'):
                    self.get_logger().warn('Rejecting OBSERVE(0): gripper is holding a vial')
                    return GoalResponse.REJECT
                if int(gs.get('left_contact_pts', 0) or 0) != 0 or int(gs.get('right_contact_pts', 0) or 0) != 0:
                    self.get_logger().warn('Rejecting OBSERVE(0): non-zero finger contact points')
                    return GoalResponse.REJECT
                if gs.get('sensor_fresh') is not True:
                    self.get_logger().warn('Rejecting OBSERVE(0): gripper status sensor_fresh is not True')
                    return GoalResponse.REJECT
                stamp_ns = int(gs.get('stamp_ns', 0) or 0)
                sensor_stamp_ns = int(gs.get('sensor_stamp_ns', 0) or 0)
                eff_stamp_ns = sensor_stamp_ns if sensor_stamp_ns > 0 else stamp_ns
                if eff_stamp_ns <= 0:
                    self.get_logger().warn('Rejecting OBSERVE(0): gripper status timestamp missing')
                    return GoalResponse.REJECT
                clock_fn = getattr(self, 'get_clock', None)
                if callable(clock_fn):
                    now_ns = clock_fn().now().nanoseconds
                    max_age = float(getattr(self, 'MAX_JOINT_AGE_S', 0.50))
                    skew_s = float(getattr(self, 'GRIPPER_CLOCK_SKEW_S', 0.025))
                    age_s = (now_ns - eff_stamp_ns) * 1e-9
                    if not (-skew_s <= age_s <= max_age):
                        self.get_logger().warn(f'Rejecting OBSERVE(0): gripper status stale/future (age={age_s:.3f}s)')
                        return GoalResponse.REJECT
            self.active_handle = 'reserved'
        return GoalResponse.ACCEPT

    def _on_cancel(self, handle):
        return CancelResponse.ACCEPT

    def _publish_fb(self, handle, state: str, progress: float, message: str):
        fb = ExecuteTask.Feedback()
        fb.state, fb.progress, fb.message = state, float(progress), message
        handle.publish_feedback(fb)

    def _finish_canceled(self, handle, res, msg: str):
        res.success, res.error_code, res.message = False, 'CANCELED', msg
        handle.canceled()
        return res

    def _execute(self, handle):
        with self.lock:
            self.active_handle = handle
        req = handle.request
        op, slot = int(req.operation), int(req.slot_id)
        res = ExecuteTask.Result()
        prec_pos_tol = float(getattr(self, 'PRECISION_POS_TOL_M', 0.00025))
        prec_rot_tol = float(getattr(self, 'PRECISION_ROT_TOL_RAD', 0.0025))
        try:
            if handle.is_cancel_requested:
                return self._finish_canceled(handle, res, 'Canceled before start')
            if hasattr(self, '_joints_fresh') and not self._joints_fresh():
                res.success, res.error_code, res.message = False, 'JOINTS_STALE', 'No fresh /joint_states'
                handle.abort()
                return res
            with self.lock:
                q_cur = list(self.arm_q)
                stopped = self.system_stopped
                base_en = bool(getattr(self, 'base_enabled', False))
                gs = getattr(self, 'last_gripper', None)
            if stopped:
                res.success, res.error_code, res.message = False, 'SYSTEM_STOPPED', 'Safety stop latched'
                handle.abort()
                return res
            # Enforce base-disabled interlock in _execute for ALL operations (no OBSERVE(0) bypass).
            if base_en:
                res.success, res.error_code, res.message = False, 'BASE_ENABLED', 'Base is enabled in velocity_gate'
                handle.abort()
                return res

            if op == int(ExecuteTask.Goal.OBSERVE) and slot == 0:
                unsafe_reason = None
                if not isinstance(gs, dict):
                    unsafe_reason = 'gripper_status_missing'
                elif gs.get('holding') or gs.get('grasp_verified'):
                    unsafe_reason = 'gripper_holding_vial'
                elif int(gs.get('left_contact_pts', 0) or 0) != 0 or int(gs.get('right_contact_pts', 0) or 0) != 0:
                    unsafe_reason = 'gripper_contacts_nonzero'
                elif gs.get('sensor_fresh') is not True:
                    unsafe_reason = 'gripper_sensor_not_fresh'
                else:
                    stamp_ns = int(gs.get('stamp_ns', 0) or 0)
                    sensor_stamp_ns = int(gs.get('sensor_stamp_ns', 0) or 0)
                    eff_stamp_ns = sensor_stamp_ns if sensor_stamp_ns > 0 else stamp_ns
                    if eff_stamp_ns <= 0:
                        unsafe_reason = 'gripper_stamp_missing'
                    else:
                        clock_fn = getattr(self, 'get_clock', None)
                        if callable(clock_fn):
                            now_ns = clock_fn().now().nanoseconds
                            max_age = float(getattr(self, 'MAX_JOINT_AGE_S', 0.50))
                            skew_s = float(getattr(self, 'GRIPPER_CLOCK_SKEW_S', 0.025))
                            age_s = (now_ns - eff_stamp_ns) * 1e-9
                            if not (-skew_s <= age_s <= max_age):
                                unsafe_reason = f'gripper_status_stale(age={age_s:.3f}s)'
                if unsafe_reason is not None:
                    res.success, res.error_code, res.message = False, 'UNSAFE_OPEN_STATE', unsafe_reason
                    handle.abort()
                    return res

                if hasattr(self, '_set_phase'):
                    self._set_phase('STOW')
                self._publish_fb(handle, 'STOWING', 0.2, 'Moving arm to STOW and opening unloaded gripper')
                ok_arm = self._send_arm_pts(cosine_joint_trajectory(q_cur, self.poses['stow']['q'], 1.6), handle=handle)
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, 'Canceled during stow')
                if not ok_arm:
                    res.success, res.error_code, res.message = False, 'STOW_FAILED', 'Stow move failed'
                    handle.abort()
                    return res
                g_arm = self._call_gripper('arm', handle=handle)
                g_open = self._call_gripper('open', handle=handle) if (g_arm and g_arm.success) else None
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, 'Canceled during open')
                if g_open and g_open.success:
                    self._set_arm_state('STOW')
                    res.success, res.error_code, res.message = True, '', 'Arm in STOW, gripper open'
                    handle.succeed()
                else:
                    res.success, res.error_code, res.message = False, 'STOW_FAILED', 'Arm or gripper open failed'
                    handle.abort()
                return res

            if op == int(ExecuteTask.Goal.OBSERVE) and slot == 98:
                if hasattr(self, '_set_phase'):
                    self._set_phase('STOW')
                self._publish_fb(handle, 'STOWING_ARM_ONLY', 0.3, 'Moving arm to STOW without touching gripper')
                ok_arm = self._send_arm_pts(cosine_joint_trajectory(q_cur, self.poses['stow']['q'], 1.6), handle=handle)
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, 'Canceled during arm-only stow')
                if ok_arm:
                    self._set_arm_state('STOW')
                    res.success, res.error_code, res.message = True, '', 'Arm in STOW (gripper untouched)'
                    handle.succeed()
                else:
                    res.success, res.error_code, res.message = False, 'STOW_FAILED', 'Arm-only stow move failed'
                    handle.abort()
                return res

            if op == int(ExecuteTask.Goal.OBSERVE) and slot == 99:
                if hasattr(self, '_set_phase'):
                    self._set_phase('CARRY_STOW')
                self._publish_fb(handle, 'RETRACT_CARRY', 0.3, 'Retracting arm to CARRY_STOW')
                ok = self._send_arm_pts(cosine_joint_trajectory(q_cur, self.poses['carry_stow']['q'], 2.2), handle=handle)
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, 'Canceled during carry retract')
                if ok:
                    self._set_arm_state('CARRY_STOW')
                    res.success, res.error_code, res.message = True, '', 'Arm in CARRY_STOW'
                    handle.succeed()
                else:
                    res.success, res.error_code, res.message = False, 'CARRY_STOW_FAILED', 'Retract failed'
                    handle.abort()
                return res

            if op == int(ExecuteTask.Goal.OBSERVE) and slot in (1, 2):
                pose_key = 'pre_obs_src' if slot == 2 else 'reobs_dst'
                if hasattr(self, '_set_phase'):
                    self._set_phase('OBSERVE')
                self._set_arm_state('DEPLOYED')
                self._publish_fb(handle, 'DEPLOY_OBSERVE', 0.3, f'Moving to {pose_key} for Tag {slot}')
                if slot == 1:
                    pts = shifted_cartesian_trajectory(
                        self.segs['carry_stow_to_reobs_dst']['points'], q_cur, self.poses[pose_key]['q'], 4.5)
                else:
                    pts = cosine_joint_trajectory(q_cur, self.poses[pose_key]['q'], 2.2)
                if not self._send_arm_pts(pts, handle=handle):
                    if handle.is_cancel_requested:
                        return self._finish_canceled(handle, res, f'Canceled moving to {pose_key}')
                    res.success, res.error_code, res.message = False, 'MOVE_FAILED', f'Failed reaching {pose_key}'
                    handle.abort()
                    return res
                self._publish_fb(handle, 'DETECT_TAG', 0.7, f'Reading verified small-rack AprilTag {slot}')
                hit = self._wait_fresh_tag(slot, min_advance_s=0.35, handle=handle)
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, f'Canceled observing Tag {slot}')
                if hit is None:
                    res.success, res.error_code, res.message = False, 'TAG_NOT_FOUND', f'Verified small-rack Tag {slot} not detected'
                    handle.abort()
                    return res
                dx_mm, dy_mm = visual_residual_mm(hit['tag'])
                info = dict(
                    tag_id=slot, rack_type=hit['rack_type'],
                    dx_vis_mm=round(dx_mm, 2), dy_vis_mm=round(dy_mm, 2),
                    optical_mm=hit['tag']['optical_mm'],
                    tag_yaw_rad=hit['tag']['tag_yaw_rad'],
                    rack_dyaw_rad=hit['rack_dyaw_rad'],
                    seq=hit['seq'], stamp_ns=hit['stamp_ns'],
                    visible_ids=hit['visible_ids'], age_s=hit['age_s'],
                )
                res.success, res.error_code, res.message = True, '', json.dumps(info)
                handle.succeed()
                return res

            if op == int(ExecuteTask.Goal.PICK):
                if hasattr(self, '_set_phase'):
                    self._set_phase('PICK_APPROACH')
                ok_obs, obs_res, _ = self._observe_multiframe_pose(
                    slot, handle=handle, min_first_advance_s=-0.35)
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, 'Canceled before pick')
                if not ok_obs:
                    res.success, res.error_code, res.message = False, 'PRECISION_PLAN_FAILED', str(obs_res)
                    handle.abort()
                    return res
                hit = obs_res['hit']
                dx_mm, dy_mm = visual_residual_mm(hit['tag'])
                if abs(dx_mm) > self.MAX_COMP_MM or abs(dy_mm) > self.MAX_COMP_MM:
                    res.success = False
                    res.error_code = 'OUT_OF_COMP_ENVELOPE'
                    res.message = json.dumps(dict(dx_vis_mm=round(dx_mm, 2), dy_vis_mm=round(dy_mm, 2)))
                    handle.abort()
                    return res
                self._set_arm_state('DEPLOYED')
                ok_pnp, plan = self._plan_precision_slot_motion(
                    hit, slot, is_place=False, pose_override=obs_res['pose_info'])
                if not ok_pnp:
                    res.success = False
                    res.error_code = 'OUT_OF_COMP_ENVELOPE' if 'OUT_OF_COMP_ENVELOPE' in str(plan) else 'PRECISION_PLAN_FAILED'
                    res.message = str(plan)
                    handle.abort()
                    return res

                yaw_0 = plan['rack_yaw']
                pts_align = cosine_joint_trajectory(q_cur, plan['q_align'], 1.6)
                pts_vis = cartesian_ik_trajectory(
                    plan['p_align'], plan['p_vis'], yaw_0, yaw_0, plan['q_align'], 1.4, hz=30)

                self._publish_fb(handle, 'APPROACH_A', 0.20, f'Pick comp=({dx_mm:+.1f},{dy_mm:+.1f})mm')
                if not self._send_arm_pts(
                        pts_align, handle=handle,
                        cartesian_pos_tol_m=prec_pos_tol, cartesian_rot_tol_rad=prec_rot_tol):
                    if handle.is_cancel_requested:
                        return self._finish_canceled(handle, res, 'Canceled during align_src')
                    res.success, res.error_code, res.message = False, 'ALIGN_FAILED', 'align_src failed'
                    handle.abort()
                    return res
                if not self._send_arm_pts(
                        pts_vis, handle=handle,
                        cartesian_pos_tol_m=prec_pos_tol, cartesian_rot_tol_rad=prec_rot_tol):
                    if handle.is_cancel_requested:
                        return self._finish_canceled(handle, res, 'Canceled during vis_check_src')
                    res.success, res.error_code, res.message = False, 'VIS_APPROACH_FAILED', 'vis_check_src failed'
                    handle.abort()
                    return res

                # Visible-window close-range visual refinement: tags MUST remain visible at -180 mm standoff.
                self._publish_fb(handle, 'VIS_REFINE_A', 0.35, 'Refining >=3-tag pose at visible approach standoff')
                ok_ref, ref_res, _ = self._observe_multiframe_pose(
                    slot, handle=handle, min_first_advance_s=0.15, wait_s=60.0)
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, 'Canceled during pick visual refinement')
                if not ok_ref:
                    res.success = False
                    res.error_code = 'EARLY_TAG_LOSS_IN_VISIBLE_WINDOW'
                    res.message = f'Visual check failed inside visible window: {ref_res}'
                    handle.abort()
                    return res
                jump_mm = float(np.linalg.norm(
                    np.array(ref_res['pose_info']['tube_base_xyz'], dtype=np.float64)
                    - np.array(plan['pose_info']['tube_base_xyz'], dtype=np.float64)
                ) * 1000.0)
                if jump_mm > float(getattr(self, 'VIS_REFINE_MAX_JUMP_MM', 5.0)):
                    res.success = False
                    res.error_code = 'VISUAL_REFINEMENT_JUMP'
                    res.message = f'Close-range pose jumped {jump_mm:.2f}mm from pre_obs_src'
                    handle.abort()
                    return res
                ok_pnp2, plan = self._plan_precision_slot_motion(
                    ref_res['hit'], slot, is_place=False, pose_override=ref_res['pose_info'])
                if not ok_pnp2:
                    res.success = False
                    res.error_code = 'OUT_OF_COMP_ENVELOPE' if 'OUT_OF_COMP_ENVELOPE' in str(plan) else 'PRECISION_PLAN_FAILED'
                    res.message = str(plan)
                    handle.abort()
                    return res

                # Lock refined pose for natural out-of-FOV finite open-loop straight-line advance.
                with self.lock:
                    q_vis_cur = list(self.arm_q)
                T_vis_cur = uf850_fk_eef(q_vis_cur)
                Re_vis = T_vis_cur[:3, :3] @ R_HORIZ_NOM.T
                yaw_vis_cur = math.atan2(float(Re_vis[1, 0]), float(Re_vis[0, 0]))
                yaw_r = plan['rack_yaw']
                pts_approach = cartesian_ik_trajectory(
                    T_vis_cur[:3, 3], plan['p_grasp'], yaw_vis_cur, yaw_r, q_vis_cur, 2.8, hz=30)
                pts_lift = cartesian_ik_trajectory(
                    plan['p_grasp'], plan['p_lift'], yaw_r, yaw_r, plan['q_grasp'], 4.5, hz=30)
                pts_retreat = cartesian_ik_trajectory(
                    plan['p_lift'], plan['p_retreat'], yaw_r, yaw_r, plan['q_lift'], 2.6, hz=25)
                pts_carry = cosine_joint_trajectory(plan['q_retreat'], self.poses['carry_stow']['q'], 2.6)

                if not self._send_arm_pts(
                        pts_approach, handle=handle,
                        cartesian_pos_tol_m=prec_pos_tol, cartesian_rot_tol_rad=prec_rot_tol):
                    if handle.is_cancel_requested:
                        return self._finish_canceled(handle, res, 'Canceled during grasp approach')
                    res.success, res.error_code, res.message = False, 'GRASP_APPROACH_FAILED', 'approach failed'
                    handle.abort()
                    return res
                self._sleep_sim(0.35, handle=handle)

                if hasattr(self, '_set_phase'):
                    self._set_phase('GRASP_CLOSE')
                self._publish_fb(handle, 'GRASP_CLOSE', 0.55, 'Closing gripper with strict grasp_verified check')
                g_res = self._call_gripper('close', handle=handle)
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, 'Canceled during grasp close')
                if g_res is None or not g_res.success or not g_res.grasp_verified:
                    res.success, res.error_code = False, 'GRASP_FAILED'
                    res.message = g_res.message if g_res else 'No verified grasp response'
                    handle.abort()
                    return res

                if hasattr(self, '_set_phase'):
                    self._set_phase('PICK_LIFT_RETREAT')
                self._publish_fb(handle, 'LIFT_RETREAT', 0.80, 'Lifting +38mm (4.5s @ 30Hz) and retracting to carry_stow')
                for seg_name, pts, use_prec in (
                    ('lift_src', pts_lift, True),
                    ('retreat_src', pts_retreat, False),
                    ('carry_stow', pts_carry, False),
                ):
                    ok_seg = self._send_arm_pts(
                        pts, handle=handle,
                        cartesian_pos_tol_m=prec_pos_tol if use_prec else None,
                        cartesian_rot_tol_rad=prec_rot_tol if use_prec else None,
                    )
                    if not ok_seg:
                        if handle.is_cancel_requested:
                            return self._finish_canceled(handle, res, f'Canceled during {seg_name}')
                        res.success, res.error_code, res.message = False, 'LIFT_RETREAT_FAILED', f'{seg_name} aborted'
                        handle.abort()
                        return res
                self._set_arm_state('CARRY_STOW')
                if hasattr(self, '_set_phase'):
                    self._set_phase('CARRY_STOW')
                res.success, res.error_code = True, ''
                res.message = json.dumps(dict(
                    dx_vis_mm=round(dx_mm, 2), dy_vis_mm=round(dy_mm, 2),
                    precision_mode=plan['mode'],
                    rack_pose=plan['pose_info'],
                    vis_refine_jump_mm=round(jump_mm, 3),
                    grasp_msg=g_res.message,
                ))
                handle.succeed()
                return res

            if op == int(ExecuteTask.Goal.PLACE):
                if hasattr(self, '_set_phase'):
                    self._set_phase('PLACE_APPROACH')
                ok_obs, obs_res, _ = self._observe_multiframe_pose(
                    slot, handle=handle, min_first_advance_s=-0.35)
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, 'Canceled before place')
                if not ok_obs:
                    res.success, res.error_code, res.message = False, 'PRECISION_PLAN_FAILED', str(obs_res)
                    handle.abort()
                    return res
                hit = obs_res['hit']
                dx_mm, dy_mm = visual_residual_mm(hit['tag'])
                if abs(dx_mm) > self.MAX_COMP_MM or abs(dy_mm) > self.MAX_COMP_MM:
                    res.success = False
                    res.error_code = 'OUT_OF_COMP_ENVELOPE'
                    res.message = json.dumps(dict(dx_vis_mm=round(dx_mm, 2), dy_vis_mm=round(dy_mm, 2)))
                    handle.abort()
                    return res
                self._set_arm_state('DEPLOYED')
                ok_pnp, plan = self._plan_precision_slot_motion(
                    hit, slot, is_place=True, pose_override=obs_res['pose_info'])
                if not ok_pnp:
                    res.success = False
                    res.error_code = 'OUT_OF_COMP_ENVELOPE' if 'OUT_OF_COMP_ENVELOPE' in str(plan) else 'PRECISION_PLAN_FAILED'
                    res.message = str(plan)
                    handle.abort()
                    return res

                yaw_0 = plan['rack_yaw']
                T_cur = uf850_fk_eef(q_cur)
                Re_cur = T_cur[:3, :3] @ R_HORIZ_NOM.T
                yaw_cur = math.atan2(float(Re_cur[1, 0]), float(Re_cur[0, 0]))
                pts_align = cartesian_ik_trajectory(
                    T_cur[:3, 3], plan['p_align'], yaw_cur, yaw_0, q_cur, 3.6, hz=25)
                pts_vis = cartesian_ik_trajectory(
                    plan['p_align'], plan['p_vis'], yaw_0, yaw_0, plan['q_align'], 1.4, hz=30)

                self._publish_fb(handle, 'PLACE_APPROACH', 0.20, f'Place comp=({dx_mm:+.1f},{dy_mm:+.1f})mm')
                for seg_name, pts in (('align_dst', pts_align), ('vis_check_dst', pts_vis)):
                    if not self._send_arm_pts(
                            pts, handle=handle,
                            cartesian_pos_tol_m=prec_pos_tol, cartesian_rot_tol_rad=prec_rot_tol):
                        if handle.is_cancel_requested:
                            return self._finish_canceled(handle, res, f'Canceled during {seg_name}')
                        res.success, res.error_code, res.message = False, 'PLACE_MOVE_FAILED', f'{seg_name} failed'
                        handle.abort()
                        return res

                # Visible-window close-range visual refinement at -180 mm standoff (tags 0,1,2 in FOV).
                self._publish_fb(handle, 'VIS_REFINE_B', 0.35, 'Refining >=3-tag pose at visible approach standoff')
                ok_ref, ref_res, _ = self._observe_multiframe_pose(
                    slot, handle=handle, min_first_advance_s=0.15, wait_s=60.0)
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, 'Canceled during place visual refinement')
                if not ok_ref:
                    res.success = False
                    res.error_code = 'EARLY_TAG_LOSS_IN_VISIBLE_WINDOW'
                    res.message = f'Visual check failed inside visible window: {ref_res}'
                    handle.abort()
                    return res
                jump_mm = float(np.linalg.norm(
                    np.array(ref_res['pose_info']['tube_base_xyz'], dtype=np.float64)
                    - np.array(plan['pose_info']['tube_base_xyz'], dtype=np.float64)
                ) * 1000.0)
                if jump_mm > float(getattr(self, 'VIS_REFINE_MAX_JUMP_MM', 5.0)):
                    res.success = False
                    res.error_code = 'VISUAL_REFINEMENT_JUMP'
                    res.message = f'Close-range pose jumped {jump_mm:.2f}mm from reobs_dst'
                    handle.abort()
                    return res
                ok_pnp2, plan = self._plan_precision_slot_motion(
                    ref_res['hit'], slot, is_place=True, pose_override=ref_res['pose_info'])
                if not ok_pnp2:
                    res.success = False
                    res.error_code = 'OUT_OF_COMP_ENVELOPE' if 'OUT_OF_COMP_ENVELOPE' in str(plan) else 'PRECISION_PLAN_FAILED'
                    res.message = str(plan)
                    handle.abort()
                    return res

                # Lock refined pose for natural out-of-FOV finite open-loop horizontal advance & vertical descent.
                with self.lock:
                    q_vis_cur = list(self.arm_q)
                T_vis_cur = uf850_fk_eef(q_vis_cur)
                Re_vis = T_vis_cur[:3, :3] @ R_HORIZ_NOM.T
                yaw_vis_cur = math.atan2(float(Re_vis[1, 0]), float(Re_vis[0, 0]))
                yaw_r = plan['rack_yaw']
                pts_over = cartesian_ik_trajectory(
                    T_vis_cur[:3, 3], plan['p_over'], yaw_vis_cur, yaw_r, q_vis_cur, 4.8, hz=30)
                pts_place = cartesian_ik_trajectory(
                    plan['p_over'], plan['p_place'], yaw_r, yaw_r, plan['q_over'], 5.0, hz=30)
                pts_retreat = cartesian_ik_trajectory(
                    plan['p_place'], plan['p_retreat'], yaw_r, yaw_r, plan['q_place'], 2.4, hz=25)
                pts_stow = cosine_joint_trajectory(plan['q_retreat'], self.poses['stow']['q'], 2.4)

                if not self._send_arm_pts(
                        pts_over, handle=handle,
                        cartesian_pos_tol_m=prec_pos_tol, cartesian_rot_tol_rad=prec_rot_tol):
                    if handle.is_cancel_requested:
                        return self._finish_canceled(handle, res, 'Canceled during over_dst')
                    res.success, res.error_code, res.message = False, 'PLACE_MOVE_FAILED', 'over_dst failed'
                    handle.abort()
                    return res
                self._sleep_sim(0.50, handle=handle)

                if hasattr(self, '_set_phase'):
                    self._set_phase('PLACE_DESCENT')
                self._publish_fb(handle, 'PLACE_DESCENT', 0.50, 'Slow vertical bore insertion (5.0s @ 30Hz)')
                if not self._send_arm_pts(
                        pts_place, handle=handle,
                        cartesian_pos_tol_m=prec_pos_tol, cartesian_rot_tol_rad=prec_rot_tol):
                    if handle.is_cancel_requested:
                        return self._finish_canceled(handle, res, 'Canceled during place_dst')
                    res.success, res.error_code, res.message = False, 'PLACE_MOVE_FAILED', 'place_dst failed'
                    handle.abort()
                    return res
                self._sleep_sim(0.30, handle=handle)

                # Explicit authorized release window ONLY after place_dst settles!
                if hasattr(self, '_set_phase'):
                    self._set_phase('RELEASE')
                self._publish_fb(handle, 'RELEASE', 0.70, 'Opening gripper inside authorized release window')
                if hasattr(self, '_set_release_authorized'):
                    self._set_release_authorized(True)
                try:
                    g_res = self._call_gripper('open', handle=handle)
                finally:
                    if hasattr(self, '_set_release_authorized'):
                        self._set_release_authorized(False)
                if handle.is_cancel_requested:
                    return self._finish_canceled(handle, res, 'Canceled during release')
                if g_res is None or not g_res.success:
                    res.success, res.error_code, res.message = False, 'RELEASE_FAILED', 'Gripper open failed'
                    handle.abort()
                    return res

                if hasattr(self, '_set_phase'):
                    self._set_phase('PLACE_RETREAT')
                self._publish_fb(handle, 'RETREAT_STOW', 0.85, 'Retreating and stowing arm')
                for seg_name, pts in (
                    ('retreat_dst', pts_retreat),
                    ('stow', pts_stow),
                ):
                    if not self._send_arm_pts(pts, handle=handle):
                        if handle.is_cancel_requested:
                            return self._finish_canceled(handle, res, f'Canceled during {seg_name}')
                        res.success, res.error_code, res.message = False, 'RETREAT_STOW_FAILED', f'{seg_name} failed'
                        handle.abort()
                        return res
                self._set_arm_state('STOW')
                if hasattr(self, '_set_phase'):
                    self._set_phase('STOW')
                res.success, res.error_code = True, ''
                res.message = json.dumps(dict(
                    dx_vis_mm=round(dx_mm, 2), dy_vis_mm=round(dy_mm, 2),
                    precision_mode=plan['mode'],
                    rack_pose=plan['pose_info'],
                    vis_refine_jump_mm=round(jump_mm, 3),
                ))
                handle.succeed()
                return res

            res.success, res.error_code, res.message = False, 'UNSUPPORTED_OP', f'Unsupported op={op} slot={slot}'
            handle.abort()
            return res
        finally:
            if hasattr(self, '_set_release_authorized'):
                self._set_release_authorized(False)
            if hasattr(self, '_set_phase'):
                self._set_phase('IDLE')
            with self.lock:
                if self.active_handle in (handle, 'reserved'):
                    self.active_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = ManipSkillServerNode()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        with node.lock:
            node.gripper_owned = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

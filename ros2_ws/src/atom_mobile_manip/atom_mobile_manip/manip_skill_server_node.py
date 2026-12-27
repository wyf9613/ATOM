#!/usr/bin/env python3
"""Standard ROS 2 6-DOF manipulation skill server (identical in Sim & Real).

Implements:
  - ActionServer: /atom/manip/execute_task (atom_operator_interfaces/action/ExecuteTask)
      operation=0 (OBSERVE):
        slot_id=0  -> move arm to unloaded STOW & open jaws
        slot_id=99 -> retract arm to loaded CARRY_STOW (holding tube)
        slot_id=2  -> deploy to Station A pre_obs_src & read fresh wrist Tag 2 residual
        slot_id=1  -> deploy to Station B reobs_dst (holding tube) & read fresh wrist Tag 1 residual
      operation=1 (PICK):
        Requires base disabled & fresh Tag 2 (|dx|, |dy| <= 30 mm) -> MoveIt 3x3 compensated
        6-DOF approach -> ControlGripper(close) + bilateral verify -> +38 mm lift -> carry_stow.
      operation=2 (PLACE):
        Requires base disabled & fresh Tag 1 while holding tube -> MoveIt 3x3 compensated
        6-DOF advance & descent -> ControlGripper(open) -> retreat -> stow.

Talks ONLY to standard ROS 2 interfaces (FollowJointTrajectory, ControlGripper, /atom/wrist/tag_detections,
/atom/gripper/status, /atom/base/control_state, /atom/safety/stopped). Zero Gazebo imports.
"""
import json
from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
from atom_operator_interfaces.action import ControlGripper, ExecuteTask
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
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
    cosine_joint_trajectory,
    interp_grid_q,
    shifted_cartesian_trajectory,
    visual_residual_mm,
)


def _wait_future(fut, timeout_s: float):
    ev = threading.Event()
    fut.add_done_callback(lambda _: ev.set())
    if not ev.wait(timeout=timeout_s):
        return None
    return fut.result()


class ManipSkillServerNode(Node):
    MAX_TAG_AGE_S = 1.5
    MAX_COMP_MM = 30.0

    def __init__(self):
        super().__init__('atom_manip_skill_server')
        share = Path(get_package_share_directory('atom_mobile_manip'))
        self.declare_parameter('ik_plan_file', str(share / 'config/ik_plan.json'))
        self.declare_parameter('arm_action_name', '/uf850_traj_controller/follow_joint_trajectory')
        self.declare_parameter('gripper_action_name', '/atom/gripper/control')

        plan = json.loads(Path(self.get_parameter('ik_plan_file').value).read_text())
        self.poses = plan['poses']
        self.segs = plan['segments']
        self.grids = plan['station_b_grid']

        self.lock = threading.RLock()
        self.arm_q = [0.0] * 6
        self.arm_state = 'UNKNOWN'
        self.system_stopped = True
        self.base_enabled = True
        self.last_tags = None
        self.last_gripper = None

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
        self.server = ActionServer(
            self, ExecuteTask, '/atom/manip/execute_task',
            execute_callback=self._execute, goal_callback=self._on_goal,
            cancel_callback=self._on_cancel, callback_group=cb,
        )
        self._set_arm_state('UNKNOWN')
        self.get_logger().info('atom_manip_skill_server ready on /atom/manip/execute_task')

    def _set_arm_state(self, st: str):
        with self.lock:
            self.arm_state = st
        self.arm_state_pub.publish(String(data=st))

    def _on_joints(self, msg: JointState):
        pos_map = dict(zip(msg.name, msg.position))
        if all(j in pos_map for j in ARM_JOINTS):
            with self.lock:
                self.arm_q = [float(pos_map[j]) for j in ARM_JOINTS]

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

    def _send_arm_pts(self, pts, timeout_s: float = 60.0) -> bool:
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
        gh = _wait_future(self.arm_client.send_goal_async(goal), 15.0)
        if gh is None or not gh.accepted:
            return False
        res = _wait_future(gh.get_result_async(), timeout_s)
        return (res is not None and res.status == 4
                and res.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL)

    def _call_gripper(self, command: str, position: int = 2600, timeout_s: float = 40.0):
        if not self.grip_client.wait_for_server(timeout_sec=15.0):
            return None
        goal = ControlGripper.Goal()
        goal.command = command
        goal.control_owner = 'atom_manip_skill_server'
        goal.position = int(position)
        gh = _wait_future(self.grip_client.send_goal_async(goal), 15.0)
        if gh is None or not gh.accepted:
            return None
        res = _wait_future(gh.get_result_async(), timeout_s)
        return res.result if res is not None else None

    def _wait_fresh_tag(self, expected_id: int, wait_s: float = 30.0, min_advance_s: float = 0.5):
        t_req_ns = self.get_clock().now().nanoseconds
        min_stamp_ns = t_req_ns + int(min_advance_s * 1e9)
        deadline_wall = time.monotonic() + max(wait_s, 30.0)
        while time.monotonic() < deadline_wall:
            now_ns = self.get_clock().now().nanoseconds
            with self.lock:
                if self.system_stopped:
                    return None
                det = self.last_tags
            if det is not None:
                stamp_ns = int(det.get('stamp_ns', 0))
                if stamp_ns >= min_stamp_ns:
                    age_s = (now_ns - stamp_ns) * 1e-9
                    if -0.1 <= age_s <= self.MAX_TAG_AGE_S:
                        for o in det.get('observations', []):
                            if o['id'] == expected_id:
                                return dict(tag=o, visible_ids=det.get('visible_ids', []),
                                            age_s=round(max(0.0, age_s), 3))
            time.sleep(0.05)
        return None

    def _on_goal(self, req: ExecuteTask.Goal):
        with self.lock:
            if self.system_stopped:
                self.get_logger().warn('Rejecting manip task: /atom/safety/stopped is True')
                return GoalResponse.REJECT
            # Safe STOW (slot_id=0) allowed during startup; deployment requires base disabled!
            if not (req.operation == ExecuteTask.Goal.OBSERVE and req.slot_id == 0) and self.base_enabled:
                self.get_logger().warn('Rejecting manip deploy: base is still enabled in velocity_gate')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, handle):
        return CancelResponse.ACCEPT

    def _publish_fb(self, handle, state: str, progress: float, message: str):
        fb = ExecuteTask.Feedback()
        fb.state, fb.progress, fb.message = state, float(progress), message
        handle.publish_feedback(fb)

    def _execute(self, handle):
        req = handle.request
        op, slot = int(req.operation), int(req.slot_id)
        res = ExecuteTask.Result()
        with self.lock:
            q_cur = list(self.arm_q)

        if op == ExecuteTask.Goal.OBSERVE and slot == 0:
            self._publish_fb(handle, 'STOWING', 0.2, 'Moving arm to STOW and opening gripper')
            ok_arm = self._send_arm_pts(cosine_joint_trajectory(q_cur, self.poses['stow']['q'], 1.6))
            g_arm = self._call_gripper('arm')
            g_open = self._call_gripper('open') if (g_arm and g_arm.success) else None
            if ok_arm and g_open and g_open.success:
                self._set_arm_state('STOW')
                res.success, res.error_code, res.message = True, '', 'Arm in STOW, gripper open'
                handle.succeed()
            else:
                res.success, res.error_code, res.message = False, 'STOW_FAILED', 'Stow or open failed'
                handle.abort()
            return res

        if op == ExecuteTask.Goal.OBSERVE and slot == 99:
            self._publish_fb(handle, 'RETRACT_CARRY', 0.3, 'Retracting arm to CARRY_STOW')
            ok = self._send_arm_pts(cosine_joint_trajectory(q_cur, self.poses['carry_stow']['q'], 2.2))
            if ok:
                self._set_arm_state('CARRY_STOW')
                res.success, res.error_code, res.message = True, '', 'Arm in CARRY_STOW'
                handle.succeed()
            else:
                res.success, res.error_code, res.message = False, 'CARRY_STOW_FAILED', 'Retract failed'
                handle.abort()
            return res

        if op == ExecuteTask.Goal.OBSERVE and slot in (1, 2):
            pose_key = 'pre_obs_src' if slot == 2 else 'reobs_dst'
            self._set_arm_state('DEPLOYED')
            self._publish_fb(handle, 'DEPLOY_OBSERVE', 0.3, f'Moving to {pose_key} for Tag {slot}')
            if slot == 1:
                pts = shifted_cartesian_trajectory(
                    self.segs['carry_stow_to_reobs_dst']['points'], q_cur, self.poses[pose_key]['q'], 2.4)
            else:
                pts = cosine_joint_trajectory(q_cur, self.poses[pose_key]['q'], 2.2)
            if not self._send_arm_pts(pts):
                res.success, res.error_code, res.message = False, 'MOVE_FAILED', f'Failed reaching {pose_key}'
                handle.abort()
                return res
            self._publish_fb(handle, 'DETECT_TAG', 0.7, f'Reading wrist AprilTag {slot}')
            hit = self._wait_fresh_tag(slot)
            if hit is None:
                res.success, res.error_code, res.message = False, 'TAG_NOT_FOUND', f'Tag {slot} not detected'
                handle.abort()
                return res
            dx_mm, dy_mm = visual_residual_mm(hit['tag'])
            info = dict(
                tag_id=slot, dx_vis_mm=round(dx_mm, 2), dy_vis_mm=round(dy_mm, 2),
                optical_mm=hit['tag']['optical_mm'], tag_yaw_rad=hit['tag']['tag_yaw_rad'],
                visible_ids=hit['visible_ids'], age_s=hit['age_s'],
            )
            res.success, res.error_code, res.message = True, '', json.dumps(info)
            handle.succeed()
            return res

        if op == ExecuteTask.Goal.PICK:
            hit = self._wait_fresh_tag(slot, min_advance_s=-1.0)
            if hit is None:
                res.success, res.error_code, res.message = False, 'TAG_MISSING', f'No fresh Tag {slot}'
                handle.abort()
                return res
            dx_mm, dy_mm = visual_residual_mm(hit['tag'])
            if abs(dx_mm) > self.MAX_COMP_MM or abs(dy_mm) > self.MAX_COMP_MM:
                res.success = False
                res.error_code = 'OUT_OF_COMP_ENVELOPE'
                res.message = json.dumps(dict(dx_vis_mm=round(dx_mm, 2), dy_vis_mm=round(dy_mm, 2)))
                handle.abort()
                return res
            self._set_arm_state('DEPLOYED')
            q_align = interp_grid_q(self.grids['align_src'], dx_mm, dy_mm)
            q_grasp = interp_grid_q(self.grids['grasp_src'], dx_mm, dy_mm)
            q_lift = interp_grid_q(self.grids['lift_src'], dx_mm, dy_mm)
            q_retreat = interp_grid_q(self.grids['retreat_src'], dx_mm, dy_mm)

            self._publish_fb(handle, 'APPROACH_A', 0.25, f'Pick comp=({dx_mm:+.1f},{dy_mm:+.1f})mm')
            if not self._send_arm_pts(cosine_joint_trajectory(self.poses['pre_obs_src']['q'], q_align, 1.0)):
                res.success, res.error_code, res.message = False, 'ALIGN_FAILED', 'align_src failed'
                handle.abort()
                return res
            if not self._send_arm_pts(shifted_cartesian_trajectory(
                    self.segs['align_to_grasp_src']['points'], q_align, q_grasp, 2.8)):
                res.success, res.error_code, res.message = False, 'GRASP_APPROACH_FAILED', 'approach failed'
                handle.abort()
                return res
            self._publish_fb(handle, 'GRASP_CLOSE', 0.55, 'Closing gripper with bilateral check')
            g_res = self._call_gripper('close')
            if g_res is None or not g_res.success or not g_res.grasp_verified:
                res.success, res.error_code = False, 'GRASP_FAILED'
                res.message = g_res.message if g_res else 'No gripper response'
                handle.abort()
                return res
            self._publish_fb(handle, 'LIFT_RETREAT', 0.80, 'Lifting +38mm and retracting to carry_stow')
            ok = (
                self._send_arm_pts(shifted_cartesian_trajectory(
                    self.segs['grasp_to_lift_src']['points'], q_grasp, q_lift, 2.0))
                and self._send_arm_pts(shifted_cartesian_trajectory(
                    self.segs['lift_to_retreat_src']['points'], q_lift, q_retreat, 2.6))
                and self._send_arm_pts(shifted_cartesian_trajectory(
                    self.segs['retreat_to_carry_stow']['points'], q_retreat, self.poses['carry_stow']['q'], 2.6))
            )
            if not ok:
                res.success, res.error_code, res.message = False, 'LIFT_RETREAT_FAILED', 'Lift/retract aborted'
                handle.abort()
                return res
            self._set_arm_state('CARRY_STOW')
            res.success, res.error_code = True, ''
            res.message = json.dumps(dict(dx_vis_mm=round(dx_mm, 2), dy_vis_mm=round(dy_mm, 2),
                                          grasp_msg=g_res.message))
            handle.succeed()
            return res

        if op == ExecuteTask.Goal.PLACE:
            hit = self._wait_fresh_tag(slot, min_advance_s=-1.0)
            if hit is None:
                res.success, res.error_code, res.message = False, 'TAG_MISSING', f'No fresh Tag {slot}'
                handle.abort()
                return res
            dx_mm, dy_mm = visual_residual_mm(hit['tag'])
            if abs(dx_mm) > self.MAX_COMP_MM or abs(dy_mm) > self.MAX_COMP_MM:
                res.success = False
                res.error_code = 'OUT_OF_COMP_ENVELOPE'
                res.message = json.dumps(dict(dx_vis_mm=round(dx_mm, 2), dy_vis_mm=round(dy_mm, 2)))
                handle.abort()
                return res
            self._set_arm_state('DEPLOYED')
            q_align = interp_grid_q(self.grids['align_dst'], dx_mm, dy_mm)
            q_over = interp_grid_q(self.grids['over_dst'], dx_mm, dy_mm)
            q_place = interp_grid_q(self.grids['place_dst'], dx_mm, dy_mm)
            q_retreat = interp_grid_q(self.grids['retreat_dst'], dx_mm, dy_mm)

            self._publish_fb(handle, 'PLACE_DESCENT', 0.35, f'Place comp=({dx_mm:+.1f},{dy_mm:+.1f})mm')
            ok = (
                self._send_arm_pts(cosine_joint_trajectory(self.poses['reobs_dst']['q'], q_align, 1.0))
                and self._send_arm_pts(shifted_cartesian_trajectory(
                    self.segs['align_to_over_dst']['points'], q_align, q_over, 2.6))
                and self._send_arm_pts(shifted_cartesian_trajectory(
                    self.segs['over_to_place_dst']['points'], q_over, q_place, 2.0))
            )
            if not ok:
                res.success, res.error_code, res.message = False, 'PLACE_MOVE_FAILED', 'Place descent failed'
                handle.abort()
                return res
            self._publish_fb(handle, 'RELEASE', 0.65, 'Opening gripper to release tube')
            g_res = self._call_gripper('open')
            if g_res is None or not g_res.success:
                res.success, res.error_code, res.message = False, 'RELEASE_FAILED', 'Gripper open failed'
                handle.abort()
                return res
            self._publish_fb(handle, 'RETREAT_STOW', 0.85, 'Retreating and stowing arm')
            ok = (
                self._send_arm_pts(shifted_cartesian_trajectory(
                    self.segs['place_to_retreat_dst']['points'], q_place, q_retreat, 2.4))
                and self._send_arm_pts(cosine_joint_trajectory(q_retreat, self.poses['stow']['q'], 2.4))
            )
            if not ok:
                res.success, res.error_code, res.message = False, 'RETREAT_STOW_FAILED', 'Retreat/stow failed'
                handle.abort()
                return res
            self._set_arm_state('STOW')
            res.success, res.error_code = True, ''
            res.message = json.dumps(dict(dx_vis_mm=round(dx_mm, 2), dy_vis_mm=round(dy_mm, 2)))
            handle.succeed()
            return res

        res.success, res.error_code, res.message = False, 'UNSUPPORTED_OP', f'Unsupported op={op} slot={slot}'
        handle.abort()
        return res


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
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

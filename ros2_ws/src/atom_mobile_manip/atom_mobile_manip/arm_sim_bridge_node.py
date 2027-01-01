#!/usr/bin/env python3
"""Simulation-only HAL adapter exposing xarm_ros2's FollowJointTrajectory Action for Gazebo DART.

Implements:
  - ActionServer: /uf850_traj_controller/follow_joint_trajectory (control_msgs/FollowJointTrajectory)
Subscribes:
  - /joint_states (sensor_msgs/JointState)
  - /atom/safety/stopped (std_msgs/Bool, TRANSIENT_LOCAL)
Publishes internally to Gazebo:
  - /atom/arm/traj (gz.msgs10.JointTrajectory)

On real hardware (backend:=external), xarm_ros2 directly provides this Action; this node is not launched.
"""
import math
import threading
import time

from control_msgs.action import FollowJointTrajectory
from gz.msgs10.joint_trajectory_pb2 import JointTrajectory as GzJointTrajectory
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from .common import ARM_JOINTS, uf850_fk_eef


def _make_gz_arm_msg(pts):
    msg = GzJointTrajectory()
    for j in ARM_JOINTS:
        msg.joint_names.append(j)
    for t_s, q in pts:
        pt = msg.points.add()
        for v in q:
            pt.positions.append(float(v))
        t_ns = max(0, int(round(float(t_s) * 1e9)))
        pt.time_from_start.sec = t_ns // 1_000_000_000
        pt.time_from_start.nsec = t_ns % 1_000_000_000
    return msg


class ArmSimBridgeNode(Node):
    GOAL_TOL_RAD = 0.005
    SETTLE_TOL_RAD = 0.0005
    WRIST_ROLL_SETTLE_TOL_RAD = 0.003
    SETTLE_POS_TOL_M = 0.00025
    SETTLE_ROT_TOL_RAD = 0.0025
    GOAL_POS_TOL_M = 0.0012
    GOAL_ROT_TOL_RAD = 0.008
    JOINT_STALE_S = 0.50
    GZ_RESAMPLE_HZ = 200.0

    def __init__(self):
        super().__init__('atom_arm_sim_bridge')
        self.declare_parameter('action_name', '/uf850_traj_controller/follow_joint_trajectory')
        self.declare_parameter('gz_topic', '/atom/arm/traj')
        self.declare_parameter('require_safety_clear', True)

        self.lock = threading.RLock()
        self.joint_pos = {j: 0.0 for j in ARM_JOINTS}
        self.joints_seen = False
        self.joints_stamp_ns = 0
        self.system_stopped = bool(self.get_parameter('require_safety_clear').value)
        self.active_handle = None

        self.gz_node = GzNode()
        self.gz_pub = self.gz_node.advertise(self.get_parameter('gz_topic').value, GzJointTrajectory)

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10, callback_group=cb)
        self.create_subscription(Bool, '/atom/safety/stopped', self._on_stop, latched, callback_group=cb)

        self.server = ActionServer(
            self,
            FollowJointTrajectory,
            self.get_parameter('action_name').value,
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=cb,
        )
        self.get_logger().info(f'atom_arm_sim_bridge listening on {self.get_parameter("action_name").value}')

    def _on_joints(self, msg: JointState):
        pos_map = dict(zip(msg.name, msg.position))
        if not all(j in pos_map for j in ARM_JOINTS):
            return
        now_ns = self.get_clock().now().nanoseconds
        with self.lock:
            for j in ARM_JOINTS:
                self.joint_pos[j] = float(pos_map[j])
            self.joints_seen = True
            self.joints_stamp_ns = now_ns

    def _hold_current_pose(self):
        with self.lock:
            if not self.joints_seen:
                return
            q_cur = [self.joint_pos[j] for j in ARM_JOINTS]
        self.gz_pub.publish(_make_gz_arm_msg([(0.0, q_cur), (0.15, q_cur)]))

    def _on_stop(self, msg: Bool):
        with self.lock:
            self.system_stopped = bool(msg.data)
            active = self.active_handle is not None
        if msg.data and active:
            self._hold_current_pose()

    def _on_goal(self, goal_req: FollowJointTrajectory.Goal):
        with self.lock:
            if self.system_stopped or self.active_handle is not None or not self.joints_seen:
                return GoalResponse.REJECT
        traj = goal_req.trajectory
        if set(ARM_JOINTS) - set(traj.joint_names) or not traj.points:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, handle):
        self._hold_current_pose()
        return CancelResponse.ACCEPT

    def _execute(self, handle):
        with self.lock:
            self.active_handle = handle
        res = FollowJointTrajectory.Result()
        try:
            # Strict pre-publish guard: never issue any trajectory if stopped, canceled, or missing feedback.
            with self.lock:
                stopped = self.system_stopped
                seen = self.joints_seen
                q0 = [self.joint_pos[j] for j in ARM_JOINTS]
            if handle.is_cancel_requested:
                handle.canceled()
                res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                res.error_string = 'Canceled before dispatch'
                return res
            if stopped:
                self._hold_current_pose()
                handle.abort()
                res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                res.error_string = 'System software stop latched before dispatch'
                return res
            if not seen:
                handle.abort()
                res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                res.error_string = 'No /joint_states feedback received'
                return res

            traj = handle.request.trajectory
            idx_map = [traj.joint_names.index(j) for j in ARM_JOINTS]
            raw_pts = []
            for pt in traj.points:
                t_s = float(pt.time_from_start.sec) + float(pt.time_from_start.nanosec) * 1e-9
                q = [float(pt.positions[i]) for i in idx_map]
                raw_pts.append((t_s, q))

            # Densely resample to >= 200 Hz (dt <= 5 ms, matching real xArm's internal spline)
            # to eliminate Gazebo JointTrajectoryController ZOH staircase impulses between coarse waypoints.
            resample_hz = float(getattr(self, 'GZ_RESAMPLE_HZ', 200.0))
            max_dt = 1.0 / max(1.0, resample_hz)
            if len(raw_pts) == 1:
                dur = max(0.5, raw_pts[0][0])
                q1 = raw_pts[0][1]
                n = max(12, int(math.ceil(dur / max_dt - 1e-9)))
                pts = [
                    (dur * (i / n),
                     [a + 0.5 * (1.0 - math.cos(math.pi * i / n)) * (b - a) for a, b in zip(q0, q1)])
                    for i in range(n + 1)
                ]
            else:
                pts = [raw_pts[0]]
                for (t_a, q_a), (t_b, q_b) in zip(raw_pts, raw_pts[1:]):
                    dt = t_b - t_a
                    if dt <= 1e-9:
                        if dt >= 0.0:
                            pts[-1] = (t_b, q_b)
                        continue
                    steps = max(1, int(math.ceil(dt / max_dt - 1e-9)))
                    for k in range(1, steps + 1):
                        if k == steps:
                            pts.append((t_b, q_b))
                        else:
                            u = k / steps
                            pts.append((
                                t_a + u * dt,
                                [a + u * (b - a) for a, b in zip(q_a, q_b)],
                            ))
            total_dur = pts[-1][0]
            q_goal = pts[-1][1]

            t0_ns = self.get_clock().now().nanoseconds
            self.gz_pub.publish(_make_gz_arm_msg(pts))

            # Wait in ROS clock (sim time) for genuine goal attainment; abort on timeout/stale/tolerance miss.
            deadline_s = total_dur + 0.50
            max_wait_s = total_dur + 2.50
            goal_tol = getattr(self, 'GOAL_TOL_RAD', 0.005)
            settle_tol = getattr(self, 'SETTLE_TOL_RAD', 0.0005)
            roll_tol = getattr(self, 'WRIST_ROLL_SETTLE_TOL_RAD', 0.003)
            settle_pos_tol = getattr(self, 'SETTLE_POS_TOL_M', 0.00025)
            settle_rot_tol = getattr(self, 'SETTLE_ROT_TOL_RAD', 0.0025)
            goal_pos_tol = getattr(self, 'GOAL_POS_TOL_M', 0.0012)
            goal_rot_tol = getattr(self, 'GOAL_ROT_TOL_RAD', 0.008)
            stale_limit = getattr(self, 'JOINT_STALE_S', 0.50)

            custom_pos_tol = None
            custom_rot_tol = None
            raw_tols = getattr(handle.request, 'goal_tolerance', None)
            if isinstance(raw_tols, (list, tuple)):
                for jt in raw_tols:
                    jname = getattr(jt, 'name', '')
                    jpos = float(getattr(jt, 'position', 0.0) or 0.0)
                    if jname == '__cartesian_pos__' and jpos > 0.0:
                        custom_pos_tol = jpos
                    elif jname == '__cartesian_rot__' and jpos > 0.0:
                        custom_rot_tol = jpos

            eff_settle_pos_tol = min(settle_pos_tol, custom_pos_tol) if custom_pos_tol is not None else settle_pos_tol
            eff_settle_rot_tol = min(settle_rot_tol, custom_rot_tol) if custom_rot_tol is not None else settle_rot_tol
            eff_goal_pos_tol = min(goal_pos_tol, custom_pos_tol) if custom_pos_tol is not None else goal_pos_tol
            eff_goal_rot_tol = min(goal_rot_tol, custom_rot_tol) if custom_rot_tol is not None else goal_rot_tol

            T_goal = uf850_fk_eef(q_goal)
            reached = False
            fk_pos_err = math.inf
            fk_rot_err = math.inf
            while True:
                if handle.is_cancel_requested:
                    self._hold_current_pose()
                    handle.canceled()
                    res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    res.error_string = 'Canceled'
                    return res
                now_ns = self.get_clock().now().nanoseconds
                with self.lock:
                    stopped = self.system_stopped
                    seen = self.joints_seen
                    j_stamp = getattr(self, 'joints_stamp_ns', now_ns)
                    q_cur = [self.joint_pos[j] for j in ARM_JOINTS]
                if stopped:
                    self._hold_current_pose()
                    handle.abort()
                    res.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                    res.error_string = 'System software stop latched'
                    return res
                elapsed_s = (now_ns - t0_ns) * 1e-9
                feedback_fresh = bool(
                    seen and (
                        (j_stamp == 0 and now_ns == 0)
                        or (j_stamp > 0 and 0.0 <= (now_ns - j_stamp) * 1e-9 <= stale_limit)
                    )
                )
                max_err = max(abs(a - b) for a, b in zip(q_cur, q_goal))
                pos_err_j15 = max(abs(a - b) for a, b in zip(q_cur[:5], q_goal[:5]))
                roll_err_j6 = abs(q_cur[5] - q_goal[5])
                T_cur = uf850_fk_eef(q_cur)
                dx = float(T_cur[0, 3] - T_goal[0, 3])
                dy = float(T_cur[1, 3] - T_goal[1, 3])
                dz = float(T_cur[2, 3] - T_goal[2, 3])
                fk_pos_err = math.sqrt(dx * dx + dy * dy + dz * dz)
                tr = sum(float(T_goal[i, j]) * float(T_cur[i, j]) for i in range(3) for j in range(3))
                fk_rot_err = math.acos(max(-1.0, min(1.0, 0.5 * (tr - 1.0))))
                if elapsed_s >= deadline_s:
                    if (feedback_fresh
                            and pos_err_j15 <= settle_tol
                            and roll_err_j6 <= max(settle_tol, roll_tol)
                            and fk_pos_err <= eff_settle_pos_tol
                            and fk_rot_err <= eff_settle_rot_tol):
                        reached = True
                        break
                    if elapsed_s >= max_wait_s:
                        reached = bool(
                            feedback_fresh
                            and max_err <= goal_tol
                            and fk_pos_err <= eff_goal_pos_tol
                            and fk_rot_err <= eff_goal_rot_tol
                        )
                        break
                time.sleep(0.02)

            if not reached:
                self._hold_current_pose()
                handle.abort()
                res.error_code = getattr(FollowJointTrajectory.Result, 'GOAL_TOLERANCE_VIOLATED', -5)
                res.error_string = (
                    f'Goal not reached (max_err={max_err:.4f}rad, '
                    f'fk_pos={fk_pos_err * 1000.0:.3f}mm, fk_rot={fk_rot_err:.4f}rad, fresh={feedback_fresh})'
                )
                return res

            handle.succeed()
            res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            res.error_string = 'OK'
            return res
        finally:
            with self.lock:
                if self.active_handle is handle:
                    self.active_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = ArmSimBridgeNode()
    ex = MultiThreadedExecutor(num_threads=4)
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

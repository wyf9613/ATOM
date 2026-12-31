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

from .common import ARM_JOINTS


def _make_gz_arm_msg(pts):
    msg = GzJointTrajectory()
    for j in ARM_JOINTS:
        msg.joint_names.append(j)
    for t_s, q in pts:
        pt = msg.points.add()
        for v in q:
            pt.positions.append(float(v))
        sec = int(t_s)
        pt.time_from_start.sec = sec
        pt.time_from_start.nsec = int(round((t_s - sec) * 1e9))
    return msg


class ArmSimBridgeNode(Node):
    GOAL_TOL_RAD = 0.045
    SETTLE_TOL_RAD = 0.0012
    WRIST_ROLL_SETTLE_TOL_RAD = 0.015
    JOINT_STALE_S = 0.50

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

            # Ensure dense smooth >= 20 Hz trajectory to eliminate DART step-torque impulses
            if len(raw_pts) == 1:
                dur = max(0.5, raw_pts[0][0])
                q1 = raw_pts[0][1]
                n = max(12, int(round(dur * 20)))
                pts = [
                    (dur * (i / n),
                     [a + 0.5 * (1.0 - math.cos(math.pi * i / n)) * (b - a) for a, b in zip(q0, q1)])
                    for i in range(n + 1)
                ]
            else:
                pts = raw_pts
            total_dur = pts[-1][0]
            q_goal = pts[-1][1]

            t0_ns = self.get_clock().now().nanoseconds
            self.gz_pub.publish(_make_gz_arm_msg(pts))

            # Wait in ROS clock (sim time) for genuine goal attainment; abort on timeout/stale/tolerance miss.
            deadline_s = total_dur + 0.50
            max_wait_s = total_dur + 2.50
            goal_tol = getattr(self, 'GOAL_TOL_RAD', 0.025)
            settle_tol = getattr(self, 'SETTLE_TOL_RAD', 0.008)
            stale_limit = getattr(self, 'JOINT_STALE_S', 0.50)
            reached = False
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
                feedback_fresh = bool(seen and (j_stamp == 0 or (now_ns - j_stamp) * 1e-9 <= stale_limit))
                max_err = max(abs(a - b) for a, b in zip(q_cur, q_goal))
                pos_err_j15 = max(abs(a - b) for a, b in zip(q_cur[:5], q_goal[:5]))
                roll_err_j6 = abs(q_cur[5] - q_goal[5])
                roll_tol = getattr(self, 'WRIST_ROLL_SETTLE_TOL_RAD', settle_tol)
                if elapsed_s >= deadline_s:
                    if feedback_fresh and pos_err_j15 <= settle_tol and roll_err_j6 <= max(settle_tol, roll_tol):
                        reached = True
                        break
                    if elapsed_s >= max_wait_s:
                        reached = bool(feedback_fresh and max_err <= goal_tol)
                        break
                time.sleep(0.02)

            if not reached:
                self._hold_current_pose()
                handle.abort()
                res.error_code = getattr(FollowJointTrajectory.Result, 'GOAL_TOLERANCE_VIOLATED', -5)
                res.error_string = f'Goal not reached (max_err={max_err:.4f}rad, fresh={feedback_fresh})'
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

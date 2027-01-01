#!/usr/bin/env python3
"""Simulation-only HAL adapter matching atom_gripper_hardware/hardware_bridge ROS 2 contract.

Implements:
  - ActionServer: /atom/gripper/control (atom_operator_interfaces/action/ControlGripper)
    Accepts identical commands to hardware_bridge: arm, disarm, stop, open, close, move (2000..2600).
Publishes:
  - /atom/gripper/status (std_msgs/String JSON at 20 Hz: position, q_left_mm, contact L/R,
    sensor_stamp_ns vs stamp_ns, grasp_verified, fault)
Subscribes:
  - /atom/safety/stopped (std_msgs/Bool, TRANSIENT_LOCAL)
  - /atom/gripper/control_heartbeat (std_msgs/String)
Bridges internally to Gazebo:
  - /atom/jaw/traj (gz.msgs10.JointTrajectory)
  - /atom/mobile/grasp_status (gz.msgs10.Vector3d: leftPts, rightPts, qL_mm)

On real hardware (backend:=external), atom_gripper_hardware/hardware_bridge owns /atom/gripper/control instead.
"""
import json
import math
import threading
import time

from atom_operator_interfaces.action import ControlGripper
from gz.msgs10.joint_trajectory_pb2 import JointTrajectory as GzJointTrajectory
from gz.msgs10.vector3d_pb2 import Vector3d
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from .common import ENC_CLOSE, ENC_OPEN, Q_GRASP_M, Q_OPEN_M, enc_to_jaw_m, jaw_m_to_enc

ALLOWED_COMMANDS = {'arm', 'disarm', 'stop', 'open', 'close', 'move'}


def _make_gz_jaw_msg(q0: float, q1: float, dur_s: float):
    msg = GzJointTrajectory()
    msg.joint_names.append('left_finger_joint')
    n = max(8, int(round(dur_s * 20)))
    for i in range(n + 1):
        f = i / n
        s = 0.5 * (1.0 - math.cos(math.pi * f))
        pt = msg.points.add()
        pt.positions.append(float(q0 + s * (q1 - q0)))
        t_s = dur_s * f
        sec = int(t_s)
        pt.time_from_start.sec = sec
        pt.time_from_start.nsec = int(round((t_s - sec) * 1e9))
    return msg


class GripperSimBridgeNode(Node):
    OVERTRAVEL_MM = 1.0
    CONTACT_DEBOUNCE_S = 0.15
    FEEDBACK_STALE_S = 0.50
    OPEN_POS_TOL_MM = 1.5
    MOVE_POS_TOL_MM = 1.5

    def __init__(self):
        super().__init__('atom_gripper_sim_bridge')
        self.declare_parameter('require_safety_clear', True)

        self.lock = threading.RLock()
        self.armed = False
        self.holding = False
        self.releasing = False
        self.q_hold_ref_mm = None
        self.q_left_mm = 0.0
        self.left_pts = 0
        self.right_pts = 0
        self.last_bilateral_ns = 0
        self.last_gz_sample_ns = 0
        self.fault = None
        self.system_stopped = bool(self.get_parameter('require_safety_clear').value)
        self.active_handle = None
        self.control_owner = None
        self.last_heartbeat_ns = 0

        self.gz_node = GzNode()
        self.gz_pub = self.gz_node.advertise('/atom/jaw/traj', GzJointTrajectory)
        assert self.gz_node.subscribe(Vector3d, '/atom/mobile/grasp_status', self._on_gz_grasp)

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/atom/gripper/status', 10)
        self.create_subscription(Bool, '/atom/safety/stopped', self._on_stop, latched, callback_group=cb)
        self.create_subscription(String, '/atom/gripper/control_heartbeat', self._on_heartbeat, 10, callback_group=cb)
        self.create_timer(0.05, self._tick_status, callback_group=cb)

        self.server = ActionServer(
            self,
            ControlGripper,
            '/atom/gripper/control',
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=cb,
        )
        self.get_logger().info('atom_gripper_sim_bridge ready on /atom/gripper/control')

    def _on_heartbeat(self, msg: String):
        now_ns = self.get_clock().now().nanoseconds
        with self.lock:
            if self.control_owner is None or msg.data == self.control_owner:
                self.last_heartbeat_ns = now_ns

    def _on_gz_grasp(self, msg: Vector3d):
        now_ns = self.get_clock().now().nanoseconds
        lp, rp, ql = int(round(msg.x)), int(round(msg.y)), float(msg.z)
        with self.lock:
            self.left_pts = lp
            self.right_pts = rp
            self.q_left_mm = ql
            self.last_gz_sample_ns = now_ns
            if lp > 0 and rp > 0:
                self.last_bilateral_ns = now_ns

    def _on_stop(self, msg: Bool):
        with self.lock:
            self.system_stopped = bool(msg.data)
            if self.system_stopped:
                self.armed = False
                # If holding a sample, preserve mechanical clamping force instead of releasing
                # the vial during an E-stop; otherwise halt any open/close motion immediately.
                if not self.holding:
                    q_cur_m = self.q_left_mm / 1000.0
                    self.gz_pub.publish(_make_gz_jaw_msg(q_cur_m, q_cur_m, 0.1))

    def _tick_status(self):
        now_ns = self.get_clock().now().nanoseconds
        stale_limit = getattr(self, 'FEEDBACK_STALE_S', 0.50)
        with self.lock:
            sample_ns = getattr(self, 'last_gz_sample_ns', self.last_bilateral_ns)
            sample_age_s = (now_ns - sample_ns) * 1e-9 if sample_ns > 0 else 99.0
            feedback_fresh = (sample_ns > 0 and 0.0 <= sample_age_s <= stale_limit)
            bilateral_now = (self.left_pts > 0 and self.right_pts > 0 and feedback_fresh)
            since_bilat_s = (now_ns - self.last_bilateral_ns) * 1e-9 if self.last_bilateral_ns > 0 else 99.0
            fault = self.fault
            releasing = getattr(self, 'releasing', False)
            if self.holding:
                if not feedback_fresh:
                    fault = f'contact_feedback_stale(age={sample_age_s:.2f}s)'
                elif not releasing:
                    if self.q_hold_ref_mm is not None and self.q_left_mm < self.q_hold_ref_mm - self.OVERTRAVEL_MM:
                        fault = f'jaw_overtravel(q={self.q_left_mm:.2f}mm,ref={self.q_hold_ref_mm:.2f}mm)'
                    elif not bilateral_now and since_bilat_s >= self.CONTACT_DEBOUNCE_S:
                        fault = f'contact_lost(L={self.left_pts},R={self.right_pts},dt={since_bilat_s:.2f}s)'
                self.fault = fault
            payload = dict(
                source='gazebo_dart_sim_bridge',
                stamp_ns=now_ns,
                sensor_stamp_ns=sample_ns,
                sensor_fresh=feedback_fresh,
                armed=self.armed,
                holding=self.holding,
                position=jaw_m_to_enc(self.q_left_mm / 1000.0),
                q_left_mm=round(self.q_left_mm, 3),
                left_contact_pts=self.left_pts if feedback_fresh else 0,
                right_contact_pts=self.right_pts if feedback_fresh else 0,
                grasp_verified=bool(
                    self.holding and feedback_fresh and fault is None
                    and (bilateral_now or since_bilat_s < self.CONTACT_DEBOUNCE_S)
                ),
                fault=fault,
                system_stopped=self.system_stopped,
            )
        self.status_pub.publish(String(data=json.dumps(payload)))

    def _on_goal(self, req: ControlGripper.Goal):
        if req.command not in ALLOWED_COMMANDS:
            return GoalResponse.REJECT
        if req.command == 'move' and not (ENC_CLOSE <= req.position <= ENC_OPEN):
            return GoalResponse.REJECT
        with self.lock:
            if req.command not in {'stop', 'disarm'} and self.system_stopped:
                return GoalResponse.REJECT
            if self.active_handle is not None and req.command not in {'stop', 'disarm'}:
                return GoalResponse.REJECT
            if req.command in {'open', 'close', 'move'} and self.control_owner not in (None, req.control_owner):
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, handle):
        return CancelResponse.ACCEPT

    def _wait_sim(self, dur_s: float, handle=None):
        t0_ns = self.get_clock().now().nanoseconds
        while (self.get_clock().now().nanoseconds - t0_ns) * 1e-9 < dur_s:
            if handle is not None and handle.is_cancel_requested:
                return False, 'canceled'
            with self.lock:
                if self.system_stopped:
                    return False, 'stopped'
            time.sleep(0.02)
        return True, 'ok'

    def _execute(self, handle):
        cmd = handle.request.command
        caller = handle.request.control_owner or 'unknown'
        owns = cmd not in {'stop', 'disarm'}
        if owns:
            with self.lock:
                self.active_handle = handle
        res = ControlGripper.Result()
        try:
            if cmd == 'arm':
                with self.lock:
                    if self.system_stopped:
                        handle.abort()
                        res.success, res.message = False, 'System software stop latched'
                        return res
                    self.armed = True
                    self.control_owner = caller
                    self.fault = None
                res.success, res.message = True, 'Armed'
                res.final_position = jaw_m_to_enc(self.q_left_mm / 1000.0)
                res.position_verified = True
                res.grasp_verified = self.holding
                handle.succeed()
                return res
            if cmd in {'stop', 'disarm'}:
                with self.lock:
                    if cmd == 'disarm':
                        self.armed = False
                        self.control_owner = None
                    if not self.holding:
                        q_cur = self.q_left_mm / 1000.0
                        self.gz_pub.publish(_make_gz_jaw_msg(q_cur, q_cur, 0.1))
                res.success, res.message = True, cmd
                res.final_position = jaw_m_to_enc(self.q_left_mm / 1000.0)
                res.position_verified = True
                res.grasp_verified = False
                handle.succeed()
                return res

            with self.lock:
                if self.system_stopped:
                    handle.abort()
                    res.success, res.message = False, 'System software stop latched'
                    return res
                if not self.armed:
                    self.armed = True
                    self.control_owner = caller
                q_cur_m = self.q_left_mm / 1000.0

            if cmd == 'open':
                q_tgt_m, dur_s = Q_OPEN_M, 0.9
                with self.lock:
                    # Do NOT clear self.holding before waiting & verifying open position + 0/0 contact!
                    self.releasing = True
            elif cmd == 'close':
                q_tgt_m, dur_s = Q_GRASP_M, 2.0
                with self.lock:
                    self.fault = None
            else:
                q_tgt_m, dur_s = enc_to_jaw_m(handle.request.position), 0.9
                with self.lock:
                    self.fault = None

            self.gz_pub.publish(_make_gz_jaw_msg(q_cur_m, q_tgt_m, dur_s))
            ok, why = self._wait_sim(dur_s + (0.6 if cmd == 'close' else 0.35), handle=handle)
            if not ok:
                with self.lock:
                    if not self.holding or cmd == 'open':
                        qc = self.q_left_mm / 1000.0
                        self.gz_pub.publish(_make_gz_jaw_msg(qc, qc, 0.1))
                if why == 'canceled':
                    handle.canceled()
                    res.success, res.message = False, 'Canceled'
                else:
                    handle.abort()
                    res.success, res.message = False, 'Aborted by system software stop'
                return res

            now_ns = self.get_clock().now().nanoseconds
            with self.lock:
                q_fin_mm = self.q_left_mm
                fresh = (self.last_gz_sample_ns > 0
                         and 0.0 <= (now_ns - self.last_gz_sample_ns) * 1e-9 <= self.FEEDBACK_STALE_S)
                bilat = bool(fresh and self.left_pts > 0 and self.right_pts > 0)
                if cmd == 'close':
                    self.holding = bilat
                    self.q_hold_ref_mm = q_fin_mm if bilat else None
                    if not fresh:
                        self.fault = 'no_fresh_contact_feedback_on_close'
                    elif not bilat:
                        self.fault = f'no_bilateral_contact_on_close(L={self.left_pts},R={self.right_pts})'
                    res.position_verified = fresh
                    res.grasp_verified = bool(self.holding and bilat)
                    res.success = res.grasp_verified
                elif cmd == 'open':
                    open_tol_mm = getattr(self, 'OPEN_POS_TOL_MM', 1.5)
                    open_min_mm = Q_OPEN_M * 1000.0 - open_tol_mm
                    pos_ok = bool(fresh and q_fin_mm >= open_min_mm)
                    contacts_clear = bool(fresh and self.left_pts == 0 and self.right_pts == 0)
                    if fresh and pos_ok and contacts_clear:
                        self.holding = False
                        self.q_hold_ref_mm = None
                        self.fault = None
                        res.position_verified = True
                        res.grasp_verified = False
                        res.success = True
                    else:
                        self.fault = (
                            f'release_failed(q={q_fin_mm:.2f}mm,min={open_min_mm:.2f}mm,'
                            f'L={self.left_pts},R={self.right_pts},fresh={fresh})'
                        )
                        res.position_verified = False
                        res.grasp_verified = bool(self.holding and bilat)
                        res.success = False
                    self.releasing = False
                else:
                    move_tol_mm = getattr(self, 'MOVE_POS_TOL_MM', 1.5)
                    q_tgt_mm = q_tgt_m * 1000.0
                    pos_ok = bool(fresh and abs(q_fin_mm - q_tgt_mm) <= move_tol_mm)
                    if pos_ok:
                        res.position_verified = True
                        res.success = True
                    else:
                        self.fault = (
                            f'move_failed(q={q_fin_mm:.2f}mm,tgt={q_tgt_mm:.2f}mm,'
                            f'tol={move_tol_mm:.2f}mm,fresh={fresh})'
                        )
                        res.position_verified = False
                        res.success = False
                    res.grasp_verified = bool(self.holding and bilat)
                res.final_position = jaw_m_to_enc(q_fin_mm / 1000.0)
                res.message = (f'{cmd} ok q={q_fin_mm:.2f}mm C={self.left_pts}/{self.right_pts}'
                               if res.success else f'{cmd} failed: {self.fault}')
            if hasattr(self, 'status_pub') and hasattr(self, '_tick_status'):
                self._tick_status()
            if res.success:
                handle.succeed()
            else:
                handle.abort()
            return res
        finally:
            with self.lock:
                if cmd == 'open':
                    self.releasing = False
                if owns and getattr(self, 'active_handle', None) is handle:
                    self.active_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = GripperSimBridgeNode()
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

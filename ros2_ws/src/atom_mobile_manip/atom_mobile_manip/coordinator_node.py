#!/usr/bin/env python3
"""Whole-robot Sim-to-Real ROS 2 coordinator integrating atom_base (Nav2/AMCL/FineAdjust/VelocityGate)
with atom_manip_skill_server, atom_wrist_perception, and the unified /atom/safety/stopped bus.

Zero Gazebo imports: runs identically on backend:=gazebo and backend:=external (real hardware).
"""
import json
import math
from pathlib import Path
import threading
import time
import yaml

from ament_index_python.packages import get_package_share_directory
from atom_operator_interfaces.action import ExecuteTask
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener

from .common import quat_to_yaw, visual_dock_pose_in_odom, wrap_angle, yaw_to_quat


def _wait_future(fut, timeout_s: float):
    ev = threading.Event()
    fut.add_done_callback(lambda _: ev.set())
    if not ev.wait(timeout=timeout_s):
        return None
    return fut.result()


class MobileManipCoordinatorNode(Node):
    FINE_TRIGGER_MM = 24.0

    def __init__(self):
        super().__init__('atom_mobile_manip_coordinator')
        share = Path(get_package_share_directory('atom_mobile_manip'))
        self.declare_parameter('stations_file', str(share / 'config/chem_lab_stations.yaml'))
        self.declare_parameter('src_station', 'station_a_opentrons')
        self.declare_parameter('dst_station', 'station_b_dynapro')
        self.declare_parameter('auto_reset_on_start', True)
        self.declare_parameter('use_parking_brake', True)

        cfg = yaml.safe_load(Path(self.get_parameter('stations_file').value).read_text())
        self.stations = cfg['stations']
        self.src_name = str(self.get_parameter('src_station').value)
        self.dst_name = str(self.get_parameter('dst_station').value)
        self.auto_reset = bool(self.get_parameter('auto_reset_on_start').value)
        self.use_brake = bool(self.get_parameter('use_parking_brake').value)

        self.lock = threading.RLock()
        self.state = 'IDLE'
        self.detail = 'Waiting for /atom/coordinator/start_transfer'
        self.history = []
        self.system_stopped = True
        self.mission_event = None
        self.gripper_status = None
        self.arm_state = 'UNKNOWN'
        self.running = False
        self.holding_tube = False
        self.req_seq = 0
        self.metrics = dict(fine_adjust_runs=[], station_obs={})

        cb = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.state_pub = self.create_publisher(String, '/atom/coordinator/state', latched)
        self.mission_pub = self.create_publisher(String, '/mission_cmd', 10)
        self.stop_pub = self.create_publisher(Bool, '/atom/safety/stop', 10)
        self.brake_pub = self.create_publisher(Bool, '/atom/base/brake', 10)
        self.fine_tgt_pub = self.create_publisher(String, '/atom/wrist/fine_adjust_target', 10)

        self.create_subscription(Bool, '/atom/safety/stopped', self._on_stop, latched, callback_group=cb)
        self.create_subscription(String, '/mission_event', self._on_mission_event, latched, callback_group=cb)
        self.create_subscription(String, '/atom/gripper/status', self._on_gripper, 10, callback_group=cb)
        self.create_subscription(String, '/atom/manip/arm_state', self._on_arm_state, latched, callback_group=cb)

        self.reset_cli = self.create_client(Trigger, '/atom/safety/reset', callback_group=cb)
        self.select_fine_cli = self.create_client(SetBool, '/atom/base/select_fine_adjust', callback_group=cb)
        self.enable_base_cli = self.create_client(SetBool, '/atom/base/enable', callback_group=cb)
        self.fine_ready_cli = self.create_client(Trigger, '/fine_adjust/ready', callback_group=cb)

        self.manip_cli = ActionClient(self, ExecuteTask, '/atom/manip/execute_task', callback_group=cb)
        self.fine_cli = ActionClient(self, NavigateToPose, '/fine_adjust', callback_group=cb)

        self.create_service(Trigger, '/atom/coordinator/start_transfer', self._on_start_srv, callback_group=cb)
        self.create_timer(0.10, self._tick_safety_monitor, callback_group=cb)
        self._set_state('IDLE', 'Coordinator ready')
        self.get_logger().info('atom_mobile_manip_coordinator ready')

    def _sim_s(self) -> float:
        return round(self.get_clock().now().nanoseconds * 1e-9, 3)

    def _set_state(self, state: str, detail: str = ''):
        with self.lock:
            self.state = state
            self.detail = detail
            self.history.append(dict(t_s=self._sim_s(), state=state, detail=detail))
            payload = dict(
                state=self.state, detail=self.detail, holding_tube=self.holding_tube,
                system_stopped=self.system_stopped, arm_state=self.arm_state,
                metrics=self.metrics, history=self.history[-20:],
            )
        self.state_pub.publish(String(data=json.dumps(payload)))
        self.get_logger().info(f'[{state}] {detail}')

    def _on_stop(self, msg: Bool):
        with self.lock:
            self.system_stopped = bool(msg.data)

    def _on_mission_event(self, msg: String):
        try:
            d = json.loads(msg.data)
            with self.lock:
                self.mission_event = d
        except json.JSONDecodeError:
            pass

    def _on_gripper(self, msg: String):
        try:
            d = json.loads(msg.data)
            with self.lock:
                self.gripper_status = d
        except json.JSONDecodeError:
            pass

    def _on_arm_state(self, msg: String):
        with self.lock:
            self.arm_state = msg.data

    def _tick_safety_monitor(self):
        with self.lock:
            holding = self.holding_tube
            gs = self.gripper_status
            stopped = self.system_stopped
        if holding and gs is not None and gs.get('fault') and not stopped:
            self.get_logger().error(f'HOLD FAULT DETECTED -> LATCHING /atom/safety/stop: {gs["fault"]}')
            self.stop_pub.publish(Bool(data=True))
            self.mission_pub.publish(String(data=json.dumps({'cmd': 'cancel'})))
            self._set_brake(True)
            self._set_state('FAULT_HOLD', f'gripper_fault:{gs["fault"]}')

    def _set_brake(self, engaged: bool):
        if self.use_brake:
            self.brake_pub.publish(Bool(data=bool(engaged)))

    def _call_bool(self, cli, val: bool, timeout_s: float = 5.0) -> bool:
        if not cli.wait_for_service(timeout_sec=timeout_s):
            return False
        res = _wait_future(cli.call_async(SetBool.Request(data=bool(val))), timeout_s)
        return res is not None and bool(res.success)

    def _call_trigger(self, cli, timeout_s: float = 5.0) -> bool:
        if not cli.wait_for_service(timeout_sec=timeout_s):
            return False
        res = _wait_future(cli.call_async(Trigger.Request()), timeout_s)
        return res is not None and bool(res.success)

    def _call_manip(self, op: int, slot_id: int, timeout_s: float = 180.0):
        if not self.manip_cli.wait_for_server(timeout_sec=15.0):
            return None
        goal = ExecuteTask.Goal()
        self.req_seq += 1
        goal.request_id = f'manip_{self.req_seq}'
        goal.operation = int(op)
        goal.slot_id = int(slot_id)
        gh = _wait_future(self.manip_cli.send_goal_async(goal), 15.0)
        if gh is None or not gh.accepted:
            return None
        wrapped = _wait_future(gh.get_result_async(), timeout_s)
        return wrapped.result if wrapped is not None else None

    def _lookup_tf_pose(self, target_frame: str = 'odom'):
        try:
            ts = self.tf_buffer.lookup_transform(target_frame, 'base_link', rclpy.time.Time())
            return (
                float(ts.transform.translation.x),
                float(ts.transform.translation.y),
                quat_to_yaw(ts.transform.rotation),
            )
        except Exception:  # noqa: BLE001
            return None

    def _nav_to_pose(self, label: str, xyz_yaw, timeout_s: float = 600.0) -> bool:
        with self.lock:
            if self.system_stopped:
                return False
            if self.arm_state not in ('STOW', 'CARRY_STOW'):
                self.get_logger().error(f'Refusing base nav while arm_state={self.arm_state}')
                return False
            self.mission_event = None
        self._set_brake(False)
        if not self._call_bool(self.select_fine_cli, False):
            return False
        if not self._call_bool(self.enable_base_cli, True):
            return False
        time.sleep(0.15)
        self.req_seq += 1
        req_id = f'nav_{self.req_seq}'
        cmd = dict(
            cmd='goto', x=float(xyz_yaw[0]), y=float(xyz_yaw[1]), yaw=float(xyz_yaw[2]),
            label=label, request_id=req_id, issued_ns=self.get_clock().now().nanoseconds,
        )
        self.mission_pub.publish(String(data=json.dumps(cmd)))
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self.lock:
                if self.system_stopped:
                    self.mission_pub.publish(String(data=json.dumps({'cmd': 'cancel'})))
                    self._call_bool(self.enable_base_cli, False)
                    self._set_brake(True)
                    return False
                ev = self.mission_event
            if ev is not None and ev.get('label') == label:
                st = ev.get('state')
                if st == 'arrived':
                    self._call_bool(self.enable_base_cli, False)
                    self._set_brake(True)
                    time.sleep(0.35)
                    return True
                if st in ('failed', 'cancelled'):
                    self._call_bool(self.enable_base_cli, False)
                    self._set_brake(True)
                    self.get_logger().error(f'Nav2 {label} ended with {ev}')
                    return False
            time.sleep(0.10)
        self.mission_pub.publish(String(data=json.dumps({'cmd': 'cancel'})))
        self._call_bool(self.enable_base_cli, False)
        self._set_brake(True)
        return False

    def _run_fine_adjust(self, obs: dict, dock_yaw_map: float, tag_id: int, holding: bool) -> bool:
        """Invoke atom_base/fine_adjust_server using exact rigid-body odom dock target."""
        base_odom = self._lookup_tf_pose('odom')
        base_map = self._lookup_tf_pose('map')
        if base_odom is None:
            return False
        retract_slot = 99 if holding else 0
        r_ret = self._call_manip(ExecuteTask.Goal.OBSERVE, retract_slot, timeout_s=90.0)
        if r_ret is None or not r_ret.success:
            return False

        # Use AMCL/map yaw to align cleanly to station normal (eliminates single-tag PnP yaw noise)
        dyaw_cmd = wrap_angle(dock_yaw_map - base_map[2]) if base_map is not None else 0.0
        y_obs_m = -0.060 if tag_id == 2 else 0.0
        target_odom = visual_dock_pose_in_odom(
            base_odom, obs['optical_mm'], y_obs_m=y_obs_m, dyaw_rad=dyaw_cmd)
        self.fine_tgt_pub.publish(String(data=json.dumps(dict(active=True, odom_pose=list(target_odom)))))
        try:
            ok = False
            for attempt in range(20):
                if self.system_stopped:
                    break
                self._set_brake(False)
                if not self._call_bool(self.select_fine_cli, True):
                    return False
                if not self._call_bool(self.enable_base_cli, True):
                    return False
                t_wait = time.monotonic() + 8.0
                while time.monotonic() < t_wait:
                    if self._call_trigger(self.fine_ready_cli, timeout_s=2.0):
                        break
                    time.sleep(0.15)
                if not self.fine_cli.wait_for_server(timeout_sec=10.0):
                    return False
                ps = PoseStamped()
                ps.header.frame_id = 'odom'
                ps.header.stamp = self.get_clock().now().to_msg()
                ps.pose.position.x, ps.pose.position.y = target_odom[0], target_odom[1]
                qx, qy, qz, qw = yaw_to_quat(target_odom[2])
                ps.pose.orientation.x, ps.pose.orientation.y = qx, qy
                ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
                goal = NavigateToPose.Goal()
                goal.pose = ps
                gh = _wait_future(self.fine_cli.send_goal_async(goal), 10.0)
                if gh is None or not gh.accepted:
                    time.sleep(0.25)
                    continue
                wrapped = _wait_future(gh.get_result_async(), 180.0)
                ok = (wrapped is not None and wrapped.status == 4)
                if ok or self.system_stopped:
                    break
                self.get_logger().warn(f'FineAdjust attempt {attempt + 1} interrupted; retrying cleanly')
                self._call_bool(self.enable_base_cli, False)
                time.sleep(0.25)
            self.metrics['fine_adjust_runs'].append(dict(
                dx_req_mm=round(float(obs['dx_vis_mm']), 2),
                dy_req_mm=round(float(obs['dy_vis_mm']), 2),
                dyaw_deg=round(math.degrees(dyaw_cmd), 2),
                holding=holding, ok=ok,
            ))
            return ok
        finally:
            self.fine_tgt_pub.publish(String(data=json.dumps(dict(active=False))))
            self._call_bool(self.enable_base_cli, False)
            self._set_brake(True)
            time.sleep(0.35)

    def _dock_and_observe(self, station_key: str, tag_id: int, holding: bool):
        st = self.stations[station_key]
        self._set_state(f'NAV_TO_{station_key.upper()}', f'Nav2 -> {station_key} pre_dock {st["pre_dock"]}')
        if not self._nav_to_pose(f'{station_key}_pre', st['pre_dock']):
            return None

        self._set_state(f'OBSERVE_{station_key.upper()}', f'Observing Tag {tag_id} at pre_dock')
        obs_res = self._call_manip(ExecuteTask.Goal.OBSERVE, tag_id)
        if obs_res is None or not obs_res.success:
            self.get_logger().error(f'Observe Tag {tag_id} failed: {obs_res}')
            return None
        obs = json.loads(obs_res.message)
        dx, dy = float(obs['dx_vis_mm']), float(obs['dy_vis_mm'])
        self.metrics['station_obs'][f'{station_key}_pre'] = obs

        # If outside arm +/-20 mm micro-compensation window, use atom_base/fine_adjust_server (up to 2 forward passes)
        for trim_idx in range(2):
            if abs(dx) <= 20.0 and abs(dy) <= 20.0:
                break
            if trim_idx > 0 and dx < 15.0:
                break
            self._set_state(f'FINE_ADJUST_{station_key.upper()}',
                            f'atom_base/fine_adjust pass={trim_idx + 1} dx={dx:+.1f} dy={dy:+.1f}mm')
            if not self._run_fine_adjust(obs, float(st['dock'][2]), tag_id=tag_id, holding=holding):
                self.get_logger().error(f'FineAdjust failed at {station_key}')
                return None
            obs_res2 = self._call_manip(ExecuteTask.Goal.OBSERVE, tag_id)
            if obs_res2 is None or not obs_res2.success:
                return None
            obs = json.loads(obs_res2.message)
            dx, dy = float(obs['dx_vis_mm']), float(obs['dy_vis_mm'])
            self.metrics['station_obs'][f'{station_key}_docked'] = obs
        return obs

    def _run_transfer_worker(self):
        try:
            if self.auto_reset:
                self._set_state('SAFETY_RESET', 'Clearing initial software stop via /atom/safety/reset')
                if not self._call_trigger(self.reset_cli, timeout_s=10.0):
                    self._set_state('FAULT_HOLD', 'Failed to reset /atom/safety/reset')
                    return
                time.sleep(0.3)

            self._set_brake(True)
            self._set_state('INIT_STOW', 'Stowing arm and opening gripper via manip_skill_server')
            r0 = self._call_manip(ExecuteTask.Goal.OBSERVE, 0)
            if r0 is None or not r0.success:
                self._set_state('FAULT_HOLD', f'Init stow failed: {r0}')
                return

            # 1. Station A: Nav2 -> Pre-Dock -> Observe -> FineAdjust -> Re-observe -> Pick -> CarryStow
            src = self.stations[self.src_name]
            obs_a = self._dock_and_observe(self.src_name, int(src['tag_id']), holding=False)
            if obs_a is None:
                self._set_state('FAULT_HOLD', 'Station A dock/observe failed')
                return

            self._set_state('PICK_A', f'Picking Tag {src["tag_id"]} comp=({obs_a["dx_vis_mm"]:+.1f},{obs_a["dy_vis_mm"]:+.1f})mm')
            r_pick = self._call_manip(ExecuteTask.Goal.PICK, int(src['tag_id']), timeout_s=180.0)
            if r_pick is None or not r_pick.success:
                self._set_state('FAULT_HOLD', f'Pick A failed: {r_pick.message if r_pick else "timeout"}')
                return
            with self.lock:
                self.holding_tube = True

            # 2. Station B: Nav2 (autonomous around island + unmapped low tray!) -> FineAdjust -> Place -> Stow
            dst = self.stations[self.dst_name]
            obs_b = self._dock_and_observe(self.dst_name, int(dst['tag_id']), holding=True)
            if obs_b is None:
                self._set_state('FAULT_HOLD', 'Station B dock/re-observe failed')
                return

            self._set_state('PLACE_B', f'Placing Tag {dst["tag_id"]} comp=({obs_b["dx_vis_mm"]:+.1f},{obs_b["dy_vis_mm"]:+.1f})mm')
            r_place = self._call_manip(ExecuteTask.Goal.PLACE, int(dst['tag_id']), timeout_s=180.0)
            with self.lock:
                self.holding_tube = False
            if r_place is None or not r_place.success:
                self._set_state('FAULT_HOLD', f'Place B failed: {r_place.message if r_place else "timeout"}')
                return

            self._set_state('COMPLETE', f'End-to-end ROS 2 transfer {self.src_name} -> {self.dst_name} succeeded')
        finally:
            with self.lock:
                self.running = False

    def _on_start_srv(self, req, resp):
        with self.lock:
            if self.running:
                resp.success, resp.message = False, 'Transfer already running'
                return resp
            self.running = True
        threading.Thread(target=self._run_transfer_worker, daemon=True).start()
        resp.success, resp.message = True, f'Started ROS 2 transfer {self.src_name} -> {self.dst_name}'
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = MobileManipCoordinatorNode()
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

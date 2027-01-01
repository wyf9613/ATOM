#!/usr/bin/env python3
"""Fast (~30-60 s) fixed-base Station A pick + Station B placement benchmark.

Runs inside Docker `atom-sim-offline:20261212` using the EXACT real ROS 2 manipulation
nodes (arm_sim_bridge, gripper_sim_bridge, wrist_perception, manip_skill_server) with
zero Nav2/AMCL/LiDAR overhead:
  - Single workbench carrying a small 5-slot rack at world (0, 0, 0) with drawing-exact
    15.60 mm circular holes (`hole_mode='drawing_15_6mm'`) and physical neighbor tubes
    on slots 0, 3, 4 (`remove_tubes=('tube1', 'tube2')`).
  - Dynamic 15 mm transfer tube spawns seated in slot 2; slot 1 is empty.
  - Robot base spawns at a realistic docking offset (`--dx-mm`, `--dy-mm`, `--dyaw-deg`)
    locked by `MobileTrace`'s planar parking brake.
  - Executes the real ROS 2 `/atom/manip/execute_task` sequence:
      OBSERVE(0) -> OBSERVE(2) -> PICK(2) -> OBSERVE(1) -> PLACE(1)
  - Grades the 1 kHz DART physics trace directly with `grade_nominal_trace(...)` from
    `m4_ros2_fullstack_eval.py` and prints the full insertion/release breakdown.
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

import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

from world_builder import (  # noqa: E402
    SLOT1_Y_REL,
    SLOT2_Y_REL,
    TUBE_INIT_Z,
    TUBE_X_REL,
    build_base_world,
    build_dynamic_tube,
    build_robot_model,
    build_station_rack,
)

ARM_JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6')


def compute_offset_base_pose(dx_mm: float, dy_mm: float, dyaw_deg: float):
    """Compute robot world spawn (x_m, y_m, yaw_rad) so that the rack at world (0, 0, 0)
    with nominal tube plane X = TUBE_X_REL appears in `base_link` shifted by (+dx_mm, +dy_mm)
    and yawed by +dyaw_deg (matching Station A/B visual compensation residuals)."""
    base_yaw = -math.radians(dyaw_deg)
    c, s = math.cos(base_yaw), math.sin(base_yaw)
    rx = TUBE_X_REL + dx_mm * 1e-3
    ry = dy_mm * 1e-3
    base_x = TUBE_X_REL - (rx * c - ry * s)
    base_y = -(rx * s + ry * c)
    return base_x, base_y, base_yaw


def _bridge_config():
    return [
        dict(ros_topic_name='/clock', gz_topic_name='/clock',
             ros_type_name='rosgraph_msgs/msg/Clock', gz_type_name='gz.msgs.Clock',
             direction='GZ_TO_ROS'),
        dict(ros_topic_name='/joint_states', gz_topic_name='/sim/wheels',
             ros_type_name='sensor_msgs/msg/JointState', gz_type_name='gz.msgs.Model',
             direction='GZ_TO_ROS'),
        dict(ros_topic_name='/camera/color/image_raw', gz_topic_name='/atom/wrist/rgb',
             ros_type_name='sensor_msgs/msg/Image', gz_type_name='gz.msgs.Image',
             direction='GZ_TO_ROS'),
        dict(ros_topic_name='/atom/base/brake', gz_topic_name='/atom/base/brake',
             ros_type_name='std_msgs/msg/Bool', gz_type_name='gz.msgs.Boolean',
             direction='ROS_TO_GZ', subscriber_queue=1),
        dict(ros_topic_name='/atom/manip/release_authorized',
             gz_topic_name='/atom/manip/release_authorized',
             ros_type_name='std_msgs/msg/Bool', gz_type_name='gz.msgs.Boolean',
             direction='ROS_TO_GZ', subscriber_queue=10),
    ]


def build_bench_world(trace_path: Path, *, finger_model: str,
                      dx_mm: float, dy_mm: float, dyaw_deg: float,
                      camera_rate: float = 4.0):
    base_x, base_y, base_yaw = compute_offset_base_pose(dx_mm, dy_mm, dyaw_deg)
    robot = build_robot_model(
        spawn_xyz=(base_x, base_y, 0.0005),
        spawn_yaw=base_yaw,
        trace_path=trace_path,
        camera_rate=camera_rate,
        strip_gpu_lidars=True,
        finger_contact_model=finger_model,
    )
    rack, bench = build_station_rack(
        'station_a_rack', 0.0, 0.0, yaw=0.0,
        remove_tubes=('tube1', 'tube2'),
        hole_mode='drawing_15_6mm',
        physical_neighbor_tubes=True,
        active_slots=(1, 2),
    )
    tube = build_dynamic_tube(0.0, 0.0, yaw=0.0)
    world = build_base_world('b1_insertion_bench', extra_models=(robot, rack, bench, tube))
    # Match lab_world.py front-fill illumination on the -X facing AprilTag panel.
    world.find('world').append(ET.fromstring("""<light name="lab_fill" type="directional">
      <direction>0.45 -0.35 -1</direction><diffuse>0.42 0.44 0.48 1</diffuse>
      <cast_shadows>false</cast_shadows>
    </light>"""))
    return world, (base_x, base_y, base_yaw)


def _wait_future(fut, timeout_s: float):
    ev = threading.Event()
    fut.add_done_callback(lambda _: ev.set())
    if not ev.wait(timeout=timeout_s):
        return None
    return fut.result()


def _create_driver_class():
    import rclpy  # noqa: WPS433
    from atom_operator_interfaces.action import ExecuteTask  # noqa: WPS433
    from rclpy.action import ActionClient  # noqa: WPS433
    from rclpy.node import Node  # noqa: WPS433
    from rclpy.parameter import Parameter  # noqa: WPS433
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data  # noqa: WPS433
    from sensor_msgs.msg import Image as RosImage, JointState  # noqa: WPS433
    from std_msgs.msg import Bool, String  # noqa: WPS433

    class BenchDriver(Node):
        """Minimal fixed-base ROS 2 test harness driving /atom/manip/execute_task."""

        def __init__(self):
            super().__init__(
                'b1_insertion_bench_driver',
                parameter_overrides=[Parameter('use_sim_time', value=True)],
            )
            self.lock = threading.Lock()
            self.joints_ready = False
            self.gripper_status = None
            self.phase_history = []
            self.release_auth_events = []
            self.recent_tags = []
            self.last_rgb_msg = None

            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.stop_pub = self.create_publisher(Bool, '/atom/safety/stopped', latched)
            self.base_state_pub = self.create_publisher(String, '/atom/base/control_state', latched)
            self.brake_pub = self.create_publisher(Bool, '/atom/base/brake', 10)
            self.manip_cli = ActionClient(self, ExecuteTask, '/atom/manip/execute_task')

            self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
            self.create_subscription(String, '/atom/gripper/status', self._on_gripper, 10)
            self.create_subscription(String, '/atom/manip/phase', self._on_phase, latched)
            self.create_subscription(Bool, '/atom/manip/release_authorized', self._on_rel_auth, latched)
            self.create_subscription(String, '/atom/wrist/tag_detections', self._on_tags, 10)
            self.create_subscription(RosImage, '/camera/color/image_raw', self._on_rgb, qos_profile_sensor_data)

            # Republish static safety-clear / base-disabled / brake-locked state so late
            # subscribers always observe consistent parked-base interlocks.
            self.create_timer(0.25, self._tick_interlocks)
            self._tick_interlocks()

        def _tick_interlocks(self):
            now_ns = self.get_clock().now().nanoseconds
            self.stop_pub.publish(Bool(data=False))
            self.brake_pub.publish(Bool(data=True))
            self.base_state_pub.publish(String(data=json.dumps({
                'stamp_ns': max(1, now_ns),
                'stopped': False,
                'enabled': False,
                'owner': 'fine',
                'v': 0.0,
                'w': 0.0,
                'scope': 'fixed_base_b1_insertion_bench',
            })))

        def _on_joints(self, msg: JointState):
            if all(j in msg.name for j in ARM_JOINTS):
                with self.lock:
                    self.joints_ready = True

        def _on_gripper(self, msg: String):
            try:
                data = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            with self.lock:
                self.gripper_status = data

        def _on_phase(self, msg: String):
            sim_s = self.get_clock().now().nanoseconds * 1e-9
            with self.lock:
                if not self.phase_history or self.phase_history[-1]['phase'] != msg.data:
                    self.phase_history.append(dict(sim_s=round(sim_s, 3), phase=msg.data))

        def _on_rel_auth(self, msg: Bool):
            sim_s = self.get_clock().now().nanoseconds * 1e-9
            with self.lock:
                val = bool(msg.data)
                if not self.release_auth_events or self.release_auth_events[-1]['authorized'] != val:
                    self.release_auth_events.append(dict(sim_s=round(sim_s, 3), authorized=val))

        def _on_tags(self, msg: String):
            try:
                data = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            sim_s = self.get_clock().now().nanoseconds * 1e-9
            entry = dict(
                sim_s=round(sim_s, 3),
                seq=data.get('seq'),
                stamp_s=round(int(data.get('stamp_ns', 0)) * 1e-9, 3),
                visible_ids=data.get('visible_ids', []),
                obs_summary=[
                    dict(id=o.get('id'), opt=o.get('optical_mm'))
                    for o in data.get('observations', [])
                ],
            )
            with self.lock:
                self.recent_tags.append(entry)
                if len(self.recent_tags) > 12:
                    self.recent_tags = self.recent_tags[-12:]

        def _on_rgb(self, msg: RosImage):
            with self.lock:
                self.last_rgb_msg = msg

        def sim_time_s(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def wait_sim(self, dur_s: float, wall_limit_s: float = 30.0):
            target_s = self.sim_time_s() + dur_s
            t_end = time.monotonic() + wall_limit_s
            while self.sim_time_s() < target_s and time.monotonic() < t_end:
                time.sleep(0.05)

        def wait_stack_ready(self, timeout_s: float = 60.0) -> bool:
            t0 = time.monotonic()
            while time.monotonic() - t0 < timeout_s:
                self._tick_interlocks()
                with self.lock:
                    j_ok = self.joints_ready
                    gs = self.gripper_status
                g_ok = (
                    isinstance(gs, dict)
                    and bool(gs.get('sensor_fresh'))
                    and not bool(gs.get('system_stopped', True))
                    and not bool(gs.get('holding', True))
                )
                if self.sim_time_s() > 0.1 and j_ok and g_ok and self.manip_cli.server_is_ready():
                    # Wait for manip_skill_server & arm_sim_bridge to cache fresh /joint_states
                    # and /atom/gripper/status before dispatching init_stow.
                    self.wait_sim(0.80, wall_limit_s=15.0)
                    return True
                time.sleep(0.10)
            return False

        def call_task(self, request_id: str, operation: int, slot_id: int, timeout_s: float = 180.0):
            t_wall0 = time.monotonic()
            t_sim0 = self.sim_time_s()
            goal = ExecuteTask.Goal()
            goal.request_id = request_id
            goal.operation = int(operation)
            goal.slot_id = int(slot_id)
            gh = _wait_future(self.manip_cli.send_goal_async(goal), 15.0)
            if gh is None or not gh.accepted:
                return dict(
                    request_id=request_id, operation=operation, slot_id=slot_id,
                    accepted=False, success=False, error_code='REJECTED',
                    message='Goal rejected or timed out',
                    sim_s=round(self.sim_time_s() - t_sim0, 2),
                    wall_s=round(time.monotonic() - t_wall0, 2),
                )
            wrapped = _wait_future(gh.get_result_async(), timeout_s)
            dt_sim = round(self.sim_time_s() - t_sim0, 2)
            dt_wall = round(time.monotonic() - t_wall0, 2)
            if wrapped is None:
                return dict(
                    request_id=request_id, operation=operation, slot_id=slot_id,
                    accepted=True, success=False, error_code='TIMEOUT',
                    message=f'Timed out after {timeout_s:.1f}s',
                    sim_s=dt_sim, wall_s=dt_wall,
                )
            res = wrapped.result
            parsed_msg = res.message
            try:
                parsed_msg = json.loads(res.message)
            except (TypeError, json.JSONDecodeError):
                pass
            return dict(
                request_id=request_id, operation=operation, slot_id=slot_id,
                accepted=True, success=bool(res.success and wrapped.status == 4),
                status=int(wrapped.status), error_code=res.error_code,
                message=parsed_msg, sim_s=dt_sim, wall_s=dt_wall,
            )

    return BenchDriver, ExecuteTask, rclpy


def _grade_bench_trace(trace_path: Path):
    """Call `@eval`'s `grade_nominal_trace(...)` on the single-rack fixed-base trace."""
    from m4_ros2_fullstack_eval import grade_nominal_trace  # noqa: E402

    return grade_nominal_trace(
        trace_path,
        src_station_pose=(0.0, 0.0, 0.0),
        dst_station_pose=(0.0, 0.0, 0.0),
        src_slot_y_rel=SLOT2_Y_REL,
        dst_slot_y_rel=SLOT1_Y_REL,
        require_pick_guide=True,
        require_carry_window=True,
    )


def _trace_joint_diagnostics(trace_path: Path):
    """Lightweight joint chatter / settling diagnostics from the 33-col 1 kHz trace."""
    if not trace_path.is_file() or trace_path.stat().st_size == 0:
        return {}
    arr = np.loadtxt(trace_path, comments='#')
    if arr.ndim != 2 or arr.shape[0] < 10:
        return {}
    diag = dict(rows=int(arr.shape[0]), cols=int(arr.shape[1]), sim_end_s=round(float(arr[-1, 1] * 1e-9), 3))
    if arr.shape[1] >= 32:
        q = arr[:, 26:32]
        dq = np.diff(q, axis=0)
        diag['max_1ms_dq_mrad'] = [round(float(v), 4) for v in (np.max(np.abs(dq), axis=0) * 1000.0)]
        diag['p99_1ms_dq_mrad'] = [round(float(v), 4) for v in (np.percentile(np.abs(dq), 99, axis=0) * 1000.0)]
        diag['release_auth_steps'] = int(np.sum(arr[:, 32] > 0)) if arr.shape[1] >= 33 else 0
    return diag


def _extract_breakdown(grade: dict):
    """Extract canonical breakdown fields from `grade_nominal_trace(...)` output."""
    m = grade.get('metrics', grade) if isinstance(grade, dict) else {}

    def _pick(*keys, default=None):
        for k in keys:
            if k in m:
                return m[k]
            if isinstance(grade, dict) and k in grade:
                return grade[k]
        return default

    return dict(
        schema_valid=_pick('schema_valid'),
        pick_guide_samples=_pick('pick_guide_samples'),
        pick_guide_over_0_30mm=_pick('pick_guide_over_0_30mm'),
        pick_guide_max_radial_mm=_pick('pick_guide_max_radial_mm'),
        place_guide_samples=_pick('place_guide_samples'),
        place_guide_over_0_30mm=_pick('place_guide_over_0_30mm'),
        place_guide_max_radial_mm=_pick('place_guide_max_radial_mm'),
        entered_bore_while_held=_pick('entered_bore_while_held'),
        seat_supported_before_release=_pick('seat_supported_before_release'),
        release_auth_seen=_pick('release_auth_seen'),
        release_drop_mm=_pick('release_drop_mm'),
        release_max_abs_vz_m_s=_pick('release_max_abs_vz_m_s'),
        max_insert_axial_slip_mm=_pick('max_insert_axial_slip_mm'),
        guide_wall_pts=_pick('guide_wall_pts'),
        guide_wall_contact_steps=_pick('guide_wall_contact_steps'),
        guide_wall_max_depth_mm=_pick('guide_wall_max_depth_mm'),
        seat_contact_steps=_pick('seat_contact_steps'),
        neighbor_tube_contact_steps=_pick('neighbor_tube_contact_steps'),
        final_released_contact_steps=_pick('final_released_contact_steps'),
        dst_slot1_radial_err_mm=_pick('dst_slot1_radial_err_mm'),
        all_passed=_pick('all_passed'),
    )


def _terminate_procs(procs):
    # Stop ROS 2 nodes first, then give Gazebo ample time on SIGINT to flush MobileTrace cleanly.
    ros_procs = [(n, p) for n, p in reversed(procs) if n != 'gz_sim']
    gz_procs = [(n, p) for n, p in reversed(procs) if n == 'gz_sim']
    for group, wait_s in ((ros_procs, 10.0), (gz_procs, 30.0)):
        for _, proc in group:
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        for _, proc in group:
            if proc.poll() is None:
                try:
                    proc.wait(timeout=wait_s)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    proc.wait()


def run_bench(out_dir: Path, *, finger_model: str = 'v_cradle_pad',
              dx_mm: float = 10.0, dy_mm: float = 6.4, dyaw_deg: float = -0.12,
              camera_rate: float = 4.0, step_timeout_s: float = 180.0):
    import yaml  # noqa: WPS433

    out_dir.mkdir(parents=True, exist_ok=True)
    log_dir = out_dir / 'logs'
    log_dir.mkdir(parents=True, exist_ok=True)

    trace_path = out_dir / 'b1_trace.tsv'
    sdf_path = out_dir / 'b1_world.sdf'
    bridge_yaml = out_dir / 'bridge.yaml'
    bridge_yaml.write_text(yaml.safe_dump(_bridge_config()))

    world, base_spawn = build_bench_world(
        trace_path, finger_model=finger_model,
        dx_mm=dx_mm, dy_mm=dy_mm, dyaw_deg=dyaw_deg, camera_rate=camera_rate,
    )
    ET.ElementTree(world).write(sdf_path)

    part = f'b1_bench_{os.getpid()}'
    env = {
        **os.environ,
        'GZ_PARTITION': part,
        'GZ_IP': '127.0.0.1',
        'LIBGL_ALWAYS_SOFTWARE': '1',
    }
    os.environ['GZ_PARTITION'] = part
    os.environ['GZ_IP'] = '127.0.0.1'

    BenchDriver, ExecuteTask, rclpy = _create_driver_class()

    proc_specs = [
        ('gz_sim', [
            'gz', 'sim', '-s', '-r', '--headless-rendering',
            '--physics-engine', 'gz-physics-dartsim-plugin', str(sdf_path),
        ]),
        ('ros_gz_bridge', [
            'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
            '--ros-args', '-p', f'config_file:={bridge_yaml}',
        ]),
        ('arm_sim_bridge', [
            'ros2', 'run', 'atom_mobile_manip', 'arm_sim_bridge',
            '--ros-args', '-p', 'use_sim_time:=true',
        ]),
        ('gripper_sim_bridge', [
            'ros2', 'run', 'atom_mobile_manip', 'gripper_sim_bridge',
            '--ros-args', '-p', 'use_sim_time:=true',
        ]),
        ('wrist_perception', [
            'ros2', 'run', 'atom_mobile_manip', 'wrist_perception',
            '--ros-args', '-p', 'use_sim_time:=true',
        ]),
        ('manip_skill_server', [
            'ros2', 'run', 'atom_mobile_manip', 'manip_skill_server',
            '--ros-args', '-p', 'use_sim_time:=true',
        ]),
    ]

    procs = []
    log_files = []
    steps_log = []
    phase_history = []
    release_auth_events = []
    recent_tags = []
    t_wall_start = time.monotonic()

    rclpy.init()
    driver = BenchDriver()
    spin_stop = threading.Event()

    def _spin():
        while rclpy.ok() and not spin_stop.is_set():
            rclpy.spin_once(driver, timeout_sec=0.05)

    spinner = threading.Thread(target=_spin, daemon=True)
    spinner.start()

    sequence_ok = False
    try:
        for name, cmd in proc_specs:
            lf = (log_dir / f'{name}.log').open('w')
            log_files.append(lf)
            p = subprocess.Popen(
                cmd, env=env, stdin=subprocess.DEVNULL,
                stdout=lf, stderr=subprocess.STDOUT, start_new_session=True,
            )
            procs.append((name, p))

        print(
            f'[b1_bench] finger={finger_model} offset=(dx={dx_mm:+.1f}mm, dy={dy_mm:+.1f}mm, '
            f'dyaw={dyaw_deg:+.2f}deg) base_spawn=({base_spawn[0]:+.4f},{base_spawn[1]:+.4f},'
            f'{math.degrees(base_spawn[2]):+.2f}d)',
            flush=True,
        )
        if not driver.wait_stack_ready(timeout_s=60.0):
            raise RuntimeError('Fixed-base manipulation stack did not become ready within 60 s')
        print(f'[b1_bench] Stack ready at t_sim={driver.sim_time_s():.2f}s '
              f'(wall={time.monotonic() - t_wall_start:.1f}s)', flush=True)

        sequence = [
            ('init_stow', ExecuteTask.Goal.OBSERVE, 0),
            ('observe_a2', ExecuteTask.Goal.OBSERVE, 2),
            ('pick_a2', ExecuteTask.Goal.PICK, 2),
            ('observe_b1', ExecuteTask.Goal.OBSERVE, 1),
            ('place_b1', ExecuteTask.Goal.PLACE, 1),
        ]
        sequence_ok = True
        for req_id, op, slot_id in sequence:
            print(f'[b1_bench] -> {req_id} (op={op}, slot={slot_id}) at t_sim={driver.sim_time_s():.2f}s',
                  flush=True)
            res = driver.call_task(req_id, op, slot_id, timeout_s=step_timeout_s)
            if req_id == 'init_stow' and not res['accepted']:
                for retry in range(3):
                    driver.wait_sim(0.40, wall_limit_s=10.0)
                    res = driver.call_task(req_id, op, slot_id, timeout_s=step_timeout_s)
                    if res['accepted']:
                        break
            steps_log.append(res)
            print(
                f'[b1_bench] <- {req_id}: ok={res["success"]} err={res.get("error_code") or "-"} '
                f'sim={res["sim_s"]}s wall={res["wall_s"]}s',
                flush=True,
            )
            if not res['success']:
                sequence_ok = False
                break

        # Allow settled post-release window (>1.0 s sim time) to be captured in 1 kHz trace.
        driver.wait_sim(1.5 if sequence_ok else 0.5, wall_limit_s=20.0)
        with driver.lock:
            phase_history = list(driver.phase_history)
            release_auth_events = list(driver.release_auth_events)
            recent_tags = list(driver.recent_tags)
            last_rgb = driver.last_rgb_msg
        if not sequence_ok and last_rgb is not None:
            try:
                import cv2  # noqa: WPS433
                arr_rgb = np.frombuffer(last_rgb.data, dtype=np.uint8).reshape(last_rgb.height, last_rgb.width, 3)
                bgr = cv2.cvtColor(arr_rgb, cv2.COLOR_RGB2BGR) if last_rgb.encoding.lower() == 'rgb8' else arr_rgb
                cv2.imwrite(str(out_dir / 'last_wrist_rgb.png'), bgr)
            except Exception:  # noqa: BLE001
                pass
    finally:
        spin_stop.set()
        spinner.join(timeout=2.0)
        _terminate_procs(procs)
        for lf in log_files:
            lf.close()
        driver.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    total_wall_s = round(time.monotonic() - t_wall_start, 2)
    diag = _trace_joint_diagnostics(trace_path)
    if trace_path.is_file() and trace_path.stat().st_size > 0:
        grade = _grade_bench_trace(trace_path)
    else:
        grade = dict(
            schema_valid=False,
            schema_error='trace_missing_or_empty',
            metrics={},
            checks={},
            all_passed=False,
        )
    breakdown = _extract_breakdown(grade)
    overall_passed = bool(sequence_ok and breakdown.get('all_passed'))
    breakdown['all_passed'] = overall_passed

    report = dict(
        mode='b1_fixed_base_insertion_bench',
        config=dict(
            finger_model=finger_model,
            dx_mm=dx_mm,
            dy_mm=dy_mm,
            dyaw_deg=dyaw_deg,
            base_spawn_xyz_yaw=[round(base_spawn[0], 6), round(base_spawn[1], 6), 0.0005, round(base_spawn[2], 6)],
            camera_rate=camera_rate,
        ),
        total_wall_s=total_wall_s,
        sequence_ok=sequence_ok,
        steps=steps_log,
        phase_history=phase_history,
        release_auth_events=release_auth_events,
        recent_tags=recent_tags,
        diagnostics=diag,
        breakdown=breakdown,
        grade_nominal_trace=grade,
        all_passed=overall_passed,
    )
    (out_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False, default=float) + '\n')

    print('=== B1 INSERTION BENCH BREAKDOWN ===', flush=True)
    for k in (
        'pick_guide_over_0_30mm',
        'place_guide_over_0_30mm',
        'entered_bore_while_held',
        'seat_supported_before_release',
        'release_drop_mm',
        'release_max_abs_vz_m_s',
        'max_insert_axial_slip_mm',
        'guide_wall_pts',
        'neighbor_tube_contact_steps',
        'all_passed',
    ):
        print(f'  {k}: {breakdown.get(k)}', flush=True)
    print(f'  total_wall_s: {total_wall_s} | sim_end_s: {diag.get("sim_end_s")}', flush=True)
    if not overall_passed:
        raise SystemExit(1)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--finger-model', choices=['v_cradle_pad', 'flat_audited'], default='v_cradle_pad')
    p.add_argument('--dx-mm', type=float, default=10.0,
                   help='Visual/rack X offset in mm relative to nominal (default: +10.0)')
    p.add_argument('--dy-mm', type=float, default=6.4,
                   help='Visual/rack Y offset in mm relative to nominal (default: +6.4)')
    p.add_argument('--dyaw-deg', type=float, default=-0.12,
                   help='Visual/rack yaw offset in deg relative to nominal (default: -0.12)')
    p.add_argument('--camera-rate', type=float, default=4.0,
                   help='Wrist RGB camera update rate in Hz (default: 4.0)')
    p.add_argument('--step-timeout-s', type=float, default=180.0,
                   help='Wall timeout per ExecuteTask step in seconds (default: 180.0)')
    p.add_argument('--out', type=Path, required=True, help='Output directory for SDF, trace, logs, report.json')
    args = p.parse_args()
    run_bench(
        args.out,
        finger_model=args.finger_model,
        dx_mm=args.dx_mm,
        dy_mm=args.dy_mm,
        dyaw_deg=args.dyaw_deg,
        camera_rate=args.camera_rate,
        step_timeout_s=args.step_timeout_s,
    )


if __name__ == '__main__':
    main()

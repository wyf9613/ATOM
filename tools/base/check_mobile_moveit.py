#!/usr/bin/env python3
"""Plan only, with the mobile assembly parked. No controller or joint command client."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Transform
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetMotionPlan, GetPositionFK, GetStateValidity
import rclpy
import xacro
import yaml


def parameters(top):
    share = Path(get_package_share_directory('atom_mobile_description'))
    vendor = Path(get_package_share_directory('xarm_moveit_config')) / 'config'

    def load(path):
        return yaml.safe_load((vendor / path).read_text())

    def expand(suffix):
        path = share / suffix / f'atom_mobile.{suffix}.xacro'
        return xacro.process_file(str(path), mappings={'base_top_height': str(top)}).toxml()

    ompl = {}
    for path in (
        'moveit_configs/ompl_planning.yaml',
        'moveit_configs/ompl_defaults.yaml',
        'uf850/ompl_planning.yaml',
    ):
        ompl.update(load(path))
    return dict(
        robot_description=expand('urdf'),
        robot_description_semantic=expand('srdf'),
        robot_description_kinematics=load('uf850/kinematics.yaml'),
        robot_description_planning=load('uf850/joint_limits.yaml'),
        allow_trajectory_execution=False,
        publish_robot_description=False,
        moveit_controller_manager='moveit_simple_controller_manager/MoveItSimpleControllerManager',
        moveit_simple_controller_manager=load('uf850/fake_controllers.yaml'),
        default_planning_pipeline='ompl',
        planning_pipelines=['ompl'],
        ompl=ompl,
    )


def verify(node, report, *, parked_only=False):
    def call(kind, name, req):
        client = node.create_client(kind, name)
        try:
            if not client.wait_for_service(timeout_sec=40):
                raise RuntimeError(f'{name} unavailable')
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=15)
            if not future.done():
                raise TimeoutError(name)
            return future.result()
        finally:
            node.destroy_client(client)

    arm = [f'joint{i}' for i in range(1, 7)]
    state = RobotState()
    state.joint_state.name = arm + [
        'left_wheel_joint',
        'right_wheel_joint',
        'left_finger_joint',
        'right_finger_joint',
    ]
    state.joint_state.position = [0.0] * len(state.joint_state.name)
    state.multi_dof_joint_state.header.frame_id = 'map'
    state.multi_dof_joint_state.joint_names = ['mobile_world']
    parked = Transform()
    parked.rotation.w = 1.0
    state.multi_dof_joint_state.transforms = [parked]

    def validate():
        result = call(
            GetStateValidity, '/check_state_validity', GetStateValidity.Request(robot_state=state)
        )
        if 'parked_valid' not in report:
            report['parked_valid'] = result.valid
            report['parked_contacts'] = [
                dict(pair=[c.contact_body_1, c.contact_body_2],
                     depth_m=c.depth, position_m=[c.position.x, c.position.y, c.position.z])
                for c in result.contacts
            ]
        if not result.valid:
            report['contacts'] = [[c.contact_body_1, c.contact_body_2] for c in result.contacts]
            raise ValueError(f'Assembly collision or invalid state: {report}')

    def fk():
        req = GetPositionFK.Request(robot_state=state, fk_link_names=['link_base', 'gripper_tcp'])
        req.header.frame_id = 'map'
        result = call(GetPositionFK, '/compute_fk', req)
        assert result.error_code.val == MoveItErrorCodes.SUCCESS
        return {
            name: [p.pose.position.x, p.pose.position.y, p.pose.position.z]
            for name, p in zip(result.fk_link_names, result.pose_stamped)
        }

    validate()
    if parked_only:
        report['passed'] = True
        return
    report['start_m'] = fk()
    assert (
        math.dist(report['start_m']['link_base'], [0.0, 0.0, report['base_top_height_m'] + 0.805])
        < 1e-6
    )
    request = GetMotionPlan.Request()
    plan = request.motion_plan_request
    plan.group_name = 'uf850'
    plan.start_state = state
    plan.num_planning_attempts = 3
    plan.allowed_planning_time = 5.0
    plan.max_velocity_scaling_factor = 0.1
    plan.max_acceleration_scaling_factor = 0.1
    target = [0.12, -0.10, -0.08, 0.06, 0.08, -0.04]
    plan.goal_constraints = [
        Constraints(
            joint_constraints=[
                JointConstraint(
                    joint_name=name,
                    position=q,
                    tolerance_above=0.01,
                    tolerance_below=0.01,
                    weight=1.0,
                )
                for name, q in zip(arm, target)
            ]
        )
    ]
    result = call(GetMotionPlan, '/plan_kinematic_path', request).motion_plan_response
    report['moveit_code'] = result.error_code.val
    assert result.error_code.val == MoveItErrorCodes.SUCCESS
    trajectory = result.trajectory.joint_trajectory
    assert set(trajectory.joint_names) == set(arm)
    assert not result.trajectory.multi_dof_joint_trajectory.points
    assert len(trajectory.points) >= 2
    for point in trajectory.points:
        assert len(point.positions) == len(arm) and all(map(math.isfinite, point.positions))
        for name, q in zip(trajectory.joint_names, point.positions):
            state.joint_state.position[arm.index(name)] = q
        validate()
    assert all(abs(a - b) <= 0.010001 for a, b in zip(state.joint_state.position, target))
    report['waypoints_checked'] = len(trajectory.points)
    report['goal_rad'] = target
    report['end_m'] = fk()
    assert math.dist(report['end_m']['gripper_tcp'], report['start_m']['gripper_tcp']) > 0.001
    report['passed'] = True


def main(output, top, *, parked_only=False, omit_action_clients=False):
    if omit_action_clients and not parked_only:
        raise ValueError('Controller comparison is for stationary checks only')
    if parked_only and not math.isclose(top, 0.169, abs_tol=1e-9) and not math.isclose(top, 0.15, abs_tol=1e-9):
        raise ValueError('Static check requires the nominal TRACER 2.0 (0.169 m) or legacy (0.15 m) deck')
    if not math.isfinite(top) or top <= 0:
        raise ValueError("Expected positive deck height")
    if not Path('/.dockerenv').exists() or any(
        p.parent.name != 'lo' and int(p.read_text(), 16) & 1
        for p in Path('/sys/class/net').glob('*/flags')
    ):
        raise RuntimeError('Run the planning check inside Docker with --network none')
    if not __debug__:
        raise RuntimeError('Run with assertions enabled')
    output.parent.mkdir(parents=True, exist_ok=True)
    report = dict(
        passed=False,
        base_top_height_m=top,
        scope='Stationary planar base, joint planning only, no execution',
    )
    with tempfile.TemporaryDirectory() as tmp, output.with_suffix('.log').open('w') as log:
        config = Path(tmp) / 'params.yaml'
        params = parameters(top)
        if parked_only:
            assert params['allow_trajectory_execution'] is False
            report['scope'] = 'Parked zero state validity only, no plan or execution'
            if omit_action_clients:
                del params['moveit_simple_controller_manager']
            report['omit_action_clients'] = omit_action_clients
            report['keep_plugin'] = os.environ.get('ATOM_TRIAL_KEEP_MOVEIT_PLUGIN') == '1'
            report['model_sha256'] = {
                key: hashlib.sha256(params[key].encode()).hexdigest()
                for key in ('robot_description', 'robot_description_semantic')
            }
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        cmd = [
            'ros2',
            'run',
            'moveit_ros_move_group',
            'move_group',
            '--ros-args',
            '--params-file',
            str(config),
        ]
        if os.environ.get('ATOM_TRIAL_KEEP_MOVEIT_PLUGIN') == '1':
            # Keep the plugin mapped through move_group shutdown on MoveIt 2.12.4.
            cmd[2:2] = ['--prefix', 'env LD_PRELOAD=libmoveit_simple_controller_manager.so']
        proc = subprocess.Popen(cmd, start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            rclpy.init()
            try:
                node = rclpy.create_node('parked_planning_check')
                try:
                    verify(node, report, parked_only=parked_only)
                finally:
                    node.destroy_node()
            finally:
                rclpy.try_shutdown()
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=5)
            report['move_group_exit'] = proc.returncode
            report['passed'] = report['passed'] and proc.returncode == 0
            output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
            print(report)
    if not report["passed"]:
        raise RuntimeError("Planning or move_group shutdown failed")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument(
        '--base-top-height', type=float, default=0.169, help='Diagnostic input in metres'
    )
    parser.add_argument('--parked-only', action='store_true', help='Only query nominal state validity')
    parser.add_argument('--omit-action-clients', action='store_true',
                        help='Stationary diagnostic without a fake trajectory controller list')
    args = parser.parse_args()
    main(args.output, args.base_top_height, parked_only=args.parked_only,
         omit_action_clients=args.omit_action_clients)

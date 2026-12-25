"""Unit tests for MobileManipSupervisor interlocks (nominal + 8 fault controls)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from supervisor import ArmState, MissionState, MobileManipSupervisor, Telemetry


def test_nominal_a_to_b_mission_transitions():
    sup = MobileManipSupervisor(expected_rack='small', src_tag=2, dst_tag=1)
    assert sup.transition(MissionState.DRIVE_TO_A, Telemetry(0.0, arm_state=ArmState.STOW)).base_drive_permitted
    assert sup.transition(MissionState.PARKED_AT_A, Telemetry(5.0, base_drive_locked=True)).state == MissionState.PARKED_AT_A
    assert sup.transition(MissionState.OBSERVE_A, Telemetry(5.5, base_drive_locked=True)).arm_deploy_permitted
    assert sup.transition(
        MissionState.PICK_A,
        Telemetry(7.0, base_drive_locked=True, arm_state=ArmState.DEPLOYED,
                  tag_rack='small', tag_id=2, tag_age_s=0.1),
    ).arm_deploy_permitted
    held = dict(base_drive_locked=True, arm_state=ArmState.DEPLOYED, holding_tube=True,
                left_contact_pts=2, right_contact_pts=2, q_left_mm=-11.84, q_right_mm=-11.84,
                q_hold_ref_mm=-11.84)
    assert sup.transition(MissionState.LIFT_RETREAT_A, Telemetry(11.0, **held)).arm_deploy_permitted
    held_stow = dict(**held)
    held_stow['arm_state'] = ArmState.CARRY_STOW
    assert sup.transition(MissionState.CARRY_STOW, Telemetry(16.0, **held_stow)).state == MissionState.CARRY_STOW
    assert sup.transition(MissionState.DRIVE_TO_B, Telemetry(17.0, **held_stow)).base_drive_permitted
    assert sup.transition(MissionState.PARKED_AT_B, Telemetry(24.0, **held_stow)).state == MissionState.PARKED_AT_B
    assert sup.transition(MissionState.REOBSERVE_B, Telemetry(25.0, **held_stow)).arm_deploy_permitted
    assert sup.transition(
        MissionState.PLACE_B,
        Telemetry(28.0, **held, tag_rack='small', tag_id=1, tag_age_s=0.08),
    ).arm_deploy_permitted
    assert sup.transition(
        MissionState.RETREAT_STOW_B,
        Telemetry(34.0, base_drive_locked=True, arm_state=ArmState.DEPLOYED, holding_tube=False),
    ).arm_deploy_permitted
    assert sup.transition(
        MissionState.COMPLETE,
        Telemetry(38.0, base_drive_locked=True, arm_state=ArmState.STOW, holding_tube=False),
    ).state == MissionState.COMPLETE


def test_fault_drive_blocked_when_arm_deployed():
    sup = MobileManipSupervisor()
    dec = sup.transition(MissionState.DRIVE_TO_A, Telemetry(1.0, arm_state=ArmState.DEPLOYED))
    assert not dec.base_drive_permitted and dec.state == MissionState.FAULT_HOLD
    assert 'arm_not_stow' in dec.fault_reason


def test_fault_drive_with_tube_requires_carry_stow():
    sup = MobileManipSupervisor()
    dec = sup.transition(
        MissionState.DRIVE_TO_B,
        Telemetry(10.0, arm_state=ArmState.DEPLOYED, holding_tube=True,
                  left_contact_pts=2, right_contact_pts=2),
    )
    assert not dec.base_drive_permitted and dec.state == MissionState.FAULT_HOLD
    assert 'not_carry_stow' in dec.fault_reason


def test_fault_arm_deploy_blocked_while_base_moving_or_unlocked():
    sup = MobileManipSupervisor()
    dec = sup.transition(MissionState.OBSERVE_A, Telemetry(2.0, base_v_mps=0.05, base_drive_locked=True))
    assert not dec.arm_deploy_permitted and dec.state == MissionState.FAULT_HOLD
    sup2 = MobileManipSupervisor()
    dec2 = sup2.transition(MissionState.OBSERVE_A, Telemetry(2.0, base_v_mps=0.0, base_drive_locked=False))
    assert not dec2.arm_deploy_permitted and dec2.state == MissionState.FAULT_HOLD


def test_fault_transit_contact_loss_latches_hold():
    sup = MobileManipSupervisor()
    tel_ok = Telemetry(10.0, arm_state=ArmState.CARRY_STOW, holding_tube=True,
                       left_contact_pts=2, right_contact_pts=2, q_left_mm=-11.84, q_right_mm=-11.84,
                       q_hold_ref_mm=-11.84)
    assert sup.transition(MissionState.DRIVE_TO_B, tel_ok).base_drive_permitted
    tel_drop = Telemetry(12.5, arm_state=ArmState.CARRY_STOW, holding_tube=True,
                         left_contact_pts=0, right_contact_pts=0, q_left_mm=-13.2, q_right_mm=-13.2,
                         q_hold_ref_mm=-11.84)
    dec = sup.check_base_drive(tel_drop)
    assert not dec.base_drive_permitted and dec.state == MissionState.FAULT_HOLD
    assert 'contact_lost' in dec.fault_reason


def test_fault_overtravel_latches_hold():
    sup = MobileManipSupervisor()
    tel = Telemetry(12.0, arm_state=ArmState.CARRY_STOW, holding_tube=True,
                    left_contact_pts=1, right_contact_pts=1, q_left_mm=-13.0, q_right_mm=-13.0,
                    q_hold_ref_mm=-11.84)
    dec = sup.check_carry_step(tel)
    assert dec.state == MissionState.FAULT_HOLD and 'overtravel' in dec.fault_reason


def test_fault_wrong_rack_or_stale_tag_rejected():
    sup = MobileManipSupervisor(expected_rack='small', src_tag=2, dst_tag=1)
    dec1 = sup.transition(MissionState.PICK_A, Telemetry(3.0, tag_rack='four', tag_id=2, tag_age_s=0.05))
    assert dec1.state == MissionState.FAULT_HOLD and 'wrong_rack' in dec1.fault_reason
    sup2 = MobileManipSupervisor(expected_rack='small', src_tag=2, dst_tag=1)
    dec2 = sup2.transition(MissionState.PICK_A, Telemetry(3.0, tag_rack='small', tag_id=2, tag_age_s=0.65))
    assert dec2.state == MissionState.FAULT_HOLD and 'stale_tag' in dec2.fault_reason


def test_fault_lidar_obstacle_blocks_drive():
    sup = MobileManipSupervisor()
    dec = sup.check_base_drive(Telemetry(4.0, arm_state=ArmState.STOW, lidar_blocked=True))
    assert not dec.base_drive_permitted and dec.state == MissionState.FAULT_HOLD


def test_reset_returns_safe_idle_without_auto_resume():
    sup = MobileManipSupervisor()
    sup.transition(MissionState.DRIVE_TO_A, Telemetry(1.0, arm_state=ArmState.DEPLOYED))
    assert sup.state == MissionState.FAULT_HOLD
    dec = sup.reset(Telemetry(2.0, arm_state=ArmState.STOW))
    assert dec.state == MissionState.IDLE_STOW
    assert not dec.base_drive_permitted and not dec.arm_deploy_permitted
    assert dec.fault_reason is None

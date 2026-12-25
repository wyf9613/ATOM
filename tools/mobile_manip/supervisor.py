"""Deterministic whole-robot mobile manipulation supervisor & safety interlocks.

Enforces ROADMAP 2027 S1 Stage 2/3 hard interlocks:
  1. Base drive is forbidden unless arm_state in {STOW, CARRY_STOW}; if holding a
     tube, continuous bilateral positive-depth contact & no overtravel are mandatory.
  2. Arm deployment is forbidden unless base is parked/settled (|v|, |w| below
     standstill bounds), base_drive_locked is True, and station Tag observation is
     fresh, matches expected rack profile, and has not timed out.
  3. Any bilateral contact loss or jaw overtravel (>1.0 mm past hold) while holding
     a tube immediately latches FAULT_HOLD, locking both base and arm; reset clears
     faults to IDLE_SAFE without auto-resuming motion.
"""
from dataclasses import dataclass, field
from enum import Enum
from typing import List, Optional


class MissionState(str, Enum):
    IDLE_STOW = 'IDLE_STOW'
    DRIVE_TO_A = 'DRIVE_TO_A'
    PARKED_AT_A = 'PARKED_AT_A'
    OBSERVE_A = 'OBSERVE_A'
    PICK_A = 'PICK_A'
    LIFT_RETREAT_A = 'LIFT_RETREAT_A'
    CARRY_STOW = 'CARRY_STOW'
    DRIVE_TO_B = 'DRIVE_TO_B'
    PARKED_AT_B = 'PARKED_AT_B'
    REOBSERVE_B = 'REOBSERVE_B'
    PLACE_B = 'PLACE_B'
    RETREAT_STOW_B = 'RETREAT_STOW_B'
    COMPLETE = 'COMPLETE'
    FAULT_HOLD = 'FAULT_HOLD'


class ArmState(str, Enum):
    STOW = 'STOW'
    DEPLOYED = 'DEPLOYED'
    CARRY_STOW = 'CARRY_STOW'


@dataclass
class Telemetry:
    sim_time_s: float
    base_v_mps: float = 0.0
    base_w_rps: float = 0.0
    base_drive_locked: bool = True
    arm_state: ArmState = ArmState.STOW
    holding_tube: bool = False
    left_contact_pts: int = 0
    right_contact_pts: int = 0
    q_left_mm: float = 4.0
    q_right_mm: float = 4.0
    q_hold_ref_mm: Optional[float] = None
    lidar_blocked: bool = False
    tag_id: Optional[int] = None
    tag_rack: Optional[str] = None
    tag_age_s: float = 0.0


@dataclass
class InterlockDecision:
    state: MissionState
    base_drive_permitted: bool
    arm_deploy_permitted: bool
    fault_reason: Optional[str] = None


class MobileManipSupervisor:
    STANDSTILL_V_MPS = 0.003
    STANDSTILL_W_RPS = 0.008
    MAX_TAG_AGE_S = 0.50
    OVERTRAVEL_MM = 1.0
    MAX_PAIR_SYNC_MM = 0.30

    def __init__(self, expected_rack: str = 'small', src_tag: int = 2, dst_tag: int = 1):
        self.expected_rack = expected_rack
        self.src_tag = src_tag
        self.dst_tag = dst_tag
        self.state = MissionState.IDLE_STOW
        self.fault_reason: Optional[str] = None
        self.history: List[dict] = []

    def _record(self, event: str, t_s: float, detail: str = ''):
        self.history.append(dict(t_s=round(t_s, 4), state=self.state.value,
                                 event=event, detail=detail))

    def _latch_fault(self, reason: str, t_s: float) -> InterlockDecision:
        self.state = MissionState.FAULT_HOLD
        self.fault_reason = reason
        self._record('FAULT_HOLD', t_s, reason)
        return InterlockDecision(
            state=self.state,
            base_drive_permitted=False,
            arm_deploy_permitted=False,
            fault_reason=reason,
        )

    def _is_settled(self, tel: Telemetry) -> bool:
        return (
            abs(tel.base_v_mps) <= self.STANDSTILL_V_MPS
            and abs(tel.base_w_rps) <= self.STANDSTILL_W_RPS
            and tel.base_drive_locked
        )

    def _bilateral_ok(self, tel: Telemetry) -> Optional[str]:
        if tel.left_contact_pts <= 0 or tel.right_contact_pts <= 0:
            return f'contact_lost(L={tel.left_contact_pts},R={tel.right_contact_pts})'
        if abs(tel.q_left_mm - tel.q_right_mm) > self.MAX_PAIR_SYNC_MM:
            return f'jaw_desync({abs(tel.q_left_mm - tel.q_right_mm):.3f}mm)'
        if tel.q_hold_ref_mm is not None and tel.q_left_mm < tel.q_hold_ref_mm - self.OVERTRAVEL_MM:
            return f'jaw_overtravel(q={tel.q_left_mm:.2f}mm,ref={tel.q_hold_ref_mm:.2f}mm)'
        return None

    def check_base_drive(self, tel: Telemetry) -> InterlockDecision:
        if self.state == MissionState.FAULT_HOLD:
            return InterlockDecision(self.state, False, False, self.fault_reason)
        if tel.lidar_blocked:
            return self._latch_fault('lidar_obstacle_or_timeout', tel.sim_time_s)
        if tel.holding_tube:
            if tel.arm_state != ArmState.CARRY_STOW:
                return self._latch_fault(f'drive_rejected_arm_not_carry_stow({tel.arm_state.value})',
                                         tel.sim_time_s)
            err = self._bilateral_ok(tel)
            if err:
                return self._latch_fault(f'transit_grasp_fault:{err}', tel.sim_time_s)
        else:
            if tel.arm_state != ArmState.STOW:
                return self._latch_fault(f'drive_rejected_arm_not_stow({tel.arm_state.value})',
                                         tel.sim_time_s)
        return InterlockDecision(self.state, True, False, None)

    def check_arm_deploy(self, tel: Telemetry, *, require_tag: Optional[int] = None) -> InterlockDecision:
        if self.state == MissionState.FAULT_HOLD:
            return InterlockDecision(self.state, False, False, self.fault_reason)
        if not self._is_settled(tel):
            return self._latch_fault(
                f'arm_rejected_base_not_settled(v={tel.base_v_mps:.4f},w={tel.base_w_rps:.4f},locked={tel.base_drive_locked})',
                tel.sim_time_s,
            )
        if tel.holding_tube:
            err = self._bilateral_ok(tel)
            if err:
                return self._latch_fault(f'arm_hold_fault:{err}', tel.sim_time_s)
        if require_tag is not None:
            if tel.tag_rack != self.expected_rack:
                return self._latch_fault(f'wrong_rack(got={tel.tag_rack},exp={self.expected_rack})',
                                         tel.sim_time_s)
            if tel.tag_id != require_tag:
                return self._latch_fault(f'wrong_tag(got={tel.tag_id},exp={require_tag})',
                                         tel.sim_time_s)
            if tel.tag_age_s > self.MAX_TAG_AGE_S or tel.tag_age_s < 0.0:
                return self._latch_fault(f'stale_tag(age={tel.tag_age_s:.3f}s)', tel.sim_time_s)
        return InterlockDecision(self.state, False, True, None)

    def check_carry_step(self, tel: Telemetry) -> InterlockDecision:
        if self.state == MissionState.FAULT_HOLD:
            return InterlockDecision(self.state, False, False, self.fault_reason)
        if not tel.holding_tube:
            return InterlockDecision(self.state, False, True, None)
        err = self._bilateral_ok(tel)
        if err:
            return self._latch_fault(f'carry_lost:{err}', tel.sim_time_s)
        return InterlockDecision(self.state, tel.arm_state == ArmState.CARRY_STOW, True, None)

    def transition(self, target: MissionState, tel: Telemetry) -> InterlockDecision:
        if self.state == MissionState.FAULT_HOLD:
            return InterlockDecision(self.state, False, False, self.fault_reason)
        if target in (MissionState.DRIVE_TO_A, MissionState.DRIVE_TO_B):
            dec = self.check_base_drive(tel)
            if not dec.base_drive_permitted:
                return dec
        elif target == MissionState.OBSERVE_A:
            dec = self.check_arm_deploy(tel)
            if not dec.arm_deploy_permitted:
                return dec
        elif target == MissionState.PICK_A:
            dec = self.check_arm_deploy(tel, require_tag=self.src_tag)
            if not dec.arm_deploy_permitted:
                return dec
        elif target == MissionState.LIFT_RETREAT_A:
            dec = self.check_arm_deploy(tel)
            if not dec.arm_deploy_permitted:
                return dec
            if not tel.holding_tube:
                return self._latch_fault('lift_without_grasp_confirmation', tel.sim_time_s)
        elif target == MissionState.REOBSERVE_B:
            dec = self.check_arm_deploy(tel)
            if not dec.arm_deploy_permitted:
                return dec
        elif target == MissionState.PLACE_B:
            dec = self.check_arm_deploy(tel, require_tag=self.dst_tag)
            if not dec.arm_deploy_permitted:
                return dec
        self.state = target
        self._record('TRANSITION', tel.sim_time_s, target.value)
        return InterlockDecision(
            state=self.state,
            base_drive_permitted=(target in (MissionState.DRIVE_TO_A, MissionState.DRIVE_TO_B)),
            arm_deploy_permitted=(target in (
                MissionState.OBSERVE_A, MissionState.PICK_A, MissionState.LIFT_RETREAT_A,
                MissionState.REOBSERVE_B, MissionState.PLACE_B, MissionState.RETREAT_STOW_B,
            )),
        )

    def reset(self, tel: Telemetry) -> InterlockDecision:
        """Reset clears FAULT_HOLD to IDLE_STOW with ALL actuators locked; never auto-resumes."""
        self.state = MissionState.IDLE_STOW
        self.fault_reason = None
        self._record('RESET_SAFE', tel.sim_time_s, 'manual_reset_no_autoresume')
        return InterlockDecision(self.state, False, False, None)

# Assumptions and Open Questions

Items remain open until evidence is linked in `docs/DECISIONS.md`.

| ID | Item | Current treatment |
|---|---|---|
| A-001 | The commercial arm may be a UFactory xArm 850. | Candidate only; do not build against it yet. |
| A-002 | Ubuntu and ROS 2 will be used for integration. | Direction accepted; exact versions unconfirmed. |
| A-003 | Fiducials may be placed at workstations. | Preferred baseline, subject to lab approval. |
| A-004 | Real Opentrons Flex and DynaPro NanoStar access will be available. | Unconfirmed; maintain a representative test fixture plan. |
| A-005 | Precise insertion into the real DynaPro is required. | Unconfirmed; this changes sensing/control requirements. |
| A-006 | The inherited physical gripper matches the received F3Z and report. | Must be checked by inspection and measurement. |
| A-007 | Magnetic sensing can verify grasp force. | Only threshold-based contact was shown; force calibration is missing. |
| A-008 | The mobile base can carry and power the selected arm safely. | Requires payload, CoM, overturning moment and power data. |
| A-009 | Printed bracket fasteners match the actual arm, camera, PCB and gripper interfaces. | STL geometry checked on 2026-10-07; actual thread depths, mating parts, print dimensions and load capacity remain unverified. See `PRINTED_BRACKET_FASTENERS_20261007.md`. |
| A-010 | The ESP32 DevKit VIN and URT1 logic power can share an external regulated 5 V rail. | Proposed wiring only. Confirm exact ESP32 board and URT1 revision, existing servo supply voltage, regulator capacity and grounding; measure rails before connection. See `ESP32_URT1_POWER_20261007.md`. |
| A-011 | The physical rack, vessel and target numbering are still undecided. | Evaluate the four-slot Gazebo fixture and both five-hole V1 sizes separately. Never infer the rack type from a Tag ID alone. |
| A-012 | The wrist optical centre, loaded pinch centre and usable finger opening match the nominal CAD estimates. | Unverified. The 210 mm review section differs from the nominal TCP. Only consider a revised bracket after checking these quantities. See [design review](HORIZONTAL_TAG_DESIGN.md). |

## Questions for supervisors and partner teams

1. What exact arm has been ordered, with what controller and delivery date?
2. What Ubuntu/ROS 2 versions are required by the arm and mobile-base teams?
3. What is the exact sample-transfer workflow and success criterion?
4. Is real instrument insertion mandatory, and what is the true tolerance?
5. Can fiducials or structured fixtures be attached to each workstation?
6. Which cameras, force/torque sensors and compute hardware are available?
7. What laboratory safety review and emergency-stop architecture are required?
8. Can the previous team provide firmware, ROS code, wiring, raw data and a handover session?
9. What are the base payload, power, mounting, docking and navigation interfaces?

## 2026-12-14 · Simplified button probe

[Bench candidates](BUTTON_SIMPLE.md) assume axial compliance, interchangeable complete rods, local supply of the exact lever switch and a suitable compression spring. Actual key recess, lateral error, required force, allowable travel, sourcing and print tolerances are unconfirmed.

## 2026-12-14 · Wireless trigger feasibility

Check battery holder fit outside the nominal 22 mm grip, antenna clearance, switch contact reliability at coin-cell voltage, peak supply sag, packet loss and stopping delay. The USB BP1 input circuit assumes 5 V and needs reassessment. Calibrate trip and release force over orientations, speeds and repeated cycles before selecting thresholds. No wireless or load measurements yet.

## 2026-12-14 · W1 bench gates

[W1](BUTTON_W1.md) assumes the exact JDY-23 revision supports E7 A1 and the documented reply layout. Check unverified 3 V low-current dry contact operation against Omron’s 5 V, 1 mA reference, CR2032 sag during connected use, insulation, antenna clearance, actual lead exit, fasteners, tooling access and cable fit. Trigger force range, allowable instrument peak force, stopping distance, TCP, BLE latency and runtime remain unknown.

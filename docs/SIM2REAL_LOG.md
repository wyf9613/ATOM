# Simulation-to-Real Log

Record every material mismatch between the robot model/simulation and measured hardware.

| Date | Subsystem | Simulated assumption | Real measurement | Correction | Validation |
|---|---|---|---|---|---|
| TBD | Gripper | Finger travel and joint limits from CAD | Pending | Pending | Pending |
| TBD | Gripper | Mass/inertia from CAD materials | Reported mass 580 g; measurement pending | Pending | Pending |
| TBD | Mount | CAD flange-to-gripper transform | Pending | Pending | Pending |
| TBD | TCP | TCP at nominal cuvette centreline | Pending calibration | Pending | Pending |
| TBD | Perception | Ideal camera extrinsics | Pending calibration | Pending | Pending |
| TBD | Collision | Simplified collision meshes | Pending clearance tests | Pending | Pending |

For each entry, attach units, measurement method, configuration/revision and the test that closes the discrepancy.


## 2026-12-13 · Isolated contact replay (tools/pick)

One nominal fixed-rack trial in MuJoCo 3.3.7. UF850 vendor frames with prescribed kinematics, artificial joint armature for the ideal motion source, no arm mesh contacts, symmetric surrogate fingers with 44 mm nominal open gap and 200 mm flange-to-tip length. No G1 linkage or ATOM V2 hardware calibration. Uses a fronto-parallel, known rack orientation, ideal wrist intrinsics, simulated tag pixels and ground-truth contact checks. Tube walls rendered blue with a non-contact highlight for legibility. Physical samples N=0, model uncertainty unknown. Before hardware comparison measure pad shape/compliance/friction, actual jaw speed, travel and load, TCP, hand-eye and fixture geometry, and validate release and stopping separately. See docs/TUBE_PICK_PLAN.md.

## 2026-12-13 · ATOM V2 wrist re-observation

- Source: Docker atom-sim-offline:20261212, mobile Xacro, original finger STL, adapter V2, camera bracket V3, D435i nominal box. TCP in the description is 222.5 mm from the flange along tool Z. A candidate grasp section 210 mm from the flange is used inside the fingertips. The difference is intentional. No measured optical transform or real gripper stroke.
- Model-only choices: flange clocking −90°, wrist optical axis along the gripper, pitch 60° down, known vertical rack attitude. Two moving contact boxes with stiff prescribed arm tracking and simplified slide dynamics, no cable or full-arm collision verification. The simulation uses exact contact pairs, tube tilt, slip and bottom support to terminate stages. Physical counterparts unvalidated. An aborted episode stops the simulator and is not a hardware stop.
- The parked TRACER body and pedestal are fixed at the review height of 0.955 m. No navigation, payload dynamics or stopping-distance experiment. Kinematic pose, optical intrinsics and camera frame timing are idealized. Reprojection error alone did not reject a synthetic 1° calibration error.
- Hardware sample count 0. Revalidate instrument geometry and insertion clearance, loaded hand-eye transform, slot offset, printed tags, tube movement in the fingers and real contact detection with an empty nonhazardous fixture. Simulation thresholds are not acceptance specifications.

## 2026-12-14 · Wrist check of a second tube in the destination

- Docker MuJoCo, fixed TRACER, V2 wrist pitch 60°, 640×480 RGB. Nine deterministic episodes, one per condition and direction listed in [the trial log](REOBSERVATION.md#slot-inspection). Two contained a second free 15 g simulated tube. Both ended without payload-to-resident contact or release. Hardware trials 0. No statistical error bounds.
- The camera transform and rack attitude are ideal. The gate depends on a white edge seen through the opening and a cyan simulated wall. A transparent tube can transmit the same background. A lighting or focus change can reject a real empty opening. The station could change after inspection. No continuous occupancy sensing, real-time latency validation, recovery path or safety guarantee.
- Before relying on this observation, test actual empty and occupied guides with representative clear tubes, reflections, load, camera calibration drift and partial views. Evaluate independent sensing if the backgrounds are indistinguishable.

## 2026-12-14 · Level V2, Tag 2

Two identical deterministic resets in the parked fixture stopped at the gripper base box versus the front rail before closure. A separate projected STL sweep also places vertices within the rail later in the planned feed. This does not locate first physical contact. Camera, grasp and fixture dimensions remain nominal. No hardware samples or uncertainty estimate. See [conditions and traces](REOBSERVATION.md#level-tag).

## 2026-12-14 · Fixture-dependent geometry review

- One source model per case, no hardware measurements or new physics trials. The four-slot Gazebo model has a 99.5 mm Tag-to-axis depth. The two five-hole prototype drawings specify 39 mm. A camera-body shift inferred from one does not transfer to the others.
- The review assumes a level tool, nominal housing-centred optics, zero finger joints and a 210 mm section from the flange. Collision boxes, mesh intersections and projected distances have distinct meanings. Calibrate the optical centre, finger travel, loaded grip, Tag-to-seat transform and printed or cut dimensions before inferring a placement tolerance. [Geometry and checks](HORIZONTAL_TAG_DESIGN.md).

## 2026-12-14 · V1S/V2S button probe

[Nominal CAD](BUTTON_SIMPLE.md) passed five STEP part round trips and nine displacement samples per rod (0–8 mm in 1 mm steps, two spring envelopes). No lever dynamics, switching, surface friction, stop latency or real load measured. Physical n = 0, uncertainty unknown. Do not use the geometric stop as a motion command.

## 2026-12-14 · W1 wireless bench design

Nominal W1 STEP checks include 646 intersection tests, two rods at nine axial positions each, two spring envelopes, fastener clearance samples and cap lift. The original 13 mm slot position interfered with a 4.5 mm washer. Tested trial heights 13.6 and 17 mm instead and relieved the cover. Seven synthetic host tests passed including simulated loss of communications. No physical samples, uncertainty estimates, on-air BLE measurements, measured clicks or gripper trials. See [bench plan](BUTTON_W1.md).

## 2026-12-14 · Gazebo four-slot G1 approach

Two independent simulated pre-observations requested a horizontal tool. Measured joint FK gave −3.738° and −2.083° at the first recorded observation. One completed approach had a 37.53 px radial residual at the second lock on 640×480 wrist RGB. All 84 recorded frames from that lock retained ID 1 in offline JPEG detection. The other run timed out during alignment. The completed run had a wrapper error after execution. No physical samples, no loss-of-view or grip validation, no estimate of real calibration uncertainty. The G1 front reference and wrist transform cannot be transferred to the ATOM gripper. See [measurements and limitations](GAZEBO_G1_REVIEW.md).

## 2026-12-15 · G1 RGB projection check

One unperturbed four-slot Gazebo run completed both segments. At the second lock the measured vertical offset was +51.01 px. Projection from measured simulated joints attributed +47.40 px to the pitch term at that pose. The median projection discrepancy was 0.33 px over 316 paired images of 317 using a 5 ms pairing window. This compares two outputs of the same simulation. It gives no physical calibration bound. Hardware n = 0. All 79 frames from lock retained ID 1. Blind advance and pickup remain untested. [Recording and method](GAZEBO_G1_REVIEW.md)

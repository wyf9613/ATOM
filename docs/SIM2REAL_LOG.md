# Simulation-to-Real Log

## 2026-12-27 — M4 Sim-to-Real full ROS 2 stack boundaries (`atom_mobile_manip`, branch `gemini/ros2-full-stack`)

- **Identical upper ROS 2 topology, swappable HAL (`mobile_manip.launch.py`)**: Verified full 15-node ROS 2 Jazzy graph (`map_server`, `amcl`, `ekf_filter_node`, 8 Nav2 servers, `mission_manager`, `fine_adjust_server`, `base_velocity_gate`, `atom_wrist_perception`, `atom_manip_skill_server`, `atom_mobile_manip_coordinator`, plus Gazebo HAL bridges `atom_arm_sim_bridge` & `atom_gripper_sim_bridge`) on strictly existing onboard sensors with zero `/sim/truth` in control/navigation (`99.984%` bilateral carry over `111.42 s`, `(1.46, 1.34, 0.00) mm` Station B placement error, 8/8 `/atom/safety/stop` cross-subsystem interlocks).
- **Explicit hardware transition gates**: Gazebo runtime overrides (`odom0_config[11]=False` in EKF, `rotate_to_heading_angular_vel=0.35 / max_angular_accel=1.5` in Nav2, `data_timeout_s=2.5` in `fine_adjust_server`, `backend:=gazebo` bridges) are scoped strictly to `backend:=gazebo` and are NOT applied on `backend:=external`. Real hardware commissioning still requires: (1) A05 physical V3 bracket hand-eye/intrinsics/TCP calibration (replacing temporary `+34.3403 mm` offset), (2) A04 physical pedestal & footprint tape measurement, (3) real ESP32 magnetic-sensor grasp verification & force calibration, (4) physical E-stop relay wiring across TRACER 2.0 and xArm 850, and (5) native Ubuntu A06 `150 ms` timing verification ([M4_ROS2_FULLSTACK_20261227.md](M4_ROS2_FULLSTACK_20261227.md)).

## 2026-12-25 — Whole-robot mobile manipulation M1 & M2 boundaries (`gemini/mobile-manip-sim`)

- **Unified DART whole-robot dynamics (`atom_mobile_dart.urdf.xacro`)**: Combines TRACER 2.0 (`0.169 m`, nominal `55 kg` body / `2 kg` wheels pending weighing), `0.805 m` pedestal (`0.36 × 0.32 m` placeholder), 6-DOF UF850 (`JointTrajectoryController` torque PID with wrist `j4–j6` gains tuned for 1 ms DART stability), `atom_gripper_gz` (`mu = 0.88` explicitly injected on all 4 finger segments, `±4.8 N` leader limit), and wrist `sim_rgb`. Planar parked brake in `atom::MobileTrace` models real electromagnetic wheel lock while parked without constraining vertical floor contact; physical TRACER 2.0 brake compliance and floor unevenness remain to be measured ([M1_PARKED_6DOF_20261225.md](M1_PARKED_6DOF_20261225.md)).
- **Two-station & complex chemistry lab transfer (`m2_station_a_to_b.py`, `m3_chem_lab_transfer.py`)**: Uses ONLY existing onboard sensors (`/sim/odom + /sim/imu` fusion at `v ≤ 0.11 m/s, w ≤ 0.32 rad/s`, live forward Livox `/sim/scan` + `/sim/scan_low` `±35.2°`, wrist RGB), live `MobileManipSupervisor` interlocks (with `150 ms` DART 1 ms contact-flicker debounce in M3), MoveIt-verified `±30 mm` 3×3 6-DOF IK compensation grids, `20 mm` slotted rack guide pocket (preserving `28 mm` guide height; vs `15.6 mm` real circular hole), and explicit temporary `+34.3403 mm` optical-to-jaw lateral offset. Physical deployment still requires A05 hand-eye/TCP calibration, real Nav2/AMCL + Livox 3D point-cloud filtering, hardware E-stop, and native Ubuntu A06 `150 ms` timing verification ([M2_MOBILE_TRANSFER_20261225.md](M2_MOBILE_TRANSFER_20261225.md), [M3_CHEM_LAB_TRANSFER_20261225.md](M3_CHEM_LAB_TRANSFER_20261225.md)).

## 2026-12-25 — Track 1 simulation integration boundaries (A03, A04, A07, A08)

- **A03 `atom_gripper_gz` (`libatom_rack_pinion_coupling.so`)**: Simulated rack-and-pinion coupling uses `Kp=9000 N/m, Kd=20 N·s/m, Ki=200000 N/(m·s)` at `1 ms` DART steps with `±40 N` coupling clamp and leader `JointTrajectoryController` `position_i_min/max = ±0.15 N, cmd_cap = ±5.0 N`; assumes uniform `0.05 N/finger` Coulomb friction and `0.88` silicone-to-tube friction. Real backlash, gear tooth compliance, motor current-to-force nonlinearities, and wet glass friction remain unmeasured ([A03_ROS2_STRESS_20261225.md](A03_ROS2_STRESS_20261225.md)).
- **A04 MoveIt 2 whole-robot planning**: Verified free-space self-collision and TRACER 2.0 chassis/wheel/pedestal clearance (`0/474` substeps colliding) with `base_top_height=0.169 m` and provisional `0.36 × 0.32 m` pedestal; excludes external lab bench/rack collision geometry, cable harness envelopes, and dynamic base-arm coupling ([A04_MOVEIT_PLAN_20261225.md](A04_MOVEIT_PLAN_20261225.md)).
- **A07 dynamic fixed-station `small` rack transfer**: Uses a 3-axis horizontal gantry carrying `atom_gripper_gz`, an `18 mm` slotted guide-plate pocket (vs `15.6 mm` nominal circular hole with `0.30 mm/side` radial play), and explicit `+34.3403 mm` lateral compensation for the known temporary simulation camera-to-jaw offset; real transfer requires A05 physical camera/TCP calibration, real 6-DOF xArm 850 servo compliance, and glass-tube optical/friction validation ([A07_DYNAMIC_LOOP_20261225.md](A07_DYNAMIC_LOOP_20261225.md)).
- **A08 dual-scan jitter/dropout stress**: Verified ROS 2 DDS two-process pairing, `500 ms` wall/ROS timeout enforcement, single-layer dropouts, `600 ms` total blackout, and early low-layer obstacle latching under `LOCALHOST` single-CPU replay; does not replace physical Livox point-cloud filtering, real network jitter, or physical braking distance ([A08_SCAN_STRESS_20261225.md](A08_SCAN_STRESS_20261225.md)).

## 2026-12-12 — Headless mobile navigation with a fixed upper assembly

The explicit Gazebo variant imports the handover simulation's 55 kg body,
2 kg per wheel, inertias, 340 mm track and four frictionless contact spheres.
These are inherited model inputs with unknown physical uncertainty. Payload
geometry comes from the modular description. Support, camera and bracket
mass contributions remain incomplete. Upper joints are fixed for this run.
No test of loaded stability, wheel slip, braking performance or grasping.

The world extrudes occupied runs in the robotics-lab PGM at 50 mm per pixel
to 0.8 m walls. Unknown cells remain open in physics. Two ideal 10 Hz planar
scans replace point-cloud processing. A 100 Hz IMU is checked for output.
Wheel odometry is bridged directly to the filtered odometry topic without
an EKF. AMCL is seeded at a known location. Gazebo model pose is used only
for scoring. This scenario does not reproduce the chemistry laboratory,
sensor calibration, physical stop latency or hardware emergency stopping.

[Results, conditions and limitations](MOBILE_SIM_PLAN_20261212.md).

## 2026-10-22 — Modular mobile description and Jazzy interface verification

User-supplied XY centering and chassis-top-to-arm height 0.805 m are composed
through `base_top` / `arm_mount`. Nominal 0.15 m top height gives a calculated
0.955 m ground-to-arm mounting plane; top height and support envelope are not
measured. Mount yaw is an explicitly unconfirmed parameter. The chassis model
is a simplified review envelope, without accepted mass/inertia data or a
whole-body physics/control claim.

Targeted Ubuntu 24.04 / Jazzy container build: 11 packages pass, including the
pinned TRACER/UGV sources and odometry, CMake and command-watchdog patches.
45 regression checks pass, including one ROS/fake-serial supervisor integration
check; urdfdom accepts the single-root mobile model. Nine ideal-base interface
checks pass; runtime TF resolves 0.805 m from base_top to link_base. Ten actual
Nav2/localisation nodes activate with synthetic scan/odom, and one current-pose
goal succeeds with the base gate stopped. Five production fine-adjust action
checks pass with synthetic corrections: rejection while stopped, exclusive
goal/success, stop/zero, cancel and stale-target abort.

These are final single-run functional checks, not physical accuracy or
stopping-time samples. No CAN, real arm/gripper/camera/IMU, force data or
whole-robot dynamics were exercised. Full production Docker build and the
original arm Gazebo trajectory baseline were not rerun. The 300 ms downstream
timeout/50 ms polling period, 0.5 s input/state freshness bounds and velocity
limits are software settings, not measured stop performance. Machine-readable
evidence and exact environment/pins are in
[validation_summary.json](data/mobile/20261022/validation_summary.json).

## 2026-10-03 — Reinforced adapter v2 geometry supersedes v1

The review CAD now places the robot flange contact plane at inherited x=80.8 mm, 52 mm behind the gripper rear plane x=28.8 mm; the prior 64.2 mm v1 separation is historical. ESP32 moved to a separate lower-shell bracket opposite the camera. No robot-description transform, payload, inertia, TCP or collision model was updated: printed fit and measured transforms remain prerequisites. The provisional lowest electronics envelope is z=-97 mm and must enter future collision/clearance validation. See [CAD v2](../source_cad/backplate/v2/README.md).

## 2026-10-03 — New mechanical adapter review CAD

The open backplate v1 places its gripper rear contact plane at inherited-CAD x = 28.8 mm and nominal robot flange plane at x = 93.0 mm (64.2 mm separation). This is an unvalidated design transform, not a hardware measurement, and has not replaced the existing neutral/provisional simulation mounting transform. The camera bracket v2 and side-mounted ESP32 carrier also remain separate CAD assemblies without calibrated TF, mass/inertia or collision integration. After physical manufacture/fit validation, measure flange-to-gripper and camera/TCP transforms and mass/inertia, then update modular Xacro and simplified collision descriptions. Source/limits: [backplate CAD v1](../source_cad/backplate/v1/README.md).

Record every material mismatch between the robot model/simulation and measured hardware.

| Date | Subsystem | Simulated assumption | Real measurement | Correction | Validation |
|---|---|---|---|---|---|
| 2026-08-29 | Gripper | Migrated limits of -15 to +5 mm per finger, 0.03 m/s maximum and simplified terminal-pad collisions | Pending physical measurement | Retain as explicitly provisional inputs in robot-independent Xacro | Standalone description tests pass; no physical validation |
| 2026-08-29 | Gripper | Total 0.58 kg distributed as 0.48/0.05/0.05 kg with box inertias | Previous report states 580 g; scale measurement and component mass properties pending | Retain traceable approximation | Xacro mass test passes; no physical validation |
| 2026-08-29 | Mount | Gripper mount coincident and axis-aligned with xArm `link_eef` | Pending adapter/quick-disconnect measurement | Neutral placeholder `xyz=0 0 0` m, `rpy=0 0 0` rad | Combined Xacro and override test pass; not validated on hardware |
| 2026-08-29 | TCP | `xyz=-0.0018 0 0.170536` m from `gripper_base` | Pending calibration | Retain inherited nominal value | Description test passes; no physical validation |
| TBD | Perception | Ideal camera extrinsics | Pending calibration | Pending | Pending |
| 2026-09-24 | Wrist camera comparison fixture | Gazebo RGB-only or one RGB-D camera, 640×480 px, 10 Hz, 1.0472 rad horizontal FOV; both modes use the current provisional fixed transform from the temporary G1 base of `xyz=[-0.080, 0, 0.060] m`, `rpy=[0, -1.5708, 0] rad`, with optical axis aligned to gripper +Z; 0.040 m AprilTag per slot and simplified opaque tubes | Physical camera models, depth noise on transparent tubes, bracket transform, hand-eye/TCP and rack dimensions remain unmeasured | Keep camera choice open; use the same provisional under-gripper pose and scene perturbation for both modes, then replace the transform with measured bracket/hand-eye calibration | The earlier side-mounted pose detected tag ID 1 in one manual image per mode; the first forward-looking trial at `xyz=[-0.065, 0, 0.100] m` was self-occluded. The revised current mount subsequently supported nominal pre-observation and two-segment approach in both modes, with independent simulated-truth errors recorded below. These are simulation results, not mount calibration or procurement evidence |
| 2026-09-25 | Two-stage visual observation contract | Pre-observation consumes `/atom/pre_observation_target` (`geometry_msgs/msg/PoseStamped`, `link_base`); its z field carries the pre-observation TCP height and yaw carries `theta_true + U(-5°, +5°)`. The independent target-pose node publishes a default TCP target at 0.35 m along that bearing on `/atom/pre_observation_pose`; the execution node moves there and outputs Tag 1/2 poses in robot coordinates. The planned approach consumes a valid selected-Tag observation and performs constrained horizontal correction in two segments; environmental obstacle avoidance is deferred | Base localisation error, camera coverage and obstacle map are not measured; the input topic is currently published by the provisional demo rather than the base system | Replace the provisional input publisher with the base/rack localisation output after that interface is measured. Calibrate Tag-to-slot, camera-to-gripper and TCP transforms before approach execution | `pre_observation_target_pose` and `pre_observation_demo` are implemented as a simulation baseline; nominal RGB/RGB-D obstacle-free approach passed once each; no grasp or placement validation |
| 2026-09-25 | Two-segment Tag approach simulation baseline | Proposed front reference point lies 0.20 m along gripper extension from `link_eef`; first/second segment standoffs from the selected Tag plane are 0.40/0.10 m. `link_eef` height/roll/pitch stay fixed while x/y/yaw and camera visibility are constrained; selected-Tag RGB/RGB-D estimates are published/logged at a provisional maximum processing rate of 5 Hz but only the first segment's latest valid estimate seeds the second plan | Front-point length, camera mount, tag plane geometry, depth behavior, valid-observation latency and reachable constrained paths are not calibrated or validated on hardware; environmental obstacle geometry is absent from MoveIt | Repeat the obstacle-free baseline under rack perturbations and observation noise; then add measured collision geometry, hardware transforms and online replanning if needed | An earlier nominal RGB/RGB-D pair reported 0.1017/0.1002 m standoff and 0.0022/0.0006 m lateral error **against each run's visual target estimate**. Later independently checked successful runs (RGB seed `2026092504`, RGB-D seed `2026092502`) had true horizontal error 12.573/11.587 mm and true standoff error 12.491/10.598 mm against theoretical rack geometry; see [single-run comparison](RGB_VS_RGBD_SINGLE_RUN_COMPARISON_20260925.md). Different runs and reference frames must not be merged into a single accuracy claim. |
| 2026-09-24 | Two-level four-slot transfer fixture | One rack on a static upper shelf; four vertical front-facing tags with IDs 0–3; transparent dynamic tube initially in slot 1 with twelve wall facets and closed bottom, provisional 0.015 kg mass, 0.007 m outer radius, 0.095 m length, friction coefficient 0.6; experiment-world gravity 9.81 m/s². The current task is slot 1 (tag 1) to slot 2 (tag 2) within this rack | Real fixture dimensions, material, mass/inertia, friction and depth response on glass/plastic pending | Keep visual transparency separate from collision/inertia; replace the approximate hollow wall with measured geometry/material inputs; derive both task targets from measured tag-to-slot transforms | Gazebo entities spawned, one G1 `drive_joint` command to 0.5 rad reported success, both camera modes decoded front tag ID 0, and observation trajectories completed. In one static world run, 289 tube pose messages over 5 s wall-clock showed z within 1.215–1.216 m while seated in slot 1; this is simulator stability only, with physical uncertainty unknown. Tag 1/2 observations and Tag 1 approach targets now pass nominal simulation; calibrated grasp/place target generation, contact grasp and slot-to-slot transfer have not passed |
| 2026-09-25 | RGB repeated-run robustness | The team's separate RGB test used 10 runs and reported 4 planning-failure terminations (4/10). The individual trial conditions and logs are not yet in this repository | Hardware and cross-view performance remain unknown; the current simulation does not fuse depth into Tag pose | Archive all ten trial records with seeds, viewing angles, planner/controller result codes and theoretical-vs-estimated Tag pose; investigate whether errors arise in perception, boundary alignment or planning | Team-reported aggregate: N=10 RGB runs, 4 planning failures. This is a condition-specific count, not an estimated field success rate or a measured RGB-D advantage |
| TBD | Collision | Simplified collision meshes | Pending clearance tests | Pending | Pending |
| 2026-08-29 | xArm 850 software baseline | Official generic six-axis `uf850` at pinned vendor commit | Arm delivered; controller/firmware, serial calibration, payload and TCP remain pending | Restrict the baseline to eight core vendor packages, add an ATOM-owned server-only wrapper and keep the custom gripper modular | Two consecutive runs after the controller-readiness fix: nine packages compiled; Xacro passed; six joint states and `world -> link_eef` TF present; both controllers active; MoveIt produced six points; 0.05 rad joint-1 offset and return over 2 s per leg completed with maximum reported simulated final-joint error 0.000050 rad across the two runs (test tolerance 0.02 rad) |
| 2026-09-03 | Bare-arm trajectory planning/control | Generic vendor `uf850`, exactly six arm joints, no gripper; current visible demo offsets are `[+0.70, -0.45, -0.55, +0.50, +0.45, -0.50]` rad at MoveIt velocity/acceleration scaling 0.05 | Physical path accuracy, payload, TCP, collision clearance and controller behavior pending commissioning | Keep `uf850_arm_only.launch.py` and its MoveIt plan-and-execute acceptance test independent of custom-gripper integration | Initial two Docker/Gazebo Harmonic runs passed the smaller trajectory; subsequent six-joint visible-motion run produced 69 points for both offset and return, with maximum simulated final-joint error 0.010035 rad against a 0.02 rad tolerance |
| 2026-09-03 | Arm actuator response | DART rigid-body simulation driven by saturated joint-space PD torques; gains `[1000, 1000, 1000, 800, 800, 1000]` N·m/rad, damping gains `[30, 30, 25, 15, 8, 5]` N·m·s/rad and vendor URDF effort limits `[200, 200, 90, 68, 19, 19]` N·m | Motor/gearbox/servo response, current, temperature, delay, friction, compliance, backlash and payload dependence pending measurement | Treat parameters as nominal only; retain the official ideal path as regression baseline and identify the physical plant before predictive-control work | One DART nominal-dynamics run completed offset and return with maximum final error 0.015873/0.016712 rad (0.03 rad tolerance); 100 Hz controller-state report found maximum transient error 0.019042 rad. This validates software plumbing, not physical fidelity |
| 2026-09-03 | Gazebo physics backend | Bullet Featherstone was used for the ideal position-interface baseline | No physical comparison yet | Use DART for the torque-driven nominal dynamics path | During development, Bullet reported velocity signs inconsistent with position change and isolated 20–100 rad/s wrist-joint spikes; DART produced internally consistent response for the passing nominal test. Backend selection still requires sim-to-real validation |
| 2026-09-10 | Post-grasp transfer | Ideal arm-only Gazebo model; fixed `world`-frame poses; `link_eef` used as TCP; grasp success simulated; no attached tube or workstation collision objects | Gripper TCP, mount, workstation frames, grasp feedback, tube load and collision clearances remain pending measurement/integration | Keep target publication and staged execution interfaces, then replace the provisional TCP/targets and add combined SRDF, attached-object and collision-aware planning | One ideal-simulation run at 0.05 velocity/acceleration scaling completed lift, transfer and descent at Cartesian fraction 1.0; maximum measured constrained-stage orientation error 0.057725 rad, maximum vertical lateral component 0.002713 m, and maximum constrained-stage final-position error 0.000010 m. Limits were 0.09 rad, 0.004 m and 0.003 m respectively; N=1, so no uncertainty or repeatability claim is made |

| 2026-09-11 | Planned shared-workspace perception and avoidance | D-011 fixed targets and obstacle-free, arm-only motion do not model camera invalid depth/occlusion, attached tube or human intrusion | No camera calibration, dynamic-obstacle or hardware-stop measurements yet | Add measured static geometry, calibrated TCP/targets, attached tube and injected perception/stop faults before shared-space validation; see roadmap Phase 4a/4b | Planned only; no new simulation or physical validation in this documentation update |

For each entry, attach units, measurement method, configuration/revision and the test that closes the discrepancy.

## Operator GUI — 2026-09-30

Demo arm/base/battery states are synthetic. Fake ROS messages/services validate the software gateway only. No physical stopping, base motion, camera-stream timing or wireless link measurement has been performed. Robot-local supervisor must retain stop inhibition across GUI/process disconnect or restart; browser controls cannot replace the hardware emergency-stop chain.

2026-09-30 follow-up: actual headless Gazebo RGB telemetry reaches the GUI gateway with 2 status snapshots 1 s apart, advancing source timestamps, JPEG, controller diagnostics, gripper and tool TF. This validates monitoring interoperability only. Hardware joint namespace, vendor RobotMsg errors, system time, calibrated TCP, camera properties and software-stop implementation differ and need independent tests; base navigation is absent from this simulation.

Gazebo control increment: observation uses ExecuteTask/MoveIt and GazeboSimSystem. Software stop deactivates uf850_traj_controller after goal cancellation; standstill uses fresh simulated velocity below 0.01 rad/s with three samples, supplemented by two position snapshots 1 s apart in the integration test. This mechanism must not be copied to hardware without testing vendor stop/hold semantics and measured stop behavior. Simulation has no hardware E-stop circuit; status reports not_applicable. Pick/place/navigation remain unsupported.

RGB-D workflow monitor: full-image depth validity is defined as finite values in (0.08,2.00) m; 32FC1 is m and 16UC1 is normalized mm→m. GUI PnP uses provisional 40 mm tags and camera_info; the active approach controller still uses its original detector/TF. Current RGB-D Gazebo monitoring does not establish depth accuracy on transparent tubes. Stage progress values are discrete presentation weights rather than measured trajectory completion percentages.

### Existing transfer monitored by GUI (2026-09-30)

One Gazebo run completed MOVE_TO_PICK, VERTICAL_LIFT, CONSTRAINED_TRANSFER and VERTICAL_DESCENT using existing provisional fixed targets. Single-run results are in `tmp/operator_gui/workflow/run_20260930_043337/transfer_summary.json`; no success-rate estimate. Simulated grasp verification is explicitly exposed in GUI; physical grasp and placement are false/unvalidated. The preview path no longer imposes 2 Hz backend + 1 Hz browser cadence. Camera frame rates are wall-clock delivery/encoding rates, not hardware optical or network benchmark results.

2026-09-30 preview measurement: depth mode, 640×480, one Gazebo run using software rendering; final 4.94 s wall-clock window contained 49 RGB and 49 depth frames. Received and encoded preview rates were approximately 9.7 frames/s for both streams. This measures ROS gateway delivery/encoding, not browser display FPS or wireless/hardware performance. Samples: `tmp/operator_gui/transfer_camera_measurement.json`.

### Correction: legacy transfer targets do not match the tube scene (2026-09-30)

The previous default-to-transfer GUI launcher decision was incorrect for the tube experiment and is superseded. Default is restored to `approach`; `transfer` must be explicitly selected and labelled as a legacy fixed-target motion test. Nominal scene coordinates from source: robot spawn [-0.2, -0.54, 1.021] m with yaw -1.571 rad; tube centre [0.530, -1.035, 1.2155] m in Gazebo. Converting into the nominal robot base frame gives approximately [0.495, 0.730, 0.195] m. Legacy pick uses [0.32085, 0.24571, 0.22907] m for link_eef, with no calibrated finger/TCP conversion. These poses are not the same target; the Gazebo spawn transform differs from the temporary identity ROS world-to-base TF. This is a source-based nominal calculation, not measured pose accuracy. Do not relabel the fixed-target motion PASS as a tube transfer or simply substitute the tube centre for the flange target. Full integration still requires Tag-to-slot/TCP conversion, collision-aware reachability, gripper/contact verification and physical transfer/release.

### Same-frame rack estimate and bounded realignment (2026-09-30)

A GUI-observed approach failure was reproduced: initial alignment passed against its frozen pose, then independent latest single-tag PnP positions changed the inferred normal and gave 0.0696 m lateral error against the unchanged 0.025 m bound. Rack estimation now deduplicates marker contours, fits tags 1/2 jointly in one image using provisional 0.040 m size / 0.070 m spacing, rejects reprojection RMS >2 px, and requires a fresh coherent pair for normal/selected pose. It uses observed image data and TF, not simulator truth. Motion still freezes observations per trajectory. After settling, the updated ray and distance are checked; up to three corrective alignment motions are allowed, otherwise the task fails. Limits on height, tilt, visibility and ray width are unchanged. GUI exposes a realignment phase and the updated geometric error rather than the prior frozen error.

First depth-mode run after the change passed alignment and perpendicular approach: updated-ray lateral 0.0151 m; final estimated plane distance 0.1016 m, frozen-ray lateral approximately 0.0002 m. Conditions: nominal static rack, software rendering, N=1, uncalibrated simulator geometry; no uncertainty/reliability or physical grasp claim. Report `tmp/operator_gui/workflow/run_20260930_045125/approach_report.json`. This run needed zero corrective motions; retry exhaustion and correction execution still require separate validation. Three synthetic-image regression tests verify known board pose, subpixel noise/rigid spacing and inconsistent-corner rejection; 16 gateway/sensor/geometry tests passed in the Jazzy container.

Final-code depth repeat also passed both approach segments and `tube_workflow_check.py --require-success`, with RGB/depth/Tag/joints and terminal heartbeat delivered to GUI. Report: `tmp/operator_gui/workflow/run_20260930_045345/approach_report.json`; final frozen-snapshot plane distance 0.101015 m and ray lateral 0.002645 m. Two nominal successful runs do not establish reliability.

2026-09-30 module refactor regression: existing simulation geometry, nominal TCP, camera setup, motion tolerances and hardware assumptions preserved. Observe and approach reuse one visual task node; legacy bare-arm/transport algorithms are capabilities shared by regression clients. Tests and single-run conditions in REFACTOR_TEST_REPORT. This changes code composition, not physical calibration or hardware capability; safety supervisor validation applies only to the separate fixed Observe Gazebo mode.

## 2026-10-01 — Coarse XY input and multi-tag rack identity

Simulation-only change: rack tag-centre XY receives independent uniform ±0.025 m axis noise; pre-observation TCP z remains nominally exact. This replaces ±5° yaw noise, so the two input models are not equivalent localization distributions. Scene truth generates the initial hint only; subsequent rack/selected tag poses are image PnP + TF. All configured rack IDs (0..3) must appear in one coherent pre-observation fit, then only the selected observed target drives alignment. RGB/Depth full tag1 approach each passed once; tag3 Depth observation passed once. No uncertainty or success-rate inference, no real calibration or depth-fusion claim. Actual measured coarse position noise, rack inventory/geometry, camera-to-TCP offset and multi-rack identity need verification before hardware deployment. [Regression evidence](TAG_RACK_TEST_20261001.md).

## 2026-10-01 — First depth-fused rack approach

Nominal Gazebo static rack, software rendering, seed 20260925, XY noise ±0.025 m/axis, target tag1. Registered depth now constrains the RGB board distance/normal. Initial fused approach completed once. In 87 correlated paired frames within that run, mean position error relative to nominal scene truth decreased from 1.549 mm (RGB PnP) to 0.611 mm (fusion); this is not hardware accuracy, repeatability or an independent-trial uncertainty estimate. Real depth artifacts, bias, occlusion, registration/time offset and hand-eye/TCP error are not reproduced/validated. [Method](DEPTH_FUSION.md); generated evidence `tmp/operator_gui/workflow/run_20261001_133323/depth_fusion_comparison.json`. This supersedes the earlier depth-quality-only implementation note for current depth mode.

## 2026-10-03 — First bounded motor motion preparation

User provided successful STS3215 PING: ID1, 1 Mbps, mode0, feedback valid; tight endpoint1917 and open endpoint2688 encoder counts, one observation each; earlier closed1944/1917 variation means endpoint repeatability remains unmeasured. User-reported adapter approximately7.5V; feedback raw voltage76–77, temperature19–21, load0. Actual rated voltage not independently confirmed. Positive encoder change opens.

Provisional inward bounds1937–2668 (20counts margin) selected for first manual test. At open2688 ARM rejects; manually reposition torque-off into range (~2660) before arming. Speed20counts/s, raw load abort20, voltage raw72–82, temperature40 are conservative provisional test gates, not measured safe force or hardware protection. Default JOG_ONLY limits commands to +/-5counts and rejects OPEN/CLOSE. Magnetic close remains uncalibrated. Completion tolerance reduced from5 to1count so a 5count step cannot immediately report done without approaching target. Host heartbeat console required. No physical motion or new upload performed by agent; software stop is best effort, not emergency stop.

## 2026-10-03 — Lubricated three-cycle sweep PASS

Evidence: tmp/gripper_bringup/sweep_20261003_150022_860815/. Condition label lubricated_load80; user reported WD-40 Multi-Use on metal slide rail, provisional firmware load threshold80. N=1 run with3cycles/72completed segments across nominal waypoints2000–2600; all segment verifications passed, no auto fault recovery, torque release confirmed at cleanup. Quantitative summary: {"summary": {"passed": true, "failure": null, "torque_release_confirmed": true, "condition": "lubricated_load80", "requested_cycles": 3, "completed_segments": 72, "waypoints": [2200, 2300, 2400, 2100, 2500, 2000, 2600, 2300], "sampled_peak_abs_load": 52, "notes": "Encoder-only verification. Sampled load is not calibrated force. No automatic fault reset."}, "max_abs_error_counts": 3, "durations_ms": [1501, 2132], "directions": {"open": {"segments": 36, "max_sampled_load": 44, "mean_segment_peak": 41.78}, "close": {"segments": 36, "max_sampled_load": 52, "mean_segment_peak": 41.78}}}. Peak values are approximately100ms-sampled raw servo loads, not force; encoder error is not measured physical displacement uncertainty. No matched unlubricated run at threshold80: lubricant effect cannot be isolated. Not full mechanical stroke/contact or calibrated force validation.


## 2026-10-03 — Real gripper control boundary

The ESP32 bridge emits real encoder/raw servo/magnetic telemetry with system clock. It does not publish synthetic gripper joint angles or replace existing Gazebo drive_joint feedback. Converting counts to jaw opening/joint position needs measured geometry (G02); force/grasp are unknown. Real gripper recipes reject simulation clock; combined visual/arm recipe also requires separate hardware verification, because current task executive contains simulation inputs. One successful empty-gripper sweep (N=1run,3cycles/72segments) is not simulated grasp success or physical transport acceptance. Protocol/HTTP simulation tests do not drive COM4. See GRIPPER_SYSTEM_INTEGRATION.md.

## 2026-10-03 — Gripper ROS software acceptance with fake serial

Generated ControlGripper Action and native Jazzy bridge/UI adapter passed real ROS messaging with a protocol fake device. Covered SI magnetic telemetry, read-only ARM rejection, session exclusion, segmented position commands, uncalibrated-force rejection, in-motion cancellation with STOP/latched fault/manual recovery, and caller-heartbeat expiry with hold rather than torque release. Also passed 21 protocol/serial,14 HTTP gateway,7 sweep regression tests and native C++ motor state/policy checks. No hardware port opened, no firmware uploaded, no physical motion. Fake telemetry/elapsed times provide no physical force, stopping-distance, latency or reliability evidence. Grasp remains unverified; G01–G09 hardware requirements and joint arm safety acceptance remain open. Logs: tmp/gripper_integration/.


## 2026-10-03 — Local UI live telemetry connection recovery

N=1 observed reconnect after bounded STREAM ON startup retries, CP2102 USB serial at115200baud, local Linux UI gateway; log tmp/gripper_bringup/operator_hardware.jsonl. Fresh STS feedback and valid address0x14 magnetic samples reached the HTTP state API; armed=false,moving=false,fault=null. A snapshot reported position1937 encoder counts, voltage77raw,temp27raw,load0raw. These are device telemetry without independent measurement or uncertainty characterization. No ARM, RESET, JOG or torque-release request was issued in this check. Position lies outside2000–2600 UI enable range; no position/motion/force acceptance claim.


### 2026-10-03 — Live disarmed telemetry restored after stream loss

N=1 follow-up local USB connection: device position2193counts,armed=false,moving=false,fault=null, motor_fresh=true,sensor_valid=true,sensor_fresh=true at HTTP state API. Only startup/telemetry commands issued by the agent. Software regressions cover stream silence recovery without ARM/RESET and fault latching on an armed board reboot. No physical motion, stopped-load retention, force or stopping-latency result is established. Raw serial/HTTP evidence remains under tmp/gripper_bringup/ and tmp/gripper_integration/.


## 2026-10-03 — Continuous motion software change, no physical acceptance

Fake-device tests verify one absolute MOVE request, normal Stop/cancel without a fault or torque release, same-session resume without RESET/ARM, old-firmware rejection and actual-fault latching. Native firmware tests verify a single WritePosEx target,absolute2000–2600 request bounds,continuous completion,hold/resume and operation beyond former7s jog timeout while heartbeat/sensor gates are serviced. User confirmed empty gripper/motor power off and elected Arduino IDE upload. No agent firmware upload or real continuous movement; firmware20s whole-move timeout is provisional. Existing segmented sweep evidence remains evidence only for its original segmented conditions.


### 2026-10-03 — User-uploaded continuous firmware telemetry confirmed

Read-only live check after user Arduino upload: continuous_position=true,position2001counts,armed=false,moving=false,fault=null with fresh motor and valid/fresh magnetic samples. One startup raw capture saved to tmp/gripper_bringup/boot_diagnostic.bin showed successful firmware boot; current gateway uses startup garbage resynchronization. No agent ARM,continuous MOVE or force test. This confirms protocol deployment/telemetry, not physical motion/stop performance.


### 2026-10-03 — User confirms local gripper frontend integration

After Arduino IDE firmware upload and gateway startup recovery, user explicitly reports no issue and successful frontend integration. This closes local UI connection/deployment acceptance on user confirmation; exact exercised command sequence, repetition count and quantitative stop/force measurements were not supplied. Force calibration, independent grasp verification and combined physical arm supervision remain open.

## 2026-10-07 — CAD v2 collision description, no hardware acceptance

New model uses restored print-pack coordinates and nominal flange-to-gripper
+Z51.964mm; inherited TCP becomes nominal[-1.8,0,222.500]mm from flange.
These are CAD values, not measured transforms. Complete per-link visual AABBs
plus0.5mm per-side provisional margin replace partial gripper collisions.
Tool-internal overlaps and adapter/link6 contact are excluded in the supplied
SRDF; other tool/arm checks remain. Camera/PCB/cables/carried object and measured
inertials/finger-state mapping remain absent. Four offline geometry regressions
pass; no runtime MoveIt/FCL, physical collision clearance or arm deployment was
verified. Existing arm-only/G1 launcher still uses its original vendor model.
See GRIPPER_MOUNT_V2_INTEGRATION.md. Force calibration procedure is prepared
but no new force/holding data collected; force requests remain blocked.


## 2026-10-08 — Current CAD review vs runtime/hardware

Offline Xacro now composes flange V2, ESP32 V1, camera V3 and nominal D435i body,
with inherited CAD transforms. Camera-body centre is [0,-73,97.561] mm from
nominal gripper_base, not measured optical TF. Arm-only/G1/Gazebo runtime launchers
are not migrated, and inherited dynamics/limits are unmeasured. Review defaults to
fake hardware; changing driver/IP is not deployment validation. Static structure,
collision-envelope coverage, installed description-package tests and urdfdom checks pass; no MoveIt/FCL trajectory or
physical fit/load/motion/stop validation is claimed. Details and conditions:
GRIPPER_MOUNT_V2_INTEGRATION.md.

## 2026-10-22 — Received base code: offline replay only

Reviewed two unchanged ZIP handovers in `basement/`; extracted copies and check
outputs are under `tmp/base_handover_20261022/`. All 71 Python files parsed and
31 shell files passed `bash -n`; no ROS build, hardware connection or motion was
performed. Replayed the original six fine-adjust example starts with the original
`control.py` defaults, ideal unicycle Euler integration at 0.05 s and a 120 s
limit per case: 6/6 reached their configured 0.02 m / 2 degree termination bounds.
Maximum final position/yaw errors were approximately 0.01968 m / 1.991 degrees;
command peaks were 0.050 m/s / 0.250 rad/s. These are deterministic model results,
without slip, noise, obstacles, server acceleration limits or communication delay;
they neither test the real YAML (0.12 rad/s angular limit) nor measure docking
accuracy. Hardware uncertainty is unknown. Supplied hand-eye fit residuals
(N=25, RMS 2.3847 mm / 0.9935 degrees) need current-mount verification. The supplied
kinematics fit (600 fitting/200 test queries) compares against controller FK,
not independent physical measurements. See
[handover review](BASE_HANDOVER_REVIEW_20261022.md) for provenance and limitations.

## 2026-12-15 · ATOM tool on mobile model

Two static Gazebo captures, zero hardware samples. The six custom mesh paths and hashes were checked. The housing is a nominal box, the navigation fingers are fixed, and no wrist optical transform, contact grasp or payload performance was validated. [Evidence](INTEGRATE_20261215.md)

## 2026-12-15 · V2 horizontal fixture

Nine unloaded Gazebo runs, no hardware samples. The last three used a single trajectory in a separate bench model with Gazebo Bullet Featherstone, with sampled peak speed 13.48 mm/s per finger. The original seven collision bodies were retained. No force, pad compliance, contact stability, hardware timing or real uncertainty was measured. [Conditions and evidence](GAZEBO_JAWS_20261215.md)

## 2026-12-15 · Isolated contact gauges

88 first-tick cases, 44 per Gazebo backend, one run per configuration. Only the finger collision geometry was tested. Candidate segmented envelopes are diagnostic only. No validated contact force, motion, grip or payload measurement. [Evidence and method](GAZEBO_JAWS_20261215.md)

## 2026-12-15 · Fixed-centre cylinder checks

Six paired Gazebo configurations, one zero-gravity 1 ms step per scene, 12 gauges per scene. DART matched 72/72 expected side sets. Bullet Featherstone matched 41/72 by name and 42/72 with positive depth. Original open-envelope counterexamples count as expected. No physical samples, independent repeatability estimate, dynamic grip or validation of applied force. [Data](../output/jaws_20261215/symmetry.json)

## 2026-12-16 · Free gauge responses

Gazebo Harmonic, zero gravity, witness block retained. Four valid scenes with 12 free gauges each, 20 successive 1 ms pose and contact samples per gauge. Fixed finger envelopes, no robot commands. The chart is an offline plot of the two bilateral cases. It cannot establish contact forces, repeatability or physical holding performance. [Evidence](../output/jaws_20261215/trace.json)

## 2026-12-17 · Single-station controls

Four isolated SDF scenes per backend, one 1 ms update each. All witnesses returned positive depth. DART reported bilateral contact in 4/4 and Bullet Featherstone in 0/4. No independent repeatability measurements, physical samples or force validation. [Evidence](../output/jaws_20261215/single/single.json)

## 2026-12-18 · Same-step contact observations

Eight isolated Gazebo TestFixture runs, 1 ms each, no actuation. All component and topic pairs agreed. DART reported both sides in four of four scenes and Bullet Featherstone in zero of four. Matching published fields cannot establish force accuracy or real holding ability. [Method](GAZEBO_JAWS_20261215.md)

## 2026-12-21 · Native plugin comparison

Eight independent single-step Gazebo Physics runs with 1 ms input matched the archived component data across 38 contact points including witnesses. DART met the bilateral condition in 4/4 scenes and Featherstone in 0/4. No hardware, contact force or repeatability measurements. [Method](GAZEBO_JAWS_20261215.md)

## 2026-12-21 · A05 static horizontal reference

Two exports of the same ATOM V2 fixture and rack inputs reproduced the geometry report and side view byte for byte. One nominal geometry per rack, zero measured specimens. The housing centre reference is a conditional clearance test only. No optical TF, RGB capture, dynamic grasp, or physical fit validation. [Results](WRIST_AXES_20261221.md)

## 2026-12-21 · A06 small rack

Four offline Gazebo runs on a one-axis fixture, one per target/offset condition. Simulated optical offsets of ±32.5 mm and horizontal FOV of 70 degrees were assumed. Endpoint overshoot was 0.20–0.37 mm against nominal geometry. No hardware uncertainty estimate, rack contact, full robot or grasp validation. [Conditions and data](WRIST_APPROACH_20261221.md)

## 2026-12-21 · A06 fault and rack trials

Small rack, N=1 per fault condition. Three moving masks at 10 Hz and a 60 mm/s command limit gave 4.38–5.58 mm peak forward travel after the first masked frame. Image-plane injection and simulated hold only. Four-slot and large racks were visual-only with a 125 mm observation target and no blind travel. Actual optical and stop uncertainties remain unknown. [19 records and conditions](WRIST_RACK_TRIALS_20261221.md)

## 2026-12-21 · A06 paired offline replay

Reprocessed 776 Gazebo frames from nine one-axis trials and two repeats. At the nine original final single-frame updates, mean range bias was +1.336 mm with the original detector and +0.630 mm after offline corner refinement. Eight trials would change the update window. No new motion, calibration, compensation or hardware accuracy claim. [Conditions, uncertainties and per-target results](WRIST_RANGE_20261221.md)

## 2026-12-22 · A06 three static Gazebo wrist images

One 480 mm image per rack, recorded before slide travel. Target centre errors included +4.08 mm vertically on four-slot and +4.49 mm axially on small, the latter from a partial diagnostic fit after rejecting both duplicate tags. The visual five-hole panels are 0.2 mm behind the black surface. Physical print offsets and optical TF remain unknown. No new motion. [Per-rack results](WRIST_FRAMES_20261222.md)

## 2026-12-22 · Centred static wrist sweep

Gazebo, 3 racks × 4 distances, one frame per condition. Single-marker range overestimated by 2.06–6.18 mm at rest. Subpixel refinement worsened both far distances. With provisional extrinsics, centring the marker displaces the tube axis 34.34 mm from the jaw midpoint. No hardware calibration or grasp. [Conditions and images](WRIST_STATIC_20261222.md)

## 2026-12-22 · A06 lateral sampling at 240 mm

Three racks × five static Gazebo placements, one image each. A horizontal projection span of 1 px gave a 2.17 mm range spread per rack with the single-marker estimator. All three centred PNGs match the preceding sweep. No physical calibration, motion or controller changes. [Data and limitations](WRIST_PIXEL_20261222.md)

## 2026-12-22 · A03 finite gauges and A06 sample skew

Full mesh geometry, 40 placements. At ±6 mm lateral offset with the 15 mm tube centred in its guide and fixed, the far finger would need 18.34 mm at the 210 mm station, beyond the model limit. In six prior Gazebo traces, partial masks led to 16 premature permissions in 192 replay conditions. The candidate edge test rejected these but missed one natural exit with a 10 ms earlier rail sample. No hardware thresholds inferred. [Methods and data](FIRST_TOUCH_20261222.md)

## 2026-12-22 · A03 contact sweep and A06 timestamp replay

Two native Gazebo Physics backends, two gauge diameters, two locations, eight per-finger offsets, one 1 ms step each. DART matched all 32 padded-box expectations. Featherstone matched the eight separated cases only. The candidate boxes close 0.5 mm earlier than the nominal mesh. Offline timing tests rejected 114 faults, with no actuator or live watchdog verification. [Results](CONTACT_SWEEP_20261222.md)

## 2026-12-22 · A06 independent timeout monitor

Six stationary Gazebo starts. The unmodified input stream tripped the 150 ms shadow guard in all six. In two instrumented starts the latest received joint stamp led 18 post-startup RGB stamps by 76–100 ms at callback entry. No command path or physical braking tested. [Results](WATCHDOG_20261222.md)

## 2026-12-22 · A06 in-process image timing

[Seven stationary starts and fault-specific replay](RENDER_CLOCK_20261222.md). Native image age reached 75–100 ms of simulation time in the default trace. Three paced runs passed the split-clock observer only. The original 150 ms guard tripped on clean input in all seven runs. No motion, no controller changes. Next isolate default-rate sensor update and dispatch.

## 2026-12-22 · A06 camera message timing and matched fault controls

[Static Gazebo records](CAMERA_INFO_20261222.md). RGB lagged same-stamp camera information in 14/14 samples. All ten strict controls latched. One of four paced split-clock controls also latched after a long image gap. No measurement of physical camera latency or braking. Keep motion blocked.

## 2026-12-22 · A03 equivalent collision frames and A04 parked reference

[144 native Gazebo Physics one-step cases](CONTACT_EQUIVALENCE_20261222.md). For an unchanged occupied volume, Featherstone produced all four combinations of finger contact. DART agreed with the nominal split envelope in 72/72 cases, with mimic support still unresolved. No loaded motion. The parked measurement sheet uses nominal geometry only.

## 2026-12-22 · A03 gauge response

[96 Gazebo Physics traces](GAUGE_RESPONSE_20261222.md). Equal first-step observations diverged at 2 ms for the 25 mm gauge under equivalent collision frames. The 20 ms lateral difference exceeded 0.34 mm in both placements. The witness remains active. This numerical diagnostic does not estimate real slip or grip force.

## 2026-12-22 · A03 fixed-duration step sweep

[144 new trajectories and 48 archived controls](GAUGE_STEPS_20261222.md). All 72 Featherstone prefix comparisons matched by step index. The largest 20 ms lateral spread reached 1.374 mm at 0.25 ms. Initial overlap and the witness fixture limit interpretation. No physical slip inference or controller changes.

## 2026-12-22 · A03 opening precondition

[36 Gazebo Physics snapshots and full-travel geometry checks](OPENING_20261222.md). At maximum opening the finger meshes span a 49.68 mm gap at the 210 mm section, yet the deployed collision boxes overlap by 49.21 mm. Two pairs of historical segmented boxes also intersect across travel. The V2 mesh pair remains separated. No model override, loaded closure or physical test.

## 2026-12-22 · A03 finger partition and case

[STEP and mesh comparison](PARTITION_20261222.md). The right finger intersects the housing in the inherited digital assembly at +1.320 mm and +5 mm. No hardware limit inferred. Four-box diagnostic fingers remain mutually separated, but Featherstone matched 9/18 static gauge cases. The fixed base mesh includes the pinion. No mechanism motion or deployed model change.

## 2026-12-22 · A03 nominal transmission

[Static CAD and mesh comparisons](TRANSMISSION_20261222.md). A 17 mm pitch radius fits both racks. The two right sleeve axes are offset from their shafts by 0.05 mm in CAD. Encoder zero and backlash are unmeasured. No model edits, hardware commands or dynamic acceptance.

### 2026-12-23 A02 / A03 单输入随动

[复现、录像和证据](POSE_AUDIT_20261223.md)。自研 V2 独立 Gazebo 空载，960 组位姿与左指预测误差低于 0.001 mm，四组回归通过。齿轮按同步、固定、反向推算分别有 0、574、589 组截面交叉。原齿轮仍固定。最小网格开口 15.662 mm，未带管。接续核对同一后端随动与双侧接触，继续查 A06 原生帧回调。A04 驻车干涉未解，整机保持静止。

### 2026-12-23 A06 固定记录时间下界

[复现与结果](WRIST_BUDGET_20261223.md)。10 次静态记录中，60/60 相邻图像对应的物理步实际间隔超过 150 ms。固定原步进与第 4 帧起点，后续零延迟也不能全过。五项边界回归通过。未改门槛，下一步同场景核对软件渲染吞吐和步进阻塞。无新增运动。

### 2026-12-23 A06 同场景四轮订阅对照

[证据与复现](WRIST_PAIR_20261223.md)。Gazebo 静止，订阅及退订各 12 个周期全部超时。每周期扣除最慢一步后最短 210.31 ms，四项回归通过。未改相机、控制器或门槛。下一步核对容器线程 CPU 时间与限流。无运动。

### 2026-12-23 A06 线程与关节反馈对照

[八轮记录和命令](WRIST_CPU_20261223.md)。容器限流计数增量均为零，Python 及进程内关节订阅两组共 48/48 个周期超时。算术扣除采样开销后最短 178.38 ms。13 项回归通过。未改门槛，下一步核对物理求解与发布阶段，A03、A04 继续独立推进。静态无录像。

### 2026-12-23 A06 逐步分段

[证据与复现](WRIST_PHASE_20261223.md)。四轮 2400 步，54 条关节反馈跨一步。PostUpdate 标记至下一步耗时最长，扣除后仍 11/24 超时。18 项回归通过。下查探针对调度的影响。静止无录像，保持原门槛。

### 2026-12-23 A03 等价场景对照

[132 次静态计算和复现](CONTACT_INVARIANCE_20261223.md)。去重后预期双侧的 40 组 DART 全检出，Featherstone 全漏双侧。定心旋转改变报告，纯平移不改变接触侧。五项回归通过。下查接触点、法向与形状映射。DART 随动和整机驻车仍未通过，无运动。

### 2026-12-23 A03 原生点与法向

[逐点复核](CONTACT_FRAME_20261223.md)。复核 132 份归档。Featherstone 右侧 34/40 无点，6/40 仅非正深度，另有两个左侧正深度点法向偏差约 90°。五项反例与回归通过。下一步查首步冲量、量规速度变化和形状映射。无新增运动。

### 2026-12-23 A03 量规冲量与速度

[视频、数据、复核入口](IMPULSE_20261223.md)。Gazebo Physics 36 条新轨迹，12 条分离对照通过。25 mm 量规名义重叠 1 mm 时 Featherstone 的首步局部 Y 速度随定心朝向从 −19.9621 变至 +0.0109 或 0 mm/s。默认质量 1 kg，无重力，指箱固定，不能推算实物夹持力。已核对 624 帧离线曲线。继续检查单输入关节约束，未放行整机。

### 2026-12-23 A03 关节加载与反力分解

[原生接口与反力](JOINT_PROBE_20261223.md)。两插件都找到自研 V2 左右指。Featherstone 接受 1∶1 约束，DART 插件未提供接口。固定箱初始重叠时 DART 240 步报告约 20 万 N 对压，净力接近零，不能验收夹力。16 项回归通过。无新增运动。下一步核查保留单输入和反力传递的约束适配，正间隙带管试验仍受干涉限制。

### 2026-12-23 A03 双向扰动和三维齿面边界

[六组 Gazebo 轨迹、视频、截面图和 STEP 复核](PULSE_20261223.md)。Featherstone 单侧 0.2 N 外力加载 4 ms，两指峰值各 0.1222 mm，DART 仅受力侧移动。450 帧离线曲线已核验。323 个截面位置，STEP 23/24 符合。左齿条 q = −7.34 mm 正向偏移 0.345 至 0.347 mm 间出现交叠，保留失败。下一步核对 STEP 曲面与 STL 离散偏差。带管与整机运动未放行。

### 2026-12-23 原夹爪只读核验

31 项基线核验通过。齿轮网格导致左侧一处静态首触高估约 0.02218 mm，交叉对照及命令见 [齿面复核](TOOTH_PROFILES_20261223.md)。未修改夹爪，无新运动或视频。后续核对 A06 探针时序。

### 2026-12-23 A06 静态回调对照

8 轮 Gazebo 静态试验，去回调仍超时 2/24，保留回调超时 21/24，存在长暂停，不能归因。下一步交错对照并记录主机时序。命令及证据见 [时序对照](WRIST_PHASE_20261223.md)。整机运动仍禁止。

### 2026-12-23 A06 交错复测

16 轮静态 Gazebo，图像到达超时 2/48，两次对应步进均正常。未通过，下一步配对关节与图像回放。夹爪 31 项一致，A04 仍阻塞整机运动。见 [复测与命令](WRIST_PHASE_20261223.md)。

### 2026-12-23 A04 直接碰撞检查和 A06 图像配对

[驻车复核](PARKED_SCENE_20261223.md)在六次 move_group 和两次直接查询中复现原碰撞。可独立运行 core 避开控制器退出流程，运动仍受阻。原夹爪 31 项一致。现需要底板与横梁实测。[时序配对](WRIST_STREAM_20261223.md)复核 8 轮原图像流，另做 8 轮 Gazebo 静态采集。关闭光源投影仅作诊断，图龄改善，复测仍有实际超时。下一步复核实时旁路锁存，不放宽门槛。

### 2026-12-23 A05 历史标定与 A06 在线监测

[25 组历史手眼重算](HANDEYE_REVIEW_20261223.md)复现交接矩阵。若当前法兰和装配与当时相同，240 mm 居中后管轴偏离指中线 38.92 mm。安装与 SDK 偏移未核实，未应用外参。[8 轮只读在线监测](WRIST_STREAM_20261223.md)原光照 0/4 正常，诊断光照仅 1/4 正常。继续保持 A07 实际夹取与整机运动禁用，转向同号 Tag 和工位交接的离线故障验证。

### 2026-12-23 · A06/A08 同一帧的底盘 Tag 对照

[静态 Gazebo 存档和 DDS 回放](TAG_REVIEW_20261223.md)使用 27 张独立文件、30 个条件，两个同号冲突已拒绝。16 对输入只在断网容器测试配对和本地 TF，未广播校正或驱动。多码结果限已知仿真几何，没有实机同步、光心、标定、动态模糊或停靠误差证据。

### 2026-12-23 · A08 微调许可和扫描

[17 项异常输入及 8 个交接时点](BASE_INPUTS_20261223.md)基于合成扫描和测试 TF。已拒绝过期、乱序、翻转和无效校正。没有发速度、导航或驱动，不能推断底盘处于驻车状态。仍缺实测制动、里程计漂移、扫描遮挡和命令链延迟。

### 2026-12-23 · A08 静止交接回放

[停车交接](PARKING_HANDOFF_20261223.md)采用模拟控制状态、里程计和重标时的历史图像。3 条标称、40 条异常的结果仅适用于所列输入。停稳门槛、停靠误差和工位标识尚无实物依据。没有整机运动、导航实测或夹持验收。

### 2026-12-23 UTC · A06 居中静态图

[三架近距对照](WRIST_NEAR_20261223.md)由 123 个不同静态条件和 18 张复测构成。6 mm 位移是独立图像的假设配对。未发运动、未改光心和碰撞，原架管仅有视觉，不能证明近距可达、机械余量或相机实物清晰度。

### 2026-12-23 UTC · A07 退出和重新看码

[16 张独立静态 Gazebo 图与 37 条离线顺序记录](PLACEMENT_20261223.md)对照小架两个目标和三种架外观察高度边界。视觉场景保留全部原管，未模拟抓稳、空位或接触。记录中的时间、停稳、退出和携物状态均为注入，未控制设备或模拟运动。越障高度来自名义尺寸，未含装配及抓取误差。

### 2026-12-23 UTC · A03、A05、A06 直进与出画

[指面和原 STEP 复核](ENTRY_GEOMETRY_20261223.md)使用名义管形、零行程、水平工具与三个独立条件。当前临时相机下小架 2 号失码位置与 3 号管首次干涉边界相差约 11.65 mm。该值不能用作制动余量或盲行指令。板面及指体的体积交叠不代表实物受力。无新运动、夹持或视频。

### 2026-12-23 UTC · A05 光轴差异

[光轴复核](OPTICAL_AXIS_20261223.md)比较历史 25 对手眼样本、台架临时针孔模型与合成数据。四个独立起始距离不构成运动轨迹。0.107° 是 320 mm 跨度用尽理想横向空间的代数结果，不作为实际安装公差或运行限值。

### 2026-12-23 UTC 观测同步与在线延迟分开

[九个独立初始状态](STATION_20261223.md)用相同仿真时戳比对腕部、侧面、全局和近距视角。采集期间为空爪、静止，架管仅视觉。没有实物相机、运动模糊或夹持证据。0 ms 时差只描述记录中的仿真时戳配对，不替代原在线流延迟和现场标定。

### 2026-12-23 UTC 端到端离线自检

[自检](STATION_CHECK_20261223.md)两次稳定输出仅观察。当前仓库展开模型、既有 FCL 证据、九组 Gazebo 静态画面和离线消息回放可一起核对。此处没有重新执行 FCL、整机轨迹、运动回放或实测。多码诊断只用于核对架型，未改原腕部单目标 Tag 流程。

### 2026-12-24 UTC 限制仿真超前量的诊断

[两组自然调度和两组有限等待](WRIST_PACING_20261224.md)都未通过原双时钟门槛。硬件图像链路延迟未知。保留原场景和控制，未将等待应用到任何运行流程。固定时间区间推导仅解释原始记录，不替代动态试验。

### 2026-12-24 UTC 双工位访问

[12 个有序组合、39 个故障](STATION_TRANSFER_20261224.md)来自 4 个独立静态场景，回放时间另列。命令、停车和里程计采用内存消息。没有物理转移、实机反馈、带载观测或动作授权。279 项为软件回归计数。

### 2026-12-24 UTC 两种传感器安装基准

[底盘和腕部来源](MOUNT_SOURCES_20261224.md)对照了三份展开记录，实测样本为零。水平扫描切片与雷达的坐标系不同，原雷达示意盒只用于提出实测位置，不增加驻车碰撞对。

### 2026-12-24 UTC 按压台架合成记录

[BP1 对照](BENCH_REVIEW_20261224.md)含 25 组预设场景和 4 次 CSV 入口验证，板卡实测为零。无命令、无串口、无仪器。保留独立的主机时刻、板端时刻和模拟 RUN。不依据合成数据推断实体按压成功率。

### 2026-12-24 UTC 原生接触事件

[66 对固定量规](MANIFOLDS_20261224.md)使用既有四段候选诊断 SDF，仅运行首步。投影与接触记录各自可复核。无新运动、无实物数据，不能证明传动力、持管能力或用来改机械尺寸。

### 2026-12-24 UTC Gazebo 更新目标

[原光照十秒静态观察](WRIST_DISPATCH_20261224.md)中可连续接收的有 7/8 轮，计入预热仅 4/8 轮通过。只说明本机容器的图像交付。接收与检测完成有时间差，未包含实测外参、运动模糊或硬件调度。

2026-12-24 UTC，[静止双时钟](TAG_TIMING_20261224.md)。原腕部检测、仿真进程的原生监测和容器私有回执分开计时。检测完成时的图龄另行离线复算。原四个静态初态 196 帧均找到指定 Tag。28 轮无人工注错，在新的检测完成条件下全部超时。无实测光心、控制指令或运动。

2026-12-24 UTC，[桥接核验](BENCH_BRIDGE_20261224.md)。静止台架仅从 Gazebo 向 ROS 2 传感器话题桥接，服务器 200 Hz 目标、1 ms 步长。腕部可靠订阅的两轮四站采集 56/56 张，不能外推实际传输速度和时限。实际定时器检查缺 TF，所有试验无执行端。

2026-12-24 UTC，[驻车传感器仿真](STATIC_SENSORS_20261224.md)。两条平面激光固定在离地 0.25、0.18 m 的位置，前向 141 束。实机雷达数据与同步方式未知。5 个固定工况共 35 对及 305 条 IMU，另两档各 35 对回调观测。没有动态 IMU、车体扫掠或实际制动测量。

2026-12-24 UTC，[候选对核查](CONTACT_CANDIDATES_20261224.md)。60 个去重初态只测静态分段诊断箱和量规第一步，候选形状身份在本构建下可分，无法从浮点末位差推算制造公差。实机样本为零。

2026-12-24 UTC，[原始回执与独立回放](TAG_BUDGET_20261224.md)。448 次检测来自 4 张静态腕部图，与旧 Gazebo 采集时钟分开。没有合并成在线试验，未改变接收时限。

### 2026-12-24 UTC · A05 共用测距

[同点三维检查](JOINT_AXIS_20261224.md)只证明带界观测能够由同一条直线解释。384 组为合成比较，Docker 复核了既有的 25 组历史记录，无新实测。对准 Tag 仍须确认当前装配、RGB 光学坐标系、主点、误差界与试管间隙，不从该检查导出控制补偿。

### 2026-12-24 UTC · 两路扫描的 ROS 2 订阅

[静态激光回放](SCAN_TRANSPORT_20261224.md)使用原时间戳、受控时钟和单线程执行器。两个订阅端各收 219 条，故障后恢复只涉及距离标记。无控制输出、无实机测距和行驶记录。与未解决的驻车干涉、实机传感器布局和慢速间隔超时分开判断。

### 2026-12-24 UTC · 腕部采集实际时限

[四种在线静态条件](WRIST_ONLINE_20261224.md)均未同时通过仿真和实际 150 ms 检查。组合条件仿真年龄峰值 145 ms，实际峰值 387.42 ms。宿主负载和调度变化明显，不能据此认定实机检测率。未改生产参数。

### 2026-12-24 UTC · 重观察的记录身份

[同号错架和旧图](TRANSFER_CHECKS_20261224.md)目前通过 16 张固定原图的清单检查。合成的回放时刻与真实采集时刻分离。实物没有离线清单中的场景摘要，需站点配置、同一相机记录和退出后新采集证据。

### 2026-12-25 UTC · 持管视线假设与半透明渲染

[18 组静态视线检查](SIGHTLINE_20261224.md)仅移动视觉试管，未模拟夹持接触或滑移。原四槽 `atom_transfer_tube` 采用 `transparency = 0.72` 无折射透明渲染，导致管身 100% 覆盖 Tag 区域时仍可得到与空位逐像素相同的角点。真实透明试管的折射、反光、贴标与液面可能引发失锁，须在实测光学外参和持管高度下重新核验。

### 2026-12-25 UTC · Mac Docker 软渲染与实机/Ubuntu 时序差异

[A06 环境隔离对照](A06_ENV_DIAG_20261225.md)表明 Mac Docker 下的 `LIBGL_ALWAYS_SOFTWARE=1` 软渲染在静态空载下已占用约 `60–67 ms` 交付延迟并受宿主 2.5×–6.2× 抖动影响，与实机硬件相机采集链路及原生 Ubuntu GPU 渲染均不可直接等同。A06 实时时限验收延后至原生 Ubuntu 复测与实物采集链实测。

### 2026-12-25 UTC · Bullet 3.24 单精度米制阈值与 DART 双向耦合仿真边界

[A03 窄相位根因定位](A03_NARROWPHASE_ROOTCAUSE_20261225.md)表明 `0/40` 右侧正深度接触源于单精度 `libBulletCollision.so.3.24` 的米制阈值限制。[DART 方案 A 验证](A03_DART_MIMIC_20261225.md)通过 `atom::RackPinionCoupling` 在同一 DART 后端同时实现了单输入 1:1 双向传力与双侧动态夹持（1× 重力零滑移），但采用名义指重（50 g）、名义摩擦（`0.88`）与诊断用四段指面盒，实际夹持力与齿隙仍须实物标定。

### 2026-12-25 UTC · TRACER 2.0 官方原语几何与定制铝型材支座

[A04 几何更新](A04_TRACER2_GEOMETRY_20261225.md)采用松灵官方 `tracer2_description.urdf` 的原语碰撞包络（车顶 `169 mm`、轮径 `125 mm`、轮距 `524.7 mm`），使 MoveIt 驻车零位自碰撞清零；但定制铝型材支座占地（`360 × 320 mm`）、底板厚度、称重惯量及雷达安装位尚未经实物测量复核。

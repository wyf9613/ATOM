# Project Status

[12 月整机集成进展、近景和空载录像](../output/review_20261224/index.html) · [ROS 2 双层激光订阅回放](SCAN_TRANSPORT_20261224.md) · [A08 抖动与丢包压测](A08_SCAN_STRESS_20261225.md) · [持管视线遮挡检查](SIGHTLINE_20261224.md) · [A06 软渲染环境归因](A06_ENV_DIAG_20261225.md) · [A03 ROS2合入与压测](A03_ROS2_STRESS_20261225.md) · [A04 整机MoveIt规划](A04_MOVEIT_PLAN_20261225.md) · [A07 动态取放闭环](A07_DYNAMIC_LOOP_20261225.md) · [M1 整机6-DOF取管](M1_PARKED_6DOF_20261225.md) · [M2 双工位移动转运](M2_MOBILE_TRANSFER_20261225.md) · [M3 复杂化学实验室转运](M3_CHEM_LAB_TRANSFER_20261225.md) · [M4 全栈ROS2架构集成](M4_ROS2_FULLSTACK_20261227.md) · [M4 录像](../output/video/ATOM_ros2_fullstack_lab_20261227.mp4)

For the 2026-12-12 mobile branch, see the [offline simulation report](MOBILE_SIM_PLAN_20261212.md).
The nominal parked model has a wheel-to-pedestal collision. Keep whole-robot
motion on hold pending geometry verification.

The [23 December integration check](STATION_CHECK_20261223.md) is observation-only.
The [Gazebo wrist and global views](../output/station_20261223/index.html)
show nine independent initial conditions. Contact, parking, optical alignment
and continuous input timing remain unresolved. See the [task log](ATOM_TASKS.md).

The [24 December two-station replay](STATION_TRANSFER_20261224.md) passed 279 software tests. The 12 ordered observation pairs use separate stationary scenes. No robot motion was authorized.

The [additional timing trials](WRIST_ONLINE_20261224.md) detected the target in 112 more frames. All 16 static trials exceeded the wall-clock limit. No motion was enabled.

The [24 December Tag timing audit](TAG_TIMING_20261224.md) found the requested marker in 196 static wrist frames. None of the 28 ordinary seven-frame runs maintained both age limits through detection. The [contact callback audit](MANIFOLDS_20261224.md) still found no positive right-side contact in the tested geometry.

The [Gazebo to ROS 2 bridge check](BENCH_BRIDGE_20261224.md) matched all 28 slow-run wrist images to their own camera information. No optical TF was available. All 314 software regression checks passed.

The [stationary dual-scan comparison](STATIC_SENSORS_20261224.md) found seven missed low obstacles with the upper scan alone. The Gazebo-only paired input caught all seven. Both static clock trials agreed on the five conditions. The slower run did not maintain the wall-clock freshness interval. All 359 software checks passed, including the previous 314. [View the original frames](../output/static_sensors_20261224/index.html).

The [compound contact audit](CONTACT_CANDIDATES_20261224.md) found both tip candidates in all 40 overlapping diagnostic scenes. None produced a positive depth on the right. Loaded grasping remains on hold.

The [wrist timing breakdown](TAG_BUDGET_20261224.md) found 83 of 168 recorded intervals would still be late even with zero detection time. The four-thread-count comparison reproduced all 448 observations. No timing or controller setting was changed.

The [joint optical-axis check](JOINT_AXIS_20261224.md) rejected inconsistent distances across the two projections and agreed with an independent solver on 384 synthetic cases. No new physical measurements were available.

The [held-tube sightline check](SIGHTLINE_20261224.md) archived 18 static views across the three racks and verified all 18 wrist redetections in offline Docker. Small and large racks showed 0% target Tag ROI overlap, whereas the four-slot rack `axis` centering hypothesis overlapped 100% of Tag 0 (`8,836/8,836 px`) and succeeded only through `transparency=0.72` rendering. No motion was authorized.

The [A06 environment isolation check](A06_ENV_DIAG_20261225.md) ran 7 controlled arms on `station_02.sdf`. Physics without cameras ran at RTF `0.998` (`100.04 ms` median per 100 ms sim) and standalone OpenCV Tag detection took `4.40 ms` (4 threads) / `7.37 ms` (1 thread); CPU software OpenGL rendering with shadows added `~60–67 ms` delivery latency and dropped RTF to `0.76–0.80` (with 2.5×–6.2× cross-session swing on the Intel i5-1038NG7 MacBook Docker VM). A06 timing remains unaccepted and is deferred to native Ubuntu verification; work pivots to A03.

The [A03 DART mimic validation](A03_DART_MIMIC_20261225.md) implemented `atom::RackPinionCoupling` on stock `gz-physics-dartsim-plugin` and passed all three acceptance suites in offline Docker: unilateral `0.2 N` bidirectional force transfer (`0.0 mm` mirror error), `10 s` unloaded single-input trajectory (`0.027 mm` max pair error, all 5 hold windows `< 0.073 mm`), and dynamic positive-clearance bilateral grasp on 15 mm & 25 mm tubes at both `0°` and `180°` yaw (`801/801` simultaneous bilateral hold steps, `0.000 mm` Z slip under 1× weight load, `< 5 N` single-input limit). Inherited URDF/assets remain untouched pending production collision integration.

The [A04 TRACER 2.0 geometry update](A04_TRACER2_GEOMETRY_20261225.md) replaced the placeholder chassis/wheel envelope with official AgileX TRACER 2.0 primitive dimensions (`ugv_gazebo_sim@49e93b4b`, deck top `0.169 m`, wheel `r = 0.0625 m`, `|Y| = 0.26235 m`). MoveIt 2.12.4 FCL parked self-collision check now passes with `0` collisions (`bounds = 1`, `core_exit = 0`, `link_base Z = 0.974 m`), and `check_urdf` plus 12 mobile pytest checks pass. Custom pedestal footprint (`0.36 × 0.32 m`) and hardware measurements remain pending lab confirmation.

**Track 1 simulation integration milestone (2026-12-25)**:
- **A03 ROS 2 package + stress tests** ([A03_ROS2_STRESS_20261225.md](A03_ROS2_STRESS_20261225.md)): Packaged `atom::RackPinionCoupling` (with clamping anti-windup) and audited 4-segment finger collisions into `ros2_ws/src/atom_gripper_gz` (leaving all 31 inherited assets untouched). Passed `colcon build`, 6/6 eccentric grasps (`±1, +2, −3 mm` self-centered to `< 0.0007 mm`, `801/801` bilateral hold, `0.0 mm` slip), 2/2 `5 N` unilateral stalls (with leader `JointTrajectoryController` `position_i_min/max = ±0.15 N` anti-windup), and sudden tube-drop fault injection (`+13 ms` contact loss, `+48 ms` 1 mm overtravel detection, `30.0 mm/s` bounded).
- **A04 MoveIt 2 whole-robot planning** ([A04_MOVEIT_PLAN_20261225.md](A04_MOVEIT_PLAN_20261225.md)): Verified dual-layer LiDAR/IMU clearances above the `0.169 m` TRACER 2.0 deck (`+81/+11/+31 mm`), passed `check_mobile_moveit.py --base-top-height 0.169`, rejected 2/2 deliberate FCL collision controls (`arm_pedestal` and arm self-collision), and planned 4 OMPL legs (`parked_zero → stow → pre_observe → approach_ready → stow`) with `0/474` collisions across 5× interpolated substeps (`move_group_exit = 0`).
- **A07 first dynamic fixed-station pick-and-place loop** ([A07_DYNAMIC_LOOP_20261225.md](A07_DYNAMIC_LOOP_20261225.md)): Executed an `18.5 s` continuous DART + Ogre2 transfer on the `small` rack (`ID 2 → ID 1`, `15 mm` dynamic tube under `-9.81 m/s²` gravity) using wrist-only AprilTag detection (both initial `ID 2` and live held-tube `ID 1` re-observation at `+38.19 mm` lift, `+10.19 mm` above guide plate), `100.0%` bilateral carry contact (`0.000 mm` median / `0.0136 mm` P99 sync diff), and final placement error `(0.022, 0.042, 0.000) mm` (explicitly using the temporary `+34.34 mm` camera-to-jaw offset pending A05 lab calibration).
- **A08 dual-scan jitter & dropout stress** ([A08_SCAN_STRESS_20261225.md](A08_SCAN_STRESS_20261225.md)): Passed 6/6 two-process ROS 2 DDS (`rmw_fastrtps_cpp`) stress scenarios on `VelocityGate` and `FineAdjustServer` (recorded arrival order/spacing across 5 scenes, `10–420 ms` jitter pass vs `540 ms` HOLD, 3-frame upper & lower dropouts, `600 ms` total blackout + stale-frame rejection, and early low-layer obstacle under `123.7 ms` jitter).

**Whole-robot mobile manipulation integration milestones M1 & M2 (2026-12-25, branch `gemini/mobile-manip-sim`)**:
- **Unified movable DART whole-robot URDF & MoveIt 2 6-DOF IK/FCL plan**: Created `ros2_ws/src/atom_mobile_description/urdf/atom_mobile_dart.urdf.xacro` (TRACER 2.0 `0.169 m` + 805 mm pedestal + movable 6-DOF UF850 + `atom_gripper_gz` 4-segment fingers & bilateral `atom::RackPinionCoupling` + wrist `sim_rgb`, leaving `atom_mobile.urdf.xacro` and all 31 inherited gripper assets untouched). MoveIt 2 verified 12 key poses, 9 dense Cartesian segments, and 8 `±30 mm` 3×3 parking-compensation grids with `375 / 375` FCL checks collision-free (`move_group_exit = 0`).
- **M1 parked whole-robot 6-DOF pick & stow** ([M1_PARKED_6DOF_20261225.md](M1_PARKED_6DOF_20261225.md)): Executed 22 s DART pick (`ID 2`, `15 mm / 15 g` dynamic tube under `-9.81 m/s²` gravity), `+38.78 mm` lift (`+10.78 mm` above guide plate), retreat, and 6-DOF `carry_stow` retract: `99.817%` bilateral carry contact (`0.00101 mm` median / `0.0486 mm` P99 sync diff), `0.403 mm` steady Z drift, `1.939 mm / 0.1258°` parked base drift.
- **M2 end-to-end Station A → Station B mobile transfer & fault control** ([M2_MOBILE_TRANSFER_20261225.md](M2_MOBILE_TRANSFER_20261225.md)): Completed `85.21 s` two-workstation transfer (`y = -0.70 m → +0.70 m`) using onboard `/sim/odom + /sim/imu` fusion, live `MobileManipSupervisor` interlocks (9/9 unit tests), and live wrist-RGB visual parking compensation at both Station A (`-6.04, +0.44 mm` truth → `+6.38, +0.67 mm` comp) and Station B while holding the tube (`+7.40, -8.01 mm` truth → `-7.61, +8.87 mm` comp): `99.93%` bilateral contact over 60.3 s carry (`0.00004 mm` median / `0.02634 mm` P99 diff), final Slot 1 placement error `(1.05, 1.51, 0.00) mm`, 0 release contact, and verified 3-panel H.264 MP4 ([ATOM_mobile_transfer_A_to_B_20261225.mp4](../output/video/ATOM_mobile_transfer_A_to_B_20261225.mp4)). Mid-transit drop injection (`--fault-drop`) tripped `FAULT_HOLD` in `+47 ms` and halted `827 mm` before Station B.
- **M3 complex enclosed chemistry automation lab transfer & live forward Livox low-obstacle detour/hold** ([M3_CHEM_LAB_TRANSFER_20261225.md](M3_CHEM_LAB_TRANSFER_20261225.md)): Built a `5.8 m × 5.4 m` enclosed lab (`lab_world.py`: Opentrons Flex East bench at `0°`, orthogonal DynaPro NanoStar North bench at `+90°`, central lab island, fume hood, yellow flammable cabinet, reagent shelf, and `21.5 cm` low spill tray) using ONLY existing onboard sensors (live forward Livox `/sim/scan` + `/sim/scan_low` `±35.2°`, `/sim/imu`, `/sim/odom`, wrist RGB). Completed `174.18 s` transfer (`145.79 s` continuous loaded carry, `99.984%` bilateral contact, `0.00001 mm` median / `0.01083 mm` P99 sync diff): `/sim/scan_low` alone caught the `21.5 cm` spill tray (`0.710 m` vs upper `/sim/scan = 3.137 m`), triggering an autonomous around-the-island detour; orthogonal `+90°` Station B held-tube Tag 1 re-observation compensated `(+9.72, +17.53) mm` truth error down to **`(0.74, 0.42, 0.00) mm`** final Slot 1 placement error. Wide low-obstacle control (`--fault-low-obstacle`) tripped `FAULT_HOLD (lidar_obstacle_or_timeout)` from `/sim/scan_low = 0.659 m` while upper `/sim/scan = 3.086 m`. Verified 4-panel radar HUD video ([ATOM_chem_lab_transfer_20261225.mp4](../output/video/ATOM_chem_lab_transfer_20261225.mp4)). Explicit simulation boundaries (A05 temporary `+34.34 mm` offset, A04 provisional pedestal, `20 mm` slotted guide pocket, A06 native Ubuntu timing) remain documented for hardware transition.
- **M4 Sim-to-Real standard ROS 2 whole-robot architecture (`ros2_ws/src/atom_mobile_manip`, branch `gemini/ros2-full-stack`, 2026-12-27; GPT audit hardened 2026-12-28; drawing-exact `15.60 mm` holes 2026-12-31; Codex `b9420ee` #01–#05 remediation closed 2027-01-01)** ([M4_ROS2_FULLSTACK_20261227.md](M4_ROS2_FULLSTACK_20261227.md)): Integrated the `atom_base` production stack (explicit `352d150 -> HEAD` baseline: 12 files from dependency commit `834a69c` plus a minimal `use_sim_time`-only duplicate-stamp/20 ms lag guard in `velocity_gate.py`, with `atom_base/measurements.py` untouched) with Sim/Real-identical upper ROS 2 nodes (`atom_wrist_perception`, `atom_manip_skill_server`, `atom_mobile_manip_coordinator`, zero `gz` imports) and swappable Gazebo HAL adapters (`atom_arm_sim_bridge` with 200 Hz sim resampling, `atom_gripper_sim_bridge`) via unified `mobile_manip.launch.py` (`backend:=gazebo` vs `backend:=external` refusing simulation/provisional defaults). All 31 inherited gripper assets remain untouched (`verify_inherited.py` 31/31 matching `7877811`). Closed all 5 Codex #01–#05 findings:
  - **Offline build & regression**: 6 ROS 2 packages + `mobile_trace.cc` (`-Wall -Wextra -Werror`, 33-col 6D/full-contact TSV + atomic per-line flush) build cleanly with `--network none`; **150/150** pytest pass (`125` core M4 tests + `25` `tools/base/input_review/test_probes.py`, 0 skipped), including all Codex `probes.py` controller/vision/grader counterfactuals and rejection of the archived `b9420ee` free-fall trace.
  - **Fixed-base B1 gripper contact A/B (`b1_gripper_ab/`)**: bare inherited STL inner faces are straight walls (`X=21/18 mm`); `flat_audited` rolls off the `15.60 mm` bore (`guide_wall_pts=50,879`, `neighbor=179`, `all_passed=False`), whereas provisional compliant-pad model `v_cradle_pad` passes **17/17** strict gates (`pick_over=0`, `place_over=0`, `guide_wall_pts=0`, `entered_bore_while_held=True`, `seat_supported_before_release=True`, `release_drop=0.00142 mm`, `release_vz=0.00930 m/s`, `axial_slip=0.419 mm`, `dst_radial_err=0.049 mm`, `neighbor=0`) and is retained as the documented provisional simulation default pending physical pad CAD/measurement.
  - **Low-obstacle A/B (`low_obstacle_ab/`, `--nav-only`, identical start & waypoints)**: tray ON vs OFF produces **+35.18 cm** actual path detour at `X=0.15 m` (`1.3502` vs `0.9984 m`), **+38.58 cm** Nav2 `/plan` shift, `54` vs `0` timestamp-paired & bearing-sector-matched `/scan_low`-only detections (`min_paired_delta=-2.0775 m`), and `0.3147` vs `0.0467 m` clearance.
  - **N = 3 independent M4 full-stack repeatability (`repeatability_n3/`) + `--fault-stop`**: **3/3 `COMPLETE`** and **3/3 controlled bore insertion** (`entered_bore_while_held=True`, `seat_supported_before_release=True`, `release_drop <= 0.0045 mm`, `release_vz <= 0.0099 m/s`, `axial_slip <= 0.692 mm`, `pick_over=0`, `neighbor=0`, `final_released=0`, **0** spurious `/clock` ownership-loss revocations vs 14 in `b9420ee`, with 1 `coordinator` 180 s wall-timeout retry per run at Station B during software-rendered yaw turn logging intentional base-disable revocation before attempt 2 succeeds), **2/3 strict 22/22 PASS** (Run 1 & Run 3: `place_over=0`, `guide_wall_pts=0`, `dst_radial=0.193/0.171 mm`; Run 2: `21/22`, cleared the bore descent cleanly and grazed `0.300 mm` by `3.81 µm` [`0.30381 mm`, `max_depth=2.14 µm`] during `-0.7 mm` seat touchdown compression); Run 1 verified 4-panel H.264 video (`728/728` frames, `1.90 MiB`, [ATOM_ros2_fullstack_lab_20261227.mp4](../output/video/ATOM_ros2_fullstack_lab_20261227.mp4)); `--fault-stop` passed **8/8** interlock flags + 1 kHz trace audit (`400/400` continuous bilateral hold, `tube_drop=0.153 mm`, `base_disp_100ms=0.000 mm`, `neighbor=0`).
  - **Open boundaries**: `v_cradle_pad` provisional pending physical pad CAD/measurement; large-rack `69.0 mm` PnP is unit-verified while Gazebo E2E transfer is small-rack only; Run 2 `3.8 µm` seat-touchdown graze; hardware commissioning (A04 pedestal/inertials, A05 hand-eye/TCP calibration, A06 native Ubuntu timing, G-002 ESP32 force calibration, hardware E-stop relay) remains pending.

The arm baseline below was last updated on 2026-09-25.

## Phase

**Phase 0 - handover and architecture definition, with xArm 850 software-baseline verification underway**

The pinned official xArm 850 ROS 2 stack builds in Docker. A clean bare-arm path
now performs MoveIt planning and simulated trajectory execution without loading
the gripper. A separate arm-only transfer baseline publishes configurable pick
and place poses, then verifies vertical lift, orientation-constrained transfer
and vertical descent after simulated grasp success. Separately, the migrated
generic ATOM gripper description composes with the official arm model. Integrated
gripper control, attached-object handling, the complete task state machine and
physical-arm commissioning are not yet implemented or verified.

## Assets present

| Asset | Status | Location |
|---|---|---|
| Project context and proposed roadmap | Present | `ATOM_Project_Context.md` |
| Project scope and Stage 0–4 plan | Present, pending physical confirmation | `docs/PROJECT_SCOPE.md` |
| Related-work index and source papers | Present | `docs/RELATED_WORK.md`, `paper/paper/` |
| Previous-team final report | Present, 34 pages | `previous report/Capstone_Robotic_Hand_Lab_Experiment.pdf` |
| End-effector Fusion 360 archive | Present | `hardware/end effector/End Effector Assembly V3.f3z` |
| Derived ATOM gripper description | Migrated from the UR3e branch; standalone tests pass | `ros2_ws/src/atom_gripper_description`; parameters remain provisional pending measurement |
| Previous STM32 firmware | Missing | To request |
| Previous ROS/serial integration code | Missing | To request |
| Wiring diagram and pin map | Missing | To request |
| Raw experiment data | Missing | To request |
| Robot arm | UFactory xArm 850 delivered | Physical controller/accessory inventory and commissioning evidence required |
| Development environment | Docker image built: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic | Base image digest pinned; headless acceptance tests pass; Gazebo and RViz X11 startup plus automated bare-arm motion verified on the current Ubuntu host |
| Vendor ROS stack | Official UFactory `xarm_ros2` Jazzy commit pinned and eight core packages built | `uf850` Xacro, TF, MoveIt planning and simulated trajectory control pass; physical hardware compatibility remains unverified |
| ATOM simulation packages | Ideal bare-arm, nominal actuator-dynamics and configurable transfer baselines pass | `ros2_ws/src/atom_xarm_sim` and `atom_xarm_dynamics`; server-only launch, MoveIt plan-and-execute acceptance, 100 Hz per-joint tracking reports, published pick/place poses and constrained three-segment transfer |
| Wrist camera and two-level tube-transfer fixture | One four-slot rack on the upper shelf with front-facing tag IDs 0–3, a transparent dynamic tube initially in slot 1, and a temporary vendor G1 gripper; mutually exclusive RGB / single RGB-D modes run in Gazebo. The current stage target is an in-rack slot 1 (tag 1) to slot 2 (tag 2) transfer. The workflow is topic-driven pre-observation followed by a separate approach phase | `docs/CAMERA_EXPERIMENT.md`; `pre_observation_target_pose` computes the default 0.35 m bearing target and `pre_observation_demo` executes it and reports Tag 1/2 poses in `link_base`, while the GUI wrapper launches Gazebo/RViz. The two-segment obstacle-free approach now executes to a 0.10 m selected-Tag standoff; one nominal RGB and one nominal RGB-D run passed with FK path checks and recorded visual updates. The real base/rack input, environment collision planning, actual contact grasp, in-rack transfer and hardware validation remain pending |
| Visual approach comparison and progress report | One complete successful RGB run and one complete successful RGB-D run have independent simulated-geometry error measurements. A separate 10-run RGB test reported by the team had 4 terminations classified as planning failures; its run-level logs and conditions are not archived here | `docs/RGB_VS_RGBD_SINGLE_RUN_COMPARISON_20260925.md`; `output/slides/ATOM_observation_progress_2026-09-25.html`; `output/video/Observation.webm`. The single-run comparison is not a success-rate or RGB-D-benefit estimate; depth is not yet fused into Tag pose |
| xArm + gripper composition | Description checks pass | `ros2_ws/src/atom_xarm_description`; neutral mount transform is a simulation placeholder, not a measured interface |
| Mobile-base specification/interface | Missing | Coordinate with base team |

## Demonstrated by the previous team

- UR3e-based, fixed-workstation pick-and-place using manually defined waypoints.
- Two simulated cuvette holders on one level surface, not the real instrument pair.
- 49 successful complete cycles out of 50 trials under that setup.
- Reported cycle time: 25.3 s for one cycle and 51.11 s for two continuous cycles.
- Quick-disconnect removal: approximately 5 s average over 20 trials.

## Not yet demonstrated

- Real Opentrons Flex to DynaPro NanoStar transfer or the specified +/-0.2 mm insertion accuracy.
- Measured gripping force below 5 N.
- Perception-guided grasp/place and online replanning. A simulated Tag-guided approach to 0.10 m standoff is demonstrated, but it does not execute a grasp or placement.
- Robust empty-grasp, timeout and maximum-travel handling.
- Hardware emergency-stop architecture.
- Commissioning on the delivered xArm 850.
- Dynamic Gazebo/MoveIt operation of the xArm 850 with the ATOM gripper attached.
- Physically identified arm actuator dynamics or validated vibration prediction.
- MPC implementation or comparison against the deterministic trajectory controller.
- Mobile-base navigation, docking or complete mobile manipulation.

## Development gates

| Gate | State | Exit evidence |
|---|---|---|
| 1. Inherited gripper understood | Not passed | Physical inspection, CAD hierarchy, firmware, wiring and parameter reconciliation |
| 2. Gripper robot description | In progress | Standalone Xacro, mesh provenance and parameter tests pass; RViz inspection and physical measurements remain |
| 3. Arm + gripper model | In progress | Modular combined Xacro and `check_urdf` pass with a neutral placeholder transform; measure the flange/adapter transform and validate collisions |
| 4. Simulation baseline | In progress | Ideal and nominal torque-driven bare-arm MoveIt runs pass without a gripper; 100 Hz per-joint reports and a target-publisher-driven lift/constrained-transfer/descent test are implemented. Physical model identification, combined gripper control/SRDF, attached-object handling and the complete task state machine remain follow-on work |
| 5. Real-arm deployment | Not started | Controller inventory, hardware-safe bring-up, mount/TCP measurement and commissioning |
| 6. Perception-guided manipulation | Tag-guided approach baseline passes; full gate open | RGB and RGB-D streams, pre-observation target topic, selected-Tag localisation and MoveIt approach to 0.10 m standoff pass in nominal simulation. Still require measured calibration, environment collision planning, robust repeated trials, grasp/place execution and fixed-waypoint comparison |
| 7. Mobile integration | Not started | Base interfaces, docking measurements and end-to-end trials |

## Immediate next work

1. Add arm-reach/reachability checks to pre-observation and an explicit realignment step when the latest Tag normal no longer passes through the alignment endpoint; archive the team's ten RGB trial logs and failure categories.
2. Obtain and verify the inherited gripper control code, then integrate measured TCP, contact feedback, grasp, lift and placement for the in-rack slot 1 → slot 2 task.
3. Design and 3D-print the rack and camera adapter, measure their transforms and repeatability, and begin small supervised physical trials after hardware-safe bring-up.

## Operator GUI increment — 2026-09-30

Added a browser monitoring/command UI and standalone Python gateway, demo mode and ROS 2 read-only telemetry mode, camera compressed-image reception, static lab map preview, Trigger service clients, event logs and snapshot export. The proposed `atom_operator_interfaces/ExecuteTask` action package builds under the existing Jazzy baseline. Six gateway tests and fake ROS JointState/stop-service integration pass. Browser visual verification was blocked by local browser permission; real pick/place/navigation action integration, live map TF overlays, deployment authentication/control ownership and physical safety supervision remain pending. Start/connection guidance: `tools/operator_gui/README.md`.

2026-09-30 follow-up: GUI English text and expanded integration/connection/task status panels implemented. Gazebo monitor at port 8089 receives live six-arm-joint/gripper/TF/controller/clock/diagnostic/camera data; two-sample read-only acceptance check passed. Port 8088 remains synthetic demo. Real task and stop execution interfaces remain unconnected; see OPERATOR_GUI_INTERFACES.md for migration gates.

Gazebo control follow-up: ExecuteTask ActionClient and Gazebo-only observation/stop supervisor implemented. Observation round trip, in-motion software stop, motion inhibit, reset and standard Action cancellation validated against Gazebo. Supervisor startup locks motion pending manual reset; stop feedback comes from controller state and fresh simulated joints. Hardware task/stop server, visual-approach integration, physical pick/place and base navigation remain pending. Launch with `./scripts/atom.sh observe --camera rgb --control`.

Actual tube workflow monitor follow-up: the original pre-observation/two-segment approach node now publishes stage status, actual outcomes and geometry metrics for GUI monitoring. RGB-D raw depth previews/quality, independent AprilTag annotations/current-frame IDs/PnP poses are visible through the gateway. A real depth-mode run completed both approach segments; 13 gateway/sensor checks pass. Independent attach and combined workflow launch scripts added. This is real experiment monitoring, not the separate fixed Observe task. Physical grasp/place remain false and unimplemented.

2026-09-30 GUI follow-up: original fixed-target transfer motion baseline now launches with the live RGB/depth/Tag monitor; one run completed lift/transfer/descent. This corrects the earlier omission of that branch capability from the GUI. Physical tube contact/transport/release and vision-to-transfer chaining remain unimplemented. Image refresh now runs independently of telemetry and exposes measured camera/depth rates.

### Correction: legacy transfer targets do not match the tube scene (2026-09-30)

The previous default-to-transfer GUI launcher decision was incorrect for the tube experiment and is superseded. Default is restored to `approach`; `transfer` must be explicitly selected and labelled as a legacy fixed-target motion test. Nominal scene coordinates from source: robot spawn [-0.2, -0.54, 1.021] m with yaw -1.571 rad; tube centre [0.530, -1.035, 1.2155] m in Gazebo. Converting into the nominal robot base frame gives approximately [0.495, 0.730, 0.195] m. Legacy pick uses [0.32085, 0.24571, 0.22907] m for link_eef, with no calibrated finger/TCP conversion. These poses are not the same target; the Gazebo spawn transform differs from the temporary identity ROS world-to-base TF. This is a source-based nominal calculation, not measured pose accuracy. Do not relabel the fixed-target motion PASS as a tube transfer or simply substitute the tube centre for the flange target. Full integration still requires Tag-to-slot/TCP conversion, collision-aware reachability, gripper/contact verification and physical transfer/release.

2026-09-30 modular refactor: on `refactor/modular-task-composition`, visual_observe and visual_approach are recipes hosted by one TaskExecutive. Perception/motion/gripper verification/simulation inputs/telemetry are reusable modules, with shared MoveIt client wiring for regression clients. Existing default-topic contracts and motion limits retained. 13-package build, 29 software checks, 7 colcon checks, RGB/depth visual tasks and existing control/arm/transfer/smoke/nominal-dynamics regressions passed; details in REFACTOR_TEST_REPORT. Default visual GUI remains read-only; physical pick/place and unified visual task Action/stop remain pending.

## 2026-12-15 · Integration branch

[Parked Gazebo inspection and open issues](INTEGRATE_20261215.md). The source-tree ATOM tool is present in the assembled robot. The navigation payload locks both fingers. The G1 visual demonstration is excluded from custom-tool validation. Both wheel contacts persist at nominal zero.

## 2026-12-15 · Horizontal unloaded bench

[ATOM project tasks](ATOM_TASKS.md) and [nine Gazebo trials](GAZEBO_JAWS_20261215.md). The standalone V2 gripper tracked a single-input trajectory on three independent starts. Contact, wrist sensing and integrated motion are still outstanding.

## 2026-12-23 UTC · Integration checkpoint

The inherited ATOM tool remains unchanged. See the [task register](ATOM_TASKS.md), [static wrist views and height constraints](PLACEMENT_20261223.md), [parked collision audit](PARKED_SCENE_20261223.md) and [offline parking handoff](PARKING_HANDOFF_20261223.md). Reacquisition was checked with an empty tool in independent stationary Gazebo scenes. Bilateral grasp, loaded transfer, the optical transform and collision-free whole-robot motion remain unverified.

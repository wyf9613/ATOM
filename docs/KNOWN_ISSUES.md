# Known Issues

## 2027-01-01 — M4 Codex `b9420ee` (#01–#05) remediation & remaining open boundaries

Closed in offline Docker (`atom-sim-offline:20261212`, `verify_inherited.py` 31/31 untouched, 150/150 pytest including all Codex `probes.py` counterfactuals, see [M4_ROS2_FULLSTACK_20261227.md](M4_ROS2_FULLSTACK_20261227.md)):
- **#01 (Controlled bore insertion & zero free-fall)**: replaced `23.59 mm / 0.637 m/s` rim-hang drop with verified controlled entry -> seat support -> authorized release across fixed-base B1 (`0.00142 mm` drop, `0.0093 m/s`, `0` guide-wall contacts) and N=3 full-stack lab transfers (`<= 0.0045 mm` drop, `<= 0.0099 m/s`, `<= 0.692 mm` axial slip).
- **#02 (Controller safety contracts)**: fixed jammed-gripper `open` false success, `OBSERVE(0)` base/holding interlock bypass (split arm-only `OBSERVE(98)`/`99`), `PICK_A`/`PLACE_B` coordinator drop-monitor blind spots via `/atom/manip/phase`, and `arm_sim_bridge` `0.040 rad` fresh-feedback timeout false success (FK Cartesian + tight real constants).
- **#04 (Telemetry & grader loopholes)**: upgraded to 33-col 6D/full-contact traces with rack `rack_guide_contact` / `rack_seat_contact` / `rack_neighbor_contact` (all robot links + transfer tube), strict header/schema validation, raw 6D tilt `over_0_30mm == 0` bore clearance, controlled release order, and `--fault-stop` 1 kHz trace hold/displacement audit.
- **#05 (Vision, fine-adjust & low-obstacle A/B)**: rejected `N < 3` tags for tight insertion & fixed fake `0.0` 2-tag RMSE, added 1 kHz timestamp-interpolated joint pairing & close-range visible-window refinement, eliminated all 14 spurious `/clock` `fine_adjust` ownership-loss revocations (`velocity_gate.py` minimal sim-clock guard with `measurements.py` untouched; only 1 intentional `coordinator` 180 s wall-timeout retry per run remains under low-RTF software rendering at Station B) and removed the `dx < 15 mm` early-exit bypass, and verified `+35.18 cm` live `--nav-only` tray-on vs tray-off detour with timestamp+bearing paired `/scan` vs `/scan_low` audit.

Remaining open boundaries before physical deployment:
- **Provisional gripper contact model (`v_cradle_pad`, Codex #03)**: bare inherited STL inner faces are straight walls (`X=21/18 mm`); B1 A/B proved `flat_audited` rolls off the bore in rigid DART (`all_passed=False`), whereas `v_cradle_pad` passes 17/17 strict gates. `v_cradle_pad` remains a **provisional compliant-pad approximation** pending physical pad CAD/section measurement and real-gripper verification.
- **Large-rack Gazebo E2E scope**: `RACK_SPECS['large']['tag_to_tube_up_m'] = 69.0 mm` and multi-tag PnP are unit-verified (`test_vision_precision.py`), but full Gazebo E2E transfer is verified on the **small 5-slot rack (`15.60 mm` holes) only**; large-rack full-stack transfer remains unverified.
- **N=3 Run 2 `3.81 µm` seat-touchdown graze**: 3/3 full-stack runs completed controlled insertion (`2/3` strict 22/22 PASS), while Run 2 (`21/22`) grazed the `0.30000 mm` limit by `3.81 µm` (`0.30381 mm`, `guide_wall_max_depth=2.14 µm`) during the `-0.7 mm` seat-touchdown press. Retained honestly without loosening thresholds; physical chamfer/compliance and force-terminated touchdown remain to be validated on hardware.
- **Physical commissioning gates**: A05 real hand-eye/intrinsics/TCP calibration, A04 pedestal footprint & inertial weighing, A06 native Ubuntu GPU OpenGL real-time latency, G-002 ESP32 force calibration & wet-glass/silicone release friction, and physical hardware E-stop relay chain (software `/atom/safety/stop` cannot replace hardware E-stop) remain open for real-robot commissioning.

## 2026-12-25 — Track 1 simulation updates and remaining physical gates

- **A03 (Resolved in `atom_gripper_gz` DART simulation)**: `atom_gripper_gz` passes `colcon build`, eccentric grasp (`±1, +2, −3 mm`), `5 N` unilateral stall (with leader `position_i_min/max = ±0.15 N` anti-windup), and sudden tube-drop fault injection ([A03_ROS2_STRESS_20261225.md](A03_ROS2_STRESS_20261225.md)). Remaining gap: physical gripper force/friction/encoder calibration (G-002).
- **A04 (Resolved in simulation; hardware measurements pending)**: Official TRACER 2.0 `0.169 m` deck clears parked self-collision (`collision=0`) and passes 4-leg MoveIt 2 OMPL+FCL whole-robot stow/pre-observe/approach planning with 2/2 negative collision controls rejected ([A04_MOVEIT_PLAN_20261225.md](A04_MOVEIT_PLAN_20261225.md)). Remaining gap: physical tape measurement of the custom aluminum pedestal footprint (`0.36 × 0.32 m` placeholder) and real Livox mount, plus adding external bench/rack collision geometry into MoveIt.
- **A05 (Still open — blocks real transfer accuracy)**: Temporary wrist optical model still has a `+34.34 mm` lateral offset from jaw midline; A07 dynamic simulation explicitly compensates this known simulation offset, whereas physical deployment requires measured V3 bracket optical center, intrinsics, principal point, mounting angle, and TCP.
- **A06 (Deferred to native Ubuntu GPU OpenGL)**: MacBook Docker CPU soft-rendering (`LIBGL_ALWAYS_SOFTWARE=1`) + thermal throttling dominates `150 ms` dual-clock latency ([A06_ENV_DIAG_20261225.md](A06_ENV_DIAG_20261225.md)); remains unaccepted until native Ubuntu verification.
- **A07 (Whole-robot 6-DOF M1 parked pick & M2 Station A → B mobile transfer passed on DART)**: Upgraded from the 3-axis gantry loop ([A07_DYNAMIC_LOOP_20261225.md](A07_DYNAMIC_LOOP_20261225.md)) to unified movable TRACER 2.0 + 6-DOF UF850 + `atom_gripper_gz` M1 ([M1_PARKED_6DOF_20261225.md](M1_PARKED_6DOF_20261225.md), `99.817%` bilateral carry, `+38.78 mm` lift) and M2 Station A → B end-to-end transfer ([M2_MOBILE_TRANSFER_20261225.md](M2_MOBILE_TRANSFER_20261225.md), `99.93%` bilateral carry over 60.3 s, live held-tube Tag 1 visual parking compensation, `(1.05, 1.51, 0.00) mm` Slot 1 placement error, `+47 ms` mid-transit drop `FAULT_HOLD`). Remaining gaps are real `0.30 mm/side` (`15.6 mm`) circular-hole insertion repeatability under calibrated A05 physical noise, real glass-tube friction/wet compliance, and four-slot rack held-tube occlusion (`100%` Tag 0 overlap in [SIGHTLINE_20261224.md](SIGHTLINE_20261224.md)).

## 2026-12-12 — Mobile assembly collision at nominal deck height

The parked MoveIt whole-state validity query at zero joint angles reports
both wheel links against `arm_pedestal`. In the existing simplified envelopes
the wheel top is 165 mm, the solid pedestal starts at 150 mm and its half
depth is 160 mm. Each wheel occupies 140–200 mm from centre laterally. These
are model values. They do not establish physical interference. Gazebo lumps
the fixed assembly and does not validate this internal clearance.

A diagnostic run with the deck at 170 mm clears these pairs. Keep the nominal
150 mm input and the collision matrix pending evidence. Measure the deck,
wheel swept envelope, support cross-sections and offsets or obtain confirmed
CAD. Repeat the whole-state and path checks before using the assembled model
for manipulation. See [test record](MOBILE_SIM_PLAN_20261212.md).

## 2026-12-12 — Nominal DART trajectory result missing on the offline image

Three nominal runs failed on the first offset with 69 planned points and
zero executed points in the MoveGroup result. Both the controller and
MoveIt logged success. In the third run, the controller-state CSV has
586 samples per joint and the live recording frequency parameter is 10 Hz.
The ideal position-interface run returns nonempty executed trajectories.
This differs from D-010's historical result. No nominal return leg was
authorized after a missing offset trace.

Keep the nonempty result check. Preserve partial controller data under a
separate `_failed` stem. Compare the MoveIt versions, runtime parameters
and state-monitor lifecycle against a clean D-007 build before attributing
the symptom to the actuator model. The installed release implements
[execution](https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/planning/plan_execution/src/plan_execution.cpp)
and [trajectory recording](https://github.com/moveit/moveit2/blob/2.12.4/moveit_ros/planning/planning_scene_monitor/src/trajectory_monitor.cpp)
separately. The root cause has not been established.

## 2026-10-22 — First mobile integration supersedes the source-only review

The new `atom_base` and `atom_mobile_description` now build with the existing
gripper packages under Jazzy. Final velocity ownership, software-stop state,
input expiry and the inherited fine-adjust action are integrated and tested
with synthetic sensors/kinematics and fake serial. Earlier handover findings
remain historical for the unchanged ZIPs; the new runtime disables the String
ALIGN/SDK arm-search path and does not require the missing `combine_nav` or
`my_lab_world` packages. The base source pin and CMake/watchdog patches compile;
real CAN/controller/Livox/Tinkerforge compatibility is not established.

Physical arm control, a calibrated optical/TCP chain, measured finger-state
mapping, loaded footprint, mobile MoveIt planning/execution, hardware stop
supervision and whole-robot Harmonic dynamics remain unverified. No full
production-image rebuild or original arm Gazebo regression was performed in
this targeted integration check. Base top height, mounting yaw, support
dimensions/mass/CoM and real wheel geometry still need confirmation. Default
entry is model review with motion stopped; do not present the fake fixture as
an autonomous lab or measured docking result. Details and passing evidence:
[MOBILE_BASE_INTEGRATION](MOBILE_BASE_INTEGRATION.md).

## 2026-10-07 — v2 tool description is exported, deployment still pending

P-007 now has a CAD-based v2 flange/bracket composition and explicit tool SRDF,
with full inherited body/finger collision envelopes. The existing arm-only/G1
launcher does not consume it. No runtime or physical self-collision result has
been established; calibrated camera TF, PCB/cables/carried-object envelopes and measured flange
clocking/TCP/inertials/finger-state mapping remain missing. The print manifest's
source_cad/backplate/v2 and bracket STEP paths are absent locally, so original
source verification of those revisions remains open. Details:
[integration](GRIPPER_MOUNT_V2_INTEGRATION.md).

G-002 remains open: force estimate is uncalibrated and force requests remain
rejected. The fixed object's identity/mass/material, standard-force instrument,
actual serial connection and installed flange status have not been supplied.
No physical calibration data collected on 2026-10-07. Prepared procedure:
[force calibration](GRIPPER_FORCE_CALIBRATION.md).

## Project blockers

| ID | Issue | Impact | Next evidence/action |
|---|---|---|---|
| P-001 | The xArm 850 has arrived, but its controller variant, firmware, calibration files and supplied interfaces have not been inventoried. | Blocks hardware-safe configuration and physical commissioning. | Photograph labels, archive supplied files and record controller/firmware/network details. |
| P-002 | The ATOM headless xArm 850 smoke test passed twice consecutively after fixing a controller-readiness race; the camera experiment has since opened Gazebo GUI and RViz on the host. | A few simulation runs remain limited repeatability evidence. | Expand automated repetitions and record graphical startup/trajectory timing across runs. |
| P-003 | Firmware, ROS code, wiring and raw data are absent. | Cannot reproduce inherited control behaviour. | Request complete handover and archive it unchanged. |
| P-004 | Real workflow and instrument access are unconfirmed. | Test fixtures and precision requirements may be wrong. | Agree acceptance test with Chemical Engineering. |
| P-005 | Mobile-base interface is absent. | 2027 mechanical/electrical/software integration risk. | Freeze an interface-control document during 2026 S2. |
| P-006 | No 3D occupancy-map sensor plugin is configured in the arm-only MoveIt baseline. | The planner does not yet model sensed obstacles. | Add perception only after selecting a sensor model and defining its calibration and validation plan. |
| P-007 | The combined xArm 850 + ATOM gripper description uses a neutral placeholder mount and is not yet connected to gripper `ros2_control` or combined MoveIt collision semantics. | The model is suitable for description checks, not grasp simulation or hardware commands. | Measure the mounting transform, port the gripper controller independently, define SRDF collision rules and add integrated simulation acceptance tests. |
| P-008 | The temporary vendor G1 gripper and two-level four-slot rack scene can observe a front tag, but the requested tag-guided slot 1 to slot 2 transfer within that rack is not implemented. | A tag/trajectory video cannot be presented as a successful pick-and-place demonstration. | Measure or provisionally calibrate camera/tag/slot/TCP transforms for tag IDs 1 and 2, add the shelf and rack collision geometry to MoveIt, verify finger mimic/contact and grasp feedback, then execute and repeat a physical tube lift and in-rack placement in Gazebo. |
| P-009 | The new `pre_observation_target_pose` and `pre_observation_demo` implement the provisional `/atom/pre_observation_target` → `/atom/pre_observation_pose` pre-observation path and the two-segment obstacle-free approach. The base system does not yet publish the real bearing/height. The former default 0.2 m target at the current simulated height/orientation is not sampled by MoveIt; 0.35 m is now the default and completes. | The current demo cannot demonstrate real base-localisation input, grasp or placement; the requested 0.2 m pre-observation point needs a reachable UF850 pose or a clarified TCP/height definition. | Replace the provisional publisher with the base/rack localisation publisher, resolve the 0.2 m workspace issue with measured kinematics/target height, validate settling and Tag quality, then add environment collision geometry to the approach. |
| P-010 | The two-segment 0.40 m to 0.10 m approach is implemented and passed one RGB and one RGB-D nominal run, but a changed Tag center/plane can make the second-stage normal line miss the measured first-stage endpoint. Current checks stop if the mismatch exceeds 0.025 m; alternate rack perturbations remain unvalidated. | A new observation at the segment boundary may make the second segment's start violate its line constraint; simply issuing a new MoveIt goal cannot guarantee a perpendicular path. | Keep the boundary check; add an explicit realignment path when the updated normal line misses, and validate perturbed racks and degraded observations. |
| P-011 | The team reports 4 planning-failure terminations in 10 separate RGB runs (4/10, conditions and individual logs not yet archived here). In the retained automated batch, only four complete RGB trials are available and their failure categories differ. | The repeated-test result indicates a robustness problem, but the effect of viewing angle or RGB pose error cannot be isolated from planning and controller faults without run-level evidence. | Archive all ten runs with seeds, scene/camera settings, estimated-vs-true poses, planner result codes and controller readiness; classify each failure before changing the planner or camera choice. |
| P-012 | Single successful RGB and RGB-D runs have about 10–12 mm final horizontal error against independent simulated rack geometry; their selected-Tag observations show a positive `link_base` y bias. | The current standoff may be close to the visual estimate while missing the theoretical rack geometry. Single trajectories do not establish repeatability or depth benefit. | Check Tag plane geometry, camera extrinsics and AprilTag PnP calibration against independent truth, then repeat with matched seeds and measured calibration. |

## Gripper risks

| ID | Issue | Impact |
|---|---|---|
| G-001 | No timeout or maximum travel limit. | Empty grasp and unnecessary loading. |
| G-002 | No calibrated force measurement. | FR2 (< 5 N per the previous requirement) remains unverified. |
| G-003 | Silicone adhesion on release. | Placement failures; tape workaround is not production-ready. |
| G-004 | Quick-disconnect wear. | TCP and mounting repeatability can degrade. |
| G-005 | Low-mounted STM32 holder. | Collision/clearance risk. |
| G-006 | Bonded pads and magnets. | Durability and sensor alignment risk. |
| G-007 | Software-only reported emergency behaviour. | Does not satisfy a system-level hardware emergency stop. |
| G-008 | Conflicting final speed (180 in text, 200 in table). | Configuration cannot be trusted without firmware. |

## Evidence limitations

- The 49/50 result used fixed manually tuned waypoints and simulated holders.
- Placement accuracy on the real DynaPro and workspace integration with real instruments were only partially verified.
- The one failure was attributed to manual setup, but the system also lacked autonomous detection/recovery for that misplacement.
- Long-term pad wear, quick-release repeatability and varying object geometries were not evaluated.

## Operator GUI integration (2026-09-30)

- Browser UI is implemented but browser visual verification was blocked by the browser permission policy in this session. API and fake-source ROS checks passed; real hardware execution/stop remains unverified.
- Real pick/place/navigation buttons are unavailable until the proposed ExecuteTask ActionClient/server is connected. Stop/observe services require robot-local supervisor/task servers.
- Static map is shown; live OccupancyGrid, map/odom TF overlays, hardware stop feedback, authentication/control lease and persistent stop supervision are deployment work. See `OPERATOR_GUI_INTERFACES.md`.

Gazebo control follow-up supersedes the earlier missing-server note for observation/stop only. The new simulation supervisor supports fixed observation, arm-controller stop/reset and Action cancellation. It does not support hardware, environment avoidance, physical grasp, base navigation or system-wide stop of independent command publishers; authentication/control lease and real operator visual verification remain pending.

RGB-D workflow monitor verification: first monitored run completed alignment/perpendicular; a second run terminated after alignment because the refreshed Tag normal ray missed the alignment point by approximately 0.0920 m (configured limit 0.0250 m). GUI correctly reports FAILED with the reason and keeps live depth/Tag feedback; the algorithm needs a separately validated realignment step. Two runs are not a success-rate estimate. Monitoring acceptance and approach-task acceptance are separate; `tube_workflow_check.py --require-success` additionally requires the physical simulation approach to complete.

### Transfer GUI integration scope (2026-09-30)

The branch already has complete arm motion transfer phases, previously omitted from the GUI launch. These are now monitored through the same task schema. Original transfer still accepts `simulate_grasp_success=true`; its fixed pick/place poses are not calibrated to the current tube racks, no gripper closure/contact/attachment/release is performed, and visual approach has not been chained to transfer. A motion PASS is not physical pick/place PASS. GUI command buttons remain disabled for this external experiment runner. Browser visual/frame rendering validation remains pending.

### Correction: legacy transfer targets do not match the tube scene (2026-09-30)

The previous default-to-transfer GUI launcher decision was incorrect for the tube experiment and is superseded. Default is restored to `approach`; `transfer` must be explicitly selected and labelled as a legacy fixed-target motion test. Nominal scene coordinates from source: robot spawn [-0.2, -0.54, 1.021] m with yaw -1.571 rad; tube centre [0.530, -1.035, 1.2155] m in Gazebo. Converting into the nominal robot base frame gives approximately [0.495, 0.730, 0.195] m. Legacy pick uses [0.32085, 0.24571, 0.22907] m for link_eef, with no calibrated finger/TCP conversion. These poses are not the same target; the Gazebo spawn transform differs from the temporary identity ROS world-to-base TF. This is a source-based nominal calculation, not measured pose accuracy. Do not relabel the fixed-target motion PASS as a tube transfer or simply substitute the tube centre for the flange target. Full integration still requires Tag-to-slot/TCP conversion, collision-aware reachability, gripper/contact verification and physical transfer/release.

### Same-frame rack estimate and bounded realignment (2026-09-30)

A GUI-observed approach failure was reproduced: initial alignment passed against its frozen pose, then independent latest single-tag PnP positions changed the inferred normal and gave 0.0696 m lateral error against the unchanged 0.025 m bound. Rack estimation now deduplicates marker contours, fits tags 1/2 jointly in one image using provisional 0.040 m size / 0.070 m spacing, rejects reprojection RMS >2 px, and requires a fresh coherent pair for normal/selected pose. It uses observed image data and TF, not simulator truth. Motion still freezes observations per trajectory. After settling, the updated ray and distance are checked; up to three corrective alignment motions are allowed, otherwise the task fails. Limits on height, tilt, visibility and ray width are unchanged. GUI exposes a realignment phase and the updated geometric error rather than the prior frozen error.

First depth-mode run after the change passed alignment and perpendicular approach: updated-ray lateral 0.0151 m; final estimated plane distance 0.1016 m, frozen-ray lateral approximately 0.0002 m. Conditions: nominal static rack, software rendering, N=1, uncalibrated simulator geometry; no uncertainty/reliability or physical grasp claim. Report `tmp/operator_gui/workflow/run_20260930_045125/approach_report.json`. This run needed zero corrective motions; retry exhaustion and correction execution still require separate validation. Three synthetic-image regression tests verify known board pose, subpixel noise/rigid spacing and inconsistent-corner rejection; 16 gateway/sensor/geometry tests passed in the Jazzy container.

Modular refactor boundary (2026-09-30): visual task composition is implemented within one ROS node using same-process capability modules/shared runtime state. Dedicated cross-node perception/motion APIs and the visual ExecuteTask/stop ownership integration are not implemented. Legacy demos remain isolated regression clients; their motion success does not establish physical tube transfer.

### RGB visual approach intermittently fails endpoint IK (2026-10-01)

On `refactor/modular-task-composition` at `7bbd038`, nominal static-rack RGB `visual_approach` completed joint Tag observation and 0.40 m alignment but failed the 0.10 m perpendicular endpoint IK gate: all seven yaw candidates returned MoveIt -31 / NO_IK_SOLUTION. A second run with the same seed (20260925) and scene parameters passed; Depth passed once. These three runs do not establish reliability or isolate the cause. The error alone does not distinguish collision, reachability, IK seed or observation variation. Limits were unchanged, the task stopped at the failed stage, and the GUI correctly exposed FAILED. Details and per-run evidence: [2026-10-01 Tag/rack test](TAG_RACK_TEST_20261001.md). Investigate sampled target/normal and IK seed/collision diagnostics before changing constraints.

## 2026-10-03 — First user-operated jog and unresolved feedback fault

User console reports ARM_OK; first JOG -5 returned MOVE_DONE; second JOG -5 caused servo_feedback_or_limit, followed by best-effort hold request and a latched fault. Physical displacement/direction was not reported; no force or motion accuracy result claimed. Existing message combined transport and limit failures, and stop handling could overwrite trigger values with newer feedback.

Added FEEDBACK_ERROR with SDK result/error/servo status; LIMIT_ERROR with values, configured bounds and per-limit flags; FAULT_TRIGGER and state snapshot before hold reads feedback again. MOVE_DONE now includes actual/target encoder values and telemetry. Existing raw load limit20 and all other motion gates remain unchanged. Cause (communication, load, voltage, temperature or position) remains unresolved; do not increase thresholds to bypass it. Native regressions cover feedback failure and injected load-only limit classification. Await physical diagnostic data after explicit DISARM, new firmware and guarded retry.

## 2026-10-03 — Directional jog debug instrumentation

User transcript: -50 from2310 reached2260; -100 from2260 reached2161(target2160); +100 from2161(target2261) faulted at2161 with raw load-52>absolute50, voltage76/temp21 within bounds. User quit. Root cause of this stop is confirmed absolute-load threshold; physical reason for directional asymmetry remains unknown. Completion load0 for negative moves is not their peak. Official pinned SDK SMS_STS::ReadLoad uses bit10 for direction, consistent with signed readings; no signed-load conversion bug found.

Added MOVE_START, approximately100ms MOTION samples, and MOTION_SUMMARY sampled absolute/signed peak, sample count, timing and encoder start/target/last position. Fault sample is included before stop feedback can overwrite it. Peaks are sampled, not guaranteed instantaneous maxima. Console saves commands and received lines to timestamped JSONL under tmp/gripper_bringup, with UTC arrival timestamps; no automatic movement. Threshold50, speed20, range1937–2668, +/-100 and heartbeat/fault gates unchanged. Native regression injects negative-load overlimit and verifies captured signed peak/fault summary; Python compilation passes. No real port opened or motion performed in this debug turn. QUIT sends best-effort STOP; it does not guarantee torque release—explicit DISARM or external power-off before uploading.

## 2026-10-03 — User transcript confirms four bounded jog completions

Source: user pasted attachment 4c83e827-d91a-4be2-a0b9-44c6978ce712/已粘贴的文本.txt; newest session references tmp/gripper_bringup/motor_20261003_143750_128786.jsonl. Older fault at-52 precedes new session, not a failure of these four motions. New session:

| Encoder start→target | Last position | Duration ms | Samples | Sampled absolute load peak | Signed peak |
|---|---:|---:|---:|---:|---:|
|2161→2111|2112|1020|12|28|28|
|2110→2010|2010|2111|22|48|48|
|2010→2110|2109|2105|22|44|-44|
|2109→2209|2208|2030|22|36|-36|

All four report done, endpoint error0–1 encoder counts; no new-session fault appears in provided excerpt. N=1 per command, not repeatability/reliability verification. Close/open over approximately2010–2110 have sampled peaks48 and44 respectively, so this trace does not support generally higher opening load. Previous opening-start52 remains evidence of variability; software threshold50 has only2 raw units margin over observed closure48. Approx100ms sampling can miss instantaneous peaks; physical displacement/force/current not independently measured. Raw voltage76–77, temperature19–21 during these records. No torque release appears at excerpt end: user should DISARM explicitly.

Important configuration discrepancy: speed register is set20, but measured100count movements take approximately2.0–2.1s, around47–49 encoder counts/s. Earlier comments interpreted speed20 as20counts/s; that interpretation is not established by this physical trace. SDK/model speed register units must be checked before claiming commanded physical velocity. Existing7s timeout remains conservative provisional bound, not measured stop latency.

### 2026-10-03 — Sweep residual-chasing fix

Physical run sweep_20261003_144358_789365 completed3segments then motion_timeout: after a100count move start2299/target2399, post-dwell encoder settled2398; host requested another2counts to waypoint2400. Feedback remained2398 for70samples over7096ms with sampled load peak24, raw voltage76–77/temp23, no load/electrical limit fault. End transcript confirms DISARM_OK; torque_release_confirmed=true. This is observed small-step non-response, consistent with servo deadband/friction; precise cause unmeasured.

Host waypoint tolerance changed1→3counts to avoid chasing residual2counts, matching existing post-dwell drift gate. Firmware commanded-target tolerance and all fault limits unchanged. Physical run remains FAIL; no completed3cycle claim. Regression checks2398→2400 generates no new command, and error4 still requires movement. Five tests pass. New script requires no firmware upload; existing latched fault must be manually DISARM/RESET with healthy feedback before rerun.

### 2026-10-03 — Firmware/host arrival tolerance alignment

Second physical sweep_20261003_144533_722742 failed after3segments: full command start2300 target2400 stayed2398 through7014ms,70samples, peak36 (voltage76–77,temp23). Unlike previous run, no2count follow-up command caused this failure; firmware1count arrival gate itself timed out. Cleanup confirmed DISARM_OK. Host-only prior fix was incomplete.

Firmware POSITION_TOLERANCE now3 encoder counts, host segment acceptance and waypoint/dwell tolerance all3; actual error remains in CSV. Timeout/load/position/voltage/temperature/watchdog gates unchanged. Native regression verifies error4 does not complete and error2 completes;6 host tests include accepting error2/rejecting4. Firmware upload required before physical rerun. Both physical sweeps remain failures, not repeatability passes; stable residual is observed, precise friction/deadband cause unproven.

### 2026-10-03 — Sweep cached/live feedback race

Physical sweep_20261003_144913_282840 stopped after10 recorded completions due host summary mismatch, not firmware fault. Host cached start2301 and sentJOG100; firmware MOVE_START and summary start2302/target2402, done2400 within3counts, peak44,2092ms. Cleanup DISARM_OK confirmed. Relative JOG is based on fresh firmware feedback, which may change between STATUS and command; strict equality to cached position was an incorrect host assumption.

Use MOVE_START live start/target as transaction reference, still requiring cached-to-live start and expected target discrepancy<=3counts, requested-vs-live delta discrepancy<=3 and target within1937–2668. Summary and completion must match that live target exactly, final encoder error<=3. CSV start now reflects live firmware start. Seven regressions pass, including1count feedback change accepted and4count change rejected. Host-only correction, no upload required. Run remains incomplete, not3cyclePASS.


## 2026-10-03 — UI / ROS gripper integration acceptance outstanding

New shared serial controller, ROS ControlGripper interface, operator controls and task capability pass host protocol/HTTP checks; this machine currently lacks rclpy/Jazzy; Docker Desktop startup was attempted but daemon queries remained unresponsive, so generated Action/colcon/ROS process interoperability is unverified. No physical UI/arm joint run in this coding task. Combined recipe remains opt-in and additionally blocked until real-arm integration verification; existing executive retains simulation-specific inputs and task cancellation/supervision is incomplete. Fingertip force calibration/control, physical grasp verification, mount TF/covariance, endpoints/aperture, exact electrical/load limits and stopping/holding behavior remain //TODO G01–G09. See GRIPPER_SYSTEM_INTEGRATION.md.

### 2026-10-03 — Gripper ROS environment blocker resolved on Linux

Follow-up to UI / ROS gripper integration acceptance above: the existing native Jazzy environment now builds ControlGripper and atom_gripper_hardware with system Python 3.12. ROS UI/bridge Action communication, cancellation/fault recovery and caller-loss STOP passed against a fake serial device. Conda Python 3.13 caused import/rosidl failures; the dedicated gripper validation script selects system Python explicitly. The earlier Windows/Docker blockage is historical, not the current ROS software status. Physical UI/arm integration, G01–G09 measurement requirements and task-supervisor synchronized cancellation remain outstanding; combined hardware recipe stays disabled.


### 2026-10-03 — USB boot race in gripper telemetry handshake

Live local UI connection failed with Timeout waiting for # STREAM ON. The serial log contained ESP32 POWERON_RESET/boot/sensor-ready output after the first STREAM ON, followed by command_unknown_or_motor_disabled. Add at most three 2 s telemetry handshake attempts; retry only STREAM ON, without ARM, RESET or motion. A fake boot regression drops the first request and verifies recovery without actuation; all 22 protocol/serial tests pass. After restarting the local gateway, CP2102 /dev/ttyUSB0 returned fresh motor and valid magnetic telemetry with no fault, armed=false. Position1937 is outside the UI ARM range2000–2600; manual disarmed repositioning is required, not a relaxed software envelope.


### 2026-10-03 — Motor replies continued after magnetic stream stopped

Live UI at position2193 showed valid last sensor data but sensor_fresh=false; motor PING remained fresh. Log contained another ESP32 POWERON_RESET at host monotonic1472.13s, after which V1 output ceased. Root cause of the reboot is unconfirmed. Idle controller now retries only STREAM ON when telemetry is stale (2 s retry interval,0.5 s acknowledgment timeout), preserving all motion/fault gates. An armed/moving reboot latches a host fault and cancellation; telemetry recovery cannot re-arm or clear it. POSIX serial opens request exclusive ownership to reject another cooperating pyserial owner.24 protocol/serial tests and ROS Action smoke pass. Live gateway restarted disarmed; both streams fresh, position2193 and no fault; ARM gate cleared. No motor motion performed.


### 2026-10-03 — Continuous firmware deployment pending user Arduino upload

Host/firmware sources now implement a single MOVE target and same-session normal Stop/resume. Firmware advertises continuous_position=1; older firmware blocks motion with an update-required reason, not a silent segmented fallback. User elected to compile/upload in Arduino IDE; no agent upload, full Arduino cross-compile or continuous hardware run claimed. Current UI gateway is stopped and CP2102 serial is free. After upload, restart tools/operator_gui/server.py and verify firmware/feedback before a user-operated empty-gripper test. Protocol/ROS fake-device and native C++ tests do not establish physical stopping latency or load protection.


### 2026-10-03 — Startup boot-text overflow recovery

User-uploaded continuous firmware was confirmed by live continuous_position=1 and sensor_ready output. Failed gateway log contained repeated/concatenated ROM boot text and Oversized device record, not an oversized normal MOTOR line (diagnostic capture longest138bytes). During bounded initial STREAM ON synchronization only, discard oversized startup records and replace non-ASCII boot characters; retain strict framing/ASCII checks after handshake.28 protocol tests pass, including startup garbage recovery and rejection of oversized post-handshake records. Restarted local gateway reports connected,fresh motor/sensor,position2001,armed=false,fault=null. No ARM/motion by agent. Upload is now user-confirmed through device capability; physical continuous-motion acceptance remains pending.


### 2026-10-03 — User confirms local gripper frontend integration

After Arduino IDE firmware upload and gateway startup recovery, user explicitly reports no issue and successful frontend integration. This closes local UI connection/deployment acceptance on user confirmation; exact exercised command sequence, repetition count and quantitative stop/force measurements were not supplied. Force calibration, independent grasp verification and combined physical arm supervision remain open.


## 2026-10-08 — Current CAD and description review boundaries

Hardware is consolidated under hardware/end effector: flange V2, ESP32 V1,
camera V3 and the inherited assembly. The old 2-wall/15%-infill sliced 3MF was
removed from the active files; the printing recommendation is in that folder's
README. Current Xacro includes V3 and a nominal D435i body envelope; runtime
launcher migration, calibrated optical TF, measured inertials, PCB/cables and
physical fit/load validation remain open. Tool-internal blanket box exclusions
still prevent SRDF from validating internal mechanics. Default fake hardware
supports review, not a tested Gazebo/hardware deployment. See
GRIPPER_MOUNT_V2_INTEGRATION.md.

## 2026-10-22 — Mobile-base handover received, integration unverified

P-005's earlier absence of a base interface is now qualified: two ZIP archives
under `basement/` provide Humble navigation, JSON mission, visual fine-adjust and
direct xArm SDK control sources, but none is integrated into the ATOM runtime.
The handover's environment differs from D-007; no migration or cross-version
interoperation has been accepted or verified. `my_lab_world` lacks a package
definition, and the visual Gazebo demo lacks the complete `combine_nav` package.
Nav2, fine-adjust and the software stop guard share `/cmd_vel` without a common
output gate; fine-adjust and SDK arm motion do not consume the navigation stop
state. The visual launcher searches/moves the arm by default even without
`--go`. Fine-adjust scan checking is disabled in the supplied real configuration,
and scan/TF age gates are absent. Multiple fine-adjust entry points can share
mutable goals without complete exclusion/cancellation. Current mount and camera
calibration applicability, loaded footprint and docking/stop performance remain
unverified. See [handover review](BASE_HANDOVER_REVIEW_20261022.md) for source
locations, interface differences, reproduction limits and proposed next steps.

## 2026-12-15 · Parked assembly

The nominal wheel contacts are with the solid pedestal collision box. The four visual posts alone do not describe the lower structure. Verify the actual cross-members and mounting plate before revising the envelope. MoveIt also segfaulted during shutdown after returning the contacts. [Inspection](INTEGRATE_20261215.md)

## 2026-12-15 · V2 jaw simulation

Default Gazebo physics reported unsupported mimic constraints and the right finger did not follow. Under Bullet Featherstone, a streamed position test exceeded the model speed limit on one of three lower-gain runs. Both inherited finger collision boxes contain the centre of the visual aperture. Keep contact claims on hold. [Data](GAZEBO_JAWS_20261215.md)

## 2026-12-15 · Cylinder contact discrepancy

On identical isolated SDF inputs, DART reproduced all expected first-tick contacts. Bullet Featherstone missed one or both sides in nine cylinder sweep cases. Both backends reproduced the original boxes reporting contact with an open jaw. Do not accept a rectangular reference as a substitute for cylindrical contact. [Cases](GAZEBO_JAWS_20261215.md)

## 2026-12-15 · A03 mirrored contact and signed depth

For the isolated 25 mm gauge with 0.25 mm overlap per side, Bullet Featherstone reported only the world +Y side before and after reflection. The named finger changed sides. With 0.25 mm clearance and a 45° cylinder yaw, a named contact carried negative depth. Counting only positive depths still left 30 of 72 cases inconsistent. The underlying cause is unresolved. [Evidence](GAZEBO_JAWS_20261215.md)

## 2026-12-16 · Persistent cylinder discrepancy

The 15 mm bilateral probe had no positive finger depth over 20 ms in Bullet Featherstone. For 25 mm only the world +Y side had positive depth. Both mid-height radial samples remained inside the respective boxes across all 20 recorded poses in each layout. First-tick delay or complete separation alone cannot account for this window. Inspect cylinder support mapping and signed distance reporting before grip tests. [Trace](GAZEBO_JAWS_20261215.md)

## 2026-12-17 · A03 isolated gauge reproduction

The bilateral discrepancy persisted with one station, even at the world origin. Bullet shape constructor defaults preserve outer Y extents. Actual Gazebo plugin margin overrides remain unverified. Compare native contact points, normals and sensor depths before concluding why finger messages are missing. [Reproducer](GAZEBO_JAWS_20261215.md)

## 2026-12-18 · A03 contacts already missing in the component

For all eight first-step samples, the per-collision Gazebo Sim component matched the sensor payload after timestamp normalization. Inspect the physics plugin contact list and shape mapping before attributing the failure to a solver. [Comparison](../output/jaws_20261215/contact_layers.json)

## 2026-12-21 · A03 native Gazebo Physics contact list

All eight native shape inventories matched the isolated SDF files. Featherstone already omitted the expected contacts at GetContactsFromLastStep. This narrows the issue to the plugin or earlier stages. Of the four installed plugins queried, only Featherstone advertises both the 3D mimic constraint and last-step contact interfaces. Keep bilateral grasp acceptance blocked. [Evidence](../output/jaws_20261215/native.json)

## 2026-12-21 · A05 conditional wrist clearance

Only the D435i housing is present in the expanded custom fixture. RGB optical TF, actual principal point and assembly tolerances remain unverified. With the housing centre aligned to a front tag and zero finger travel, the four-slot rail blocks the housing, the small rack end plates intersect finger surfaces at IDs 0 and 4, and the large rack guide intersects both fingers. The effects of optical offsets remain open. [Geometry and witnesses](WRIST_AXES_20261221.md)

## 2026-12-21 · A06 small rack

RackObserver now rejects spatially distinct copies of a configured ID in one detection pass. An isolated wrong-size tag can still bias distance. The four pre-aligned runs continued 67.99–74.20 mm after the last accepted image. Optical calibration, off-axis starts and early occlusion remain open. [Conditions and data](WRIST_APPROACH_20261221.md)

## 2026-12-21 · A06 fault and rack trials

All nine four-slot and large-rack observation runs overshot the nominal 355 mm travel. Large ID 5 exceeded the 2 mm trial limit at +2.09 mm. Five-frame retests gave +1.32 mm on large ID 5 and +1.84 mm on four-slot ID 1. A near-edge occlusion can still resemble normal field-of-view loss. No transverse correction or contact clearance verified. [19 records and conditions](WRIST_RACK_TRIALS_20261221.md)

## 2026-12-21 · A06 wrist ranging and tag axes

All nine original standoff commands were long by 0.67–2.09 mm. Over 78 near-range command frames all detected side lengths averaged over four edges were shorter than nominal. Subpixel refinement increased final command error on four-slot IDs 0 and 1 in paired replay. Ordered edge 0 to 1 points in opposite image directions on four-slot and large racks. Verify each rack's signed transform separately. [Data and scope](WRIST_RANGE_20261221.md)

## 2026-12-22 · A06 frame conventions

The four-slot simulation reference and OpenCV marker frames differ by a half-turn around local x and a 0.2 mm origin offset. Four-slot black-face to axis is 99.3 mm versus 98 mm from the rail. Both five-hole prints invert local x and y relative to four-slot. The small scene contains two copies of ID 0 and fails the duplicate guard. [Signed offsets and checks](WRIST_FRAMES_20261222.md)

### 2026-12-23 驻车检查退出与腕部时延

[原始及去控制器列表的 move_group](PARKED_SCENE_20261223.md)在零位报告后仍会在回调组析构时崩溃。独立 PlanningScene 可复核原碰撞。静态 [Gazebo 图像交付](WRIST_STREAM_20261223.md)受渲染与调度影响，旧帧的仿真年龄可能先超限。保持运动禁用。

### 2026-12-23 手眼数据适用性

[交接手眼重算](HANDEYE_REVIEW_20261223.md)确认原拟合可复现，原设备 SDK TCP 偏移、支架拆装和当前光学 TF 未确认。历史记录条件下无法满足光轴对准与水平直取的横向间隙。不能将其写入现有标定。

### 2026-12-23 · A06/A08 默认同号目标

[小架 480 mm 回放](TAG_REVIEW_20261223.md)显示仅凭默认 ID 0 可能得到 242.383 mm 的错误深度。两个已知冲突已拒绝，当前单码算法在小架存档中无可用 ID 0。单个孤立同号码仍有尺寸歧义。需核实工位、黑边、相机采集同步与真实遮挡再评估。

### 2026-12-23 · A08 停车凭据

[离线交接](PARKING_HANDOFF_20261223.md)要求本次任务、禁行、连续里程计停稳和新腕部画面。现有无编号导航消息仍可使用，但不足以交接。去重仅覆盖单个管理进程，尚未验证重启后的跨进程状态和实际工位绑定。

### 2026-12-23 UTC · A06 居中判定

[居中近距离观测](WRIST_NEAR_20261223.md)中，上一帧整数角点相同的三种距离，假设等量前进后分别得到可识别、漏检及裁切三种结果。现有台架的最近边距判定不能证明自然出画。四边投影只作离线诊断，实际光心、近焦、运动模糊和持管遮挡仍待核实。

### 2026-12-23 UTC · A07 重新对准后仍需越障

[三架高度核对](PLACEMENT_20261223.md)。假设取放面及两目标 Tag 各自等高，管不滑移，重新对中并等高进给就会把管底带回落座高度。原四槽、小架、大架的管底相对落座面必须分别高出 46.5、28、43 mm 以上才有正的竖向间隙。五孔架理想孔管半径差仅 0.30 mm。不能用空爪看到邻码代替持管后的越障和插入检查。

### 2026-12-23 UTC · A05 对准目标后发生邻管干涉

[直进几何](ENTRY_GEOMETRY_20261223.md)表明当前临时光轴并不穿过夹指中线。五孔小架满载时，2 号对中后右指会先遇 3 号。实际摆放和实物光心未知。仅调整出画判定或后移相机不能消除当前模型的横向错位。请先核实 V2、V3 组合下的真实相机装配。

### 2026-12-23 UTC · A05 初始距离变化带来的光轴差

[历史角度筛查](OPTICAL_AXIS_20261223.md)在装配沿用条件下发现小架多起点不能靠同一个横向常量对中。实物坐标链、误差界和接触顺应性未知，须独立核验当前安装。

### 2026-12-23 UTC 相同 ID 列表可能来自不同架型

[固定工位](STATION_20261223.md)中，240 mm 小架 1 号与原四槽 1 号都看到 0、1、2、3。只按可见编号集合无法确认架型。台架临时光心与移动 URDF 中的相机外壳坐标也不能互换。保留工位和架型来源，单独复核每种参数和两套模型的变换。

### 2026-12-23 UTC 滑台命名与移动装配不同义

[整合自检](STATION_CHECK_20261223.md)复核了独立台架 SDF 的 tool_flange_joint 是滑台，移动 URDF 同名关节固定。禁止按名字转接。移动导航载荷无腕部 RGB 光学 TF 和夹爪控制。两次转换中 gz_frame_id 扩展字段产生保留警告，实际底盘传感器 TF 仍需核对。

### 2026-12-24 UTC 双时钟故障

[A06 原光照](WRIST_PACING_20261224.md)新四轮均有壁钟超时，最长连续帧间隔 9286 ms，监测线程最大检查间隔 289.66 ms。独立时间探针使用的 120 ms 条件等待也可能晚返回。此调度不能用于执行许可，尤其不能令失联后的到达消息或重发图像恢复动作。

### 2026-12-24 UTC 关联命令和迟到应答

[内存复现并修复](STATION_TRANSFER_20261224.md)了转发丢失请求号、签发时间及可选定位在取消后丢失待答对象的问题。原网页不提供关联时钟，HTTP 200 不能证明任务已接受。取消后服务器一直无终态可能保持占用，尚未进行真实导航服务器验证。

### 2026-12-24 UTC 雷达外形与相机版本

[资料核对](MOUNT_SOURCES_20261224.md)发现旧雷达示意盒在当前假定支座包络内有 5 mm 交叠，待核实横梁和雷达支架。历史相机 V2 螺丝坐标不适用于当前 V3 支架的 RGB 光心。

### 2026-12-24 UTC 手动按压记录限制

[合成 BP1 回放](BENCH_REVIEW_20261224.md)中有一组主机 300 ms、板端 90 ms 仍得到旧监视器的 BENCH_OK。新复核单独检查板端时间。未改固件和旧监视器。专用台架只有开关状态，没有命令应答和真实仪器反馈。

### 2026-12-24 UTC 接触起始通知

[原始回调对照](MANIFOLDS_20261224.md)在有预期重叠的 40 组中没有观察到右侧正深度。30 个点均传到 Gazebo。无事件时尚不能定位到插件内部哪个阶段。保留原碰撞与载荷限制。

### 2026-12-24 UTC 预热和间歇超时

[十秒观察](WRIST_DISPATCH_20261224.md)复现一次 239.945 ms 壁钟超时。Mac 和容器独立采样、物理步进、关节与监测线程都出现长间隔。长短窗口合计八轮有 100 ms 预热等待超时。尚不能判断具体原因，原暂停条件保留。

2026-12-24 UTC，A06 [指定 Tag 时限](TAG_TIMING_20261224.md)。28 次无人工注错的静止七帧窗口有 11 次原生接收合格，计到检测结束无一全程在 150 ms 双时限内。双视角四轮的 24 个实际间隔均超时。不能据此批准运动或扩大视觉开环段。

2026-12-24 UTC，[腕部接口](BENCH_BRIDGE_20261224.md)。静态 Gazebo 桥接后的 ATOM_UF850/tool_flange/sim_rgb 与原任务帧 wrist_camera_optical_frame 名称、变换依据未统一。四站 28 帧可按实际名称配对参数，缺真实 TF 不产生位姿。共享相机参数的话题不可只取最新一条。

2026-12-24 UTC，[低挡块](STATIC_SENSORS_20261224.md)只被下层仿真激光看到。仅 Gazebo 速度门控和微调输入已配对。实际扫描平面、遮挡和实机接口待核。慢速场景约 29/30 跨对接收间隔达到 500 ms，不能据此批准连续运行。

2026-12-24 UTC，[A03 两侧候选](CONTACT_CANDIDATES_20261224.md)在 40/40 个静态重叠工况中都出现，双侧正深度仍为 0/40。不能通过合并两个后端的结果或更改判据宣称抓取成功。

2026-12-24 UTC，[静态 Tag 帧间隔](TAG_BUDGET_20261224.md)。约一半的间隔在固定回放里即使瞬时检测也超时。线程对照只检验同一算法和像素的计算表现，摄像头、调度和真实负载待测。

### 2026-12-24 UTC · A05 光轴测量缺口

[联合检查](JOINT_AXIS_20261224.md)已能拒绝同一读数要求两个不同前向距离的情形。当前装配的实测表仍为空。缺少三维测量界、对应原图与内参时，不能从历史数据推断光心或更改进给。

### 2026-12-24 UTC · 同号 Tag 与场景身份

旧取放检查在导入时用任务架型覆盖实际来源。已在[独立归档核验](TRANSFER_CHECKS_20261224.md)中修复，原四槽与小架共有的编号仍不能单独证明实物架型。

### 2026-12-25 UTC · 原四槽持管光轴对齐时的半透明穿透遮挡

[18 组持管视线假设](SIGHTLINE_20261224.md)显示，原四槽 `axis` 居中位姿下悬挂管覆盖目标 Tag 0 区域 100%（8,836 / 8,836 px），`search` 阶段覆盖锚点 Tag 1 区域 100%（9,025 / 9,025 px）。仿真中仍检出完全依赖 `atom_transfer_tube` 的 `transparency = 0.72` 渲染假设，不能作为实物无遮挡依据。五孔小架与大架在当前高度假设下未遮挡正面 Tag，但实测光心与伸出长度仍待确认。另 `small_centre_*.overview.png` 左侧留有模板场景孤立 Tag（在架体外侧）。

### 2026-12-25 UTC · A06 受限于 Mac Docker CPU 软渲染与 VM 调度抖动

[7 组环境隔离对照](A06_ENV_DIAG_20261225.md)证实无渲染物理为 RTF `0.998`、OpenCV 检测 `4.4–7.4 ms`，超时由 Intel i5-1038NG7 MacBook 上 LinuxKit Docker VM 的 CPU 软渲染（`LIBGL_ALWAYS_SOFTWARE=1`，阴影使单帧交付翻倍至 `60–67 ms`）与跨批 2.5×–6.2× 热节流/宿主抖动主导；同时 `station_02.sdf` 内含 `side` 与 `overview` 两台 `always_on=true` 相机（共 2.26M px），且开启 `ATOM_RENDER_EVENTS=1` 会将 RTF 压至 `0.157`。A06 仍未验收，待转原生 Ubuntu 环境复测。

### 2026-12-25 UTC · A03 单精度 Bullet 3.24 毫米级窄相位阈值失效（已由 DART 方案 A 绕开）

[窄相位只读根因定位](A03_NARROWPHASE_ROOTCAUSE_20261225.md)证实 `libBulletCollision.so.3.24`（`float`）内 `btVoronoiSimplexSolver` 的 `equalVertexThreshold = 1e-4f`（`10 mm`）与 `pointOutsideOfPlane` 的 `signd² < 1e-8f`（`|signd| < 1e-4 m³`，地址 `0xb1848`）共同导致毫米级接触失效。已按批准的方案 A 在原装 DART 后端验证 [atom::RackPinionCoupling](A03_DART_MIMIC_20261225.md)（三项验收全通过，15/25 mm 双侧接触 `801/801` 步且 `0°`/`180°` 逐位一致）；但生产 URDF 7 箱粗碰撞体自身重叠问题尚未合并修改，待后续集成。

### 2026-12-25 UTC · A04 官方 TRACER 2.0 替换后仍待返校复测铝型材占地与雷达支架

[A04 TRACER 2.0 几何更新](A04_TRACER2_GEOMETRY_20261225.md)已消除原占位模型的 15 mm 轮-支座假碰撞（MoveIt FCL `collision = 0`）。自制铝型材支座（`arm_pedestal`）的真实占地长宽（当前占位 `360 × 320 mm`）、底板厚度、称重惯量及前方雷达支架净空仍待返校实测确认。

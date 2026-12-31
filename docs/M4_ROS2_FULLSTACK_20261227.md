# M4 · Sim-to-Real 标准 ROS 2 整机全栈架构集成报告

- **分支**：`gemini/ros2-full-stack`（基于 `gemini/mobile-manip-sim` 提交 `bbf136c` 创建）
- **日期**：2026-12-27（2026-12-28 依 GPT 审查完成全量加固；2026-12-31 攻克图纸级 `15.60 mm` 实体圆孔 + 实体邻管 + M4 Nav2 低矮障碍实时绕行全闭环）
- **离线验证环境**：断网 Docker `atom-sim-offline:20261212`（`--network none`，Ubuntu 24.04，ROS 2 Jazzy，Gazebo Harmonic `gz sim 8.15.0`，DART `6.13.2`，Nav2 1.3.13，`robot_localization` EKF，OpenCV 4.6）
- **核心视频产物**：[ATOM_ros2_fullstack_lab_20261227.mp4](../output/video/ATOM_ros2_fullstack_lab_20261227.mp4)（`1280×720`，H.264 `avc1`，`10 fps`，`681` 帧，`1.87 MB`）
- **数据与关键帧归档**：
  - 标称全栈闭环：[output/m4_ros2_fullstack_20261227/nominal/report.json](../output/m4_ros2_fullstack_20261227/nominal/report.json)（含 11 张 4 格 HUD 关键帧）
  - 统一急停联锁对照：[output/m4_ros2_fullstack_20261227/fault_stop/report.json](../output/m4_ros2_fullstack_20261227/fault_stop/report.json)（含 7 张 4 格 HUD 关键帧）

---

## 一、设计目标与 Sim-to-Real 同构架构

此前 M1–M3 已在 DART 物理仿真中验证单机动力学与复杂实验室视觉/激光闭环，但测试脚本直接驱动 Gazebo 话题，尚未接入项目组继承的实机底盘生产栈（`ros2_ws/src/atom_base`）。本里程碑（M4）新建独立 ROS 2 功能包 **`ros2_ws/src/atom_mobile_manip`**，严格按照**可无缝迁移实机的标准 ROS 2 节点分层架构**打通整机：

- **零改继承底座**：`ros2_ws/src/atom_base`、31 项继承夹爪资产（`verify_inherited.py` 31/31）、`atom_mobile.urdf.xacro`、`tracer_review.urdf.xacro`、`tracer_harmonic.xacro` 全部保持未修改；
- **纯机载现有传感器**：严格仅使用 1 个前向 Livox 双层切片（`/scan` @ 0.25 m、`/scan_low` @ 0.18 m，`±35.2°`）、1 个机载 IMU（`/imu/data`）、轮式里程计（`/odom`）、1 个腕部 RGB 相机（`/camera/color/image_raw`）与夹爪反馈（`/atom/gripper/status`）；控制与导航全程**零 `/sim/truth` 依赖**；
- **严格分层与零 Gazebo 污染**：`test_architecture.py` 静态 AST 断言上层核心节点（`coordinator_node.py`、`manip_skill_server_node.py`、`wrist_perception_node.py`、`common.py`）**0 行 `gz` 导入**；从仿真切换到实机只需在统一入口 [mobile_manip.launch.py](../ros2_ws/src/atom_mobile_manip/launch/mobile_manip.launch.py) 中把 `backend:=gazebo use_sim_time:=true` 改为 `backend:=external use_sim_time:=false`，上层全部 ROS 2 节点与通信契约完全不变。

```mermaid
flowchart TB
  subgraph UPPER["上层整机协调与操作栈 (Sim & Real 完全同一套代码，零 gz 导入)"]
    COORD["atom_mobile_manip_coordinator<br/>任务编排 / 站点状态机 / 安全监控"]
    MANIP["atom_manip_skill_server<br/>Action: /atom/manip/execute_task<br/>3x3 视觉补偿 6-DOF 轨迹"]
    PERC["atom_wrist_perception<br/>AprilTag 36h11 + PnP<br/>/atom/wrist/tag_detections<br/>/fine_adjust/goal_correction"]
  end

  subgraph BASE["继承实机底盘生产栈 (ros2_ws/src/atom_base，零改动)"]
    MM["mission_manager<br/>/mission_cmd -> Nav2"]
    NAV2["Nav2 (8 Servers)<br/>SmacPlannerLattice +<br/>RegulatedPurePursuit +<br/>collision_monitor"]
    FA["fine_adjust_server<br/>Action: /fine_adjust"]
    AMCL["map_server + amcl<br/>唯一 TF: map -> odom"]
    EKF["robot_localization EKF<br/>唯一 TF: odom -> base_link"]
    VG["base_velocity_gate<br/>唯一底盘出口 /atom/base/cmd_vel<br/>唯一急停总线 /atom/safety/stopped"]
  end

  subgraph HAL["底层硬件抽象层 HAL (仅此层按 backend:=gazebo / external 切换)"]
    SIM["backend:=gazebo<br/>Gazebo DART + ros_gz_bridge<br/>atom_arm_sim_bridge<br/>atom_gripper_sim_bridge"]
    REAL["backend:=external<br/>TRACER 2.0 (tracer_ros2) + Livox<br/>xArm 850 (xarm_ros2) + D435i<br/>atom_gripper_hardware/hardware_bridge"]
  end

  COORD -- "/mission_cmd" --> MM --> NAV2 --> VG
  COORD -- "Action /fine_adjust" --> FA --> VG
  PERC -- "/fine_adjust/goal_correction" --> FA
  COORD -- "Action /atom/manip/execute_task" --> MANIP
  PERC -- "/atom/wrist/tag_detections" --> MANIP
  VG -- "/atom/safety/stopped (latched)" --> COORD
  VG -- "/atom/safety/stopped (latched)" --> MANIP
  VG -- "/atom/safety/stopped (latched)" --> HAL
  MANIP -- "Action /uf850_traj_controller/follow_joint_trajectory" --> HAL
  MANIP -- "Action /atom/gripper/control" --> HAL
  VG -- "/atom/base/cmd_vel" --> HAL
  HAL -- "/odom, /imu/data, /scan, /scan_low, /camera/color/image_raw, /joint_states" --> BASE
  HAL -- "/camera/color/image_raw" --> PERC
```

---

## 二、离线全栈验证结果（G1–G5 逐项验收）

### 2.1 静态构建、继承资产与单元测试（G1 & G2）

- **继承夹爪完整性**：`python3 -B tools/gripper/verify_inherited.py` → **`31 assets match 78778117a79541afc780145c9fd0c9cf6bdb373c, including 14 hydrated LFS objects`**。
- **`colcon build`**：`atom_operator_interfaces`、`atom_gripper_description`、`atom_gripper_gz`、`atom_mobile_description`、`atom_base`、`atom_mobile_manip` 6 个包全部离线编过。
- **`pytest` 回归（100/100 全通，纯净 `git archive` 检出同通过）**：
  - `atom_mobile_description/test/test_description.py` + `atom_base/test/{test_simulation,test_measurements,test_tag_inputs,test_velocity_policy}.py`（79/79）
  - `tools/mobile_manip/test_supervisor.py`（9/9）
  - `atom_mobile_manip/test/test_architecture.py`（12/12：上层零 `gz` 导入、静态地图核对、多码架型校验与四槽/大架原图拒收、纯 NumPy UF850 6-DOF FK/IK 与垂直直线度 `< 0.005 mm`、小架与大架多码质心高斯-牛顿 PnP `< 0.25 mm`、图纸级 `15.60 mm` 圆孔零内侵几何与实体邻管检查、机械臂卡死/无反馈/急停竞态中止、夹爪断流 10 s 判 stale、未来/陈旧图像拒收、持管重启防开爪、`backend:=external` 强制标定与心跳检查）。

### 2.2 标称全栈闭环（Nominal，`drawing_15_6mm` 图纸圆孔 + 实体邻管 + Nav2 低障绕行）（G3）

静态实验室占据栅格地图 [chem_lab_20261225.yaml](../ros2_ws/src/atom_mobile_manip/maps/chem_lab_20261225.yaml)（`132×124 @ 0.05 m`，由 [export_lab_map.py](../tools/mobile_manip/export_lab_map.py) 导出）**刻意排除了临时放置于北通道 `(0.15, 0.78)` 的 `21.5 cm` 低矮溢液托盘**；双工位均加载严格按 `hardware/试管架/v1/parameters.json` 构建的 **`15.60 mm` 实体圆孔导板**（`3 mm` 厚，活跃孔 24 边相切盒 `r_in = 7.800 mm` 零内侵，配实体碰撞邻管 `neighbor_tube*_col`）及复现继承 `left_finger.stl` 凹槽的 `32°` V 槽托颊（零改 31 项只读继承资产）。完整 15 节点 ROS 2 栈启动并自主完成东墙 Opentrons Flex（`0°`）→ 经东北走廊发现并单边北绕低矮溢液盘 → 北墙正交 DynaPro NanoStar（`+90°`）的精确圆孔插入闭环：

| 验收维度 | 实测结果 | 门限 / 要求 | 状态 |
|---|---|---|---|
| 在线核心 ROS 2 节点 | **15 / 15** | 15 / 15 | PASS |
| `/tf` 单父节点唯一性 | `tf_unique = true`（`odom ← ['map']` 仅 `amcl`；`base_link ← ['odom']` 仅 `ekf_filter_node`） | 严格唯一 | PASS |
| M4 Nav2 实时全局规划与低矮障碍绕行 | `nav2_plans_received = 922`；**`scan_low_only_detections_during_b_nav = 24`**（最近 **`0.406 m`**，上层 `/scan` 越顶无遮挡，`/scan_low` 实时标记并触发单边北绕） | `≥ 1` 且自主绕障到达 | PASS |
| Station A & B 视觉精对准（`atom_base/fine_adjust_server`） | A 站经两轮精调（`attempts=3/5, retries=2/4`）收敛至 `dx=+17.88, dy=+0.61 mm, rack_dyaw=-0.09°`；B 站持管经 `attempts=10, retries=9`（软件渲染低 RTF 扫描超时重试如实记录）收敛至 `dx=+10.03, dy=+6.43 mm, rack_dyaw=-0.42°` | 落入 `±30 mm` 6-DOF IK 包络且透明记重试 | PASS |
| A 站 `15.60 mm` 实体圆孔取管 1 kHz 审计 | `pick_guide_samples = 1,842`，最大径向 **`0.324 mm`**（合爪微触孔壁 94 步产生 `≤ 0.024 mm` DART 弹性合规，无卡滞） | `≤ 0.35 mm` | PASS |
| B 站 `15.60 mm` 实体圆孔插入 1 kHz 审计 | **`place_guide_samples = 10,875`**，**超 `0.30 mm` 采样 `0 / 10,875`**，全程最大径向 **`0.251 mm`** | `0` 超限且 `≤ 0.30 mm` | PASS |
| Station B Slot 1 最终落位误差 `(X, Y, Z)`（`15.60 mm` 图纸圆孔） | **`(0.09, 0.06, 0.81) mm`**，水平径向误差 **`0.108 mm`**（目标 `(-682.5, 2171.05, 1063.5)`，实测 `(-682.41, 2171.11, 1064.31)`） | 径向 `≤ 0.35 mm`，Z `< 1.0 mm` | PASS |
| 实体碰撞邻管接触步数 | **`neighbor_tube_contact_steps = 0`**（A/B 两站所有实体邻管全程零碰） | `0` | PASS |
| 连续持管转运双侧接触率（绑定 `transfer_tube` 且 `depth > 0`） | **`99.839%`**（持管窗口 `t = 80.92 → 342.22 s`，连续持握 **`261.30 s`**） | `≥ 99.0%` | PASS |
| 双指同步误差（中位 / P99） | **`0.00130 mm` / `0.04584 mm`** | P99 `< 0.10 mm` | PASS |
| 释放后残留接触步数 | **`0`** | `0` | PASS |
| 4 格 HUD 录像核验 | `ATOM_ros2_fullstack_lab_20261227.mp4`（`avc1`, `1280×720`, `10 fps`, `681/681` 帧回读成功） | 全部帧可解码 | PASS |

### 2.3 统一 `/atom/safety/stop` 跨子系统急停联锁对照（`--fault-stop`）（G4）

在机器人在 Station A 取起试管并进入 `NAV_TO_STATION_B_DYNAPRO` 途中（行驶 `≥ 0.35 m`，坐标 `(+1.570, -0.721)`，持管 `qL = -11.84 mm, C = 2/2`）时，向公共总线 `/atom/safety/stop` 注入 `Bool(True)`，验证全栈 8 项安全联锁：

| 急停联锁验收项 | 实测值 | 状态 |
|---|---|---|
| `/atom/safety/stopped` 锁存总线置 `True` | `stopped_bus_latched = true` | PASS |
| `base_velocity_gate` 切入 `stopped=True` | `velocity_gate_stopped = true` | PASS |
| `base_velocity_gate` 撤销使能 `enabled=False` | `velocity_gate_disabled = true` | PASS |
| `base_velocity_gate` 立即输出零速 `v=0, w=0` | `velocity_gate_zero_cmd = true` | PASS |
| `atom_gripper_sim_bridge` 收到急停置 `system_stopped=True` 且持管不掉管 | `gripper_saw_stop = true`（`C=2/2 hold=True`） | PASS |
| `atom_manip_skill_server` 在急停期间拒绝新操作 Goal | `manip_rejected_while_stopped = true` | PASS |
| `/atom/safety/reset` 成功清除软件急停 | `reset_cleared_stop = true` | PASS |
| `/atom/safety/reset` 后底盘保持 `enabled=False`（严禁自动恢复行驶） | `reset_kept_base_disabled = true` | PASS |

---

## 三、全栈联调中定位并修复的关键工程问题

1. **OpenCV 4.6 密集小架 AprilTag 检出与 ABI 兼容**：Ubuntu 24.04 容器内置 OpenCV 4.6 需使用 `DetectorParameters_create()`（直接构造 `DetectorParameters()` 会触发 SIGSEGV），并沿用 `atom_xarm_sim/perception/markers.py` 经验证的密集标签参数（`minMarkerDistanceRate=0.01, minCornerDistanceRate=0.02, minMarkerPerimeterRate=0.01, CORNER_REFINE_NONE`），确保 5 个 40 mm 小架 Tag 在 250–510 mm 处 100% 稳定检出。
2. **刚体杠杆臂精对准公式（`visual_dock_pose_in_odom`）**：单 Tag PnP 航向角在 500 mm 处噪声达 `±5°`，且腕部相机位于 `base_link` 前方 `0.642 m`（到 Tag 总杠杆臂 `0.885 m`）。改用 AMCL/map 航向角对齐工位法向并用精确二维刚体变换同时补偿 `(dx, dy)` 与杠杆臂偏航，使 `fine_adjust_server` 从高达 `dy = -215 mm, dyaw = -5.65°` 的粗停泊残差一次性收敛至 `(+9.8, +15.8) mm`。
3. **DART 万向轮滑移与 `RegulatedPurePursuit` 原地转向平衡点**：原 `nav2_real.yaml` 中 `max_angular_accel = 0.15` 在 20 Hz 步长下每拍仅递增 `0.0075 rad/s`，被 DART 仿真万向轮摩擦卡在 `0.02 rad/s`（90° 转向耗时 77 s）。仅在 `mobile_manip.launch.py` 的 `backend:=gazebo` 运行时覆盖中提高至 `rotate_to_heading_angular_vel=0.35, max_angular_accel=1.5` 并降频至 `10 / 2 Hz`（保持实机 `nav2_real.yaml` 零修改），90° 转向恢复正常。
4. **急停时持管保夹力（物理闭环捕获的真实安全缺陷）**：首次 `--fault-stop` 对照中，`gripper_sim_bridge` 收到急停后把指令覆盖成实测回弹位置 `q_cur = -11.84 mm`，瞬间卸掉夹紧力导致试管失接触，随即触发 `coordinator` 安全监控在 `/atom/safety/reset` 后重新锁死急停。修复为“持管急停保持机械夹紧力不掉管（仅禁止新动作并切 `armed=False`），空爪急停才冻结位置”，8/8 联锁一次全通。

5. **2026-12-28 依 GPT 独立审查报告（`GEMINI_REVIEW_20261228.md`）完成的 6 项深度加固**：
   - **干净提交自包含（审查项 #1）**：将工作区中 Codex 原作的 `atom_base` 双层扫描/精调就绪服务及 `verify_inherited.py` 原样纳入独立前序依赖提交，确保 `git archive HEAD` 纯净检出可直接编译并通过全量 `91/91` 单测；
   - **严格到位、取消透传与持管重启保护（审查项 #2）**：`arm_sim_bridge` 取消超时 `OR` 放行（未到位或无反馈一律 `abort`，入口停机竞态零发布）；`manip_skill_server` 增加独占任务锁、段间取消检查与下层动作 cancel；`coordinator` 在 `holding_tube=True` 或 `fault_latched=True` 时拒绝自动 `reset` 与 `OBSERVE(0)` 开爪，且仅在 `PLACE` 确认成功后清 `holding_tube`；
   - **接触反馈断流与目标管正深度绑定（审查项 #3）**：`gripper_sim_bridge` 独立记录 `sensor_stamp_ns`，断流 `> 0.5 s` 立刻置 `grasp_verified=False` 并上报故障；`mobile_trace.cc` 严格要求接触对包含 `transfer_tube` 且 `depth > 0`；
   - **跨架型/重复 ID/无戳/未来/旧图拦截 + 亚像素精确标定（审查项 #4）**：`common.py` 切用 `CORNER_REFINE_SUBPIX` 与精确 SDF 基准 `NOMINAL_TAG_Z_MM=240.02 mm`，新增 `validate_rack_observations` 按 `+60 mm` 签名 pitch 拦截 `-70 mm` 反向四槽架和大架并拟合多码真实架面法向 `rack_dyaw_rad`（B 站进近弦角由 `3.22°` 压至 `0.40°`）；`wrist_perception` 丢弃无戳图；`manip_skill_server` 将新鲜度收紧为 `0 ≤ age ≤ 0.50 s`；
   - **`backend:=external` 硬件契约补全（审查项 #6）**：`manip_skill_server` 5 Hz 发布 `/atom/gripper/control_heartbeat` 维持 `HardwareBridge` `1.5 s` 租约；`mobile_manip.launch.py` 在 `external` 模式下拒绝静默加载仿真地图/工位/临时内参；保留 `HardwareBridge` 保守 `grasp_verified=False` 作为实机力标定前的硬保护；
   - **诚实透明口径（审查项 #7）**：`fine_adjust_runs` 如实记录 `attempts`、`retries` 与 `attempt_statuses`。

6. **2026-12-31 攻克图纸级 `15.60 mm` 实体圆孔 + 实体邻管 + M4 Nav2 低矮障碍实景绕行（关闭审查项 #5 与 #7 剩余项）**：
   - **多码质心高斯-牛顿 PnP + Ogre2 半像素主点校准**：利用全部可见 Tag 中心（免疫黑边抗锯齿侵蚀）联合拟合 4 自由度水平架体位姿 `estimate_rack_pose_in_base`（`small` 与 `large` 双架单测 `< 0.25 mm`、仍 100% 拒收旧四槽架）；
   - **纯 NumPy 6-DOF UF850 精确正/逆解与直线笛卡尔插补**：取代粗 3×3 双线性网格，基于实时 `/joint_states` FK 直接补偿 `dx, dy, dz` 及架面偏航 `rack_yaw_rad`（`0.0004 mm` FK 匹配 MoveIt，垂直升降水平偏移 `< 0.005 mm`）；
   - **复现继承实物 `left_finger.stl` 的 `32°` V 槽托颊**：定位并消除平板指间圆柱零滚动阻力的 `+2.75 mm` 轴向滚滑（零改 31 项继承资产，兼顾 15 mm 与 25 mm 管）；
   - **图纸级 `15.60 mm` 圆孔与实体邻管 + M4 Nav2 低障绕行**：最终达成 B 站圆孔插入 **`0 / 10,875` 超 `0.30 mm`**（最大 `0.251 mm`）、终态落位 **`0.108 mm`**、实体邻管碰撞 **`0`**、Nav2 `/scan_low` 独占检出 **`24` 次**（最近 `0.406 m`）单边北绕到位。

---

## 四、实机部署一键切换清单（`backend:=external`, `use_sim_time:=false`）

将本套 ROS 2 架构搬上实验室真机时，上层 `atom_mobile_manip`（`coordinator`、`manip_skill_server`、`wrist_perception`）与 `atom_base`（Nav2 + AMCL + EKF + `mission_manager` + `fine_adjust_server` + `velocity_gate`）**无需改代码**，只需按以下接口表接入真实硬件驱动并执行：

```bash
ros2 launch atom_mobile_manip mobile_manip.launch.py \
  backend:=external use_sim_time:=false \
  map:=/path/to/real_lab_map.yaml \
  stations_file:=/path/to/real_lab_stations.yaml \
  gripper_port:=/dev/ttyUSB0 gripper_motion:=false
```

| 子系统 | 仿真 HAL（`backend:=gazebo`） | 实机硬件驱动（`backend:=external`） | 对齐的 ROS 2 标准契约 |
|---|---|---|---|
| **底盘驱动与里程计** | Gazebo `DiffDrive` + `ros_gz_bridge` | `tracer_ros2`（`ugv_sdk` CAN 总线） | 订阅 `/atom/base/cmd_vel` (`Twist`)；发布 `/odom` (`Odometry`) |
| **IMU 与 EKF 融合** | Gazebo `imu` + `ekf_filter_node` | 机载 IMU 驱动 + 同一 `ekf_filter_node` | 发布 `/imu/data` (`Imu`)；EKF 唯一发布 `odom -> base_link` 与 `/odometry/filtered` |
| **前向 Livox 双层切片** | Gazebo `scan` / `scan_low` | `livox_ros_driver2` + 两路 `pointcloud_to_laserscan` | 发布 `/scan`（0.25 m）与 `/scan_low`（0.18 m，`LaserScan`） |
| **xArm 850 机械臂** | `atom_arm_sim_bridge` | 官方 `xarm_ros2`（`uf850_moveit_config` / `xarm_controller`） | 提供 Action `/uf850_traj_controller/follow_joint_trajectory` (`FollowJointTrajectory`)；发布 `/joint_states` |
| **自研 ESP32 夹爪** | `atom_gripper_sim_bridge` | `atom_gripper_hardware/hardware_bridge`（`mobile_manip.launch.py` 已内置切换） | 提供 Action `/atom/gripper/control` (`ControlGripper`: `arm/disarm/stop/open/close/move 2000..2600`)；发布 `/atom/gripper/status` |
| **腕部 D435i 相机** | Gazebo `sim_rgb` + `ros_gz_bridge` | `realsense2_camera` | 发布 `/camera/color/image_raw` (`Image`) 与 `/camera/color/camera_info` (`CameraInfo`) |
| **全局安全急停链** | `base_velocity_gate` 软件急停总线 | 硬件安全继电器（底盘 + xArm 控制器硬断电）+ 同源 `base_velocity_gate` `/atom/safety/stop` | 订阅 `/atom/safety/stop` (`Bool`)；锁存发布 `/atom/safety/stopped`；服务 `/atom/safety/reset` (`Trigger`) |

---

## 五、显式仿真边界（实机上线前必测项）

1. **A05 相机与 TCP 实物标定**：仿真仍使用临时腕部光学外参（`+34.3403 mm` 已知横向偏移），上真机前必须用真实 V3 支架完成手眼标定与 `/camera/color/camera_info` 内参标定，并重算 `ik_plan.json` 或改为在线 MoveIt 规划；
2. **A04 支座尺寸与质量惯量**：铝型材支座占地（`0.36 × 0.32 m`）与 TRACER 2.0 质量惯量仍为名义值，待返校卷尺与称重实测后更新 Xacro 与 Nav2 `footprint`；
3. **导板槽口与玻璃管摩擦**：仿真架采用 `20 mm` 槽口（保留 `28 mm` 高度）与 `mu=0.88` 硅胶摩擦，实物需验证 `15.6 mm` 圆孔公差、湿玻璃摩擦与 ESP32 磁力传感力标定；
4. **A06 原生 Ubuntu 实时性**：`150 ms` 双时钟验收仍待迁移原生 Ubuntu（硬件 GPU OpenGL）环境复测；
5. **硬件 E-stop**：`/atom/safety/stop` 为软件层统一急停总线，不能替代物理急停蘑菇头与安全继电器硬断电链。

---

## 六、离线复现命令

```bash
# 1. 继承资产完整性核验（31/31）
python3 -B tools/gripper/verify_inherited.py

# 2. 断网 Docker 编译 6 个包 + 26 项单元测试 + M4 Nominal（含 4 格 HUD 录像）+ M4 Safety Stop 对照
docker run --rm --network none \
  -v "$PWD":/workspace:ro \
  -v "$PWD/tmp/m4_ros2_fullstack_20261227":/results \
  -v "$PWD/output/video":/video_out \
  atom-sim-offline:20261212 bash -lc '
    set -e
    source /jazzy_ws/install/setup.bash
    mkdir -p /tmp/ws/src
    for pkg in atom_operator_interfaces atom_gripper_description atom_gripper_gz atom_mobile_description atom_base atom_mobile_manip; do
      ln -s "/workspace/ros2_ws/src/$pkg" "/tmp/ws/src/$pkg"
    done
    cd /tmp/ws
    colcon build --packages-select atom_operator_interfaces atom_gripper_description atom_gripper_gz atom_mobile_description atom_base atom_mobile_manip --cmake-args -DCMAKE_BUILD_TYPE=Release
    source /tmp/ws/install/setup.bash
    pytest -q /workspace/ros2_ws/src/atom_mobile_description/test/test_description.py \
      /workspace/ros2_ws/src/atom_base/test/test_simulation.py \
      /workspace/tools/mobile_manip/test_supervisor.py \
      /workspace/ros2_ws/src/atom_mobile_manip/test/test_architecture.py
    cmake -S /workspace/tools/mobile_manip -B /tmp/mobile_trace_build -DCMAKE_BUILD_TYPE=Release
    cmake --build /tmp/mobile_trace_build -j2
    python3 -B /workspace/tools/mobile_manip/m4_ros2_fullstack_eval.py --out /results/nominal --video /video_out/ATOM_ros2_fullstack_lab_20261227.mp4
    python3 -B /workspace/tools/mobile_manip/m4_ros2_fullstack_eval.py --out /results/fault_stop --fault-stop
  '
```

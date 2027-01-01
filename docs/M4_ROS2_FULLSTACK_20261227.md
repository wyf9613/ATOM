# M4 · Sim-to-Real 标准 ROS 2 整机全栈架构集成报告

- **分支**：`gemini/ros2-full-stack`（比较基线明确对照 `352d150` 与 `integrate@7877811`；在 `b9420ee` 基础上于 2027-01-01 闭环关闭 Codex 独立复核报告全部 5 项阻断发现 `#01–#05`）
- **日期**：2026-12-27（2026-12-28 依 GPT 审查加固；2026-12-31 图纸级 `15.60 mm` 实体圆孔 + 邻管 + Nav2 低障绕行；**2027-01-01 闭环关闭 Codex `b9420ee` 复核 `#01–#05`：受控插孔零砸落、控制器安全契约加固、夹爪 `flat_audited` vs `v_cradle_pad` A/B 对照、33 列全接触遥测与防漏判评分器、低障同条件 A/B 对照、N=3 重复性验证与急停 1 kHz 轨迹审计**）
- **离线验证环境**：断网 Docker `atom-sim-offline:20261212`（`--network none`，Ubuntu 24.04，ROS 2 Jazzy，Gazebo Harmonic `gz sim 8.15.0`，DART `6.13.2`，Nav2 1.3.13，`robot_localization` EKF，OpenCV 4.6）
- **核心视频产物**：[ATOM_ros2_fullstack_lab_20261227.mp4](../output/video/ATOM_ros2_fullstack_lab_20261227.mp4)（Run 1 实录，`1280×720`，H.264 `avc1`，`10.0 fps`，`728/728` 帧可解码，`1,995,587 bytes` / `1.90 MiB`，SHA-256 `5301333d0ae3ef7f2045730e4e4db3c8d8d7dbab12f17959110ecd39022b874f`，由 Git LFS 跟踪）
- **数据与关键帧归档**（仅归档轻量 JSON 报告、HUD 关键帧与 Run 1 视频，原始 1 kHz `.tsv` 保存在本地 `tmp/`）：
  - 标称全栈闭环（Run 1）：[output/m4_ros2_fullstack_20261227/nominal/report.json](../output/m4_ros2_fullstack_20261227/nominal/report.json)（含 10 张 4 格 HUD 关键帧）
  - 统一急停联锁对照：[output/m4_ros2_fullstack_20261227/fault_stop/report.json](../output/m4_ros2_fullstack_20261227/fault_stop/report.json)（含 7 张 4 格 HUD 关键帧 + 1 kHz 轨迹持管/停稳审计）
  - N=3 独立重复性归档：[run1_report.json](../output/m4_ros2_fullstack_20261227/repeatability_n3/run1_report.json) · [run2_report.json](../output/m4_ros2_fullstack_20261227/repeatability_n3/run2_report.json) · [run3_report.json](../output/m4_ros2_fullstack_20261227/repeatability_n3/run3_report.json)
  - 固定底盘 B1 夹爪接触模型 A/B：[v_cradle_pad_report.json](../output/m4_ros2_fullstack_20261227/b1_gripper_ab/v_cradle_pad_report.json) · [flat_audited_report.json](../output/m4_ros2_fullstack_20261227/b1_gripper_ab/flat_audited_report.json)
  - 低矮障碍同起终点/同途经点 A/B：[tray_on_report.json](../output/m4_ros2_fullstack_20261227/low_obstacle_ab/tray_on_report.json) · [tray_off_report.json](../output/m4_ros2_fullstack_20261227/low_obstacle_ab/tray_off_report.json)

---

## 一、设计目标、交接比较基线与 Sim-to-Real 同构架构

此前 M1–M3 已在 DART 物理仿真中验证单机动力学与复杂实验室视觉/激光闭环，但测试脚本直接驱动 Gazebo 话题，尚未接入项目组继承的实机底盘生产栈（`ros2_ws/src/atom_base`）。本里程碑（M4）新建独立 ROS 2 功能包 **`ros2_ws/src/atom_mobile_manip`**，严格按照**可无缝迁移实机的标准 ROS 2 节点分层架构**打通整机。

### 1.1 明确交接比较基线（`352d150 -> HEAD` 与 `integrate@7877811`）

- **31 项继承夹爪资产零改动**：`python3 -B tools/gripper/verify_inherited.py` 严格核验 `hardware/end effector` 与 `ros2_ws/src/atom_gripper_description` 共 31 项资产逐字节匹配 `78778117a79541afc780145c9fd0c9cf6bdb373c`（含 14 个已展开 Git LFS 对象）；`atom_gripper_hardware`、`atom_mobile.urdf.xacro`、`tracer_review.urdf.xacro`、`tracer_harmonic.xacro` 亦零修改。
- **`ros2_ws/src/atom_base` 改动范围透明披露（对照 `352d150`）**：
  1. 前序依赖补齐提交 `834a69c` 将工作区已有的双层激光/精调就绪基线共 **12 个文件**合入提交历史（`fine_adjust_server.py`、`gazebo_scans.py`、`measurements.py`、`mission_input.py`、`mission_manager.py`、`simulation.py`、`tag_goal_publisher.py`、`task_bridge.py`、`velocity_gate.py`、`package.xml`、`test_measurements.py`、`test_tag_inputs.py`），确保 `git archive HEAD` 断网纯净检出可自包含编译与测试；
  2. 本轮 Codex `#05` 修复仅对 **`ros2_ws/src/atom_base/atom_base/velocity_gate.py`** 做了最小必要补丁：在租约活跃期间抑制非单调重复 `stamp_ns` 定时发布，并仅在 `use_sim_time:=true` 仿真时钟下对发布的控制状态时间戳做 `20 ms` 保守滞后（实机 `use_sim_time:=false` 完全不变，急停立即发布），消除跨进程 `/clock` DDS 竞态引发的 14 次误撤销；**`atom_base/measurements.py` 的 `fresh()` 校验零修改**，`atom_base` 全套 75 项单元测试 100% 通过。
- **纯机载现有传感器与零 Gazebo 污染**：严格仅使用前向 Livox 双层切片（`/scan` @ 0.25 m、`/scan_low` @ 0.18 m，`±35.2°`）、机载 IMU（`/imu/data`）、轮式里程计（`/odom`）、腕部 RGB 相机（`/camera/color/image_raw`）与夹爪反馈（`/atom/gripper/status`）；控制与导航全程**零 `/sim/truth` 依赖**（离线审计接触传感器与 `mobile_trace.cc` 仅用于第三方评测，绝不反哺任何控制节点）。`test_architecture.py` 静态 AST 断言上层核心节点（`coordinator_node.py`、`manip_skill_server_node.py`、`wrist_perception_node.py`、`common.py`）**0 行 `gz` 导入**。

```mermaid
flowchart TB
  subgraph UPPER["上层整机协调与操作栈 (Sim & Real 完全同一套代码，零 gz 导入)"]
    COORD["atom_mobile_manip_coordinator<br/>任务编排 / 站点状态机 / 阶段联锁监控"]
    MANIP["atom_manip_skill_server<br/>Action: /atom/manip/execute_task<br/>/atom/manip/phase + /atom/manip/release_authorized<br/>多帧质心 PnP + 6-DOF 直线笛卡尔插补"]
    PERC["atom_wrist_perception<br/>AprilTag 36h11 + 同心内框去重<br/>/atom/wrist/tag_detections<br/>/fine_adjust/goal_correction"]
  end

  subgraph BASE["实机底盘生产栈 (ros2_ws/src/atom_base；834a69c 基线 + velocity_gate 最小仿真时钟保护)"]
    MM["mission_manager<br/>/mission_cmd -> Nav2"]
    NAV2["Nav2 (8 Servers)<br/>SmacPlannerLattice +<br/>RegulatedPurePursuit +<br/>collision_monitor"]
    FA["fine_adjust_server<br/>Action: /fine_adjust"]
    AMCL["map_server + amcl<br/>唯一 TF: map -> odom"]
    EKF["robot_localization EKF<br/>唯一 TF: odom -> base_link"]
    VG["base_velocity_gate<br/>唯一底盘出口 /atom/base/cmd_vel<br/>唯一急停总线 /atom/safety/stopped"]
  end

  subgraph HAL["底层硬件抽象层 HAL (仅此层按 backend:=gazebo / external 切换)"]
    SIM["backend:=gazebo<br/>Gazebo DART + ros_gz_bridge<br/>atom_arm_sim_bridge (200 Hz 重采样)<br/>atom_gripper_sim_bridge"]
    REAL["backend:=external<br/>TRACER 2.0 (tracer_ros2) + Livox<br/>xArm 850 (xarm_ros2) + D435i<br/>atom_gripper_hardware/hardware_bridge"]
  end

  COORD -- "/mission_cmd" --> MM --> NAV2 --> VG
  COORD -- "Action /fine_adjust" --> FA --> VG
  PERC -- "/fine_adjust/goal_correction" --> FA
  COORD -- "Action /atom/manip/execute_task" --> MANIP
  MANIP -- "/atom/manip/phase (latched)" --> COORD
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

## 二、离线全栈验证结果（Codex `#01–#05` 逐项闭环验收）

### 2.1 静态构建、继承资产与反事实回归测试（G1 & G2，关闭 Codex `#02` & `#04`）

- **继承夹爪完整性**：`python3 -B tools/gripper/verify_inherited.py` → **`31 assets match 78778117a79541afc780145c9fd0c9cf6bdb373c, including 14 hydrated LFS objects`**。
- **断网纯净构建**：`colcon build` 离线编过 `atom_operator_interfaces`、`atom_gripper_description`、`atom_gripper_gz`、`atom_mobile_description`、`atom_base`、`atom_mobile_manip` 全部 6 个包；`tools/mobile_manip/mobile_trace.cc` 以 `-Wall -Wextra -Werror` 零警告编过；`xacro` + `gz sdf -p` 同时核验 `finger_contact_model:=v_cradle_pad` 与 `flat_audited`。
- **全量 `pytest` 回归（`150/150` 全通，0 skipped；核心 M4 套件 `125/125` + `tools/base/input_review/test_probes.py` `25/25`）**：
  - `atom_mobile_description/test/test_description.py`（4）
  - `atom_base/test/{test_measurements,test_simulation,test_tag_inputs,test_velocity_policy}.py`（75）
  - `tools/mobile_manip/test_supervisor.py`（9）
  - `tools/mobile_manip/test_eval_grader.py`（11：涵盖 Codex `probes.py` 全部评分器反例——单点 `0.33 mm` 必判 FAIL、6D 管轴倾角包络超限必判 FAIL、缺第 25 列/缺表头必判 `schema_valid=False`、非零邻管接触必判 FAIL、未持管入孔/未触底提前释放/释放落差 `>0.50 mm`/速度 `>0.05 m/s`/轴向滑移 `>2.5 mm` 必判 FAIL、直接喂入历史 `b9420ee` 自由落体轨迹在 22 列原格式和 33 列升级格式下均必判 FAIL、`--fault-stop` 末 400 ms 掉管或末 100 ms 底盘蠕动必判 FAIL、双激光时间戳+方位配对审计与 `--no-tray` 验证）
  - `atom_mobile_manip/test/test_architecture.py`（17：直接读取 `ArmSimBridgeNode` 真实类常量检验 `0.040 rad` / `0.006 rad` / `__cartesian_pos__` 超差必 `GOAL_TOLERANCE_VIOLATED (-5)`、卡爪 `open` 保持 `-11.84 mm` 且 `2/2` 接触必报错并维持 `holding=True`、中段 `PICK_A` 提管与 `PLACE_B` 下放掉管必触发 `/atom/safety/stop`、仅在 `PLACE_B` 经过 `RELEASE` 后允许合法空爪撤回、`_dock_and_observe` 删除 `dx<15 mm` 提前跳过并强制三轴放行门控、`VelocityGate` 重复戳/仿真时钟滞后保护、`arm_sim_bridge` 200 Hz 轨迹重采样）
  - `atom_mobile_manip/test/test_vision_precision.py`（9：2-Tag 退化实算 8 角点 `solvePnP` 像素 RMSE 或返回 `None` 绝不伪造 `0.0`、精密插孔严格拒绝 `N < 3` 全部 7/7 历史 `pair.json` 双码子集、大架 `69.0 mm` 偏移单测、Ogre2 `(399.5, 299.5)` 零偏实证、`interpolate_joint_state` 2500 点 1 kHz 缓冲配对、同心内框去重同时仍严格拒收不同物理同号 Tag、`OBSERVE(0)`/`OBSERVE(98)` 入口双锁、`PLACE` 授权释放窗口与可见期提前丢码中止）

### 2.2 固定底盘 B1 受控插孔与夹爪接触模型 A/B 对照（关闭 Codex `#01` & `#03`）

在 `tools/mobile_manip/b1_insertion_bench.py` 固定底盘单架基准上（真实 Station B 停泊偏置 `dx=+10.0 mm, dy=+6.4 mm, dyaw=-0.12°`，`drawing_15_6mm` 图纸 `15.60 mm` 实体圆孔 + 实体邻管 `0, 3, 4`，完全同一套 ROS 2 操作与视觉节点），对两种夹爪碰撞模型做严格同轨迹 A/B 对照：

- **诚实几何说明（回应 Codex `#03`）**：31 项继承夹爪资产零改动。按 SDF 装配变换切片原始裸 `left_finger.stl` / `right_finger.stl` 后确认，裸 STL 接触区内壁为直面（左指 `X=21/18 mm`，右指 `X=-24.68/-21.68 mm`），并非 32° 凹槽；因此 `atom_gripper_v2_dart.urdf.xacro` 已修正旧注释并新增参数 `finger_contact_model:=v_cradle_pad|flat_audited`，明确标注 `v_cradle_pad` 为**待实物硅胶垫 CAD/截面实测确认的临时仿真软垫近似模型**。

| 指标（33 列 1 kHz 严格评分器） | `v_cradle_pad`（临时软垫模型） | `flat_audited`（纯审计 4 段平面） | 验收门限 |
|---|---:|---:|---|
| `schema_valid`（33 列 + 表头） | `True`（75,702 行） | `True`（78,648 行） | `True` |
| `pick_guide_over_0_30mm`（最大径向） | **`0`**（`0.25030 mm`, N=28,157） | **`0`**（`0.26369 mm`, N=29,245） | `== 0` |
| `place_guide_over_0_30mm`（最大径向） | **`0`**（`0.19169 mm`, N=15,748） | `0`（未入孔, N=0） | `== 0` 且 `N > 0` |
| `entered_bore_while_held`（持管入孔） | **`True`**（`t=59.955 s`） | **`False`** | `True` |
| `seat_supported_before_release`（先触底后授权释放） | **`True`**（`seat=62.915 < auth=64.106 < last_bilat=64.159 s`） | **`False`** | `True` |
| `release_drop_mm`（释放落差） | **`0.00142 mm`**（旧 `b9420ee` 为 `23.59 mm`） | `null` | `≤ 0.50 mm` |
| `release_max_abs_vz_m_s`（释放峰值下坠速度） | **`0.00930 m/s`**（旧 `b9420ee` 为 `0.637 m/s`） | `null` | `≤ 0.05 m/s` |
| `max_insert_axial_slip_mm`（插入期相对法兰轴向滑移） | **`0.41931 mm`**（旧 `b9420ee` 为 `28.0+ mm`） | `null` | `≤ 2.50 mm` |
| `guide_wall_pts` / 接触步数（最大深度） | **`0`** / `0`（`0.000 mm`） | `50,879` / `15,464`（`0.369 mm`） | 零撞卡 |
| `neighbor_tube_contact_steps`（全连杆+转运管） | **`0`** | `179`（`0.005 mm`） | `== 0` |
| `carry_bilateral_contact_pct`（同步 P99） | **`99.9912%`**（`0.058 mm`） | `99.4546%`（`0.058 mm`） | `≥ 99.0%` |
| `dst_slot1_radial_err_mm`（原始未舍入坐标） | **`0.04949 mm`**（`dz=0.000 mm`） | `108.028 mm`（倾倒脱孔） | `≤ 0.30 mm` |
| **`all_passed`（17/17 硬门槛）** | **`True`** | **`False`** | `True` |

**A/B 结论**：在 DART 刚体线接触假设下，纯平面 `flat_audited` 无法阻止光滑圆柱管在转运/部署期沿平面滚移，导致管体偏出 `15.60 mm` 孔口并碰撞邻管；而 `v_cradle_pad` 以 **`0` 孔壁接触、`0.00142 mm` 释放落差、`0.049 mm` 终态径向误差** 17/17 全过。因此本阶段保留 `v_cradle_pad` 作为显式标注的临时仿真软垫默认模型，并把实物软垫截面/图纸实测列为实机前必测项。

### 2.3 低矮障碍同起终点、同途经点 A/B 对照（`--nav-only`，关闭 Codex `#05` 低障项）

两组试验在完全相同的起点 `STATION_A_POSE=(1.55, -1.05, 0.0)`、完全相同的途经点 `transit_via=[1.55, 0.85, 2.85]` 与目标点 `pre_dock=[-0.65, 1.13, +90°]`、完全相同的静态地图（不含低矮托盘）与 15 节点 Nav2 栈下运行，唯一变量为是否在 `(0.15, 0.78)` 放置高 `21.5 cm` 的低矮溢液托盘（处于 `/scan_low` `0.18 m` 与 `/scan` `0.25 m` 之间），并对 `/scan` 与 `/scan_low` 做严格时间戳配对（`|dt| ≤ 0.15 s`，实测 `max_paired_dt_s = 0.000 s`）及同方位角扇区逐束比较：

| 对照试次 | `include_low_tray` | `all_passed` | 耗时 (s) | 过 `X=0.15 m` 实测 `robot_y` | 距托盘最小净距 `min_base_to_tray` | Nav2 `/plan` 过 `X=0.15 m` 中位 Y | 配对扫描帧数 | 同方位低层独占检出 | 最小配对差值 `min_paired_delta` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `tray_on` | `True` | **True** | `163.89` | **`1.3502 m`** | **`0.3147 m`** | **`1.4986 m`** | `1,347` | **`54`** | **`-2.0775 m`** |
| `tray_off` | `False` | **True** | `136.57` | **`0.9984 m`** | `0.0467 m`（无托盘直穿） | **`1.1128 m`** | `1,024` | **`0`** | `0.0000 m` |

- **定量因果对比**：放置托盘后，`/scan_low` 相对同时间戳同方位 `/scan` 稳定检出低障（54 帧，最大距离差 `2.0775 m`），触发 Nav2 全局 `/plan` 向北偏移 **`+38.58 cm`**，实车 1 kHz 轨迹过 `X = 0.15 m` 时向北绕行 **`+35.18 cm`**，距托盘包络最小净距由无托盘直行的 `0.0467 m` 提升至安全绕行的 **`0.3147 m`**（`+26.80 cm`）。

### 2.4 N = 3 独立整机 M4 标称转运重复性验收（`v_cradle_pad` + `drawing_15_6mm` + 实体邻管，关闭 Codex `#01` & `#05` & `#06`）

连续 3 轮独立启动完整 15 节点 ROS 2 栈（东墙 Opentrons Flex `0°` → 绕行中央实验岛与未建图 `21.5 cm` 低矮托盘 → 北墙正交 DynaPro NanoStar `+90°`），所有 3 轮原始数据完整保留、零筛选如实报告：

| 试次 | 终态 | 22 项总检 | `fine_adjust`（尝试/重试，**0 次误撤销**） | 持管双侧率 (P99 同步) | A 孔超 `0.30 mm` (峰值) | B 孔超 `0.30 mm` (峰值) | 入孔 / 触底 / 授权 / 末双侧 (s) | 释放落差 `drop` | 释放峰值 `|vz|` | 插入轴向滑移 | 孔壁点数 (深) | 邻管步数 | 终态径向误差 |
|---|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|
| **Run 1**（含录像） | `COMPLETE` | **PASS (22/22)** | A:1/0, B:2/1 | `99.9993%` (`0.052 mm`) | **`0`** (`0.1363 mm`) | **`0`** (`0.2578 mm`) | `362.58 / 365.45 / 366.68 / 366.74` | **`0.00446 mm`** | **`0.00984 m/s`** | **`0.6735 mm`** | **`0`** (`0`) | **`0`** | **`0.1935 mm`** |
| **Run 2** | `COMPLETE` | **FAIL (21/22)** | A:1/0,1/0 B:2/1,1/0 | `99.9997%` (`0.052 mm`) | **`0`** (`0.1302 mm`) | `466` (**`0.30381 mm`**) | `428.70 / 431.59 / 432.79 / 432.85` | **`0.00265 mm`** | **`0.00921 m/s`** | **`0.5227 mm`** | `874` (`2.14 µm`) | **`0`** | **`0.2512 mm`** |
| **Run 3** | `COMPLETE` | **PASS (22/22)** | A:1/0, B:2/1 | `99.9996%` (`0.053 mm`) | **`0`** (`0.1701 mm`) | **`0`** (`0.2402 mm`) | `348.36 / 351.23 / 352.55 / 352.59` | **`0.00000 mm`** | **`0.00980 m/s`** | **`0.6922 mm`** | **`0`** (`0`) | **`0`** | **`0.1707 mm`** |

- **N = 3 如实统计与 Run 2 根因说明**：
  - **端到端完成率与受控插入率**：**3/3** `COMPLETE`，**3/3** 满足全部核心受控插孔指标（`entered_bore_while_held=True`、`seat_supported_before_release=True`、`release_drop_mm ≤ 0.0045 mm`、`release_max_abs_vz_m_s ≤ 0.0099 m/s`、`max_insert_axial_slip_mm ≤ 0.692 mm`、`pick_guide_over_0_30mm = 0`、`neighbor_tube_contact_steps = 0`、`final_released_contact_steps = 0`、`tf_unique = True`、`15/15` 节点在线、低障配对检出 `38 / 504 / 11` 次）。关于 `fine_adjust` 日志口径：跨进程 `/clock` 抖动/重复戳导致的自发误撤销已由 `b9420ee` 的 **14 次降至 0 次**；每轮在 Station B 大角度旋转时受软渲染低 RTF 影响各有 **1 次** `coordinator` 180 s 壁钟等待超时重试（`attempt 1 interrupted` 后由 `coordinator` 主动禁能底盘准备重试，因此 `m4_launch.log` 每轮在 L2200/L2260/L2133 对应产生 1 条主动撤权日志 `motion ownership lost or software stop`，随后 `attempt 2` 一次收敛）。
  - **严格 22/22 一次通过率**：**2/3**（Run 1、Run 3 均为 `22/22 PASS` 且 B 站孔壁零接触）；**Run 2 为 `21/22`**——其整个垂直穿越导板过程均保持 `r = 0.250–0.275 mm` 且孔壁零接触，仅在末段 `-0.7 mm` 触底预压阶段因法兰微偏 + V 槽偏移 + 触底弹性挠曲叠加，令 6D 包络径向超 `0.30000 mm` 门限 **`3.81 µm`**（峰值 `0.30381 mm`，孔壁最大渗透深度 `2.14 µm`）。我们保持 `0.30000 mm` 硬门槛与 Run 2 原始记录不放宽、不重跑剔除，并在第五节与 `KNOWN_ISSUES.md` 中如实登记。
  - **Run 1 录像核验**：[ATOM_ros2_fullstack_lab_20261227.mp4](../output/video/ATOM_ros2_fullstack_lab_20261227.mp4) 经 OpenCV 逐帧回读确认 `avc1 / 1280×720 / 10.0 fps / 728/728` 帧完整可解码（`1,995,587 bytes`，SHA-256 `5301333d0ae3ef7f2045730e4e4db3c8d8d7dbab12f17959110ecd39022b874f`）。

### 2.5 统一 `/atom/safety/stop` 跨子系统急停联锁与 1 kHz 轨迹审计（`--fault-stop`，关闭 Codex `#04`）

在机器人于 Station A 夹起试管并驶向 Station B 途中（`injected_xy = [+1.523, -0.718]`，`total_sim_time_s = 114.046 s`）向 `/atom/safety/stop` 注入 `Bool(True)`，同步校验 8 项 ROS 2 联锁标志与 33 列 1 kHz 物理轨迹（`all_passed = True`，8/8 门控全过）：

| 急停联锁与 1 kHz 轨迹审计项 | 实测值 | 门限 | 状态 |
|---|---|---|---|
| 8 项跨子系统软件急停联锁标志 | `stopped_bus_latched` / `velocity_gate_stopped` / `velocity_gate_disabled` / `velocity_gate_zero_cmd` / `gripper_saw_stop` / `manip_rejected_while_stopped` / `reset_cleared_stop` / `reset_kept_base_disabled` 全部 `True` | 8 / 8 `True` | PASS |
| 33 列轨迹完整性与 `/tf` 单父节点 | `schema_valid = True`，`tf_unique = True` | `True` | PASS |
| 末 `400 ms` 连续双侧正深度持管 | **`400 / 400`**（`last_400ms_continuous_bilateral = True`） | `100%` 连续 2/2 | PASS |
| 持管高度与掉管检测 | `tube_z = 1101.5810..1101.5813 mm`，`tube_drop_mm = 0.15314 mm` | 保持高空且 `< 2.0 mm` | PASS |
| 末 `100 ms` 底盘平面静止位移 | **`base_disp_last_100ms_mm = 0.00000 mm`** | `< 0.50 mm` | PASS |
| 全程实体邻管接触步数 | **`0`** | `== 0` | PASS |

---

## 三、全栈联调与审查闭环中的关键工程修复

1. **OpenCV 4.6 密集小架 AprilTag 检出与近距同心内框去重**：沿用 `minMarkerDistanceRate=0.01, minCornerDistanceRate=0.02, minMarkerPerimeterRate=0.01` + `CORNER_REFINE_SUBPIX`；同时针对近距 `121 px` 标牌下 OpenCV 偶发返回内外同心双框的问题，在 `common.py:detect_apriltags_36h11` 仅对严格同心嵌套内框（质心距 `< 0.15 × 边长` 且位于外框内部）合并保留 40 mm 外框，对任意非同心重复物理同号 Tag 仍严格整帧拒收。
2. **刚体杠杆臂精对准与 `fine_adjust` 消除自发 `/clock` 误撤销**：采用多码拟合架面法向 `rack_dyaw_rad` + 精确二维刚体变换 `visual_dock_pose_in_odom`；通过 `velocity_gate.py` 单调时间戳去重与 `use_sim_time` 20 ms 保守滞后、`_run_fine_adjust` EKF TF 时间戳对齐及 `gazebo`-only `timeout_s=240 s`，彻底消除 `b9420ee` 的 14 次自发跨进程 `/clock` 控制权误撤销（N=3 中仅余每轮 1 次 Station B 大角转向 180 s 壁钟超时触发的 `coordinator` 主动禁能重试，非自发误撤销），并移除 `_dock_and_observe` 中 `dx < 15 mm` 提前跳过 `dy/dyaw` 的分支，改为三轴统一放行门控（`|dx| ≤ 20 mm, |dy| ≤ 20 mm, |dyaw| ≤ 1.5°`）。
3. **控制器四大安全契约漏洞修复（关闭 Codex `#02`）**：
   - `gripper_sim_bridge_node.py`：`open` 不再提前清 `holding`，必须同步验证反馈新鲜、实际开度达 `Q_OPEN - 1.5 mm` 且 `L==0, R==0` 才回报成功，卡爪或断流一律保持 `holding` 并 `abort`；
   - `manip_skill_server_node.py`：`OBSERVE(0)` 取消底盘使能绕过，且在 `_on_goal` 与 `_execute` 双重校验底盘禁行 + 新鲜且确认空载 `0/0` 接触；新增纯收臂不动爪槽位 `OBSERVE(98)`（空载）与 `OBSERVE(99)`（持管）；
   - `coordinator_node.py`：订阅 `TRANSIENT_LOCAL` `/atom/manip/phase`，在 `holding_tube` 或 `gripper_status.holding` 为真时立即启动监控（关闭 `PICK_A` 提管盲区），取消 `PLACE_B` 整段豁免，仅在 `PLACE_B` 真实经过 `RELEASE` 阶段后允许合法释放与空爪撤回；
   - `arm_sim_bridge_node.py`：收紧真实类常量（`GOAL_TOL_RAD=0.005`, `SETTLE_POS_TOL_M=0.00025`, `GOAL_POS_TOL_M=0.0012`）并叠加 FK 法兰笛卡尔位姿误差与 `__cartesian_pos__`/`__cartesian_rot__` 精密容差验收，彻底堵死 `0.040 rad`（`36.9 mm`）超时假成功。
4. **受控插孔零砸落与动力学轨迹平滑（关闭 Codex `#01`）**：
   - `arm_sim_bridge_node.py`（仅仿真 HAL）将 20/30 Hz 路径点线性重采样至 `200 Hz`（`dt ≤ 5 ms`），消除 Gazebo `JointTrajectoryController` 零阶保持阶跃冲击引发的转运期 `-3.48 mm` 轴向棘轮下滑；
   - `atom_mobile_dart.urdf.xacro` 调优 UF850 关节 PID（`j1/j2/j3` 匹配刚度与阻尼抑制下压弓形，`j4/j5/j6` 低/零外部微分消除 1 ms 抖振）；
   - `mobile_trace.cc` 强化驻车平面制动刚度（`kx=ky=3.0e6, kz=4.0e5`，行驶时自动关闭）将驻车受臂反力滑移由 `0.98 mm` 压至 `< 0.15 mm`，并改用单行缓冲原子写入+即时刷盘杜绝末尾截断；
   - `manip_skill_server_node.py` 增加 2 帧静止多帧均值 PnP（`< 0.40 mm` 一致性）、可见期 `-180 mm` 近距二次视觉精修（异常丢码立即安全中止）、`4.8 s` 缓减速 `over_dst`、`5.0 s` 慢速垂直 `place_dst` 与 `-0.7 mm` 柔和触底预压，实现全流程先入孔→先触底→再显式发布 `/atom/manip/release_authorized=True`→再开爪撤回。
5. **全维度 33 列离线物理遥测与防漏判评分器（关闭 Codex `#04`）**：
   - `world_builder.py` 在双工位架体 `panel` 新增 3 个 1 kHz 离线审计接触传感器（`rack_guide_contact`、`rack_seat_contact`、`rack_neighbor_contact`，后者覆盖机器人**任意连杆 + 转运管**对邻管的碰撞，堵死原仅监听两指的盲区）；
   - `mobile_trace.cc` 输出带 `# columns:` 表头的 33 列 1 kHz 轨迹（底盘 6D、开度、试管 6D、左右指/孔壁/底座/邻管点数与最大深度、`j1..j6`、`release_auth`）；
   - `m4_ros2_fullstack_eval.py` 抽离无 ROS 依赖的纯评分函数 `grade_nominal_trace` 与 `grade_fault_stop_trace`，强制 33 列结构校验、原始未舍入坐标 + 6D 倾角包络 `over_0_30mm == 0`、入孔/支撑/授权释放时序、落差/速度/轴向滑移硬门槛与 `--fault-stop` 1 kHz 轨迹审计。
6. **2-Tag 拦截、大架常量与时间戳配对（关闭 Codex `#05`）**：
   - `common.py` 将 `tag_to_tube_depth_m` 与 `tag_to_tube_up_m` 移入 `RACK_SPECS`（小架 `56.50 mm`、大架 `69.00 mm`），精密插孔强制 `require_min_tags=3` 拒绝 2-Tag 漂移解，2-Tag 退化不再伪造 `0.0` 重投影误差；
   - `manip_skill_server_node.py` 维护 2500 点 `/joint_states` 环形缓冲并按图像采集时间戳线性插值精确配对 `q_obs`，同时禁止精密取放静默退回旧 3×3 网格；
   - 在 `Ogre2 800×600` 真值渲染图上实测确认 `(cx, cy) = (399.5, 299.5)` 为零偏主点（残差 `0.000 px`），保留并记录实证注释于 `wrist_intrinsics_provisional.json`。

---

## 四、实机部署一键切换清单（`backend:=external`, `use_sim_time:=false`）

将本套 ROS 2 架构搬上实验室真机时，上层 `atom_mobile_manip`（`coordinator`、`manip_skill_server`、`wrist_perception`）与 `atom_base`（Nav2 + AMCL + EKF + `mission_manager` + `fine_adjust_server` + `velocity_gate`）**无需改代码**，只需按以下接口表接入真实硬件驱动并提供显式标定路径（`backend:=external` 严格拒绝任何仿真/临时默认路径）：

```bash
ros2 launch atom_mobile_manip mobile_manip.launch.py \
  backend:=external use_sim_time:=false \
  map:=/path/to/real_lab_map.yaml \
  stations_file:=/path/to/real_lab_stations.yaml \
  intrinsics_file:=/path/to/calibrated_d435i_intrinsics.json \
  gripper_port:=/dev/ttyUSB0 gripper_motion:=false
```

| 子系统 | 仿真 HAL（`backend:=gazebo`） | 实机硬件驱动（`backend:=external`） | 对齐的 ROS 2 标准契约 |
|---|---|---|---|
| **底盘驱动与里程计** | Gazebo `DiffDrive` + `ros_gz_bridge` | `tracer_ros2`（`ugv_sdk` CAN 总线） | 订阅 `/atom/base/cmd_vel` (`Twist`)；发布 `/odom` (`Odometry`) |
| **IMU 与 EKF 融合** | Gazebo `imu` + `ekf_filter_node` | 机载 IMU 驱动 + 同一 `ekf_filter_node` | 发布 `/imu/data` (`Imu`)；EKF 唯一发布 `odom -> base_link` 与 `/odometry/filtered` |
| **前向 Livox 双层切片** | Gazebo `scan` / `scan_low` | `livox_ros_driver2` + 两路 `pointcloud_to_laserscan` | 发布 `/scan`（0.25 m）与 `/scan_low`（0.18 m，`LaserScan`） |
| **xArm 850 机械臂** | `atom_arm_sim_bridge` | 官方 `xarm_ros2`（`uf850_moveit_config` / `xarm_controller`） | 提供 Action `/uf850_traj_controller/follow_joint_trajectory` (`FollowJointTrajectory`)；发布 `/joint_states` |
| **自研 ESP32 夹爪** | `atom_gripper_sim_bridge` | `atom_gripper_hardware/hardware_bridge`（`mobile_manip.launch.py` 已内置切换，保守 `grasp_verified=False` 直至力标定） | 提供 Action `/atom/gripper/control` (`ControlGripper`)；发布 `/atom/gripper/status`；消费 `/atom/gripper/control_heartbeat` |
| **腕部 D435i 相机** | Gazebo `sim_rgb` + `ros_gz_bridge` | `realsense2_camera` | 发布 `/camera/color/image_raw` (`Image`) 与 `/camera/color/camera_info` (`CameraInfo`) |
| **全局安全急停链** | `base_velocity_gate` 软件急停总线 | 硬件安全继电器（底盘 + xArm 控制器硬断电）+ 同源 `base_velocity_gate` `/atom/safety/stop` | 订阅 `/atom/safety/stop` (`Bool`)；锁存发布 `/atom/safety/stopped`；服务 `/atom/safety/reset` (`Trigger`) |

---

## 五、显式仿真边界（实机上线前必测项）

1. **夹爪接触模型待实物标定（`v_cradle_pad` 临时近似）**：31 项继承裸 STL 接触区为直面；B1 A/B 已证明纯平面 `flat_audited` 在刚体 DART 中无法防止圆柱管滚滑，而 `v_cradle_pad` 仅是待实物硅胶软垫图纸/实测截面验证的临时仿真托垫近似模型，不可直接等同于裸 STL 实物夹持力学。
2. **大架整机转运范围边界**：大架（`tag_to_tube_up_m = 69.0 mm`）的几何常量与多码 PnP 已在 `common.py` 与 `test_vision_precision.py` 中完成单测闭环，但本轮 Gazebo 整机全栈转运验收仅覆盖 **5 槽小架（`15.60 mm` 实体圆孔 + 实体邻管）**，大架整机 Gazebo 与实物转运尚未验收。
3. **N = 3 触底微擦余量（Run 2 `3.8 µm` 记录）**：虽然 3/3 均完成受控插孔且垂直穿越孔段零接触，但 Run 2 在 `-0.7 mm` 触底预压期间出现 `0.30381 mm`（超 `0.300 mm` 门限 `3.81 µm`，渗透深 `2.14 µm`），表明在 `±0.30 mm` 极窄孔隙下仍需在实物柔性/倒角与力控到位条件确认后持续压缩触底横向偏差。
4. **A05 相机与 TCP 实物标定**：仿真仍使用临时腕部光学外参（`+34.3403 mm` 已知横向偏移）与 Ogre2 临时内参；上真机前必须用真实 V3 支架完成手眼外参、内参及 TCP 实测标定。
5. **A04 支座尺寸、质量惯量与摩擦/力标定**：铝型材支座占地（`0.36 × 0.32 m`）、TRACER 2.0 质量惯量仍为名义值；仿真采用 `drawing_15_6mm` 图纸圆孔（`3 mm` MDF）与 `mu=0.88` 硅胶摩擦，实物仍需验证湿玻璃摩擦、硅胶粘附释放与 ESP32 磁力传感力标定（`G-002`）。
6. **A06 原生 Ubuntu 实时性**：`150 ms` 双时钟验收仍待迁移原生 Ubuntu（硬件 GPU OpenGL）环境复测。
7. **硬件 E-stop**：`/atom/safety/stop` 为软件层统一急停总线（短时停机持管已由 1 kHz 轨迹验证），不能替代物理急停蘑菇头与安全继电器硬断电链或长时断联保护。

---

## 六、离线复现命令

```bash
# 1. 继承资产完整性核验（31/31，零修改）
python3 -B tools/gripper/verify_inherited.py

# 2. 断网 Docker 纯净编译 6 个 ROS 2 包 + mobile_trace.cc (-Wall -Wextra -Werror) + 全量 150 项 pytest
docker run --rm --network none \
  -v "$PWD":/workspace:ro \
  -v "$PWD/tmp/m4_repro":/results \
  atom-sim-offline:20261212 bash -ec '
    source /jazzy_ws/install/setup.bash
    mkdir -p /tmp/ws/src
    for pkg in atom_operator_interfaces atom_gripper_description atom_gripper_gz atom_mobile_description atom_base atom_mobile_manip; do
      ln -s "/workspace/ros2_ws/src/$pkg" "/tmp/ws/src/$pkg"
    done
    cd /tmp/ws
    colcon build --packages-select atom_operator_interfaces atom_gripper_description atom_gripper_gz atom_mobile_description atom_base atom_mobile_manip --cmake-args -DCMAKE_BUILD_TYPE=Release
    source /tmp/ws/install/setup.bash
    cmake -S /workspace/tools/mobile_manip -B /tmp/mobile_trace_build -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-Wall -Wextra -Werror"
    cmake --build /tmp/mobile_trace_build -j2
    cd /workspace
    python3 -m pytest -p no:cacheprovider -q -rs --disable-warnings \
      ros2_ws/src/atom_mobile_description/test/test_description.py \
      ros2_ws/src/atom_base/test \
      tools/mobile_manip/test_supervisor.py \
      tools/mobile_manip/test_eval_grader.py \
      ros2_ws/src/atom_mobile_manip/test \
      tools/base/input_review/test_probes.py

    # 3. 固定底盘 B1 夹爪接触模型 A/B 对照
    python3 -B /workspace/tools/mobile_manip/b1_insertion_bench.py --finger-model v_cradle_pad --dx-mm 10.0 --dy-mm 6.4 --dyaw-deg -0.12 --out /results/b1_vcradle
    python3 -B /workspace/tools/mobile_manip/b1_insertion_bench.py --finger-model flat_audited --dx-mm 10.0 --dy-mm 6.4 --dyaw-deg -0.12 --out /results/b1_flat

    # 4. 低矮障碍同起终点/同途经点 A/B 对照（有托盘 vs 无托盘）
    python3 -B /workspace/tools/mobile_manip/m4_ros2_fullstack_eval.py --nav-only --finger-model v_cradle_pad --out /results/tray_on
    python3 -B /workspace/tools/mobile_manip/m4_ros2_fullstack_eval.py --nav-only --no-tray --finger-model v_cradle_pad --out /results/tray_off

    # 5. N=3 独立整机标称转运（Run 1 录 4 格 HUD H.264 视频）+ 软件急停联锁与 1 kHz 轨迹审计
    python3 -B /workspace/tools/mobile_manip/m4_ros2_fullstack_eval.py --finger-model v_cradle_pad --out /results/run1 --video /results/ATOM_ros2_fullstack_lab_20261227.mp4
    python3 -B /workspace/tools/mobile_manip/m4_ros2_fullstack_eval.py --finger-model v_cradle_pad --out /results/run2
    python3 -B /workspace/tools/mobile_manip/m4_ros2_fullstack_eval.py --finger-model v_cradle_pad --out /results/run3
    python3 -B /workspace/tools/mobile_manip/m4_ros2_fullstack_eval.py --finger-model v_cradle_pad --fault-stop --out /results/fault_stop
  '
```

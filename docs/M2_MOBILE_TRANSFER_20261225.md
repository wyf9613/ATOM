# Milestone 2（M2）：整机双工位端到端移动抓取与转运闭环报告（2026-12-25）

- **日期**：2026-12-25
- **分支**：`gemini/mobile-manip-sim`（基于 `6cf40c2`）
- **运行环境**：断网 Docker `atom-sim-offline:20261212`（Ubuntu 24.04，ROS 2 Jazzy，Gazebo Harmonic `gz sim 8.15.0`，MoveIt 2.12.4，DART `6.13.2`）
- **核心产物**：
  - 任务状态机与安全互锁：[supervisor.py](../tools/mobile_manip/supervisor.py)、[test_supervisor.py](../tools/mobile_manip/test_supervisor.py)（`9 passed`）
  - 端到端双工位转运闭环脚本：[m2_station_a_to_b.py](../tools/mobile_manip/m2_station_a_to_b.py)
  - 标称转运归档：[nominal/report.json](../output/m2_mobile_transfer_20261225/nominal/report.json) 及 24 张三视角关键帧（`output/m2_mobile_transfer_20261225/nominal/*.png`）
  - 途中失夹故障对照归档：[fault_drop/report.json](../output/m2_mobile_transfer_20261225/fault_drop/report.json) 及 15 张关键帧（`output/m2_mobile_transfer_20261225/fault_drop/*.png`）
  - 全程 3 面板 H.264 录像：[ATOM_mobile_transfer_A_to_B_20261225.mp4](../output/video/ATOM_mobile_transfer_A_to_B_20261225.mp4)（`avc1`，`1280×720`，`8.0 fps`，`335` 帧全部回读通过，`895 KB`）

---

## 一、系统闭环与任务流程

M2 在**同一 DART 物理世界**中布置两座物理实验台（Station A：`y = -0.70 m`，五孔小架 2 号孔含 `15 mm / 15 g` 动态试管；Station B：`y = +0.70 m`，五孔小架 1 号孔为空位），以统一可动整机 `ATOM_MOBILE_DART` 完成全自主移动抓取转运：

1. **实时监督互锁（`MobileManipSupervisor`）**：贯穿全部 12 步状态跃迁（`IDLE → DRIVE_TO_A → PARKED_AT_A → OBSERVE_A → PICK_A → LIFT_RETREAT_A → CARRY_STOW → DRIVE_TO_B → PARKED_AT_B → REOBSERVE_B → PLACE_B → RETREAT_STOW_B → COMPLETE`），强制执行车臂互斥（底盘锁死后才允许伸臂；机械臂处于 `STOW` 或 `CARRY_STOW` 才允许行车）、持管全周期失夹/超程监测与工位 Tag 校验。
2. **纯机载底盘导航闭环（`/sim/odom` + `/sim/imu`，不接入真值）**：
   - 将行车线速度限制在 `v ≤ 0.11 m/s`、角速度 `w ≤ 0.32 rad/s`，严格低于 TRACER 2.0 驱动轮 URDF 关节限速 `2.0 rad/s`（`0.125 m/s`），避免 `DiffDrive` 速度限幅引发的里程计滞后；
   - 将 `/sim/odom` 轮式弧长增量与机载 100 Hz `/sim/imu` 航向融合，彻底消除原地 ±90° 转向时的轮胎侧滑航向漂移（实测纯轮式转向低估 `6.4°` 导致走廊偏入 `+151 mm`，融合 IMU 后两轮转向真值误差均 `≤ 0.5°`）。
3. **双工位实时腕部 RGB 视觉停车残差补偿**：
   - 仅从 `d435i` 腕部 RGB 像素实时解码 AprilTag 36h11（`ID 2` @ Station A；**持管状态下重检 `ID 1` @ Station B**），计算底盘真实停车残差 `(dx_vis, dy_vis)`；
   - 在 MoveIt 2 预验无碰撞的 `±30 mm` 3×3 6-DOF IK 网格上作双线性插值，并平滑叠加至 MoveIt 直线笛卡尔段（20 Hz 余弦重采样），自动补偿每次停车的真实位移误差。

---

## 二、标称转运验收结果（85.21 s 连续 DART 仿真）

| 验收指标 | 实测值 | 门槛 | 判定 |
|---|---|---|---|
| 最终任务状态 | **`COMPLETE`**（12 次互锁跃迁全通） | `COMPLETE` | **PASS** |
| 全程仿真时长 / Y 向行车跨度 | `85.21 s` / `1.413 m`（含前进、倒车、±90° 转向、走廊） | 完整双工位转运 | **PASS** |
| Station A 停车真值误差 vs 腕部 Tag 2 视觉补偿 | 真值 `(-6.04, +0.44) mm` → 视觉补偿 **`(+6.38, +0.67) mm`** | 仅凭腕部 RGB 检出 ID 2 | **PASS** |
| Station B 停车真值误差 vs **持管状态**腕部 Tag 1 视觉补偿 | 真值 `(+7.40, -8.01) mm` → 视觉补偿 **`(-7.61, +8.87) mm`** | 持管无遮挡检出 ID 1 并补偿 | **PASS** |
| 全程 60.3 s 持管段双侧接触率（`17.57–77.87 s`） | **`99.93%`**（含 6-DOF 提管/收臂、2.5 m 移动、±90° 转向、再定位、插孔） | `≥ 99.0%` | **PASS** |
| 持管段双指 1:1 同步误差（中位 / P99） | **`0.00004 mm`** / **`0.02634 mm`** | P99 `< 0.10 mm` | **PASS** |
| Station B 1 号孔终态落位（实测 vs 标称） | `[920.00, 734.01, 1063.50] mm` vs `[921.05, 732.50, 1063.50] mm` | 稳立于 1 号孔底 | **PASS** |
| Station B 1 号孔终态绝对误差 `(ΔX, ΔY, ΔZ)` | **`(1.05, 1.51, 0.00) mm`** | `< (3.5, 3.5, 1.5) mm` | **PASS** |
| 释放退避后残留接触步数 | `0` 步 | `0` | **PASS** |
| 引擎/插件加载警告 | `false` | `false` | **PASS** |
| H.264 录像校验 | `avc1`, `1280×720`, `8.0 fps`, `335/335` 帧回读通过（`895 KB`） | 可播放 H.264 MP4 | **PASS** |

- 8 组标称关键帧（`01_start_stow` 至 `08_complete_b`）及 3 面板 HUD 录像帧已人工目视核验：`05_transit_corridor.overview.png` 中机器人平稳持橙色试管横穿两台之间走廊，`06_reobs_b_held.rgb.png` 中持管状态下清晰直视 Station B 空 1 号孔与 Tag 1，`08_complete_b.{overview,side}.png` 中橙色试管垂直稳立于 Station B 1 号孔、Station A 2 号孔已空、机械臂完成收臂。

---

## 三、途中失夹故障注入对照（`--fault-drop`）

为验证监督器互锁在真实动态转运中而非仅单元测试中生效，对照试验在 `t = 44.000 s`（机器人持管沿走廊驶向 Station B 中段）通过 `atom::PulseInjector` 向试管施加 `-15 N × 400 ms` 向下脉冲强行扯脱：

- **检出时刻与响应延迟**：`t = 44.047 s`（注入后 **`+47 ms`**）即由实时监控捕获 `transit_grasp_fault:jaw_overtravel(q=-13.06mm,ref=-11.84mm)`；
- **安全停机动作**：状态机立刻锁入 **`FAULT_HOLD`**，下发 `/sim/drive = (0, 0)` 并闭合平面驻车制动；
- **最终停靠坐标**：`(-0.395, -0.127) m`——距 Station B（`y = +0.70 m`）提前 **`827 mm`** 安全刹停；`06_fault_hold.overview.png` 清晰可见掉落在地面的橙色试管、闭合停驻的空夹爪与原地锁停的底盘；
- **软件单元测试**：[test_supervisor.py](../tools/mobile_manip/test_supervisor.py) 同步通过 **9/9** 用例（覆盖标称全程 + 8 类异常拦截：底盘未停/未锁伸臂、伸臂态强行行车、持管态误走卸载态、激光受阻、错架/陈旧 Tag、途中失触超 250 ms、夹爪滑移超程、锁停后拒绝非法恢复）。

---

## 四、可复现命令与显式边界

- **核心回归与 M1/M2 复现**：
  - 继承资产只读检查：`python3 -B tools/gripper/verify_inherited.py`（31/31 一致）
  - 监督器单测：`pytest tools/mobile_manip/test_supervisor.py`（9 passed）
  - 移动描述与仿真回归：`pytest ros2_ws/src/atom_mobile_description/test/test_description.py ros2_ws/src/atom_base/test/test_simulation.py`（12 passed）
  - M1 & M2 断网 Docker 入口：`tools/mobile_manip/{ik_planner.py, m1_parked_pick_stow.py, m2_station_a_to_b.py}`
- **仍保留的物理/环境边界（不夸大仿真结论）**：
  1. **A05 临时光学偏移**：双工位均使用已知临时 `+34.3403 mm` 相机至指中线偏移，实机上线前须替换为 A05 实物手眼与 TCP 标定；
  2. **A04 支座占地与惯量**：沿用 `360 × 320 mm` 占位支座与名义底盘惯量，待返校实测与称重更新；
  3. **导板孔隙简化**：仿真采用 `20 mm` 槽口（保留真实 `28 mm` 导板高度），宽于实物 `15.6 mm` 圆孔；
  4. **A06 实时性**：Mac Docker CPU 软渲染受限，A06 `150 ms` 双时钟验收仍留待原生 Ubuntu GPU 环境；
  5. **导航栈边界**：M2 闭环验证了机载 `/sim/odom + /sim/imu` 物理差速驱动与视觉停靠补偿；全场景动态避障与 Nav2 + AMCL 实测将在实物地图与 Livox 点云就绪后合入。

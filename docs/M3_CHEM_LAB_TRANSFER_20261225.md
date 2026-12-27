# Milestone 3（M3）：复杂化学自动化实验室整机移动抓取转运报告（2026-12-25）

- **日期**：2026-12-25（仿真复跑归档于 2026-12-27）
- **分支**：`gemini/mobile-manip-sim`
- **运行环境**：断网 Docker `atom-sim-offline:20261212`（Ubuntu 24.04，ROS 2 Jazzy，Gazebo Harmonic `gz sim 8.15.0`，MoveIt 2.12.4，DART `6.13.2`）
- **核心产物**：
  - 复杂化学自动化实验室 SDF 生成器：[lab_world.py](../tools/mobile_manip/lab_world.py)（基于支持工位旋转 `yaw` 的 [world_builder.py](../tools/mobile_manip/world_builder.py)）
  - 复杂实验室双工位转运与 4 面板雷达 HUD 脚本：[m3_chem_lab_transfer.py](../tools/mobile_manip/m3_chem_lab_transfer.py)
  - 标称转运归档：[nominal/report.json](../output/m3_chem_lab_20261225/nominal/report.json) 及 30 张三视角关键帧（`output/m3_chem_lab_20261225/nominal/*.png`）
  - 宽低障碍安全停机对照：[fault_low_obstacle/report.json](../output/m3_chem_lab_20261225/fault_low_obstacle/report.json) 及 15 张关键帧（`output/m3_chem_lab_20261225/fault_low_obstacle/*.png`）
  - 4 面板 H.264 录像：[ATOM_chem_lab_transfer_20261225.mp4](../output/video/ATOM_chem_lab_transfer_20261225.mp4)（`avc1`，`1280×720`，`10.0 fps`、`5×` 播放，`346/346` 帧全回读通过，`1.2 MB`）

---

## 一、实验室场景与传感器约束

在 M2 简单双台面场景基础上，构建了一座 **`5.8 m × 5.4 m` 封闭化学自动化实验室**：
- **建筑与地面**：东/西/北三面实验墙（北墙双玻璃观察窗、东墙吊柜、西南实验门）、南侧半透明低矮剖切玻璃围栏（保证 3/4 全景视角无遮挡）、环氧地坪网格、绿色 AGV 通道线与黄黑工位停靠安全框；
- **Station A（东墙，`yaw = 0°`，`(+1.55, -1.05)`）**：完整实验台 + **Opentrons Flex 移液工作站**（铝框架、透明亚克力围板、移液头、枪头盒、触控屏）+ 试剂瓶/废液桶 + 物理五孔小架（动态 `15 mm / 15 g` 试管在 Tag 2）；
- **Station B（北墙，正交旋转 `+90°`，`(-0.65, +1.25)`）**：完整实验台 + **DynaPro NanoStar 动态光散射表征仪** + 光谱分析工作站电脑 + 旋转 `90°` 朝南的物理五孔小架（空位 Tag 1）；
- **复杂环境与障碍**：房间正中**中央实验岛**（隔断 A/B 直线视野，含微型离心机、笔记本、上层试剂架与实验凳）、东北角**通风橱**（透明推拉窗与锥形瓶）、西墙 **OSHA 黄色易燃品安全柜**与 4 层不锈钢试剂架，以及南通道中段的 **`21.5 cm` 低矮化学溢液防漏托盘**（严格高于 `/sim/scan_low` 的 `18 cm` 扫描面、低于 `/sim/scan` 的 `25 cm` 扫描面）。

**严格机载传感器约束（零新增未装传感器、零真值控制）**：
- 仅使用整机现有传感器：1 颗前向 Livox 固态激光雷达双高度切片（`/sim/scan` @ `0.25 m` 与 `/sim/scan_low` @ `0.18 m`，水平视场 `±35.2°`，`141` 束，开启 `strip_gpu_lidars=False` 实采）、1 颗机载 IMU（`/sim/imu`）、轮式里程计（`/sim/odom`）、1 颗腕部 RGB 相机（`/atom/wrist/rgb`）与夹爪状态反馈（`/atom/mobile/grasp_status`）；所有推进与绕障均为正向机头探路，`/sim/truth` 仅用于事后评分与报告标注。

---

## 二、标称转运验收结果（174.18 s 连续 DART 物理仿真）

| 验收指标 | 实测值 | 门槛 | 判定 |
|---|---|---|---|
| 最终任务状态 | **`COMPLETE`**（12 次监督互锁跃迁全通） | `COMPLETE` | **PASS** |
| 全程仿真时长 / 持续持管时长 | `174.18 s` / **`145.79 s`**（`21.06–166.85 s`，含 8 次转向与 6.5 m 绕岛路径） | 全程稳持无失夹 | **PASS** |
| 前向 Livox 低层独占检出低矮障碍（`t = 50.61 s`） | `/sim/scan_low = 0.710 m` vs 上层 `/sim/scan = 3.137 m`（**仅低层检出并触发自主南侧绕行**） | `low < 0.75 m` 且 `upper > 1.30 m` | **PASS** |
| Station A（`0°`）停车误差 vs 腕部 Tag 2 视觉补偿 | 真值 `(-8.60, +0.53) mm` → 视觉补偿 **`(+9.12, +1.56) mm`** | 腕部 RGB 独立检出 | **PASS** |
| Station B（`+90°` 正交）停车误差 vs **持管**腕部 Tag 1 补偿 | 真值 `(+9.72, +17.53) mm` → 视觉补偿 **`(-10.71, -11.06) mm`** | 持管重检并补偿入网格 | **PASS** |
| 145.8 s 持管双侧接触率 | **`99.984%`** | `≥ 99.0%` | **PASS** |
| 持管双指 1:1 同步误差（中位 / P99） | **`0.00001 mm`** / **`0.01083 mm`** | P99 `< 0.10 mm` | **PASS** |
| Station B（`+90°`）1 号孔终态落位（实测 vs 标称） | `[-681.76, 2170.63, 1063.50] mm` vs `[-682.50, 2171.05, 1063.50] mm` | 稳立于正交工位 1 号孔 | **PASS** |
| Station B 1 号孔终态绝对误差 `(ΔX, ΔY, ΔZ)` | **`(0.74, 0.42, 0.00) mm`**（全轴亚毫米！） | `< (3.5, 3.5, 1.5) mm` | **PASS** |
| 释放退避后残留接触步数 / 引擎警告 | `0` 步 / `false` | `0` / `false` | **PASS** |
| 4 面板 H.264 录像校验（含实时双层激光扇区雷达） | `avc1`, `1280×720`, `10.0 fps`, `346/346` 帧回读（`1.2 MB`） | 可播放 H.264 MP4 | **PASS** |

- 关键帧与 HUD 帧均已人工目视核验：`frame_00100.png` 清晰呈现 `t = 50.4 s` 时 `/sim/scan_low` 红色障碍弧在 `0.74 m` 处锁定黄色低矮溢液托盘而上层 `/sim/scan` 直穿至 `3.16 m`；`06_detour_west.top.png` 显示机器人在南侧留出充足净空平稳持管绕行；`frame_00340.png` 与 `10_complete_b.{iso,top}.png` 中橙色试管垂直稳立于北墙正交 Station B 的 1 号孔，机械臂收臂归位。

---

## 三、宽低障碍 `/sim/scan_low` 安全急停对照（`--fault-low-obstacle`）

在南通道放置宽 `1.16 m`、高 `21.5 cm` 的低矮防漏拦截箱（完全封堵通道且位于上层 `25 cm` 激光之下）：
- 机器人自 Station A 取管转向西行至 `t = 51.1 s`、`truth = (1.036, -1.054) m` 时：
  - 上层 `/sim/scan` 仍读 **`3.086 m`**（完全漏检低障碍）；
  - 低层 `/sim/scan_low` 检出 **`0.659 m < 0.68 m`**，实时触发 `MobileManipSupervisor` 锁入 **`FAULT_HOLD (lidar_obstacle_or_timeout)`**；
- 最终在距低障碍前缘（`x = +0.12 m`）**`916 mm`** 处无碰撞刹停，证明前向 Livox 双高度切片在复杂实验室中的必要性与实时安全联锁有效性。

---

## 四、保留的仿真边界

同 M1/M2，本场景仍显式保留四项待实物/原生 Ubuntu 闭环边界：A05 临时 `+34.3403 mm` 相机偏移、A04 `360 × 320 mm` 占位支座与名义惯量、仿真 `20 mm` 导槽（保留 `28 mm` 导板高度）对比实物 `15.6 mm` 圆孔，以及 Mac Docker 软渲染下 A06 `150 ms` 实时性待原生 Ubuntu GPU 复测；复杂实验室导航已启用真实前向 Livox 实时避障与安全急停，完整 Nav2/AMCL 动态建图与实物点云滤波将在返校接入 Livox 实机后合入。

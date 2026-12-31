# Gemini 接手修复与验证交接文档（供 GPT / Codex 复审）

- **分支名称**：`gemini/fix-a03-a04-a06-sightline`（基于 `integrate/mobile-base-gripper-jazzy` 的 `7877811` 创建）
- **日期**：2026-12-25 UTC
- **运行环境**：macOS（Intel Core i5-1038NG7 @ 2.00 GHz，16 GB RAM）+ 断网 Docker `atom-sim-offline:20261212`（Ubuntu 24.04，ROS 2 Jazzy，Gazebo Harmonic `gz sim 8.15.0`，MoveIt 2.12.4，Bullet `3.24+dfsg-2.1build1` 单精度 `float`，DART `6.13.2`）
- **不变红线复核**：
  - `python3 -B tools/gripper/verify_inherited.py`：**31 项继承夹爪资产（含 14 个 LFS 对象）与 `7877811` 完全一致**；
  - `previous report/`、`hardware/` 与生产夹爪碰撞体/传动参数均未修改；
  - 未放宽 `150 ms` 双时钟门槛，未用全局相机/孔位识别替代腕部 AprilTag，未接触实机；
  - **Git 卫生说明**：原 `integrate/mobile-base-gripper-jazzy` 工作区在接手前已有 Codex 留下的未提交改动（约 25 个已跟踪文件与 4,600+ 未跟踪文件，含 ~173 MB `output/`）。为避免把 Codex 历史大产物和本次修复混为一团，本分支仅提交 **Gemini 本轮新增及直接修改的文件**（共享状态文档及 A04 移动描述文件包含此前 Codex 在工作区留下的增量，已在下方逐一标明），其余 Codex 未提交文件在本地工作区保持原状未删改。

---

## 一、总览：本轮完成的四项工作

| 序号 | 对应任务 | 性质 | 一句话结论 | 核心证据 |
|---|---|---|---|---|
| **1** | **A07 `sightline`** | 收尾 Codex 断点 | 完成 18 组持管视线归档与容器重检；发现原四槽 `axis` 居中时管身 100% 覆盖目标 Tag 0，仿真能检出仅靠 `transparency=0.72` 穿透 | [SIGHTLINE_20261224.md](SIGHTLINE_20261224.md) · `output/sightline_20261224/` |
| **2** | **A06 时限** | 根因归因与止损 | 7 组同批隔离对照证实纯物理 RTF `0.998`、OpenCV 检测 `4.4–7.4 ms`，超时由 MacBook CPU 软渲染（+阴影 60–67 ms）与 2.5×–6.2× 热节流/VM 抖动主导；暂停 Mac 端死磕并给转原生 Ubuntu 清单 | [A06_ENV_DIAG_20261225.md](A06_ENV_DIAG_20261225.md) · `output/a06_env_diag_20261225/` |
| **3** | **A03 接触与随动** | 根因定位 + **方案 A 修复并验收** | 反汇编 + 2×2 消融证实 Bullet 3.24 右侧 0/40 源于 `btVoronoiSimplexSolver` 两处硬编码米制阈值（`1e-4f` 顶点合并与 `0xb1848` 处 `1e-8f` 四面体体积退化）。经用户批准改用原装 DART + 新建双向 1:1 耦合插件 `atom::RackPinionCoupling`，三项验收全通过 | [A03_NARROWPHASE_ROOTCAUSE_20261225.md](A03_NARROWPHASE_ROOTCAUSE_20261225.md) · [A03_DART_MIMIC_20261225.md](A03_DART_MIMIC_20261225.md) · `output/a03_*_20261225/` |
| **4** | **A04 驻车干涉** | **根因查明 + 官方 URDF 修复并验绿** | 查明仓库旧底盘是占位模型（车顶 150 mm、轮径 165 mm、轮距 ±170 mm）；拉取松灵官方 `ugv_gazebo_sim@49e93b4b` TRACER 2.0 正式原语尺寸（车顶 169 mm、轮径 125 mm、轮距 ±262.35 mm）更新后，MoveIt FCL 驻车自碰撞清零（`collision=0`） | [A04_TRACER2_GEOMETRY_20261225.md](A04_TRACER2_GEOMETRY_20261225.md) · `output/a04_tracer2_20261225/` |

---

## 二、逐项详细改动与修复原理

### 1. A07 `sightline` 断点收尾

- **接手状态**：Codex 在 `2026-12-25 07:01–07:06` 已写完 `tools/gripper/sightline/{layout.py,capture.py,run.sh}` 并跑完 18 组 Gazebo 采集至 `tmp/sightline_1jXlEfZe`（130 文件，日志均空），尚未归档、复检和写报告。
- **所做工作**：
  1. 复制 `tmp/sightline_1jXlEfZe` → `output/sightline_20261224/`（保留 `tmp/` 原件不动）；
  2. 新建 [tools/gripper/sightline/summarize.py](../tools/gripper/sightline/summarize.py)，逐文件校验 18 组 `.sdf`、`.timing.json`、`.log` 及三视角 `.png` 的 SHA256，并在各可见 Tag 四角 ROI 内统计相对 `seat` 基线的逐像素灰度差，写出 `output/sightline_20261224/summary.json`；
  3. 在断网 Docker 中执行 `capture.py --replay`，输出 `18 wrist images redetected without using global views.`；
  4. 目视抽检关键帧（`four_centre_axis.rgb.png`、`four_centre_axis.side.png`、`four_centre_jaw.rgb.png`、`four_search_axis.rgb.png`、`small_centre_axis.rgb.png`、`small_centre_axis.overview.png`、`small_centre_jaw.overview.png`、`large_centre_axis.rgb.png`、`large_search_axis.rgb.png`）。
- **关键审阅点**：
  - 仅看 JSON 的 `observations` 会误以为 18/18 全部无遮挡；但逐像素 ROI 统计 + 目视核对暴露出 **`four_centre_axis` 目标 Tag 0 被半透明管 100% 覆盖（`8,836/8,836 px`，灰度 `[18,255] → [21,237]`）**，仅因 SDF `transparency=0.72` 才检出。
  - 五孔小架（`z = +56.5 mm`）完全在视野上方（`jaw` 与 `axis` 灰度图逐字节一致），五孔大架（`z = +69.0 mm`）仅管底微露最上缘，均与正面 Tag 0% 重叠。
  - `small_centre_*.overview.png` 左侧存在模板遗留孤立 Tag（在架体外侧，未被小架解码）。

---

### 2. A06 双时钟 150 ms 超时归因

- **为什么做这个实验**：此前 [WRIST_ONLINE_20261224.md](WRIST_ONLINE_20261224.md) 在 16 轮静态测试中全部超时（`0/16`，中位 296–770 ms），需要明确究竟是 ATOM 检测/物理代码过慢，还是 MacBook（i5-1038NG7）+ Docker LinuxKit VM + CPU 软渲染（`LIBGL_ALWAYS_SOFTWARE=1`）的环境上限。
- **实验设计**：新建 [tools/gripper/render_clock/env_diag/diagnose.py](../tools/gripper/render_clock/env_diag/diagnose.py)，在 `station_02.sdf`（小架 2 号，240 mm，1100 步，1 ms 步长，`-z 1000`）上连续运行 7 组独立子进程对照：
  - `A_physics_only`（剥离全部相机与 Sensors 插件，纯 Bullet Featherstone + 关节发布）
  - `B_wrist_1cam_noshadow`（仅留 `sim_rgb 800×600`，关阴影）
  - `C_wrist_1cam_shadow`（仅留 `sim_rgb 800×600`，开原阴影）
  - `D_3cam_noshadow`（原 `station_02.sdf` 内 3 台 `always_on=true` 相机 `2.26M px`，关阴影）
  - `E1_3cam_shadow_baseline`（完全未改动的原 `station_02.sdf`）
  - `E2_3cam_shadow_repeat`（间隔 ~10 s 重复 `E1` 测同批温漂）
  - `F_3cam_render_events`（`E1` + `ATOM_RENDER_EVENTS=1` 测 `PreRender/PostRender` 探针开销）
- **量化结论**：
  1. `A_physics_only`：**RTF = `0.998`**（100 ms 仿真步中位 `100.04 ms`，峰值 `100.95 ms`）→ 物理与关节发布无瓶颈；
  2. OpenCV 检测：独立 4 线程 `4.40 ms` / 单线程 `7.37 ms`，并发 `5.32–6.97 ms` → 感知算法无瓶颈；
  3. 软渲染 + 阴影：`B → C` 仅开阴影就让 `step → 原生收图` 延迟从 `29.61 ms` 翻倍至 `60.13 ms`，RTF 从 `0.900` 跌至 `0.803`；
  4. MacBook 温漂/宿主抖动：`E1 → E2` 10 秒内含检测实际峰值即从 `140.56 ms` 升至 `149.31 ms`（距 150 ms 仅 0.69 ms），对比 5 小时前同机同场景 `308–770 ms` 呈 **2.5×–6.2×** 波动；
  5. 额外发现：`station_02.sdf` 内 `side`（640×480）和 `overview`（1280×1152）均设 `always_on=true`；且 `ATOM_RENDER_EVENTS=1` 会把每步拉长到 `5.79 ms`（RTF 崩至 `0.157`），后续复测严禁开启。
- **止损决策**：暂停 Mac 端 A06 调参，保留 A06 为未验收状态，等待迁移原生 Ubuntu（硬件 GPU OpenGL）按 [A06_ENV_DIAG_20261225.md](A06_ENV_DIAG_20261225.md) 末尾三步清单复测。

---

### 3. A03 根因定位与 DART 1:1 双向耦合修复（方案 A）

#### 3.1 根因定位（纯只读证据）
- 新建探针 [tools/gripper/contact_observer/narrowphase_diag/probe_narrowphase.cc](../tools/gripper/contact_observer/narrowphase_diag/probe_narrowphase.cc) 与 [analyze.py](../tools/gripper/contact_observer/narrowphase_diag/analyze.py)，直接加载 60 份去重 SDF 中的单个 `left_3`/`right_3` 盒与 `probe` 圆柱，调用容器内原装 `libBulletCollision.so.3.24`（`sizeof(btScalar)==4`）的 `btGjkPairDetector::getClosestPointsNonVirtual()`：
  - **120/120 正深度判定与 Gazebo Physics 7 归档完全一致**（重叠 40 组左 `22/40`、右 `0/40`，30 个保留点最大深度差 `1.08×10⁻⁵ mm`，最大法向差 `0.013°`），彻底排除 `gz-physics7`、复合形状或上报层问题；
  - 将原库几何与坐标整体缩放 10×（不改一行库代码），立即从 **`0/40` 恢复为 `40/40` 双侧正深度、0 错法向、最大深度误差 `0.026 mm`**。
- 反汇编 `libBulletCollision.so.3.24` 并编写 2×2 消融证明 [prove_voronoi.cc](../tools/gripper/contact_observer/narrowphase_diag/prove_voronoi.cc) + [run_proof.py](../tools/gripper/contact_observer/narrowphase_diag/run_proof.py)，锁定两处硬编码米制阈值：
  1. **`btVoronoiSimplexSolver::inSimplex()`**：`/usr/include/bullet/.../btVoronoiSimplexSolver.h:29` 单精度分支硬编码 `VORONOI_DEFAULT_EQUAL_VERTEX_THRESHOLD = 0.0001f`（平方距离 `10⁻⁴ m²` = **`10.0 mm`**），导致直径 15 mm（半径 7.5 mm）小管提前误判重复顶点中止（`degen = 1`）。
  2. **`btVoronoiSimplexSolver::pointOutsideOfPlane()`**：`libBulletCollision.so.3.24` 地址 `0xa3aae` 读取 `.rodata` `0xb1848` 处单精度常量 **`1.0e-8f`**（比较 `signd² < 1e-8f`，即 6 倍四面体体积 `|signd| < 1e-4 m³`）。实测 ATOM 全部 40 组重叠场景中 GJK 构造的 4 顶点四面体 `|signd|` 均在 **`1.50×10⁻⁵` 至 `9.55×10⁻⁵ m³`**——100% 触发退化返回 `-1`（`m_degenerateSimplex = 3`）。0° 下的 `left_3` 仅因 Bullet 初始分离轴 `(0,1,0)` 恰好 3 顶点收敛侥幸绕开，而 `right_3` 及 90°/180° 旋转必须建四面体而全面失败（90° 还掉入 `method=10` EPA 退化回退产出 `90.1°` 错法向）。
  - 2×2 消融（1× 真实米制、单精度 `float`）：默认 `0/40` → 仅修 ① `0/40` → 仅修 ② `8/40` → **同时修 ①+② `40/40` 双侧恢复、0 错法向、0/20 分离误报**。

#### 3.2 修复实现（方案 A：原装 DART + 双向内力耦合插件）
- 用户批准方案 A 后，新建 [tools/gripper/dart_mimic/rack_pinion_coupling.cc](../tools/gripper/dart_mimic/rack_pinion_coupling.cc)（`atom::RackPinionCoupling`）及测试辅助插件 [test_helpers.cc](../tools/gripper/dart_mimic/test_helpers.cc)（`atom::PulseInjector`、`atom::BenchTrace`）与全套验证脚本 [run_suite.py](../tools/gripper/dart_mimic/run_suite.py)。
- **为什么不用 DART 自带的 `MimicMotorConstraint`**：查容器内 `MimicMotorConstraint.hpp` 确认其 `mMimicJoint` 为 `const dynamics::Joint*`，仅单向施加冲量于从动关节，无法传递右侧反力到左侧。
- **`atom::RackPinionCoupling` 原理**：
  - 在 SDF `<model>` 中紧跟单输入 `JointTrajectoryController`（仅控制 `left_finger_joint`）声明；
  - 每 1 ms 在 `PreUpdate` 计算相对误差 `e = q_R − (m·q_L + b)` 与 `ė = v_R − m·v_L`，输出内力 `F_c = clamp(−K_p e − K_d ė + ∫(−K_i e)dt, ±40 N)`（默认 `K_p = 9000 N/m`, `K_d = 20 N·s/m`, `K_i = 200000 N/(m·s)`，针对 `m_eff = 0.025 kg, dt = 1 ms` 按离散临界阻尼整定）；
  - 向 `right_finger_joint` 的 `JointForceCmd` 叠加 `+F_c`，向 `left_finger_joint` 叠加 `−m·F_c`，对称模式净内力恒为零，动量守恒且单侧外力双向传递。
- **调参中发现的真实物理细节**：DART 真实执行了 URDF 中双指各 `0.05 N` 库仑静摩擦（合计 `0.10 N`），原 `i_gain = 0, p_gain = 120` 会产生 `0.10 / 120 = 0.833 mm` 静摩擦死区；为单输入 `JointTrajectoryController` 补上积分项（`p=1200, i=1200, d=30`）后死区消除且峰值速度仍在 `30.0 mm/s` 限值内。
- **三项独立验收结果**（`output/a03_dart_mimic_20261225/report.json`，`all_passed: true`）：
  1. `PULSE` 0.2 N 单侧外力：被动/主动传力比 **98.5%**（`0.018751 / 0.019041 mm`），**左右镜像误差 `0.0 mm`**；
  2. `UNLOADED_TRAJ` 10 s 单输入空载：最大同步误差 **`0.0271 mm`**（`< 0.1 mm`），五段保持误差均 **`≤ 0.0728 mm`**，`failures = []`，零引擎警告；
  3. `BILATERAL_GRASP` 正间隙动态夹持（15 mm / 25 mm × `0° / 180°`，限力 `≤ 5 N`，`1.2–2.0 s` 施加 `1×` 管重 `-Z` 载荷）：四组均 **`801/801` 步连续双侧正深度接触**、保持期双指差 **`0.00168 mm`**、竖向滑移 **`0.0000 mm`**，**`0°` 与 `180°` 全部指标逐位一致**。
- **尚未做的集成步骤**：生产 `atom_gripper_description` 的 7 箱粗碰撞体未改（遵守 31 项继承资产不变约束）；本次夹持在独立诊断 SDF 使用 `output/partition_20261222/parts.json` 的四段非重叠指面盒。后续合入 `ros2_ws` 仿真包时需同步接入四段指面碰撞体与 `librack_pinion_coupling.so`。

---

### 4. A04 用松灵官方 TRACER 2.0 几何替换占位底盘

- **根因查明**：仓库旧 [tracer_review.urdf.xacro](../ros2_ws/src/atom_mobile_description/urdf/tracer_review.urdf.xacro) 是从交接包抽出的简化占位模型（车顶 `150 mm`、轮径 `165 mm`、轮距 `±170 mm`），轮顶捅出车顶 `15 mm` 撞上 `|Y| ≤ 160 mm` 的 `arm_pedestal`。
- **官方数据源**：克隆松灵官方 `agilexrobotics/ugv_gazebo_sim`（commit `49e93b4b936f33880f92102d9a1f0d8a8552efd5`）中的 `tracer/tracer2_description/urdf/tracer2_description.urdf`（SolidWorks 导出，自带简洁原语碰撞体；规避了其文件末尾 `right_rea_joint`/`right_rear_joint` 重复指向同一子链接的导出拼写 bug）。
- **精确几何换算（地面 `base_link`/`base_footprint` 为 `Z = 0`）**：
  - `base_footprint_joint z = 0.153 m`，`base_link` 碰撞盒 `origin = (-0.0107, 0, -0.0545)`、`size = (0.702, 0.585, 0.141)` → 离地 `[0.028, 0.169] m`（与官网 169 mm 高度、28 mm 离地间隙完全一致）；
  - 驱动轮 `r = 0.0625 m, l = 0.038 m`，关节 `xyz = (-0.018818, ±0.25735, -0.0905)`、`rpy = (±π/2, 0, 0)`，加上碰撞原语自身 `z = -0.005 m` 轮毂偏置经 `R_x(±π/2)` 旋转至 `Y = ±0.26235 m`（轮距 `0.5247 m`），`Z = 0.153 - 0.0905 = 0.0625 m`（轮顶 `0.125 m`，低于 `0.169 m` 车顶 **`44.0 mm`**；轮内缘 `0.24335 m`，距支座 `0.160 m` 横向净空 **`+83.35 mm`**）；
  - 四只万向轮球体 `r = 0.02 m`，置于官方 `x = +0.21908 / -0.29092`, `y = ±0.1977 / ±0.1830`, `z = 0.02 m`。
- **具体修改的文件列表**：
  1. `ros2_ws/src/atom_mobile_description/urdf/tracer_review.urdf.xacro`（更新 `base_body`、`left/right_wheel` 及默认 `top_height:=0.169`）
  2. `ros2_ws/src/atom_mobile_description/urdf/tracer_harmonic.xacro`（更新 `wheel_separation=0.5247`、`wheel_radius=0.0625` 及 4 只 `r=0.02` 支撑球）
  3. `ros2_ws/src/atom_mobile_description/urdf/atom_mobile.urdf.xacro`（默认 `base_top_height:=0.169`）
  4. `ros2_ws/src/atom_mobile_description/launch/display.launch.py`（默认 `base_top_height='0.169'`）
  5. `ros2_ws/src/atom_base/launch/mobile.launch.py`（默认 `base_top_height='0.169'`）
  6. `ros2_ws/src/atom_base/test/test_simulation.py`（`MOUNT['base_top_height']='0.169'`）
  7. `tools/base/check_mobile_moveit.py` & `tools/base/parked_scene/expand.py`（默认 `0.169`）
  8. `tools/base/check_parked_gripper.py`（放开旧占位 `x == 0` 断言，改记 `wheel_x_mm` 与修正后的 `visual_post_x_gap_mm = min(pillar_edges) - abs(x) - radius`）
- **验收结果**（`output/a04_tracer2_20261225/`）：
  - MoveIt 2.12.4 FCL 驻车自碰撞：`core_exit = 0`，`bounds = 1`，**`collision = 0`，`count = 0`**，`link_base Z = 0.974 m`；
  - `check_urdf` 通过；`check_parked_gripper` 通过（6 件自研夹爪网格哈希一致）；
  - `pytest ros2_ws/src/atom_mobile_description/test/test_description.py ros2_ws/src/atom_base/test/test_simulation.py`：**12 passed in 2.30s**。

---

## 三、给 GPT / Codex 复审时的重点核查清单

1. **A04 与历史 `0.15 m` 归档脚本的兼容性**：`base_top_height` 默认值从 `0.15` 改为 `0.169`（`link_base` 从 `0.955 m` 升至 `0.974 m`），请核查 `tools/base/station_check/`、`tools/base/parked_scene/compare.py` 和 `tools/base/static_sensors/` 等比对旧 `0.15 m` 归档的校验脚本，确认是否需要刷新其基线或传显式 `0.15` 对照。
2. **A04 `simulate_drive` 惯量保留边界**：为兼容 `test_simulation.py`（`wheel mass == 2`, `base mass > 55`），`tracer_review.urdf.xacro` 暂保留原名义惯量（官方 `tracer2_description.urdf` 为车体 `52.7144 kg`、单轮 `0.57 kg`）；实物称重后需统一更新。
3. **A03 合入生产仿真包的下一步**：`atom::RackPinionCoupling` 目前位于 `tools/gripper/dart_mimic/` 独立验证；合入 `ros2_ws` 时建议将其移入专用 ROS/Gazebo 包，并在仿真 URDF 中接入经审验的四段指面碰撞体，再与 xArm 850 + 静态试管架做完整取放闭环测试。
4. **A03 `RackPinionCoupling` 的高负载/偏心负载补充测试**：当前已验证居中 15/25 mm 管 + 1× 管重防滑与 0.2 N 脉冲；合入前建议补充 **偏心 1–3 mm 接触**、**5 N 满载单侧顶死** 与 **突然失夹（管脱落）** 三项极端工况，核查积分项抗饱和与双指回弹行为。
5. **A06 迁移 Ubuntu 复测**：拿到原生 Ubuntu + 硬件 GPU OpenGL 机器后，先跑 `tools/gripper/render_clock/env_diag/diagnose.py`（去掉 `LIBGL_ALWAYS_SOFTWARE=1`）确认 `E1/E2` 的 RTF 与 `step→原生收图` 延迟，再跑原有四站短窗/10 s 长窗及 5 类故障对照。
6. **返校实物测量单（仍待硬件侧补齐）**：
   - A05：当前 V3 支架下 RGB 光心相对指中线/法兰坐标、同帧内参/主点、安装角、TCP；
   - A04：定制铝型材支座真实长宽（当前占位 `360×320 mm`）、底板厚度、横梁及前方 Livox 雷达支架净空；
   - BP1：国内按压机构新板协议与真实台架日志。

---

## 四、核心复现命令

```bash
# 1. 继承资产完整性
python3 -B tools/gripper/verify_inherited.py

# 2. A07 sightline 归档与容器重检
tmp/gripper_model_env/bin/python -B tools/gripper/sightline/summarize.py verify
bash tools/gripper/sightline/run.sh replay

# 3. A04 MoveIt FCL 驻车零碰撞（建议在断网 Docker atom-sim-offline:20261212 中运行）
# 见 output/a04_tracer2_20261225/{core.tsv,model.json,check_urdf.txt}

# 4. A03 Bullet 窄相位只读证明 & DART 1:1 双向耦合三项验收
# 源码：tools/gripper/contact_observer/narrowphase_diag/ 与 tools/gripper/dart_mimic/
# 归档：output/a03_narrowphase_diag_20261225/ 与 output/a03_dart_mimic_20261225/
```

---

## 五、第二批增量（Track 1 仿真集成四项全通）

在 `776c366` 基础上继续完成了 Track 1 的全部 4 项仿真集成任务，并保持 31 项继承夹爪资产零改动：

| 序号 | 任务 | 核心交付与结果 | 文档与归档 |
|---|---|---|---|
| **5** | **A03 ROS 2 包合入与极端压测** | 新建 `ros2_ws/src/atom_gripper_gz`（`libatom_rack_pinion_coupling.so` 含条件积分抗饱和 + `GZ_SIM_SYSTEM_PLUGIN_PATH` 钩子 + 四段指面 Xacro）。发现并修复单输入主驱动 `JointTrajectoryController` 积分饱和（`position_i_min/max = ±0.15 N`）。通过 `colcon build`、6/6 偏心夹持（`±1,+2,−3 mm` → 自定心 `< 0.0007 mm`、`801/801` 双侧零滑移）、2/2 `5 N` 单侧顶死与突然失夹（`+13 ms` 失触、`+48 ms` 超程、`30.0 mm/s` 限速） | [A03_ROS2_STRESS_20261225.md](A03_ROS2_STRESS_20261225.md) · `output/a03_ros2_stress_20261225/` |
| **6** | **A04 基线对齐与 MoveIt 2 整机规划** | 保留 `2026-12-23/24` 冻结快照脚本不变；更新 `check_mobile_moveit.py` 兼容 `0.169 m` 并通过；新建 `tools/base/plan_mobile_arm.py` 验过双层激光/IMU 净空（`+81/+11/+31 mm`）、2/2 主动碰撞反例拦截、`parked_zero → stow → pre_observe → approach_ready → stow` 四段 OMPL 规划（474 密集插值点 `0` 碰撞，`move_group_exit = 0`） | [A04_MOVEIT_PLAN_20261225.md](A04_MOVEIT_PLAN_20261225.md) · `output/a04_moveit_plan_20261225/` |
| **7** | **A07 五孔小架首次 DART 动态取放闭环** | 新建 `tools/gripper/dart_mimic/a07_dynamic_loop.py`（3 轴水平龙门 + `atom_gripper_gz` + 带碰撞体五孔小架 + `15 mm` 动态管 + 腕部 RGB）。完成 `18.5 s` `ID 2 → ID 1` 完整闭环：腕部 RGB 检出源 Tag 2 与持管重检目标 Tag 1（0% 遮挡）、提升 `+38.19 mm`（高出导板 `+10.19 mm`）、全程 `100.0%` 双侧接触（中位差 `0.0 mm`/P99 `0.0136 mm`）、终态落位误差 `(0.022, 0.042, 0.000) mm`，含失夹停机互锁与 15 张三视角关键帧（已人工目视核验）。显式使用临时 `+34.34 mm` 相机偏移，待 A05 实物标定替换 | [A07_DYNAMIC_LOOP_20261225.md](A07_DYNAMIC_LOOP_20261225.md) · `output/a07_dynamic_loop_20261225/` |
| **8** | **A08 双层激光抖动/丢包/黑障压测** | 新建 `tools/base/static_sensors/jitter_drop_stress.py`，在断网双进程 ROS 2 DDS 下通过 6/6 场景：5 场景真实到达顺序/间隔、`10–420 ms` 抖动放行 vs `540 ms` 拦截、3 帧上/下层单路丢包与恢复、`600 ms` 全黑障 + 陈旧帧拒绝、早到低层障碍（`123.71 ms` 抖动）即时拦截 | [A08_SCAN_STRESS_20261225.md](A08_SCAN_STRESS_20261225.md) · `output/a08_scan_stress_20261225/` |

---

## 六、第三批增量（分支 `gemini/mobile-manip-sim`：整机底盘+6-DOF机械臂+自研夹爪 M1 & M2 闭环）

在 `6cf40c2` 基础上切出新分支 `gemini/mobile-manip-sim`，首次在单个可动整机 DART 物理世界中打通 TRACER 2.0 + 805 mm 支座 + 6-DOF UF850 + `atom_gripper_gz` + 腕部 RGB 完整移动抓取转运（保持 31 项继承资产与 `atom_mobile.urdf.xacro` 零改动）：

| 序号 | 里程碑 | 核心交付与量化证据 | 文档与归档 |
|---|---|---|---|
| **9** | **统一可动整机 URDF + MoveIt 6-DOF IK/FCL** | 新建 `ros2_ws/src/atom_mobile_description/urdf/atom_mobile_dart.urdf.xacro` 与 `tools/mobile_manip/ik_planner.py`。MoveIt 2 验过 12 关键位姿、9 条直线笛卡尔段及 8 组 `±30 mm` 3×3 停车补偿网格，共 `375/375` FCL 无碰撞（`move_group_exit = 0`，最大 IK 误差 `≤ 0.009 mm`） | [M1_PARKED_6DOF_20261225.md](M1_PARKED_6DOF_20261225.md) · `output/m1_parked_6dof_20261225/ik_plan.json` |
| **10** | **M1 整机驻车 6-DOF 取管与收臂** | 修复稀疏路点冲击（20 Hz 余弦重采样）、轮轴制动离散发散（改用 `atom::MobileTrace` 平面底盘驻车制动）、腕部 `joint6` 500 Hz 阻尼颤振（`j4–j6` 增益重整）及 `sdformat` 丢弃 `left_3`/`right_3` 摩擦四项根因。22 s DART 仿真：提管 `+38.78 mm`（高出导板 `+10.78 mm`）、持管双侧接触 `99.817%`（中位差 `0.00101 mm` / P99 `0.0486 mm`）、稳持漂移 `0.403 mm`、底盘漂移 `1.939 mm / 0.1258°` | [M1_PARKED_6DOF_20261225.md](M1_PARKED_6DOF_20261225.md) · `output/m1_parked_6dof_20261225/` |
| **11** | **M2 双工位端到端移动转运 + 录像 + 失夹对照** | 新建 `tools/mobile_manip/{supervisor.py, test_supervisor.py, m2_station_a_to_b.py}`（9/9 监督器单测通过）。采用机载 `/sim/odom + /sim/imu` 融合（限速 `≤ 0.11 m/s` 避开轮轴 `2 rad/s` 限幅）完成 `85.21 s` Station A → B 转运：双工位腕部 RGB 实时补偿真实停车残差（Station B 持管状态下以 `(-7.61, +8.87) mm` 补偿 `(+7.40, -8.01) mm` 真值误差），60.3 s 持管双侧接触 `99.93%`（中位差 `0.00004 mm` / P99 `0.02634 mm`），终态落位误差 `(1.05, 1.51, 0.00) mm`，0 残留接触；导出 `1280×720 avc1` H.264 录像（335 帧全回读）。`--fault-drop` 走廊中段扯脱试管后 `+47 ms` 锁入 `FAULT_HOLD` 提前 `827 mm` 刹停 | [M2_MOBILE_TRANSFER_20261225.md](M2_MOBILE_TRANSFER_20261225.md) · `output/m2_mobile_transfer_20261225/` · `output/video/ATOM_mobile_transfer_A_to_B_20261225.mp4` |
| **12** | **M3 复杂化学自动化实验室场景 + 实时前向双层激光绕障与急停** | 新建 `tools/mobile_manip/{lab_world.py, m3_chem_lab_transfer.py}`（并给 `world_builder.py` 增补工位旋转 `yaw` 支持）。构建 `5.8 m × 5.4 m` 封闭实验室（东墙 Opentrons Flex `0°`、北墙正交 DynaPro NanoStar `+90°`、中央实验岛、通风橱、黄色易燃品柜、试剂架与 `21.5 cm` 低矮溢液托盘），严格仅用现有前向 Livox `/sim/scan + /sim/scan_low`、`IMU`、`odom` 与腕部 RGB 完成 `174.18 s` 转运：`/sim/scan_low` 单独于 `0.710 m` 检出低障（上层 `3.137 m`）触发自主绕岛，145.8 s 持管双侧接触 `99.984%`（中位差 `0.00001 mm` / P99 `0.01083 mm`），正交 Station B 持管重检 Tag 1 补偿后落位误差 **`(0.74, 0.42, 0.00) mm`**；宽低障对照于 `0.659 m` 锁入 `FAULT_HOLD`（上层 `3.086 m`）；导出含实时双层激光扇区雷达的 4 面板 H.264 录像（346 帧） | [M3_CHEM_LAB_TRANSFER_20261225.md](M3_CHEM_LAB_TRANSFER_20261225.md) · `output/m3_chem_lab_20261225/` · `output/video/ATOM_chem_lab_transfer_20261225.mp4` |
| **13** | **M4 Sim-to-Real 标准 ROS 2 整机全栈架构、GPT 审查加固与 `15.60 mm` 图纸圆孔闭环（分支 `gemini/ros2-full-stack`）** | 新建 ROS 2 功能包 `ros2_ws/src/atom_mobile_manip`（上层零 `gz` 导入，Sim/Real 同构；`backend:=external` 强制实机标定路径并 5 Hz 续约夹爪所有权心跳）并独立纳入 `atom_base` 前序依赖提交以保证 `git archive` 纯净检出可建可测。依 GPT 审查（`GEMINI_REVIEW_20261228.md`）全量加固后，进一步升级多码质心高斯-牛顿 PnP（小/大架 `< 0.25 mm`、拒四槽）、纯 NumPy 6-DOF UF850 FK/IK 直线升降及复现继承 `left_finger.stl` 的 `32°` V 槽托颊（零改 31 项继承资产），在严格图纸级 `15.60 mm` 实体圆孔 + 实体碰撞邻管 + M4 Nav2 未建图低矮溢液盘绕行下离线断网全通：**100/100** pytest 全通、15/15 节点在线、`/tf` 单父唯一、M4 Nav2 **`24` 次 `/scan_low` 独占检出**（最近 `0.406 m`）单边北绕到位、261.30 s 目标管正深度双侧接触 **`99.839%`**（P99 `0.04584 mm`）、B 站 `15.60 mm` 圆孔插入 **`0 / 10,875` 超 `0.30 mm`**（峰值 **`0.251 mm`**）、终态落位误差 **`(0.09, 0.06, 0.81) mm`（径向 `0.108 mm`）**、实体邻管碰撞 **`0`**、`--fault-stop` 8/8 全通；导出 4 格 HUD 录像（681 帧） | [M4_ROS2_FULLSTACK_20261227.md](M4_ROS2_FULLSTACK_20261227.md) · `output/m4_ros2_fullstack_20261227/` · `output/video/ATOM_ros2_fullstack_lab_20261227.mp4` |

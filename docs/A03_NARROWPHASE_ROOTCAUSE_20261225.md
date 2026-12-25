# A03 根因定位：Bullet 3.24 窄相位双硬编码毫米级阈值导致右侧漏报

2026-12-25 UTC · [libBulletCollision 复现与 6 组消融](../output/a03_narrowphase_diag_20261225/summary.json) · [2×2 阈值因果证明](../output/a03_narrowphase_diag_20261225/voronoi_proof.json) · [前序候选对核查](CONTACT_CANDIDATES_20261224.md) · [前序接触起始对照](MANIFOLDS_20261224.md)

**根因已精确定位至系统 `libBulletCollision.so.3.24`（单精度 `float`）内 `btVoronoiSimplexSolver` 的两处硬编码米制阈值，并非 `gz-physics7` 插件、复合形状、夹爪模型或消息上报层的问题。** 本次为**纯只读诊断**，未修改任何物理插件、Bullet 库、夹爪模型或仿真配置；在拍板候选修复方案前暂停改动。

## 一、120/120 精确复现：问题完全位于单对 `(btBoxShape, btCylinderShapeZ)` 的 `btGjkPairDetector` 内部

在断网 Docker（`atom-sim-offline:20261212`，`libbullet3.24t64 3.24+dfsg-2.1build1`，`sizeof(btScalar) == 4`，`gz-physics7 7.8.0`）中，用只读探针 [probe_narrowphase.cc](../tools/gripper/contact_observer/narrowphase_diag/probe_narrowphase.cc) 直接读取原 60 份去重诊断 SDF（40 组重叠 + 20 组分离），仅构造单个指尖盒（`left_3` / `right_3`）与单个量规圆柱（`probe`），按 `gz-physics7` 相同的 `setSafeMargin(..., 0.1f)` 设置边距，直接调用已安装的 `libBulletCollision.so.3.24` 的 `btGjkPairDetector::getClosestPointsNonVirtual()`：

- **40 组重叠场景（80 次指尖检验）与 Gazebo Physics 7 归档 80/80 逐项一致**：左正深度 `22/40`、右正深度 `0/40`、双侧正深度 `0/40`、左侧保留 `24/40`、右侧保留 `6/40`。
- **60 组全部 120 次检验中正深度判定 120/120 一致**（仅 `large_before_0` 分离场景的 6 次负深度点因探针未挂宽相位 AABB 预筛而被输出，正深度误报为 `0/20`）。
- 全部 30 个保留点与 Gazebo 归档的最大深度差仅 **`1.08 × 10⁻⁵ mm`（10.8 nm）**，最大法向差 **`0.013°`**。
- 由此**彻底排除** `gz-physics7`、`btCompoundShape`、`btPersistentManifold` 共享或 `btMultiBody` 导致漏报的可能。

## 二、两处叠加的硬编码米制阈值（附反汇编与 2×2 消融证明）

反汇编 `/usr/lib/x86_64-linux-gnu/libBulletCollision.so.3.24` 并核对头文件，定位到两处面向「米级游戏刚体」硬编码、在 ATOM 毫米级（15–25 mm 试管、0.25–1.0 mm 压入）下系统性失效的阈值：

1. **阈值 ①：`btVoronoiSimplexSolver::inSimplex()` 顶点合并阈值 `VORONOI_DEFAULT_EQUAL_VERTEX_THRESHOLD = 0.0001f`**
   - 位置：`/usr/include/bullet/BulletCollision/NarrowPhaseCollision/btVoronoiSimplexSolver.h:29`（单精度 `float` 编译分支；双精度分支才为 `1e-12f`）。
   - 物理尺度：`distance2 <= 0.0001 m²` 等价于欧氏距离 **`≤ 10.0 mm`**！在直径 15 mm（半径 `7.5 mm`）的 `small` 圆柱上，GJK 相邻支撑点间距很容易小于 `10 mm`，在第 3 个顶点（`nv = 3`）即误判 `inSimplex(w) == true`（`m_degenerateSimplex = 1`），提前中止迭代，造成 `small_deep` 漏掉约 `0.94–1.32 mm` 深度、`small_after` 全灭（0/10）。
2. **阈值 ②：`btVoronoiSimplexSolver::pointOutsideOfPlane()` 四面体退化体积阈值 `signd² < 1e-8f`**
   - 位置：`libBulletCollision.so.3.24` 地址 `0xa3aae`（读取 `.rodata` `0xb1848` 处单精度常量 `9.999999e-09f ≈ 1e-8f = (1e-4f)²`），在 `0xa3ae5–0xa3ae8` 比较 `signd * signd < 1e-8f` 时直接返回 `-1`。
   - 物理尺度：`signd = (d − a) · ((b − a) × (c − a))` 是四面体有符号体积的 6 倍，单位 **`m³`**！`|signd| < 1e-4 m³` 等价于边长约 `46.4 mm` 的立方体体积。
   - **实测证据**：在 ATOM 全部 40 组重叠场景中，GJK 一旦构造出 4 顶点四面体（`nv = 4`），实测 `|signd|` 全部落在 **`1.503 × 10⁻⁵` 至 `9.552 × 10⁻⁵ m³`** 之间——**100% 严格小于 `1.0 × 10⁻⁴ m³`**，导致 `pointOutsideOfPlane()` 全部返回 `-1`（`m_degenerateSimplex = 3`），GJK 在第 3–4 步直接夭折！
3. **为何出现「左侧在 0° 有点、右侧全丢、90° 法向偏 90°、180° 双侧全丢」的对称性破缺**：
   - `btGjkPairDetector` 初始分离轴固定为世界 `+Y = (0, 1, 0)`，且 `btBoxShape` 支撑点按 `<= 0` 取负半边。在 `base`（0°）下 `left_3` 恰好位于 `+Y` 侧，仅用 3 顶点三角形（`nv = 3`）就收敛，**侥幸绕开了 `pointOutsideOfPlane`**；而 `right_3`（`-Y` 侧）以及 90°/180° 旋转场景必须经过 4 顶点四面体（`nv = 4`），必然撞上阈值 ② 中止。在 `large_deep_0_pivot90` 等工况中，中止后又落入 `btGjkPairDetector` 的 `((distance + margin) < 0.01)` 退化分支（`method = 10` EPA 回退），进而产出法向偏差 `90.1°` 的伪点。

### 完整消融对照表（全部 60 组去重 SDF，1× 真实米制与 10× 缩放对照）

| 诊断组（均单精度 `float`） | 左正深度 /40 | 右正深度 /40 | **双侧正深度 /40**（大 /20，小 /20） | 法向超 5° | 最大深度误差 mm | 分离误报 /20 |
|---|---:|---:|---|---:|---:|---:|
| `libBulletCollision` 原默认（`1e-4`, `1e-8`） | 22* | **0** | **0/40**（0，0） | 10 | 1.321 | 0 |
| `libBulletCollision` 仅改 `setEqualVertexThreshold(0)` | 22* | **0** | **0/40**（0，0） | 10 | 1.321 | 0 |
| `libBulletCollision` 仅改 `margin = 0` | 16 | 4 | **0/40**（0，0） | 0 | 1.246 | 0 |
| `libBulletCollision` **原库不变、几何缩放 10×** | **40** | **40** | **40/40**（20，20） | **0** | **0.026** | **0** |
| 复刻 Voronoi：`default`（`1e-4`, `1e-8`） | 20* | **0** | **0/40**（0，0） | 6 | 1.321 | 0 |
| 复刻 Voronoi：仅修 ①（`1e-12`, `1e-8`） | 20* | **0** | **0/40**（0，0） | 6 | 1.321 | 0 |
| 复刻 Voronoi：仅修 ②（`1e-4`, `1e-18`） | 26 | 8 | **8/40**（8，0） | 6 | 1.321 | 0 |
| 复刻 Voronoi：**同时修 ① + ②（`1e-12`, `1e-18`，1× 真实米制）** | **40** | **40** | **40/40**（20，20） | **0** | **0.199** | **0** |

> 注：带 `*` 的 2 组差额为 `large_deep_0_pivot90` / `world90` 在 `libBulletCollision` 内触发 EPA 退化回退（`method = 10`）产生的 `90.1°` 错法向正深度点。`both_1e-12_1e-18` 在 1× 米制下剩余最大深度误差 `0.199 mm` 来自 `btGjkPairDetector` 内 `REL_ERROR2 = 1e-6`（`1 mm` 平方，导致核心间距小于 `1 mm` 时提早收敛 `degen = 6`），而 `scale_10x` 将该误差进一步压至 `0.026 mm`。

## 三、待拍板的候选解决方案（当前未执行任何修改）

1. **方案 A（推荐优先评估）：切到 DART 后端 + 补齐单输入 1:1 随动约束**
   - 依据：容器内 `dartsim` 已经验证 40/40 双侧接触、`0.0001 mm` 精度、0° 法向误差与完全旋转不变性，且具备 `GetContactsFromLastStepFeature`、`AddLinkExternalForceTorque` 与 `GetJointTransmittedWrench`，唯一缺口是 `SetMimicConstraintFeature = 0`。
   - 做法：通过独立 Gazebo 约束插件或 `gz-physics7` DART 插件补齐双指 1:1 机械耦合，并用现有 `PULSE_20261223.md` 的双向扰动与反力传递测试做严格验收。
   - 优点：彻底摆脱单精度 Bullet 在毫米级抓取（15 mm 管、0.3 mm 径向间隙）上的多处米制硬编码阈值；与原生 Ubuntu 迁移兼容性好。
2. **方案 B：在容器内修补并重编 Bullet（双精度或修复 Voronoi 两处阈值 + `REL_ERROR2`）与 `gz-physics7-bullet-featherstone`**
   - 优点：保留 Featherstone 原生 `SetMimicConstraintFeature`。
   - 风险：需自行维护定制 Bullet/gz-physics 二进制包，且后续带管动力学还可能撞上 Bullet 内部其他米制硬编码常量（如 `GJK_MIN_DISTANCE = 1e-4`、`EPA_ACCURACY = 1e-4`、`contactBreakingThreshold`）。
3. **方案 C：迁移原生 Ubuntu 时同步评估新版 `gz-physics` / `gz-sim` 上游对 DART mimic 或双精度 Bullet 的支持**
   - 可与方案 A 结合，避免在当前旧容器内重复造轮子。

## 复现

```bash
# 只读探针源码位于 tools/gripper/contact_observer/narrowphase_diag/
# 归档数据位于 output/a03_narrowphase_diag_20261225/{summary.json,voronoi_proof.json,cases.json}
python3 -B tools/gripper/verify_inherited.py
```

原始运行目录：`tmp/a03_narrowphase_diag_20261225`。未更改原夹爪、模型、插件或控制器，未放行带管或整机运动。

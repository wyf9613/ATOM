# A07 持管假设下的腕部视线与遮挡检查

2026-12-25 UTC（基于 2026-12-24 批次采集归档） · [汇总与像素重叠数据](../output/sightline_20261224/summary.json) · [原始几何与越障限制](PLACEMENT_20261223.md) · [错架与旧图拦截](TRANSFER_CHECKS_20261224.md)

**三架共 18 组静态假想持管视图中，目标 Tag 全部检出且角点与原座落对照一致，但原四槽光轴居中假想下目标 Tag 已被半透明管 100% 覆盖。** 本次仅在独立静态场景中移动原视觉试管做视线假设，无物理夹持、附着、滑移、接触或运动。`jaw` 与 `axis` 两种横向位置假设彼此互斥，不能同时成立。

## 场景设计与假设条件

断网 Docker（`atom-sim-offline:20261212`），Gazebo Harmonic 与 Bullet Featherstone。原继承自研夹爪 31 项文件与 `7877811` 一致，V2 法兰、V3 支架、7 个夹爪碰撞体、800 × 600 临时针孔内参、原光照与三架静态几何均未改动。所有视角在光心距正面黑边平面 240 mm 处独立静态采集，保存 `rgb`、`side`、`overview` 三视角原图，检测仅使用腕部 `rgb` 图。

- **三套架型与起止槽**：原四槽（`four` 1 → 0）、五孔小架（`small` 2 → 1）、五孔大架（`large` 7 → 6）。
- **两阶段高度**：`search`（对准源编号，抬高至越障下界再加 1 mm，分别为 47.5、29.0、44.0 mm）与 `centre`（对准目标编号，高度差 0 mm）。
- **三种试管初始位姿假设**：
  - `seat`：试管留在源槽内（基线对照）；
  - `jaw`：仅将源槽视觉试管移至指中线截面（相对光心 `[47.95, −34.34, z]` mm）；
  - `axis`：仅将源槽视觉试管移至光轴平面（相对光心 `[47.95, 0.0, z]` mm）。

## 像素重叠与检测结果

18 组中所有 `observations`（可见编号、四角像素坐标、`offset_px` 与 `optical_mm`）均与对应 `seat` 基线逐项一致。按各 Tag 四角包围盒逐像素比较相对 `seat` 的灰度变化，暴露出仅看「是否检出」会掩盖的遮挡风险：

| 架型与阶段 | 相对光心管心 `[x, y, z]` mm | 位置假设 | 目标 Tag ROI 变化像素 | 任意 Tag ROI 受影响 | 结论 |
|---|---|---|---:|---|---|
| `four` `search` (1 → 0) | `[47.95, −34.34, +27.5]` | `jaw` | `0 / 9025` (0.0%) | 无 | 管身偏至画面右侧，不挡 Tag |
| `four` `search` (1 → 0) | `[47.95, 0.0, +27.5]` | `axis` | `0 / 9025` (0.0%) | **锚点 Tag 1：`9025 / 9025` (100.0%)** | 管身竖直横贯 Tag 1，目标 Tag 0 未受挡 |
| `four` `centre` (0) | `[47.95, −34.34, +27.5]` | `jaw` | `0 / 8836` (0.0%) | 无 | 管身偏至画面右侧，不挡 Tag 0 |
| `four` `centre` (0) | `[47.95, 0.0, +27.5]` | `axis` | **`8836 / 8836` (100.0%)** | **目标 Tag 0：`8836 / 8836` (100.0%)** | 管身完整遮盖目标 Tag 0，仅因 `transparency=0.72` 穿透检出 |
| `small` `search` / `centre` | `[47.95, −34.34 / 0.0, +56.5]` | `jaw` / `axis` | `0` (0.0%) | 无 | 管体完全在视野上方；`jaw` 与 `axis` 的 `rgb.png` 逐字节相同 |
| `large` `search` / `centre` | `[47.95, −34.34 / 0.0, +69.0]` | `jaw` / `axis` | `0` (0.0%) | 无 | 管底仅微露出画面最上缘，远离下方 Tag 带 |

- **原四槽半透明穿透风险**：`four_centre_axis` 与 `four_search_axis` 中，受覆盖 Tag 区域灰度范围由 `[18, 255]` 收窄为 `[21, 237]`，全图变化约 9.7–10.0 万像素。之所以角点未变，是因为 `atom_transfer_tube` 在 SDF 中设为 `transparency = 0.72`（alpha = 0.28），黑白对比几乎无畸变穿透。实物中透明玻璃/塑料折射、反光、标签或液面均可能破坏检测，**不得把仿真检出当作光轴对齐持管无遮挡的证据**。
- **五孔小架与大架**：在当前临时外参及 `z = +56.5 / +69.0 mm` 高度假设下，管体位于相机光轴上方，未遮挡 240 mm 处的正面 Tag。`small` 相对 `seat` 的 2,916 / 2,394 变化像素仅来自源槽原位试管移走后的背景暴露。
- **模板遗留标记说明**：`small_centre_axis.overview.png` 与 `small_centre_jaw.overview.png` 左侧可见模板场景遗留的一枚孤立 Tag（位于小架本体之外，未落入小架 ID 解码）。

## 局限与后续边界

- 仅检验静态视线假设。实际持管高度、管底伸出量、滑移、当前 V3 支架实测光心与内参均未标定，不能推算实物可见性或放管成功率。
- A03 双侧接触、A04 驻车干涉、A05 光学外参、A06 在线双时钟时限均未解除；本检查不授权带管运动或放管。

## 复现与核验

```bash
python3 -B tools/gripper/verify_inherited.py
python3 -B tools/gripper/placement_clearance.py verify
tmp/gripper_model_env/bin/python -B tools/gripper/sightline/summarize.py verify
bash tools/gripper/sightline/run.sh replay
```

原始采集目录为 `tmp/sightline_1jXlEfZe`（18 组 130 文件，日志均为空），已完整归档至 `output/sightline_20261224/`。离线容器重检测输出 `18 wrist images redetected without using global views.`。

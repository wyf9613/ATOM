# A07：五孔小架首次固定工位动态“取—提—退—重看码—放”闭环验证

2026-12-25 UTC · [归档结果](../output/a07_dynamic_loop_20261225/report.json) · [关键帧目录](../output/a07_dynamic_loop_20261225/) · [仿真脚本](../tools/gripper/dart_mimic/a07_dynamic_loop.py)

**结论**：首次将新建 ROS 2 包 `atom_gripper_gz`（原装 DART + `atom::RackPinionCoupling` + 经审验四段非重叠指面碰撞体）与带真实物理碰撞体的五孔小架（`15 mm` 动态试管、`15 g`、真实 `−9.81 m/s²` 重力、`28 mm` 导板越障）以及腕部 `sim_rgb` 相机集成，在断网 Docker（`atom-sim-offline:20261212`）中完成 **`18.5 s`（18,500 步）连续动态取放全闭环（2 号槽 → 1 号空槽）**，全部指标与失夹安全互锁均通过（`all_passed: true`）。

> **重要边界声明**：本闭环中从相机光轴到指中线的横向补偿（`+34.3403 mm`）显式采用当前仿真的临时光学外参；实机部署前仍须完成 **A05 实物光心/内参/TCP 标定** 后替换外参。

---

## 一、仿真架构与几何净空设计

- **执行器与夹爪**：3 轴水平龙门（`slide_x / slide_y / slide_z`，模拟固定工位水平保持法兰）挂载 `colcon build` 产出的 `atom_gripper_v2_dart_standalone.urdf.xacro`；仅 `left_finger_joint` 单输入驱动（`p=1200, i=1200, d=30, i_cap=±0.15 N, cmd_cap=±5.0 N`），`right_finger_joint` 完全由 `libatom_rack_pinion_coupling.so` 双向 1:1 耦合。
- **物理五孔小架与动态试管**：复用 `output/sightline_20261224/small_centre_seat.sdf` 的精确视觉与 `tag0–tag4`（40 mm AprilTag 36h11），补充真实 DART 碰撞体：底板 `seat_col`（上表面 `Z = −41.5 mm`）、前面板 `panel_col`、两侧板及开槽导板（上表面 `Z = −13.5 mm`，相对落座面高 `28.0 mm`，在 1/2 号槽位保留 `18 mm` 实孔）。2 号位替换为真实动力学圆柱 `transfer_tube`（`D = 15 mm, L = 50 mm, m = 15 g, μ = 0.88`），1 号位留空作为目标槽。
- **接近深度选型（`X_grasp = 0.232 m`）**：
  - `d435i_body` 前沿距前面板留有 **`7.65 mm`** 物理净空（`0.39455 m < 0.4022 m`）；
  - 四段指尖 `left_3/right_3` 覆盖 `X ∈ [0.3955, 0.4525] m`，完整包覆位于 `X = 0.44105 m` 的 15 mm 管（管后余量 `4.0 mm`），且指底位于导板上表面上方 `3.5 mm`，全流程无干涉。

---

## 二、八阶段连续动态闭环与量化结果

| 阶段 | 仿真时段 (s) | 核心动作与验证 | 实测指标 |
|---|---|---|---|
| **1. `OBSERVE_SRC`** | `0.0–1.2` | 240 mm 站距，腕部相机居中观测源槽 Tag 2（仅用腕部 RGB，禁用全局视图） | `01_observe_src.rgb.png` 检出 `[0,1,2,3,4]`；**Tag 2 偏差 `(−1.0, −0.5) px`，光学坐标 `(−0.43, −0.22, 244.39) mm`** |
| **2. `ALIGN + APPROACH_SRC`** | `1.2–4.5` | 横向补偿已知临时偏移 `+34.3403 mm`，开爪（`+4 mm`）水平直进至 `X = 0.232 m` | 接近全程提前误碰步数 **`0`** |
| **3. `GRASP_SRC`** | `4.5–6.0` | 单输入闭爪（限力 `5 N`）夹持 2 号槽动态管 | 保持窗 **`401/401` 步连续双侧正深度接触** |
| **4. `LIFT_CLEAR`** | `6.0–7.2` | 真实重力下垂直提升 `+38 mm`（高于 28 mm 导板） | 试管实测上升 **`+38.193 mm`**，管底高出导板 **`+10.193 mm`** |
| **5. `RETREAT + REOBSERVE_DST`** | `7.2–11.5` | 持管水平退回 240 mm 站距并居中对准目标 Tag 1，实时抓帧重检 | `03_reobserve_dst_held.rgb.png` 持管状态下清晰检出 `[0,1,2,3]`；**Tag 1 横偏 `−0.75 px`（`−0.36 mm`），纵偏 `+90.0 px`（`+38.39 mm` 吻合抬升高度），0% 遮挡** |
| **6. `ALIGN + ADVANCE_DST`** | `11.5–14.5` | 高位横向对准 1 号空槽并水平前移至槽口正上方 | 9,601 步全携物周期双侧接触 **`100.0%`**，双指同步差中位数 **`0.00000 mm`**、P99 **`0.01355 mm`**（侧向起动瞬态峰 `0.120 mm`），高位 Z 滑移 **`0.3399 mm`** |
| **7. `DESCEND + RELEASE`** | `14.5–16.8` | 垂直降回落座面，开爪（`+4 mm`）自然落位 | 释放后接触步数 **`0`**，试管在真实重力下稳立 1 号槽底 |
| **8. `RETREAT_CLEAR`** | `16.8–18.5` | 水平退回 240 mm 安全站距，复核终态落位与三视角截图 | 终态坐标 `(441.028, +32.542, −16.500) mm`，相对 1 号槽名义中心误差 **`(0.022, 0.042, 0.000) mm`**；零引擎警告 |

### 关键帧目视核验（已人工抽检归档）
- [01_observe_src.rgb.png](../output/a07_dynamic_loop_20261225/01_observe_src.rgb.png)：源槽 2 号橙管居中在位，1 号目标槽为空；
- [02_grasp_src.side.png](../output/a07_dynamic_loop_20261225/02_grasp_src.side.png)：D435i 机身清晰避开前面板，指尖稳定双侧夹持；
- [03_reobserve_dst_held.side.png](../output/a07_dynamic_loop_20261225/03_reobserve_dst_held.side.png) 与 [03_reobserve_dst_held.rgb.png](../output/a07_dynamic_loop_20261225/03_reobserve_dst_held.rgb.png)：橙管在真实重力下悬空稳持于指尖，腕部相机无遮挡清晰重检目标 Tag 1；
- [05_retreat_clear.side.png](../output/a07_dynamic_loop_20261225/05_retreat_clear.side.png) 与 [05_retreat_clear.overview.png](../output/a07_dynamic_loop_20261225/05_retreat_clear.overview.png)：夹爪空退安全站距，橙管垂直稳立于 1 号目标槽，2 号源槽已空。

### 失夹安全互锁核验
- 在 `6000–7200` 步提升窗口上验证 A07 接触门控：正常轨迹放行（`nominal_lift_permitted = true`）；在 step `6500` 注入双侧接触归零故障后，互锁在 **step `6500` 当步立即触发停机**（`injected_drop_tripped = true`），拒绝继续后退或放置。

---

## 三、局限与下一步
- 本闭环使用 3 轴水平龙门验证固定工位 A07 动力学与视觉-抓取-越障-重观测-落位顺序，尚未接完整 6-DOF xArm 850 动力学关节联动；
- 真实小架孔径间隙仅 `0.30 mm/侧`（本仿真采用 `18 mm` 方槽导板以便验证 28 mm 越障高度与落座），返校完成 **A05 光学实测** 后需结合真实圆孔倒角与实际定位噪声做重复成功率统计。

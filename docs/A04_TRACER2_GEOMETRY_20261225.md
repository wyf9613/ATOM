# A04 用松灵官方 TRACER 2.0 几何替换占位底盘，解除驻车 15 mm 假碰撞

2026-12-25 UTC · [MoveIt FCL 零碰撞输出](../output/a04_tracer2_20261225/core.tsv) · [整机检查摘要](../output/a04_tracer2_20261225/model.json) · [旧驻车碰撞记录](PARKED_SCENE_20261223.md) · [旧来源核对](MOUNT_SOURCES_20261224.md)

**已采用松灵官方开源仓库 `agilexrobotics/ugv_gazebo_sim`（commit `49e93b4b936f33880f92102d9a1f0d8a8552efd5`）中的 `tracer/tracer2_description/urdf/tracer2_description.urdf` 简化原语尺寸更新底盘描述。MoveIt 2.12.4 FCL 整机驻车自碰撞复查结果由原来的 2 处 15 mm 轮-支座碰撞变为 `collision = 0`（`count = 0`，`bounds = 1`，退出码 `0`），`check_urdf` 与 12 项移动/描述软件测试全部通过。**

## 一、官方 TRACER 2.0 与旧占位模型的尺寸对照

旧模型 [tracer_review.urdf.xacro](../ros2_ws/src/atom_mobile_description/urdf/tracer_review.urdf.xacro) 并非松灵官方模型，其简化占位把车顶设在 `150 mm`、驱动轮半径设成 `82.5 mm`（顶部 `165 mm`）、轮距缩至 `±170 mm`，导致轮子捅出车顶 `15 mm` 并侵入 `|Y| ≤ 160 mm` 的铝型材支座实心包络。按官方 SolidWorks 导出的 `tracer2_description.urdf`（以地面 `base_link` / `base_footprint` 为 `Z = 0`）：

| 几何项 | 旧占位模型 | 松灵官方 TRACER 2.0 | 变化 |
|---|---|---|---|
| 车体原语碰撞箱 (L × W × H) | `720 × 590 × 100 mm`（`Z: 50–150 mm`） | `702 × 585 × 141 mm`（`X = −10.7 mm`，`Z: 28–169 mm`） | 顶面升至 **`169 mm`**（+19 mm），离地间隙 `28 mm` |
| 驱动轮尺寸（半径 × 宽） | `r = 82.5 mm, l = 60 mm` | **`r = 62.5 mm, l = 38 mm`** | 轮顶从 `165 mm` 降至 **`125 mm`**（低于车顶 `44 mm`） |
| 驱动轮位置 `(X, Y, Z)` | `(0, ±170, 82.5) mm` | **`(−18.818, ±262.35, 62.5) mm`** | 轮内缘距中心 `243.35 mm`，距支座（`160 mm`）横向净空 **`+83.35 mm`** |
| 四只万向轮球体（`tracer_harmonic.xacro`） | `r = 40 mm`，`x = ±260, y = ±200` | `r = 20 mm`，`x = +219.08 / −290.92, y = ±197.7 / ±183.0` | 与官方 `tracer2_description.urdf` 球心一致，底面齐平 `Z = 0` |
| 机械臂 `link_base` 离地高度 | `150 + 805 = 955 mm` | **`169 + 805 = 974 mm`** | 随真实车顶高度上移 `19 mm` |

> 说明：官方 `tracer2_description.urdf` 末尾存在 SolidWorks 导出的重复关节名拼写问题（`right_rea_joint` 与 `right_rear_joint` 同时指向 `right_rear_link`）；本次只提取其精确原语几何参数，保持 `atom_mobile_description` 清洁模块化结构与原 SRDF 链接名不变。

## 二、验收结果（断网 Docker `atom-sim-offline:20261212`）

- `verify_inherited.py`：31 项继承自研夹爪资产与 `7877811` 一致，无改动。
- `check_parked_gripper.py`：6 件自研夹爪网格摘要匹配；`wheel_top_minus_deck_mm = -44.0 mm`，`box_y_overlap_mm = 0 mm`，`visual_post_x_gap_mm = +58.682 mm`。
- `check_urdf /results/mobile.urdf`：通过。
- MoveIt 2.12.4 FCL 独立驻车检查（`tools/base/parked_scene`）：`core_exit = 0`，`detector = FCL`，`bounds = 1`，`collision = 0`，`count = 0`，`link_base Z = 0.974 m`。
- `pytest -q ros2_ws/src/atom_mobile_description/test/test_description.py ros2_ws/src/atom_base/test/test_simulation.py`：**12 passed in 2.30s**。

## 三、仍待返校实物复核的边界

- 铝型材支座（`arm_pedestal`）的占地长宽（`360 × 320 mm` 实心包络）、底板厚度、横梁及雷达支架（`X = 175–180 mm` 处与旧雷达示意盒的 5 mm 重叠）仍为未实测占位，须返校卷尺复核。
- 底盘仿真惯量保留原名义值（车体 `55 kg`、单轮 `2 kg`），待实物称重与驱动参数标定后更新。
- 实机运动仍须先完成现场急停、风险评估与物理标定，不得仅凭静态零位无碰撞启动实机。

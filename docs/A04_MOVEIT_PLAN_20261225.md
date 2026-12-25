# A04：TRACER 2.0 基线对齐与 MoveIt 2 整机收臂 / 预观测规划验证

2026-12-25 UTC · [整机规划报告](../output/a04_moveit_plan_20261225/whole_robot_plan.json) · [驻车规划回归](../output/a04_moveit_plan_20261225/check_mobile_moveit.json) · [规划脚本](../tools/base/plan_mobile_arm.py)

**结论**：在官方 AgileX TRACER 2.0 几何（`base_top_height = 0.169 m`、`link_base Z = 0.974 m`）清零驻车 FCL 自碰撞后，首次跑通 `ATOM_MOBILE_UF850` 整机（驻车静止底盘 + UF850 机械臂 + V2 夹爪/相机支架）的 **MoveIt 2（OMPL + FCL）四段收臂/展开/接近规划**、**两项主动碰撞反例拦截** 以及 **双层激光/IMU 净空复核**，全部通过，MoveIt 正常退出（`move_group_exit = 0`）。

---

## 一、历史 `0.15 m` 归档脚本基线差异说明

将默认车顶高度从旧占位 `0.15 m` 升级至官方 TRACER 2.0 `0.169 m` 后，仓库内脚本分工明确：

| 脚本 / 套件 | 作用范围 | 与 `0.169 m` 关系与处置 |
|---|---|---|
| `tools/base/parked_scene/compare.py`、`tools/base/station_check/review.py`、`tools/base/static_sensors/sensor_review.py` | 2026-12-23 / 12-24 **冻结历史快照回归**（显式断言旧占位 `collision=1, count=2, link_base Z=0.955 m` 与旧 URDF SHA256） | **保留历史快照不可变**，不篡改旧归档；新增 TRACER 2.0 基线独立归档于 `output/a04_tracer2_20261225/` 与 `output/a04_moveit_plan_20261225/` |
| `tools/base/check_mobile_moveit.py` | 驻车 MoveIt 规划与状态有效性检查 | 更新 `--parked-only` 守卫同时接受新名义 `0.169 m` 与历史 `0.15 m`，实跑 `--base-top-height 0.169` 通过（`parked_valid=true`, `moveit_code=1`, `waypoints_checked=9`, `move_group_exit=0`） |
| `tools/base/plan_mobile_arm.py`（新建） | 官方 `0.169 m` 整机四段 OMPL 规划 + 碰撞反例 + 双层激光/IMU 净空核验 | 全项通过（见下） |

---

## 二、双层激光与 IMU 净空核验（`simulate_drive=true, base_top_height=0.169`）

| 传感器链接 | 父链接 | 安装坐标 `(X, Y, Z)` (m) | 相对 `0.169 m` 车顶净空 (mm) | 相对支座前缘 `X = 0.160 m` |
|---|---|---|---:|---|
| `sim_scan`（上层切片） | `base_link` | `(0.250, 0.000, 0.250)` | **`+81.0 mm`** | 前置 `+90 mm` |
| `sim_scan_low`（下层切片） | `base_link` | `(0.250, 0.000, 0.180)` | **`+11.0 mm`** | 前置 `+90 mm` |
| `imu_link` | `base_link` | `(0.000, 0.000, 0.200)` | **`+31.0 mm`** | 居中 |

三项传感器在官方 TRACER 2.0 车顶高度下均严格位于车体上方且无支座遮挡（`passed: true`）。

---

## 三、MoveIt 2（OMPL + FCL）整机姿态、反例与四段规划结果

全部在断网 Docker `atom-sim-offline:20261212`、MoveIt 2.12.4、`allow_trajectory_execution=false`（仅规划，无实机/仿真执行）、底盘平面虚关节 `mobile_world` 严格驻车 `(0, 0, 0)` 下完成；使用 `LD_PRELOAD=libmoveit_simple_controller_manager.so` 规避 MoveIt 2.12.4 退出析构崩溃（`move_group_exit = 0`）。

### 3.1 四项工作位姿（FCL 全部 `valid = true, contacts = []`）
（UF850 工具相对 `−Z` 向 `+X` 仰角满足 `θ = j2 − j3 + j5`，`θ = π/2` 即严格水平朝 `+X`）

| 位姿名 | 关节角 `[j1..j6]` (rad) | `gripper_tcp` `(X, Y, Z)` (m) | `d435i_body` `(X, Y, Z)` (m) | 工具朝向四元数 `(x,y,z,w)` | 说明 |
|---|---|---|---|---|---|
| `parked_zero` | `[0, 0, 0, 0, 0, 0]` | `(0.1482, 0.0000, 0.9895)` | `(0.1500, 0.0730, 1.0625)` | `(1.0, 0, 0, 0)` | 零位垂直朝下，`link_base Z = 0.974 m` |
| `stow` | `[0, +0.25, −0.35, 0, −0.60, 0]` | `(0.2671, 0.0000, 1.1370)` | `(0.2689, 0.0730, 1.2100)` | `(1.0, 0, 0, 0)` | 收拢转运姿态，收束于底盘投影内 |
| `pre_observe` | `[0, −0.35, −1.55, 0, +0.3708, 0]` | `(0.8976, 0.0000, 1.6880)` | `(0.8247, 0.0730, 1.6898)` | `(0.7071, 0, 0.7071, 0)` | **严格水平朝 `+X`** 预观测姿态 |
| `approach_ready` | `[0, −0.65, −1.45, 0, +0.7708, 0]` | `(0.9586, 0.0000, 1.4575)` | `(0.8857, 0.0730, 1.4593)` | `(0.7071, 0, 0.7071, 0)` | **严格水平朝 `+X`** 前探接近姿态 |

### 3.2 两项主动碰撞反例（证明 FCL 碰撞检测真实生效）
- `neg_pedestal_hit` (`[0, −0.95, −0.25, 0, −0.40, 0]`): **`valid = false`**，检出 8 对真实碰撞，包括 `["arm_pedestal", "gripper_base"]`、`["arm_pedestal", "left_finger"]`、`["link_base", "camera_bracket"]` 等；
- `neg_deep_down_collision` (`[0, −1.50, −0.10, 0, 0, 0]`): **`valid = false`**，检出 5 对真实臂身自碰（`link4/5/6` vs `link_base/link1`）。

### 3.3 四段 OMPL 闭环轨迹规划（含 5× 密集插值逐点 FCL 复核）

| 轨迹段 | 规划耗时 (s) | 路径点数 | 5× 插值校验点数 | 无效/碰撞点 | 底盘虚关节运动 | 终点最大关节误差 (rad) | TCP 位移 (m) | 判定 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `parked_zero → stow` | `0.0202` | `18` | `86` | `0` | `0` | `0.009329` | `0.1902` | PASS |
| `stow → pre_observe` | `0.0102` | `31` | `151` | `0` | `0` | `0.009607` | `0.8376` | PASS |
| `pre_observe → approach_ready` | `0.0098` | `13` | `61` | `0` | `0` | `0.009806` | `0.2535` | PASS |
| `approach_ready → stow` | `0.0236` | `36` | `176` | `0` | `0` | `0.009842` | `0.7609` | PASS |

四段共校验 **474 个**轨迹点及插值子步，**`0` 碰撞**；规划耗时 `9.8–23.6 ms`。

---

## 四、剩余边界与实物核验项
- 当前规划为静态驻车状态下的自由空间自碰与支座/车体避碰验证，尚未加入外部实验台/试管架环境障碍物，也未驱动实机；
- 铝型材支座占地（当前占位 `360 × 320 mm`）与前方 Livox 实体支架净空仍须返校实测后最终定版。

# A08：双层激光真实到达间距抖动、单路丢包与中断恢复压测

2026-12-25 UTC · [归档结果](../output/a08_scan_stress_20261225/report.json) · [压测脚本](../tools/base/static_sensors/jitter_drop_stress.py) · [前置报告](SCAN_TRANSPORT_20261224.md)

**结论**：承接 [SCAN_TRANSPORT_20261224.md](SCAN_TRANSPORT_20261224.md) 的遗留项（“保留真实到达顺序和间距，并单独评估输入中断”），在断网 Docker（`atom-sim-offline:20261212`，单 CPU 上限，`rmw_fastrtps_cpp`，独立收发双进程，所有输出端替换为 `NoOutput` 守卫且软件急停保持）下，对生产 `VelocityGate`（`stop_dist = 0.40 m`）与 `FineAdjustServer`（`stop_dist = 0.25 m`）完成 **6 项双层激光传输压力测试**，**全部通过（`all_passed: true`）**。

---

## 一、六项测试结果汇总

| 测试项 | 工况说明 | 关键观测 | 判定 |
|---|---|---|---|
| **1. `recorded_arrival_spacing`** | 按 `output/static_sensors_20261224/series/` 原始 `at` 到达次序与真实层间间隔（`0.68–7.59 ms` 记录差，实际壁钟差 `3.95–11.59 ms`），回放全部 5 场景（`empty, far, high, low, both` × 7 帧） | 5/5 场景全部 35 帧与原判据 `[gate, fine]` 100% 一致；上层漏检的 `low` 场景 7/7 全部拦截 | PASS |
| **2. `asymmetric_jitter_sweep`** | 交替顺序注入层间壁钟抖动：`10 / 80 / 250 / 420 ms`（均 `< 500 ms`）对比 **`540 ms`**（`> 500 ms` 越界） | 实测壁钟差 `12.70 / 83.30 / 252.94 / 422.78 ms` 均放行 `[false, false]`；`542.87 ms` 立即锁存 `[true, true]`，后续完整新对恢复 `[false, false]` | PASS |
| **3. `upper_dropout`** | `/scan` 连续中断 3 帧（`0.4, 0.5, 0.6 s`），仅 `/scan_low` 持续到达 | `0.4 s` 挂起未刷新时龄，`0.5 s` 第二帧一到立即 `HOLD` `[true, true]` 且持续锁定；`0.7 s` 首半帧仍保持拦截，完整配对后恢复 | PASS |
| **4. `lower_dropout`** | `/scan_low` 连续中断 3 帧（`0.4, 0.5, 0.6 s`），仅 `/scan` 持续到达 | 与 `upper_dropout` 完全对称：`0.5 s` 立即 `HOLD`，单路上层绝不刷新配对时龄，完整配对后恢复 | PASS |
| **5. `total_blackout`** | 双路同时静默 `600 ms`（`/clock` 从 `0.301 s` 推至 `0.901 s`），随后补发 `501 ms` 陈旧帧对，再发新鲜对 | 静默后 `gate_fresh = false`、`fine_ready = false`；陈旧对两半帧均拒绝 `[true, true]`；新鲜完整对恢复 `[false, false]` | PASS |
| **6. `low_obstacle_jitter`** | 下层低障碍（`< 0.25 m`）比上层无障碍早到 `123.71 ms` | 下层到达瞬间即锁存 `[true, true]`；123.7 ms 后清晰上层到达仍维持 `[true, true]`，直至下一时刻双层全清配对才解除 | PASS |

---

## 二、安全边界说明
- 全程每条消息均在接收后校验 `VelocityGate` 处于 `stopped=True, enabled=False` 且无缓冲指令、`FineAdjustServer` 处于 `system_stopped=True, control_ready=False`，并验证 `fields` 规范化 SHA256 与发送端一致；
- 本压测验证的是 ROS 2 双进程配对逻辑与超时互锁在真实抖动/丢包下的正确性，不替代实机 Livox 点云驱动、真实局域网抖动或物理制动距离标定。

---

## 三、复现命令

```bash
# 在断网 Docker atom-sim-offline:20261212 中运行（单核、LOCALHOST DDS、无执行输出）：
python3 -B tools/base/static_sensors/jitter_drop_stress.py /results
# 结果归档：output/a08_scan_stress_20261225/report.json
```

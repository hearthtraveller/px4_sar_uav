# 2026-12-06 SAR 搜索基线验证

> 结论：**cone 3/3 + orange 3/3 = 6/6 通过**。
> 现有场景、现有墙/方块/目标，**未改 UE、未移动物体、未 spawn/destroy**。
> 每轮搜索 6/6 航点、下视覆盖 **64/64（100%）**、真实代理目标 finding +
> revisit、无 abort、无显著碰撞。
> 目标是场景内 `Cone_5` / `OrangeBall`，报告明确标注“代理目标，非人员检测”。

## 1. 任务口径

```text
takeoff 2 m
→ 4×4 m 矩形搜索（6 航点，2 m 间距）
→ 前视 DINO + Qwen 检测（cone / orange ball）
→ target_confirmed → finding 落盘
→ 360° scan（40 s，45°/步，dwell 3 s）
→ hover 2 s → land
```

- 搜索中心（map 绝对坐标）：
  - cone `(-8, +8)`；
  - orange `(+8, +8)`；
- 下视相机 `Down` + `coverage_monitor`（0.5 m 网格）；
- 速度 ≤0.4 m/s；任务 `max_duration_s=240`；
- `search.timeout_s=200`（显式含转场余量）；
- `scan.target_jump_accept=false`；
- 检测器目标世界高度门：
  - cone `max_world_up_m=3.0`；
  - orange `max_world_up_m=5.5`。

## 2. 结果

| run | 目标 | 覆盖 | findings | abort | 证据 |
|---|---|---|---|---|---|
| cone 1 | cone | 64/64 | #1 real + #2 revisit | 无 | `cone_run1/report.jsonl` |
| cone 2 | cone | 64/64 | #1 real + #2 revisit | 无 | `cone_run2/report.jsonl` |
| cone 3 | cone | 64/64 | #1 real + #2 revisit | 无 | `cone_run3/report.jsonl` |
| orange 1 | orange | 64/64 | #1 real + #2 revisit | 无 | `orange_run1/report.jsonl` |
| orange 2 | orange | 64/64 | #1 real + #2 revisit | 无 | `orange_run2/report.jsonl` |
| orange 3 | orange | 64/64 | #1 real + #2 revisit | 无 | `orange_run3/report.jsonl` |

- cone 真实世界点约 `(-34, 33, 1.5–2.2)`；
- orange 真实世界点约 `(30, 32, 3.8–4.7)`；
- 第二轮 finding 是同一目标的 revisit（`revisit_of=1`，状态 `inspected`）；
- 每轮 `findings_saved`，`logs/findings/` 有完整记录；
- 下视热力图随报告保存。

## 3. 失败轮次与修复

### 3.1 假目标 `(-25, -16, z≈5.3–6.5)`

- 现象：Qwen 把远处高处方块通过为 cone，进入 hover/新 step 后
  被记为 finding；真实 cone 反而被 50 m 静态跳变门拒绝。
- 根因：
  1. 每进入新 step 清空 `_last_confirmed_target`，跨 step 跳变门失效；
  2. 没有目标世界高度门；
  3. 假目标 z 5.3–6.5，真实 cone z 1.5–2.2、orange z 3.8–4.7。
- 修复：
  - 跨 step 保留 `_last_confirmed_target`（目标丢失/新任务仍清空）；
  - 检测器新增 `max_world_up_m`，SAR 按目标设置 3.0 / 5.5；
  - scan step 也设 `target_jump_accept=false`；
  - 失败报告 `report_20261206-120518-752`、`120945-653`、`121315-365`。

### 3.2 search step 超时

- 现象：从远处转场到搜索区时，search step 按纯搜索路径估算超时，
  未计入 18 m 转场，出现 `step_timeout:search`。
- 修复：`search.timeout_s` 显式参数并纳入执行器；SAR 任务设为 200 s，
  `max_duration_s=240`。
- 失败报告 `report_20261206-122249-086`。

### 3.3 `run_dino_detector.sh` 空 best_label

- `BEST_LABEL` 为空时传 `-p best_label:=` 导致 ROS 参数解析失败；
  修复为仅在非空时传该参数。

## 4. 验收

1. 搜索 6/6：6/6 轮；
2. 下视覆盖 ≥90%：6/6 轮均为 **100%（64/64）**；
3. `target_confirmed` + finding：6/6 轮；
4. 无 abort/显著碰撞：6/6 轮；
5. 报告含 coverage/findings；`logs/findings/` 持久化；
6. 场景未改动，未使用物体坐标；
7. 全仓测试 **385 passed / 2 skipped**。

## 5. 边界

- 代理目标（cone/orange），**不是人员检测**；
- 静态目标；无移动目标；
- 单目标；无多目标同时搜索/选择；
- 搜索区域 4×4 m，高度 2 m，下视覆盖 100%；
- 样本 3+3，不能外推为全场景稳定；
- 未做 >8 m 搜索区、复杂遮挡、真机。

## 6. 复现

```bash
# 栈需带下视相机 + coverage + offboard
scripts/bringup.sh with_arbiter:=true with_down_camera:=true camera_rate_hz:=2.5

# 3 轮基线（自动重启检测器、保存报告/findings/heatmap）
scripts/run_sar_baseline.sh cone 3
scripts/run_sar_baseline.sh orange 3
```

证据目录：`logs/stability/sar_20261206_final/`
（`summary.txt`、6 个 clean run、`failed/` 失败轮次）。

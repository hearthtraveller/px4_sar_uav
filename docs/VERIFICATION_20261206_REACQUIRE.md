# 2026-12-06 真实“丢失 → 重捕获 → 继续接近”验证

> 结论：**2/2 成功**。acquire 中停检测器 12 s，任务报 `acquire_target_lost`，
> 扫描期间重启检测器后重新确认目标，第二次 acquire_done，无 abort。
> 同场景/同点位；不改变场景、不使用 AirSim 物体坐标。

## 1. 代码变更

- `mission/executor_core.py`：新增 `reacquire_candidate_ok` 纯函数；
- `mission/task_executor.py`：
  - `acquire_target_lost` 时清空旧目标身份与跳变候选，同时保存
    `reacquire_reference`（最后丢失点）；
  - 扫描重捕获候选必须距 `reacquire_reference` ≤ 10 m（默认，
    `reacquire_max_distance_m`），拒绝远距假目标；
  - 扫描窗口（默认 18 s）内重复 base/+90/-90，而不是只扫三个方向一次；
  - 扫描窗口到期仍无目标 → `search_failed_return(reacquire_timeout)`。
- 单测：**373 passed / 2 skipped**。

## 2. 测试方法

```text
clean start（AirSim reset + PX4 z 重试 + 栈/supervisor/detector）
→ cone fresh acquire
→ acquire 开始约 8 s 后 kill 检测器
→ 8 s 后任务 acquire_target_lost，进入扫描
→ 再过 12 s 重启检测器（扫描窗口内）
→ 期望：第二次 target_confirmed → 第二次 search_acquire_start → acquire_done
```

## 3. 结果

### run 1

- 报告：`logs/tasks/report_20261206-110718-312.jsonl`
- 首次确认 12.17 s；acquire_start 17.23 s
- `acquire_target_lost` 31.73 s（age 8.0，count 1）
- `target_identity_reset`，reference=(-33.57, 33.41, 1.59)
- 第二次确认 45.19 s；第二次 acquire_start 50.23 s
- `search_acquire_done` 137.83 s
- 无 abort / failed_return
- AirSim 原始 `has_collided=True` 为 Ground_2、penetration 0（地面轻接触，
  项目 collision_filter 过滤，不构成显著碰撞）

### run 2

- 报告：`logs/tasks/report_20261206-111051-865.jsonl`
- 首次确认 11.79 s；acquire_start 16.84 s
- `acquire_target_lost` 31.94 s（count 1）
- 第二次确认 45.28 s；第二次 acquire_start 50.34 s
- `search_acquire_done` 137.74 s
- 无 abort / failed_return / 碰撞

## 4. 失败轮次与修复

修复前（`report_20261206-110333-982`）：

- 丢失后完全清空目标身份，扫描在 +90° 方向确认了 51 m 外的假目标
  (-22.66,-16.39)；
- 任务改飞假目标，随后丢失 count 2 → 失败返航；
- 扫描只执行 base/+90/-90 一次，检测器重启时已错过 base 方向。

修复后：

- 扫描候选限制在最后丢失点 10 m 内，远距假目标被拒绝；
- 扫描在 18 s 窗口内重复，检测器重启后能再次看到 base 方向；
- 两次复飞均在约 45 s 重新确认真实 cone 并完成第二次 acquire。

## 5. 边界

- 未单独测试“停 4 s（<8 s）不触发丢失”的场景；连续 6/6 稳定批次和
  8 s lost 阈值提供了连续性的边界证据；
- 仍是静态目标、同场景/同点位；
- 真实移动目标/多目标、A* offboard 未做。

# 2026-12-06 多目标 / 提示词选择验证

> 结论：**2/2 轮通过**。同一 detector 同时跑 `orange ball` 与 `cone` 两个 prompt，
> 两个目标都在 360° 扫描中被确认；`/perception/best` 每轮只发布
> `BEST_LABEL` 指定的 label（第一轮 orange、第二轮 cone），Qwen 按各自 label
> 复核并拒绝大量背景假目标。无 abort、无显著碰撞。
> 场景仍为 `OrangeBall` 与 `Cone_5`，未修改场景/物体位姿，不使用 AirSim 物体坐标。

## 1. 代码变更

- `perception/victim_detector.py`
  - 新增 `target_prompts`（逗号分隔）与 `best_label` 参数；
  - 每帧对每个 prompt 独立运行 DINO，detection label=对应 prompt；
  - Qwen 复核使用 detection label，而不是固定 `target_prompt`；
  - `/perception/best` 只发布 `best_label` 匹配的 confirmed track；
  - `/perception/health` 增加 `target_prompts` / `best_label`；
  - 修正日志：被 label 过滤时不再误报“语义复核拒绝”。
- `perception/tracking.py`
  - track 关联增加 label 约束，不同 label 不合并；
  - 新增纯函数 `label_matches`（支持 `orange` 匹配 `orange ball`）。
- `scripts/run_dino_detector.sh`
  - 支持 `TARGET_PROMPTS` / `BEST_LABEL` 环境变量。
- `scripts/log_perception.py`
  - 额外记录 `/perception/tracks` 与 `/perception/best_meta`。
- `examples/tasks/scan_360_multitarget.json`
  - 3 m 起飞，360° 步进扫描（48 s，45°/步，dwell 3 s），无 acquire。
- 单测：**375 passed / 2 skipped**。

## 2. 测试方法

```text
clean start（AirSim reset + PX4 z 重试 + 栈/supervisor/detector/logger）
→ detector: TARGET_PROMPTS="orange ball,cone"
→ scan_360_multitarget.json（--no-hold-on-target）
→ 记录 tracks（两 label）与 best（selected label）
→ 第二轮只改 BEST_LABEL="cone" 复飞
```

- 任务不进入 acquire；`best` 不触发悬停。
- 场景中 orange 约 (30.8, 27.9)，cone 约 (-33.6, 33.5)；
  出生点前视约在 +43° / +135°，扫描步进会分别居中。
- 证据目录：`logs/stability/multitarget_20261206/`。

## 3. 结果

### run 1：BEST_LABEL=orange ball

- 报告：`logs/tasks/report_20261206-111858-964.jsonl`
- 扫描朝向：127.3 → 172.9 → -144.0 → -100.7 → -56.6 → -13.5 → 30.7 → 74.4°；
  `scan_complete` 55.24 s，任务 65.64 s 正常结束。
- `tracks` 中两个 label 都出现并被确认：
  - orange 真实目标 best 世界点约 **(30.4, 31.9, 3.9)**；Qwen confidence 0.98；
  - cone 真实目标 track 世界点约 **(-33.6, 33.5, 1.7)**，确认 9 帧。
- `/perception/best` **14 条，全部 label=orange ball**，全部指向真实 orange；
  cone 的确认 track 没有进入 best。
- Qwen `ok=2 / rejected=16`：两个真实目标各通过一次；背景方块/墙等假目标被拒。
- 无 abort / failed_return；`has_collided=False`。

### run 2：BEST_LABEL=cone

- 报告：`logs/tasks/report_20261206-112104-775.jsonl`
- 扫描朝向：120.5 → 166.3 → -149.1 → -104.9 → -60.5 → -16.2 → 28.4 → 72.6°；
  任务 66.34 s 正常结束。
- `tracks` 中两个 label 都出现并被确认：
  - cone 真实目标 track 32 世界点约 **(-33.8, 33.4, 1.7)**，17 hits；
  - orange 真实目标也被 Qwen 通过（world 约 (30.7, 31.5)），但被
    `BEST_LABEL=cone` 正确过滤，不发布 best。
- `/perception/best` **27 条，全部 label=cone**，全部指向真实 cone；
- Qwen `ok=3 / rejected=14`；错误 label 的检测（例如用 cone prompt 检到橙色球）
  被 Qwen 拒绝。
- 无 abort / failed_return；`has_collided=False`。

## 4. 关键观察

- 多 prompt 会让背景假目标数量增加（每帧两套 DINO），但
  **3-hit 确认 + Qwen 按 label 复核 + best label 过滤** 后，发布的 best
  始终是真实目标。
- 两个真实目标都在扫描中被确认，说明 label 关联没有把 orange/cone 合并。
- 一次任务只选择一个 label 输出；任务层尚未把 TaskSpec target label 自动传给
  detector。

## 5. 边界

- 未实现“同帧双目标居中”（场景/FOV 不支持）；
- 未实现一次任务连续 acquire 两个目标；
- 仍是静态目标、同场景/同点位，样本 1/1 per label；
- 真实移动目标、A* offboard 未做。

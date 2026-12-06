# P0.4：多目标 / 提示词选择

> 状态：已完成（2026-12-06，两轮扫描 2/2）
> 前提：单目标 cone/orange fresh acquire 3/3+3/3；真实重捕获 2/2；
> 场景仍为 `OrangeBall` 与 `Cone_5`，不修改场景/物体位姿。

## 1. 场景约束

- 两个目标相对出生点约在 ±45° 方向；前视 FOV 90°，原点视角两者都在边缘；
- 目标距离约 43–47 m，飞到南侧拉大视角会超过检测器 50 m geofence；
- 因此**同时居中两个目标**在现有场景/FOV 下不可行，本轮不做“同帧双目标居中”。

## 2. 目标

在现有场景中实现并验证：

```text
同一 detector 支持多个目标 prompt
→ 每帧对每个 prompt 做 DINO
→ track 按 label 关联，禁止跨 label 合并
→ Qwen 按 detection label 复核
→ /perception/best 只发布 selected label
→ 360° scan 中两个目标都能被检测/跟踪，best 始终是选定 label
```

## 3. 设计

- `victim_detector` 参数：
  - `target_prompts`：逗号分隔，例如 `orange ball,cone`；
  - `best_label`：只发布该 label 的 confirmed track；空=最高分；
  - 兼容旧 `target_prompt`（单目标）。
- 每帧对每个 prompt 运行 DINO（latency 叠加，2.5 Hz 相机可接受）；
  detection label=prompt。
- `TargetTracker` 关联增加 label 约束：不同 label 不合并。
- Qwen 复核使用 detection label（而不是固定 `target_prompt`）。
- `/perception/tracks` 保留全部 label；`/perception/best` 只发 selected。
- `run_dino_detector.sh` 增加 `TARGET_PROMPTS` / `BEST_LABEL` 环境变量。

## 4. 验证方案（已完成）

1. 空中 360° scan（3 m，`scan` 48 s，step 45°，dwell 3 s），
   任务执行器用 `--no-hold-on-target`，避免 best 触发悬停。
2. detector 启动：
   ```bash
   TARGET_PROMPTS="orange ball,cone" BEST_LABEL="orange ball" \
     scripts/run_dino_detector.sh "orange ball"
   ```
   记录 `/perception/tracks`（两 label）和 `/perception/best`（只 orange）。
3. 第二轮 `BEST_LABEL="cone"`，确认 best 只 cone。
4. 不改场景；无 acquire/offboard；scan 结束 land。

## 5. 验收（已完成）

1. 两 label 的 track 都出现（scan 覆盖 ±45°）：**是**；
2. 每轮 `/perception/best` 的 label 与 BEST_LABEL 一致，不出现另一 label：
   run 1 全部 orange（14/14），run 2 全部 cone（27/27）；
3. Qwen 复核按 label 正常通过/拒绝：
   run 1 `ok=2/rejected=16`，run 2 `ok=3/rejected=14`；
4. 无碰撞、无控制异常：两轮 `done`，无 abort/failed_return，
   `has_collided=False`；
5. 单测/编译通过：**375 passed / 2 skipped**。

证据：[VERIFICATION_20261206_MULTITARGET.md](VERIFICATION_20261206_MULTITARGET.md)、
`logs/stability/multitarget_20261206/`。

## 6. 非目标

- 同帧双目标居中；
- 一次任务连续 acquire 两个目标；
- 真实移动目标；
- A* offboard。

## 7. 后续

- 任务层把 TaskSpec target label 传给 detector，做“多目标候选 → 选择”；
- A* offboard 执行链与 SAR 基线。
